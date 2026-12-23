#include "rokae_sdk.hpp"
#include "CommandPacer.hpp"
#include "ImpedanceSettling.hpp"
#include "Logger.hpp"
#include "TargetTrace.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <pthread.h>
#include <rokae/robot.h>
#include <rokae/utility.h>
#include <sched.h>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <unistd.h>
#include <vector>
namespace aviator {
namespace {
void check(const std::error_code& ec, const char* action) {
    if (ec)
        throw std::runtime_error(std::string(action) + ": " + ec.message() + " [" +
                                 ec.category().name() + ":" + std::to_string(ec.value()) + "]");
}
} // namespace
class RokaeArm::Impl {
  public:
    rokae::ArRobot robot;
    mutable std::recursive_mutex
        lifecycle_mutex; // Arm lifecycle only; hand I/O never takes this lock.
    std::shared_ptr<rokae::RtMotionControlCobot<7>> rt;
    std::array<double, 7> stiffness{};
    std::array<double, 16> tool{};
    // RH56FTP tool: kg, CoG in metres, inertia in kg*m^2.
    const rokae::Load load{0.71, {0.02134, -0.02368, 0.11188}, {0.0, 0.0, 0.0}};
    std::string endpoint;
    std::function<rokae::JointPosition()> control_loop;
    std::function<void(const std::array<double, 7>&)> initialize_target;
    TargetTrace target_trace;
    uint64_t loop_epoch = 0, trace_serial = 0;
    bool trace_written = false;
    mutable std::mutex error_mutex;
    std::exception_ptr callback_error;
    bool in_rt_mode = false; // Mode change can succeed before controller acquisition fails.
    bool powered = false, receiving = false, moving = false, looping = false, prepared = false;
    static constexpr int rt_priority = 80;
    std::atomic<unsigned long long> callbacks{0}, drained{0};
    std::atomic<double> max_gap_ms{0}, max_callback_us{0};
    std::atomic<int> thread_policy{-1}, thread_priority{-1};
    bool timing_reported = false;
    std::chrono::steady_clock::time_point previous_callback{};
    CommandPacer command_pacer;
    std::thread receiver;
    std::atomic<bool> receiver_stop{false};
    std::mutex sample_mutex;
    RokaeSample latest_sample, callback_sample;
    // The robot connection survives mode changes. Its old RT controller does not.
    void leaveRealtime() {
        std::error_code ec;
        robot.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec, false);
        check(ec, "setMotionControlMode(NrtCommand)");
        in_rt_mode = false;
        if (rt)
            rt->disconnectNetwork();
        rt.reset();
    }
    void enterRealtime(const std::function<void()>& cancelled) {
        if (in_rt_mode || rt || receiving || moving || looping || receiver.joinable())
            throw std::logic_error("Previous realtime session still active");
        std::error_code ec;
        cancelled();
        robot.setRtNetworkTolerance(90, ec);
        check(ec, "setRtNetworkTolerance");
        cancelled();
        robot.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec, false);
        check(ec, "setMotionControlMode(RtCommand)");
        in_rt_mode = true;
        cancelled();
        rt = robot.getRtMotionController().lock();
        if (!rt)
            throw std::runtime_error("getRtMotionController returned null");
        cancelled();
        rt->setEndEffectorFrame(tool, ec);
        check(ec, "setEndEffectorFrame");
        cancelled();
        rt->setLoad(load, ec);
        check(ec, "setLoad");
        Logger::info("[Rokae {}] RT load mass_kg={} cog_m=[{}, {}, {}] inertia_kg_m2=[{}, {}, {}]",
                     endpoint, load.mass, load.cog[0], load.cog[1], load.cog[2], load.inertia[0],
                     load.inertia[1], load.inertia[2]);
    }
    void startHold(const std::function<void()>& cancelled, const char*& stage) {
        // Delay each subscription until this arm is ready to drain it. Both arms
        // finish their blocking RT configuration before either one starts streaming.
        stage = "startReceiveRobotState";
        cancelled();
        if (receiving || receiver.joinable())
            throw std::logic_error("Realtime state subscription still active");
        receiving = true; // Also clean up a partially started SDK subscription.
        robot.startReceiveRobotState(std::chrono::milliseconds(1),
                                     {rokae::RtSupportedFields::jointPos_m,
                                      rokae::RtSupportedFields::jointVel_m,
                                      rokae::RtSupportedFields::tcpPose_m});
        stage = "drain realtime state";
        cancelled();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
        while (robot.updateRobotState(std::chrono::steady_clock::duration::zero())) {
            cancelled();
            if (std::chrono::steady_clock::now() >= deadline)
                throw std::runtime_error("Realtime state queue did not drain within 100 ms");
        }
        stage = "jointPos before startMove";
        cancelled();
        std::error_code ec;
        const auto held = robot.jointPos(ec);
        check(ec, stage);
        for (double q : held)
            if (!std::isfinite(q))
                throw std::runtime_error("Nonfinite impedance hold position");
        cancelled();
        initialize_target(held);
        std::ostringstream position;
        for (double q : held)
            position << ' ' << q;
        Logger::info("[Rokae {}] initial_position_rad source=jointPos:{}", endpoint, position.str());
        previous_callback = {};
        command_pacer.reset();
        cancelled();
        stage = "setControlLoop";
        rt->setControlLoop(control_loop, rt_priority, false);
        cancelled();
        stage = "startMove(jointImpedance)";
        moving = true;
        const auto began = std::chrono::steady_clock::now();
        rt->startMove(rokae::RtControllerMode::jointImpedance);
        Logger::info("[Rokae {}] startMove elapsed_ms={}", endpoint,
                     std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - began).count());
        cancelled();
        stage = "start latest-state receiver";
        startReceiver();
        cancelled();
        stage = "startLoop";
        looping = true;
        ++loop_epoch;
        rt->startLoop(false);
    }
    RokaeSample readSample() {
        RokaeSample sample;
        auto read = [&](const char* field, auto& value) {
            const int rc = robot.getStateData(field, value);
            if (rc)
                throw std::runtime_error(std::string("getStateData(") + field + ") returned " +
                                         std::to_string(rc));
        };
        read(rokae::RtSupportedFields::jointPos_m, sample.position);
        read(rokae::RtSupportedFields::jointVel_m, sample.velocity);
        read(rokae::RtSupportedFields::tcpPose_m, sample.tcp);
        sample.received_time =
            std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
                .count();
        return sample;
    }
    void stopReceiver() {
        receiver_stop = true;
        if (receiver.joinable())
            receiver.join();
    }
    // Sole SDK state consumer while running. Drop intermediate frames; only the
    // newest fully decoded snapshot reaches controlLoop. The SDK's internal
    // transport queue cannot be removed through its public interface.
    void startReceiver() {
        receiver_stop = false;
        const auto drain = [&] {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
            while (robot.updateRobotState(std::chrono::steady_clock::duration::zero())) {
                if (receiver_stop)
                    return;
                if (std::chrono::steady_clock::now() >= deadline)
                    throw std::runtime_error("State receiver cannot catch up within 100 ms");
            }
        };
        // startMove may have accumulated feedback. Seed from the latest packet
        // before starting callbacks, without concurrent SDK state access.
        if (!robot.updateRobotState(std::chrono::milliseconds(100)))
            throw std::runtime_error("No realtime feedback before startLoop");
        drain();
        latest_sample = callback_sample = readSample();
        receiver = std::thread([this] {
            try {
                auto fresh = std::chrono::steady_clock::now();
                while (!receiver_stop) {
                    if (!robot.updateRobotState(std::chrono::milliseconds(3))) {
                        if (std::chrono::steady_clock::now() - fresh >
                            std::chrono::milliseconds(100))
                            throw std::runtime_error(
                                "Realtime feedback receiver timeout (>100 ms)");
                        continue;
                    }
                    const auto deadline =
                        std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
                    unsigned extra = 0;
                    while (!receiver_stop &&
                           robot.updateRobotState(std::chrono::steady_clock::duration::zero())) {
                        ++extra;
                        if (std::chrono::steady_clock::now() >= deadline)
                            throw std::runtime_error(
                                "State receiver cannot catch up within 100 ms");
                    }
                    if (extra)
                        drained.fetch_add(extra, std::memory_order_relaxed);
                    if (receiver_stop)
                        break;
                    auto sample = readSample();
                    {
                        std::lock_guard<std::mutex> lock(sample_mutex);
                        latest_sample = sample;
                    }
                    fresh = std::chrono::steady_clock::now();
                }
            } catch (...) {
                std::lock_guard<std::mutex> lock(error_mutex);
                if (!callback_error)
                    callback_error = std::current_exception();
            }
        });
    }
    std::string timing() const {
        return "RT callbacks=" + std::to_string(callbacks.load()) +
               " max_gap_ms=" + std::to_string(max_gap_ms.load()) +
               " max_callback_us=" + std::to_string(max_callback_us.load()) +
               " scheduling_policy=" + std::to_string(thread_policy.load()) +
               " priority=" + std::to_string(thread_priority.load()) +
               " requested_FIFO_priority=" + std::to_string(rt_priority);
    }
    // 只在 startMove 被拒绝、实时回调尚未启动时查询，保留清理前的实际状态。
    void printStartFailure() {
        const std::string prefix = "[Rokae " + endpoint + "] ";
        auto printState = [&](const char* name, auto state, const std::error_code& ec,
                              std::initializer_list<const char*> labels) {
            if (ec) {
                aviator::Logger::error("{}{} query failed: {} [{}:{}]", prefix, name, ec.message(),
                                       ec.category().name(), ec.value());
            } else {
                const int value = static_cast<int>(state);
                const char* label = value >= 0 && static_cast<size_t>(value) < labels.size()
                                        ? *(labels.begin() + value)
                                        : "unknown";
                aviator::Logger::error("{}{}={}({})", prefix, name, label, value);
            }
        };
        std::error_code ec;
        const auto power = robot.powerState(ec);
        printState("powerState", power, ec, {"on", "off", "estop", "gstop"});
        ec.clear();
        const auto mode = robot.operateMode(ec);
        printState("operateMode", mode, ec, {"manual", "automatic"});
        ec.clear();
        const auto state = robot.operationState(ec);
        printState("operationState", state, ec,
                   {"idle", "jog", "rtControlling", "drag", "rlProgram", "demo", "dynamicIdentify",
                    "frictionIdentify", "loadIdentify", "moving", "jogging"});
        ec.clear();
        const auto logs =
            robot.queryControllerLog(10, {rokae::LogInfo::warning, rokae::LogInfo::error}, ec);
        if (ec) {
            aviator::Logger::error("{}queryControllerLog failed: {} [{}:{}]", prefix, ec.message(),
                                   ec.category().name(), ec.value());
            return;
        }
        aviator::Logger::error("{}Recent controller warnings/errors (may include older events): {}",
                               prefix, logs.size());
        for (const auto& log : logs)
            aviator::Logger::error("{}controller_log id={} time={} content={} repair={}", prefix,
                                   log.id, log.timestamp, log.content, log.repair);
    }
    // Called only on the non-RT stop path, after stopLoop has joined the producer.
    void writeTargetTrace() noexcept {
        if (!target_trace.armed() || trace_written)
            return;
        try {
            target_trace.poll();
            const auto path = "/tmp/aviator-target-trace-" + std::to_string(getpid()) + "-" +
                              std::to_string(reinterpret_cast<uintptr_t>(this)) + "-" +
                              std::to_string(++trace_serial) + ".csv";
            std::ofstream out(path);
            out.exceptions(std::ios::failbit | std::ios::badbit);
            out << std::setprecision(17) << "# endpoint=" << endpoint
                << "\n# boundary=application_callback_return_before_sdk_filter"
                << "\n# trigger_mono_us=" << target_trace.trigger()
                << "\n# dropped_frames_since_enable=" << target_trace.dropped()
                << "\n# capture_capacity_reached=" << target_trace.full()
                << "\n# expected_target_rad=";
            for (double q : target_trace.expected())
                out << q << ' ';
            out << "\nmono_us,callback,loop_epoch";
            for (const auto* group : {"target_rad", "measured_rad", "velocity_rad_s"})
                for (int j = 1; j <= 7; ++j)
                    out << ',' << group << j;
            out << '\n';
            double max_change = 0, max_error = 0, max_step = 0;
            size_t post = 0;
            const TargetTraceFrame* previous = nullptr;
            for (const auto& f : target_trace.frames()) {
                out << f.mono_us << ',' << f.callback << ',' << f.loop_epoch;
                for (const auto* q : {&f.target, &f.measured, &f.velocity})
                    for (double v : *q)
                        out << ',' << v;
                out << '\n';
                if (f.mono_us >= target_trace.trigger()) {
                    ++post;
                    for (int j = 0; j < 7; ++j) {
                        max_change = std::max(max_change,
                                              std::abs(f.target[j] - target_trace.expected()[j]));
                        max_error = std::max(max_error, std::abs(f.target[j] - f.measured[j]));
                        if (previous)
                            max_step =
                                std::max(max_step, std::abs(f.target[j] - previous->target[j]));
                    }
                }
                previous = &f;
            }
            out.close();
            trace_written = true;
            Logger::info(
                "Target trace endpoint={} file={} post_frames={} dropped={} capacity_reached={} "
                "max_target_change_rad={} max_target_step_rad={} max_tracking_error_rad={}",
                endpoint, path, post, target_trace.dropped(), target_trace.full(), max_change,
                max_step, max_error);
        } catch (const std::exception& e) {
            try {
                Logger::error("Target trace export failed endpoint={}: {}", endpoint, e.what());
            } catch (...) {
            }
        }
    }
    void stop(bool emergency = false) {
        std::lock_guard<std::recursive_mutex> rpc(lifecycle_mutex);
        std::exception_ptr error;
        auto attempt = [&](const char* action, auto fn) {
            try {
                fn();
            } catch (const std::exception& e) {
                aviator::Logger::error("[Rokae {}] {}: {}", endpoint, action, e.what());
                if (!error)
                    error = std::current_exception();
            } catch (...) {
                aviator::Logger::error("[Rokae {}] {}: unknown exception", endpoint, action);
                if (!error)
                    error = std::current_exception();
            }
        };
        if (looping)
            attempt("stopLoop (includes asynchronous SDK errors)", [&] {
                rt->stopLoop();
                looping = false;
            });
        if (moving)
            attempt("stopMove", [&] {
                rt->stopMove();
                moving = false;
            });
        const auto cleanupReceiver = [&] {
            attempt("join state receiver", [&] { stopReceiver(); });
            if (receiving)
                attempt("stop state reception", [&] {
                    robot.stopReceiveRobotState();
                    receiving = false;
                });
        };
        if (!emergency)
            cleanupReceiver();
        if (powered || emergency)
            attempt("power off", [&] {
                std::error_code ec;
                robot.setPowerState(false, ec);
                check(ec, "setPowerState(false)");
                if (emergency) {
                    const auto power = robot.powerState(ec);
                    check(ec, "powerState after emergency power off");
                    if (power != rokae::PowerState::off && power != rokae::PowerState::estop &&
                        power != rokae::PowerState::gstop)
                        throw std::runtime_error("Power-off not confirmed: " + endpoint);
                }
                powered = false;
            });
        prepared = false;
        // Let the caller power off the other arm before joining receivers/exporting traces.
        if (emergency) {
            if (error)
                std::rethrow_exception(error);
            return;
        }
        if (in_rt_mode && !powered && !looping && !moving && !receiving && !receiver.joinable())
            attempt("disconnect RT after disable", [&] { leaveRealtime(); });
        writeTargetTrace();
        if (!timing_reported && callbacks.load() > 0) {
            timing_reported = true;
            // 只在停止周期线程后输出；不在实时回调中打印。
            aviator::Logger::error("[Rokae {}] {}", endpoint, timing());
        }
        if (error)
            std::rethrow_exception(error);
    }
    ~Impl() {
        try {
            stop();
        } catch (...) {
        }
        std::error_code ec;
        robot.setMotionControlMode(rokae::MotionControlMode::Idle, ec);
        robot.disconnectFromRobot(ec);
    }
};
RokaeArm::RokaeArm(const std::string& ip, const std::string& local_ip,
                   const std::array<double, 16>& tool, const std::array<double, 7>& stiffness)
    : impl_(std::make_unique<Impl>()) {
    auto& s = *impl_;
    s.endpoint = "robot=" + ip + " local=" + local_ip;
    s.stiffness = stiffness;
    s.robot.connectToRobot(ip, local_ip);
    std::error_code ec;
    s.robot.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
    check(ec, "setMotionControlMode(NrtCommand)");
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    s.robot.setOperateMode(rokae::OperateMode::automatic, ec);
    check(ec, "setOperateMode");
    s.tool = tool;
    auto toolset = s.robot.toolset(ec);
    check(ec, "toolset");
    std::array<double, 6> tool_pose{};
    rokae::Utils::transArrayToPosture(tool, tool_pose);
    toolset.end = rokae::Frame(tool_pose);
    toolset.ref = rokae::Frame();
    toolset.load = s.load;
    s.robot.setToolset(toolset, ec);
    check(ec, "setToolset");
}
RokaeArm::~RokaeArm() = default;
std::array<double, 7> RokaeArm::position() const {
    const auto began = std::chrono::steady_clock::now();
    std::lock_guard<std::recursive_mutex> rpc(impl_->lifecycle_mutex);
    const auto acquired = std::chrono::steady_clock::now();
    std::error_code ec;
    auto q = impl_->robot.jointPos(ec);
    const auto done = std::chrono::steady_clock::now();
    if (done - began > std::chrono::milliseconds(100))
        Logger::warn("[Rokae {}] Slow jointPos lock_wait_ms={} sdk_ms={} error={}", impl_->endpoint,
                     std::chrono::duration<double, std::milli>(acquired - began).count(),
                     std::chrono::duration<double, std::milli>(done - acquired).count(),
                     ec.value());
    check(ec, "jointPos");
    return q;
}
std::string RokaeArm::diagnostics() const {
    std::lock_guard<std::recursive_mutex> rpc(impl_->lifecycle_mutex);
    std::string result = "[Rokae " + impl_->endpoint + "] SDK hasMotionError=" +
                         (impl_->rt && impl_->rt->hasMotionError() ? "true" : "false");
    std::exception_ptr error;
    {
        std::lock_guard<std::mutex> lock(impl_->error_mutex);
        error = impl_->callback_error;
    }
    if (error) {
        try {
            std::rethrow_exception(error);
        } catch (const std::exception& e) {
            result += std::string(" callback_error=") + e.what();
        } catch (...) {
            result += " callback_error=unknown exception";
        }
    } else
        result += " callback_error=none captured (SDK errors may be reported by stopLoop)";
    return result + " " + impl_->timing();
}
RokaeTiming RokaeArm::timing() const {
    const auto& s = *impl_;
    return {s.callbacks.load(std::memory_order_relaxed),
            s.max_gap_ms.load(std::memory_order_relaxed),
            s.max_callback_us.load(std::memory_order_relaxed),
            s.thread_policy.load(std::memory_order_relaxed),
            s.thread_priority.load(std::memory_order_relaxed),
            s.drained.load(std::memory_order_relaxed)};
}
void RokaeArm::beginTargetTrace(const std::array<double, 7>& expected) {
    auto& s = *impl_;
    const auto now = std::chrono::duration_cast<std::chrono::microseconds>(
                         std::chrono::steady_clock::now().time_since_epoch())
                         .count();
    if (s.target_trace.begin(now, expected))
        Logger::info("Target trace armed endpoint={} trigger_mono_us={} boundary=callback_return",
                     s.endpoint, now);
}
void RokaeArm::pollTargetTrace() { impl_->target_trace.poll(); }
bool RokaeArm::motionFailed() const {
    std::lock_guard<std::recursive_mutex> rpc(impl_->lifecycle_mutex);
    std::lock_guard<std::mutex> lock(impl_->error_mutex);
    return bool(impl_->callback_error) || (impl_->rt && impl_->rt->hasMotionError());
}
void RokaeArm::prepare(const std::function<void()>& cancelled) {
    std::lock_guard<std::recursive_mutex> rpc(impl_->lifecycle_mutex);
    auto& s = *impl_;
    cancelled();
    if (s.prepared)
        return;
    // Finish deferred cleanup before resetting counters, trace and callback errors.
    if (s.in_rt_mode || s.receiving || s.receiver.joinable())
        s.stop();
    {
        std::lock_guard<std::mutex> lock(s.error_mutex);
        s.callback_error = nullptr;
    }
    s.target_trace.reset();
    s.trace_written = false;
    s.callbacks = 0;
    s.drained = 0;
    s.max_gap_ms = 0;
    s.max_callback_us = 0;
    s.thread_policy = s.thread_priority = -1;
    s.previous_callback = {};
    s.command_pacer.reset();
    s.timing_reported = false;
    const char* stage = "check realtime scheduling permission";
    try {
        // 在上电/startMove 前试验本进程的实时调度权限，避免启动运动后才发现权限不足。
        // 只改变这条短命探测线程；不修改主线程调度或系统配置。
        int scheduling_error = 0;
        std::thread probe([&] {
            sched_param parameters{};
            parameters.sched_priority = Impl::rt_priority;
            scheduling_error = pthread_setschedparam(pthread_self(), SCHED_FIFO, &parameters);
        });
        probe.join();
        if (scheduling_error)
            throw std::runtime_error(
                "RT scheduling unavailable before power-on: " +
                std::error_code(scheduling_error, std::generic_category()).message() +
                "; SCHED_FIFO priority 80 requires CAP_SYS_NICE or an adequate rtprio limit");
        std::error_code ec;
        cancelled();
        stage = "enter realtime";
        s.enterRealtime(cancelled);
        cancelled();
        stage = "setPowerState(true)";
        s.powered = true; // 部分成功也必须尝试下电。
        s.robot.setPowerState(true, ec);
        check(ec, stage);
        cancelled();
        stage = "setJointImpedance";
        s.rt->setJointImpedance(s.stiffness, ec);
        check(ec, stage);
        cancelled();
        s.prepared = true;
    } catch (...) {
        aviator::Logger::info("[Rokae {}] prepare stage={}", s.endpoint, stage);
        auto error = std::current_exception();
        // Let the dual-arm caller dispatch both power-off requests together on cancellation.
        try {
            cancelled();
        } catch (...) {
            std::rethrow_exception(error);
        }
        try {
            s.stop(true);
        } catch (...) {
        }
        std::rethrow_exception(error);
    }
}

void RokaeArm::start(std::function<std::array<double, 7>(const RokaeSample&)> callback,
                     std::function<void(const std::array<double, 7>&)> initialize_target,
                     const std::function<void()>& cancelled) {
    std::lock_guard<std::recursive_mutex> rpc(impl_->lifecycle_mutex);
    auto& s = *impl_;
    const char* stage = "prepare";
    try {
        prepare(cancelled);
        cancelled();
        if (!s.rt || s.receiving || s.looping || s.moving)
            throw std::logic_error("Startup requires a prepared idle RT controller");
        s.initialize_target = initialize_target;
        stage = "build control callback";
        s.control_loop = [&s, callback, command = rokae::JointPosition(7)]() mutable {
            const auto began = std::chrono::steady_clock::now();
            try {
                if (s.previous_callback == std::chrono::steady_clock::time_point{}) {
                    int policy = -1;
                    sched_param parameters{};
                    const int rc = pthread_getschedparam(pthread_self(), &policy, &parameters);
                    s.thread_policy = policy;
                    s.thread_priority = parameters.sched_priority;
                    if (rc || policy != SCHED_FIFO ||
                        parameters.sched_priority != Impl::rt_priority)
                        throw std::runtime_error(
                            "RT scheduling unavailable: expected SCHED_FIFO priority 80; "
                            "grant the process CAP_SYS_NICE or an adequate rtprio limit before "
                            "running hardware");
                }
                if (s.previous_callback != std::chrono::steady_clock::time_point{}) {
                    const double gap =
                        std::chrono::duration<double, std::milli>(began - s.previous_callback)
                            .count();
                    s.max_gap_ms.store(std::max(s.max_gap_ms.load(std::memory_order_relaxed), gap),
                                       std::memory_order_relaxed);
                }
                s.previous_callback = began;
                ++s.callbacks;
                // Read the latest state independently of SDK callback/state-arrival frequency.
                // Never wait for feedback in the RT callback; retain the previous snapshot
                // briefly if the receiver is publishing, without changing its timestamp.
                {
                    std::unique_lock<std::mutex> lock(s.sample_mutex, std::try_to_lock);
                    if (lock.owns_lock())
                        s.callback_sample = s.latest_sample;
                }
                const auto& sample = s.callback_sample;
                if (std::chrono::duration<double>(began.time_since_epoch()).count() -
                        sample.received_time >
                    .1)
                    throw std::runtime_error("Realtime feedback snapshot expired (>100 ms)");
                auto q = callback(sample);
                std::copy(q.begin(), q.end(), command.joints.begin());
                const double elapsed = std::chrono::duration<double, std::micro>(
                                           std::chrono::steady_clock::now() - began)
                                           .count();
                s.max_callback_us.store(
                    std::max(s.max_callback_us.load(std::memory_order_relaxed), elapsed),
                    std::memory_order_relaxed);
                // Some SDK runs invoke this at 2 kHz. Every return sends a command,
                // even without a new target; cap releases at 1 kHz before SDK filtering.
                // Exclude this intentional wait from callback work-time statistics.
                const auto sent = s.command_pacer.wait();
                s.target_trace.push(
                    {static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
                                               sent.time_since_epoch())
                                               .count()),
                     s.callbacks.load(std::memory_order_relaxed), s.loop_epoch, q, sample.position,
                     sample.velocity});
                return command; // SDK 接口按值接收 JointPosition；复用填充缓存，返回仍由 SDK
                                // 类型管理。
            } catch (...) {
                std::lock_guard<std::mutex> lock(s.error_mutex);
                if (!s.callback_error)
                    s.callback_error = std::current_exception();
                throw;
            }
        };
        s.startHold(cancelled, stage);
    } catch (...) {
        auto error = std::current_exception();
        try {
            cancelled();
        } catch (...) {
            std::rethrow_exception(error);
        }
        try {
            std::rethrow_exception(error);
        } catch (const std::exception& e) {
            aviator::Logger::error("[Rokae {}] start stage={}: {}", s.endpoint, stage, e.what());
        } catch (...) {
            aviator::Logger::error("[Rokae {}] start stage={}: unknown exception", s.endpoint,
                                   stage);
        }
        if (std::string(stage) == "startMove(jointImpedance)") {
            try {
                s.printStartFailure();
            } catch (...) {
                aviator::Logger::error("[Rokae {}] Controller diagnostics unavailable", s.endpoint);
            }
        }
        try {
            s.stop(true);
        } catch (...) {
        }
        std::rethrow_exception(error);
    }
}
void RokaeArm::pauseImpedance(const std::function<void()>& cancelled) {
    std::lock_guard<std::recursive_mutex> rpc(impl_->lifecycle_mutex);
    auto& s = *impl_;
    if (!s.prepared || !s.powered || !s.receiving || !s.looping || !s.moving)
        throw std::runtime_error("Impedance update requires active realtime hold: " + s.endpoint);
    const auto step = [&](const char* name, auto operation) {
        cancelled();
        const auto began = std::chrono::steady_clock::now();
        aviator::Logger::info("[Rokae {}] impedance pause step={} begin", s.endpoint, name);
        operation();
        cancelled();
        aviator::Logger::info(
            "[Rokae {}] impedance pause step={} complete elapsed_ms={}", s.endpoint, name,
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began)
                .count());
    };
    step("stopLoop", [&] {
        s.rt->stopLoop();
        s.looping = false;
    });
    step("stopMove", [&] {
        s.rt->stopMove();
        s.moving = false;
    });
    step("joinStateReceiver", [&] { s.stopReceiver(); });
    step("stopReceiveRobotState", [&] {
        s.robot.stopReceiveRobotState();
        s.receiving = false;
    });
    step("NrtCommand + disconnectNetwork", [&] { s.leaveRealtime(); });
}
void RokaeArm::rebuildImpedance(const std::array<double, 7>& stiffness, bool calibrate,
                                const std::function<void()>& cancelled) {
    std::lock_guard<std::recursive_mutex> rpc(impl_->lifecycle_mutex);
    auto& s = *impl_;
    if (!s.prepared || !s.powered || s.in_rt_mode || s.rt || s.receiving || s.looping || s.moving)
        throw std::runtime_error("Impedance update requires paused NRT motion");
    std::error_code ec;
    cancelled();
    s.robot.moveReset(ec);
    check(ec, "moveReset");
    if (calibrate) {
        cancelled();
        const auto velocity = s.robot.jointVel(ec);
        check(ec, "jointVel before calibration");
        for (double v : velocity)
            if (!std::isfinite(v) || std::abs(v) >= ImpedanceSettling::speed_limit)
                throw std::runtime_error("Arm not stationary for force sensor calibration");
        cancelled();
        s.robot.calibrateForceSensor(true, 0, ec);
        check(ec, "calibrateForceSensor");
        const auto ready = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
        while (std::chrono::steady_clock::now() < ready) {
            cancelled();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    s.enterRealtime(cancelled);
    cancelled();
    s.rt->setJointImpedance(stiffness, ec);
    check(ec, "setJointImpedance during profile update");
    // Keep the default stiffness for the next enable.
}
void RokaeArm::resumeImpedance(const std::function<void()>& cancelled) {
    std::lock_guard<std::recursive_mutex> rpc(impl_->lifecycle_mutex);
    auto& s = *impl_;
    cancelled();
    if (!s.prepared || !s.powered || !s.rt || s.receiving || s.looping || s.moving)
        throw std::runtime_error("Impedance resume requires a rebuilt realtime controller");
    const char* stage = "resume";
    try {
        s.startHold(cancelled, stage);
    } catch (...) {
        Logger::error("[Rokae {}] impedance resume failed stage={}", s.endpoint, stage);
        if (std::string(stage) == "startMove(jointImpedance)") {
            try {
                cancelled();
                s.printStartFailure();
            } catch (...) {
            }
        }
        throw;
    }
}
void RokaeArm::stop() { impl_->stop(); }
void RokaeArm::emergencyStop() { impl_->stop(true); }
} // namespace aviator
