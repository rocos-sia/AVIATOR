#include "RemoteLink.hpp"
#include "GraspWheelInput.hpp"
#include "Logger.hpp"
#include <algorithm>
#include <cmath>
namespace aviator {
namespace {
constexpr uint64_t kImpedanceFeedbackGraceUs = 500000;
}
RemoteLink::RemoteLink(const MotionConfig& c, bool authorize)
    : config_(c), session_(new_instance_id()) {
    const auto info =
        callService(context_, c, serviceRequest(session_, "describe", Json::object()));
    if (info.at("config_id") != c.config_id)
        throw std::runtime_error("Core/device config_id mismatch");
    if (info.value("device_backend", "manipulator") == "simulation")
        grasp_camera_publisher_ = "simulation";
    Logger::info("Core grasp camera publisher={}", grasp_camera_publisher_);
    latest_supported_ = info.value("capabilities", Json::object()).value("latest_servo", false);
    if (c.photoelectric.enabled &&
        !info.value("capabilities", Json::object()).value("emergency_disable", false))
        throw std::runtime_error(
            "Photoelectric interlock requires a manipulator with emergency_disable support");
    hand_.configure(c.system);
    aviator::Logger::info(
        "Core hand control: {}",
        (hand_.enabled()
             ? "dedicated ZMQ worker (up to 50 Hz; SDK targets stop repeating after ACK)"
             : "disabled by configuration"));
    state_.q = info.at("q").get<Joints>();
    state_.target = info.at("target").get<Joints>();
    speed_ = info.at("speed").get<Joints>();
    motion_allowed_ = authorize;
    if (authorize)
        epoch_ = operation("authorize").at("control_epoch");
    heartbeat();
    try {
        hand_.start(context_, config_, session_, heartbeat_, authorize);
        thread_ = std::thread([this] { io(); });
        emergency_worker_ = std::thread([this] { emergencyIo(); });
        std::unique_lock<std::mutex> lock(mutex_);
        if (!changed_.wait_for(lock, std::chrono::seconds(5),
                               [&] { return received_ || !error_.empty(); }))
            throw std::runtime_error("No arm.state via bus; start aviator_bus and manipulator");
        if (!error_.empty())
            throw std::runtime_error(error_);
    } catch (...) {
        quit_ = true;
        changed_.notify_all();
        if (emergency_worker_.joinable())
            emergency_worker_.join();
        hand_.stop();
        if (thread_.joinable())
            thread_.join();
        throw;
    }
}
RemoteLink::~RemoteLink() {
    if (protective_stop_.valid())
        protective_stop_.wait();
    quit_ = true;
    changed_.notify_all();
    if (emergency_worker_.joinable())
        emergency_worker_.join();
    hand_.stop();
    if (thread_.joinable())
        thread_.join();
}
void RemoteLink::heartbeat() { heartbeat_ = monotonic_us(); }
void RemoteLink::report(const std::string& state, const std::string& source) {
    std::lock_guard<std::mutex> lock(mutex_);
    phase_ = state;
    source_ = source;
}
void RemoteLink::reportSystem(const Json& body) {
    std::lock_guard<std::mutex> lock(mutex_);
    system_body_ = body;
}
DeviceState RemoteLink::snapshot(bool& fresh, bool* status_fresh) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = monotonic_us();
    fresh = feedback_valid_ && received_ && now >= received_ && now >= sample_ &&
            now - received_ < config_.timeout_us && now - sample_ < config_.timeout_us &&
            error_.empty();
    if (status_fresh)
        *status_fresh = received_ && status_sample_ && now >= received_ && now >= status_sample_ &&
                        now - received_ < config_.timeout_us &&
                        now - status_sample_ < config_.timeout_us && error_.empty();
    auto result = state_;
    // Only this locally requested, bounded lifecycle operation may use device status
    // instead of RT samples. Never change `fresh` or fabricate a sample timestamp.
    result.impedance_switching = impedance_deadline_ && now < impedance_deadline_;
    if (protective_stop_.valid() &&
        protective_stop_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        result.stopping = true;
    if (!error_.empty()) {
        result.fault = true;
        result.error = error_;
        result.error_code = FaultCode::unmapped;
    }
    if (const auto hand_error = hand_.blockingDiagnostic(); !hand_error.reason.empty()) {
        if (!result.fault)
            result.error_code = hand_error.code;
        result.fault = true;
        result.error += (result.error.empty() ? "" : "; ") + hand_error.reason;
    }
    return result;
}
void RemoteLink::allowMotion(bool allowed) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (allowed && emergency_requested_)
        throw MotionCancelled();
    if (allowed && protective_stop_.valid() &&
        protective_stop_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        throw std::runtime_error("Device protective stop is still pending");
    const bool stop = !allowed && motion_allowed_ && enabled_ && !emergency_requested_;
    motion_allowed_ = allowed;
    hand_.allow(allowed);
    if (!allowed) {
        if (!impedance_deadline_)
            publishing_ = false;
        changed_.notify_all();
    }
    if (stop) {
        // Keep owner heartbeats and feedback IO alive while the device decelerates.
        // This also covers an idle executor, which has no motion loop to observe cancel.
        protective_stop_ = std::async(std::launch::async, [this] {
            try {
                stopTrajectory();
            } catch (const std::exception& e) {
                std::lock_guard<std::mutex> lock(mutex_);
                error_ = std::string("Device protective stop failed: ") + e.what();
                changed_.notify_all();
            }
        });
    }
}
void RemoteLink::emergencyDisable() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (emergency_requested_)
        return;
    emergency_requested_ = true;
    motion_allowed_ = publishing_ = false;
    hand_.emergencyStop();
    changed_.notify_all();
}
void RemoteLink::emergencyIo() {
    {
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait(lock, [&] { return quit_ || emergency_requested_; });
        if (!emergency_requested_)
            return;
    }
    bool first_attempt = true;
    while (first_attempt || !quit_) {
        first_attempt = false; // A simultaneous process exit must not discard a latched request.
        try {
            // Dedicated socket inside callService: never waits on service_mutex_/stop_mutex_.
            auto request =
                serviceRequest(session_, "emergency_disable", {{"config_id", config_.config_id}});
            request["deadline_ms"] = 1000;
            const auto result = callService(context_, config_, request);
            if (!result.value("disabled_confirmed", false))
                throw std::runtime_error("Device did not confirm dual-arm power off");
            std::lock_guard<std::mutex> guard(mutex_);
            emergency_confirmed_ = true;
            emergency_error_.clear();
            enabled_ = false;
            changed_.notify_all();
            return;
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> guard(mutex_);
            if (emergency_error_ != e.what())
                Logger::error("Emergency power off: {}", e.what());
            emergency_error_ = e.what();
        }
        for (int n = 0; n < 10 && !quit_; ++n)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}
Json RemoteLink::emergencyStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {{"requested", emergency_requested_},
            {"confirmed", emergency_confirmed_},
            {"status", !emergency_requested_      ? "NOT_REQUESTED"
                       : emergency_confirmed_     ? "CONFIRMED"
                       : emergency_error_.empty() ? "PENDING"
                                                  : "RETRYING"},
            {"error", emergency_error_}};
}
Json RemoteLink::operation(const std::string& op, Json parameters) {
    std::lock_guard<std::mutex> lock(service_mutex_);
    {
        std::lock_guard<std::mutex> guard(mutex_);
        if (emergency_requested_)
            throw MotionCancelled();
    }
    parameters["config_id"] = config_.config_id;
    auto request = serviceRequest(session_, op, parameters);
    if (op == "set_impedance_profile")
        request["deadline_ms"] = kImpedanceServiceDeadlineMs;
    return callService(context_, config_, request);
}
double RemoteLink::getJointPosition(Side s, int j) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_.q.at(int(s) * 7 + j);
}
double RemoteLink::getJointVelocity(Side s, int j) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_.dq.at(int(s) * 7 + j);
}
Joints RemoteLink::jointTargets() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_.target;
}
double RemoteLink::jointVelLimit(Side s, int j) const { return speed_.at(int(s) * 7 + j); }
bool RemoteLink::isEnabled(Side s) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_ && state_.enabled[int(s)];
}
void RemoteLink::enable(Side) {
    const auto began = monotonic_us();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!motion_allowed_)
            throw std::runtime_error("Core motion authorization revoked");
        if (enabled_ && state_.enabled[0] && state_.enabled[1])
            return;
        publishing_ = latest_mode_ = streaming_ = false;
        trajectory_.reset();
        stream_.clear();
    }
    handTarget(false); // Attempt opening; hand warnings do not block arm enable.
    auto response = operation("enable");
    std::unique_lock<std::mutex> lock(mutex_);
    if (!motion_allowed_)
        throw std::runtime_error("Core motion authorization revoked during enable");
    state_.target = response.at("target").get<Joints>();
    state_.fault = false;
    state_.error.clear();
    enabled_ = true;
    trajectory_ = std::make_shared<const std::vector<JointFrame>>(
        3, JointFrame{state_.target, state_.angle, state_.displacement});
    ++trajectory_id_;
    start_ = monotonic_us();
    publishing_ = true;
    if (!changed_.wait_for(lock, std::chrono::milliseconds(500), [&] {
            return !motion_allowed_ || state_.fault || !error_.empty() ||
                   (feedback_valid_ && sample_ > began && state_.enabled[0] && state_.enabled[1]);
        }))
        throw std::runtime_error("No fresh dual-arm feedback after enable");
    if (!motion_allowed_)
        throw MotionCancelled();
    if (state_.fault || !error_.empty())
        throw std::runtime_error(state_.error + error_);
}
void RemoteLink::setImpedanceProfile(bool following) {
    std::lock_guard<std::mutex> stop_lock(stop_mutex_);
    uint64_t began;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!motion_allowed_)
            throw MotionCancelled();
        if (!enabled_ || state_.fault || !error_.empty())
            throw std::runtime_error("Impedance update requires healthy enabled arms");
        if (!state_.impedance_switching &&
            state_.impedance_profile == (following ? "following" : "default"))
            return;
        began = monotonic_us();
        impedance_deadline_ =
            began + kImpedanceServiceDeadlineMs * 1000 + kImpedanceFeedbackGraceUs;
    }
    try {
        const auto result =
            operation("set_impedance_profile", {{"profile", following ? "following" : "default"}});
        // A device configured to suppress switching acknowledges the effective default profile.
        const auto profile = result.at("profile").get<std::string>();
        if (profile != "default" && !(following && profile == "following"))
            throw std::runtime_error("Unexpected impedance profile acknowledgement");
        std::unique_lock<std::mutex> lock(mutex_);
        if (!motion_allowed_)
            throw MotionCancelled();
        const auto target = result.at("target").get<Joints>();
        const double angle = result.at("angle").get<double>();
        const double displacement = result.at("displacement").get<double>();
        if (!std::isfinite(angle) || std::abs(angle) > .8726646259971648 ||
            !std::isfinite(displacement) || displacement < -.150 || displacement > 0)
            throw std::runtime_error("Invalid impedance hold wheel reference");
        latest_mode_ = false;
        streaming_ = false;
        stream_.clear();
        trajectory_ = std::make_shared<const std::vector<JointFrame>>(
            3, JointFrame{target, angle, displacement});
        ++trajectory_id_;
        start_ = monotonic_us();
        publishing_ = true;
        if (!changed_.wait_for(lock, std::chrono::milliseconds(500), [&] {
                return !motion_allowed_ || state_.fault || !error_.empty() ||
                       (feedback_valid_ && sample_ > began && state_.id == trajectory_id_ &&
                        state_.cursor >= 2 && state_.target == target && state_.angle == angle &&
                        state_.displacement == displacement && !state_.impedance_switching &&
                        state_.impedance_profile == profile);
            }))
            throw std::runtime_error("No fresh hold feedback after impedance update");
        if (!motion_allowed_)
            throw MotionCancelled();
        if (state_.fault || !error_.empty())
            throw std::runtime_error(state_.error + error_);
        impedance_deadline_ = 0;
    } catch (...) {
        std::lock_guard<std::mutex> lock(mutex_);
        impedance_deadline_ = 0;
        throw;
    }
}
void RemoteLink::disable(Side) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!enabled_)
            return;
        publishing_ = false;
    }
    operation("disable");
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = false;
    state_.enabled = {false, false};
    trajectory_.reset();
    latest_mode_ = false;
    streaming_ = false;
    stream_.clear();
}
GraspState RemoteLink::graspState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    GraspState g;
    g.open_loop = true;
    g.heartbeat = double(received_) / 1e6;
    g.locked = state_.locked ? 3 : 0;
    g.ready = enabled_;
    g.fault = state_.fault || !error_.empty();
    g.fault_reason = error_.empty() ? state_.error : error_;
    const auto now = monotonic_us();
    const bool switching = impedance_deadline_ && now < impedance_deadline_ && status_sample_ &&
                           now - status_sample_ < config_.timeout_us &&
                           now - received_ < config_.timeout_us;
    if (enabled_ && !switching &&
        (!feedback_valid_ || monotonic_us() - received_ >= config_.timeout_us ||
         monotonic_us() - sample_ >= config_.timeout_us)) {
        g.fault = 1;
        g.fault_reason = "arm.state feedback expired";
    }
    g.angle = state_.angle;
    g.displacement = state_.displacement;
    g.ack = ack_;
    return g;
}
std::array<double, 2> RemoteLink::readCameraWheel(const std::string& camera_id,
                                                  uint64_t freshness_us, uint64_t wait_us,
                                                  const std::function<void()>& check) {
    return acquireGraspWheel(
        context_, config_.subscribe, camera_id, freshness_us, wait_us,
        [&] {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!motion_allowed_ || quit_)
                    throw MotionCancelled();
            }
            check();
        },
        grasp_camera_publisher_);
}
void RemoteLink::handTarget(bool close, const std::atomic<bool>* cancel) {
    if (!hand_.enabled()) {
        if (close)
            throw std::runtime_error(
                "Grasp verification unavailable: core_hand disabled or invalid configuration");
        return;
    }
    uint64_t version;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!motion_allowed_)
            throw std::runtime_error("Core hand authorization revoked");
        if (!error_.empty())
            throw std::runtime_error(error_);
        if (close && synchronized_hand_version_)
            version = synchronized_hand_version_;
        else {
            synchronized_hand_version_ = 0;
            version = hand_.request(close);
        }
    }
    // Do not hold the arm mutex while waiting for physical hand feedback.
    if (close)
        hand_.verifyGrasp(version, cancel);
    else
        hand_.wait(version, cancel);
}

uint64_t RemoteLink::sendGraspCommand(GraspCommand c) { return sendGraspCommand(c, nullptr); }
uint64_t RemoteLink::sendGraspCommand(GraspCommand c, const std::atomic<bool>* cancel) {
    if (cancel && *cancel)
        throw MotionCancelled();
    if (c == GraspCommand::Lock) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!motion_allowed_)
            throw std::runtime_error("Core motion authorization revoked before lock");
    }
    // ResetFault used to implicitly unlock the arm backend; open the fingers first too.
    handTarget(c == GraspCommand::Lock, cancel);
    if (cancel && *cancel)
        throw MotionCancelled();
    try {
        operation(c == GraspCommand::Lock     ? "lock"
                  : c == GraspCommand::Unlock ? "unlock"
                                              : "reset_fault");
    } catch (...) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (hand_.enabled())
            hand_.fail("Manipulator grasp operation failed; hand watchdog applies safe_pose");
        throw;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (c == GraspCommand::Lock && !motion_allowed_)
        throw std::runtime_error("Core motion authorization revoked during lock");
    state_.locked = c == GraspCommand::Lock;
    if (c == GraspCommand::ResetFault) {
        enabled_ = false;
        publishing_ = false;
        trajectory_.reset();
        latest_mode_ = false;
        streaming_ = false;
        stream_.clear();
        state_.fault = false;
        state_.error.clear();
        error_.clear();
    }
    return ++ack_;
}
void RemoteLink::setJointPositions(const Joints&) {
    throw std::runtime_error("Core must stream a planned trajectory");
}
std::string RemoteLink::servoFeedbackFailure(const char* context, uint64_t now) const {
    const auto age = [now](uint64_t stamp) {
        return !stamp        ? std::string("missing")
               : now < stamp ? std::string("future")
                             : std::to_string(now - stamp);
    };
    return fmt::format(
        "{}: latest_supported={} enabled={} fault={} feedback_valid={} "
        "receive_age_us={} sample_age_us={} timeout_us={} device_error=[{}] link_error=[{}]",
        context, latest_supported_, enabled_, state_.fault, feedback_valid_, age(received_),
        age(sample_), config_.timeout_us, state_.error, error_);
}
bool RemoteLink::latestServo(const ServoGoal& goal) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!motion_allowed_)
        throw MotionCancelled();
    const auto now = monotonic_us();
    if (!latest_supported_ || !enabled_ || state_.fault || !error_.empty() || !feedback_valid_ ||
        now - received_ >= config_.timeout_us || now - sample_ >= config_.timeout_us)
        throw std::runtime_error(servoFeedbackFailure("Latest servo feedback unavailable", now));
    if (latest_mode_ && !latest_finished_ && state_.id == trajectory_id_ && state_.servo_stopped &&
        !state_.servo_active)
        return false; // The device timed out first; let Core finish this run before accepting
                      // another.
    if (!latest_mode_ || latest_finished_) {
        trajectory_.reset();
        stream_.clear();
        streaming_ = false;
        latest_mode_ = true;
        latest_finished_ = false;
        latest_goal_ = goal;
        ++trajectory_id_;
    } else if (!latest_goal_.stop)
        latest_goal_ = goal;
    publishing_ = true;
    return true;
}
void RemoteLink::finishLatestServo() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!motion_allowed_)
        throw MotionCancelled();
    if (!latest_mode_)
        return;
    latest_goal_.stop = true;
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (state_.id != trajectory_id_ || !state_.servo_stopped || state_.servo_active) {
        if (!motion_allowed_)
            throw MotionCancelled();
        const auto now = monotonic_us();
        if (state_.fault || !error_.empty() || !feedback_valid_ ||
            now - received_ >= config_.timeout_us || now - sample_ >= config_.timeout_us)
            throw std::runtime_error(servoFeedbackFailure("Latest servo stop failed", now));
        if (std::chrono::steady_clock::now() >= until)
            throw std::runtime_error("Latest servo stop timeout");
        changed_.wait_for(lock, std::chrono::milliseconds(2));
    }
    // Keep publishing stop=true with the owner's heartbeat through the impedance switch.
    // The next Servo run must use a new ID; the stopped ID cannot resume motion.
    latest_finished_ = true;
}
void RemoteLink::beginStream(const std::vector<JointFrame>& frames) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!motion_allowed_)
        throw MotionCancelled();
    // The wire protocol requires total_ticks >= 2; Core always supplies at least one planning
    // block.
    if (!enabled_ || state_.fault || !error_.empty() || frames.size() < 3 ||
        frames.size() > servo_queue_points)
        throw std::runtime_error("Servo requires a healthy device and 2..250 ms prefill");
    for (size_t j = 0; j < 14; ++j)
        if (std::abs(frames.front().q[j] - state_.target[j]) > 1e-7)
            throw std::runtime_error("Servo prefill does not start at last device command");
    latest_mode_ = false;
    stream_.assign(frames.begin(), frames.end());
    stream_first_ = 0;
    streaming_ = true;
    stream_finished_ = false;
    ++trajectory_id_;
    start_ = monotonic_us();
    publishing_ = true;
}
void RemoteLink::appendStream(const std::vector<JointFrame>& frames) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!motion_allowed_)
        throw MotionCancelled();
    if (!streaming_ || stream_finished_ || state_.fault || !error_.empty())
        throw std::runtime_error("Servo stream unavailable: " + error_ + state_.error);
    // Also trim here so append capacity does not depend on the publisher's next tick.
    trimStreamHistory();
    if (frames.size() < 2 || stream_.size() + frames.size() > servo_queue_points)
        throw std::runtime_error("Servo queue exceeds 250 ms budget");
    for (size_t j = 0; j < 14; ++j)
        if (std::abs(stream_.back().q[j] - frames.front().q[j]) > 1e-9 ||
            std::abs(stream_.back().dq[j] - frames.front().dq[j]) > 1e-8 ||
            std::abs(stream_.back().ddq[j] - frames.front().ddq[j]) > 1e-7)
            throw std::runtime_error("Servo append is not C2 continuous");
    if (std::abs(stream_.back().angle - frames.front().angle) > 1e-9 ||
        std::abs(stream_.back().displacement - frames.front().displacement) > 1e-9)
        throw std::runtime_error("Servo append wheel reference changed");
    stream_.insert(stream_.end(), frames.begin() + 1, frames.end());
}
void RemoteLink::trimStreamHistory() {
    const uint64_t cursor = state_.id == trajectory_id_ ? state_.cursor : 0;
    while (stream_.size() > 2 && stream_first_ + servo_history_ticks < cursor) {
        stream_.pop_front();
        ++stream_first_;
    }
}
size_t RemoteLink::streamAhead() const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = monotonic_us();
    if (!motion_allowed_)
        throw MotionCancelled();
    if (!streaming_ || state_.fault || !error_.empty() || !feedback_valid_ ||
        now - received_ >= config_.timeout_us || now - sample_ >= config_.timeout_us)
        throw std::runtime_error(
            "Servo feedback unavailable: receive_age_us=" + std::to_string(now - received_) +
            " sample_age_us=" + std::to_string(now - sample_) + " " + error_ + state_.error);
    const uint64_t cursor = state_.id == trajectory_id_ ? state_.cursor : 0;
    if (cursor > stream_first_ + stream_.size() - 1)
        throw std::runtime_error("Servo cursor beyond queue");
    return stream_first_ + stream_.size() - 1 - cursor;
}
void RemoteLink::finishStream() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!motion_allowed_)
        throw MotionCancelled();
    if (!streaming_ || stream_.empty())
        throw std::runtime_error("Servo stream unavailable");
    for (size_t j = 0; j < 14; ++j)
        if (std::abs(stream_.back().dq[j]) > 1e-8 || std::abs(stream_.back().ddq[j]) > 1e-8)
            throw std::runtime_error("Cannot finish Servo before planned rest");
    stream_finished_ = true;
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (state_.id != trajectory_id_ || state_.cursor < stream_first_ + stream_.size() - 1) {
        if (!motion_allowed_)
            throw MotionCancelled();
        if (state_.fault || !error_.empty())
            throw std::runtime_error("Servo drain failed: " + error_ + state_.error);
        if (std::chrono::steady_clock::now() > until)
            throw std::runtime_error("Servo drain timeout");
        changed_.wait_for(lock, std::chrono::milliseconds(5));
    }
}
void RemoteLink::runTrajectory(const std::vector<JointFrame>& frames,
                               const std::atomic<bool>& cancel) {
    if (frames.empty())
        throw std::runtime_error("Empty trajectory");
    auto data = std::make_shared<std::vector<JointFrame>>(frames);
    if (data->size() == 1)
        data->push_back(data->back());
    if (data->size() % 2 == 0)
        data->push_back(data->back());
    std::unique_lock<std::mutex> lock(mutex_);
    if (!motion_allowed_ || !enabled_ || state_.fault)
        throw std::runtime_error("Manipulator is not enabled/healthy");
    const bool synchronized = frames.front().hand_closure[0] >= 0;
    uint64_t hand_version = 0;
    if (hand_.enabled() && synchronized) {
        synchronized_hand_version_ = 0;
        hand_version = hand_.beginApproach(); // Validate close targets before starting arm motion.
        hand_.approachProgress(hand_version, frames.front().hand_closure);
    }
    latest_mode_ = false;
    streaming_ = false;
    stream_.clear();
    trajectory_ = data;
    const auto id = ++trajectory_id_;
    start_ = monotonic_us();
    publishing_ = true;
    const auto until =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(data->size() * 4 + 10000);
    while (true) {
        if (!motion_allowed_)
            throw std::runtime_error("Core motion authorization revoked");
        if (!error_.empty() || state_.fault)
            throw std::runtime_error(error_.empty() ? state_.error : error_);
        const auto now = monotonic_us();
        if (!feedback_valid_ || now - received_ >= config_.timeout_us ||
            now - sample_ >= config_.timeout_us)
            throw std::runtime_error(
                "arm.state feedback timeout: receive_age_us=" + std::to_string(now - received_) +
                " sample_age_us=" + std::to_string(now - sample_));
        if (cancel) {
            lock.unlock();
            stopTrajectory();
            throw MotionCancelled();
        }
        if (hand_version && state_.id == id)
            hand_.approachProgress(
                hand_version,
                data->at(std::min<uint64_t>(state_.cursor, data->size() - 1)).hand_closure);
        if (state_.id == id && state_.cursor >= data->size() - 1)
            break;
        if (std::chrono::steady_clock::now() > until)
            throw std::runtime_error("Trajectory execution progress timeout");
        changed_.wait_for(lock, std::chrono::milliseconds(5));
    }
    if (hand_version) {
        if (!motion_allowed_ || cancel)
            throw MotionCancelled();
        // Lock verifies this exact endpoint's ACK and physical contact together.
        // Do not add a separate ACK timeout before the bounded grasp window.
        synchronized_hand_version_ = hand_version;
    }
}
void RemoteLink::stopTrajectory() {
    // Cancellation may also be observed by a trajectory/Servo worker.
    std::lock_guard<std::mutex> stop_lock(stop_mutex_);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!enabled_)
            return;
        publishing_ = false;
    }
    auto result = operation("stop");
    std::lock_guard<std::mutex> lock(mutex_);
    latest_mode_ = false;
    streaming_ = false;
    stream_.clear();
    state_.target = result.at("target").get<Joints>();
    state_.angle = result.value("angle", state_.angle);
    state_.displacement = result.value("displacement", state_.displacement);
    trajectory_ = std::make_shared<const std::vector<JointFrame>>(
        3, JointFrame{state_.target, state_.angle, state_.displacement});
    ++trajectory_id_;
    start_ = monotonic_us();
    publishing_ = motion_allowed_;
}
void RemoteLink::waitTick() { std::this_thread::sleep_for(std::chrono::milliseconds(1)); }
std::string RemoteLink::diagnostics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return "manipulator: " + state_.error + "; bus: " + error_ + "; hand: " + hand_.fault();
}
void RemoteLink::io() {
    try {
        zmq::socket_t pub(context_, zmq::socket_type::pub), sub(context_, zmq::socket_type::sub);
        configure(pub);
        configure(sub);
        subscribe(sub, "arm.state");
        if (!hand_.enabled())
            subscribe(sub, "hand.state");
        pub.connect(config_.publish);
        sub.connect(config_.subscribe);
        ReceiveState receiver;
        uint64_t command_seq = 0, flight_seq = 0, system_seq = 0, last_arm_seq = 0, next = 0,
                 flight_at = 0, system_at = 0, last_arm_sample = 0;
        std::string last_arm_instance;
        while (!quit_) {
            for (int n = 0; n < 64; ++n) {
                WireMessage wire;
                std::string error;
                auto received = receive(sub, receiver, wire, error);
                if (received == ReceiveResult::empty)
                    break;
                Message m;
                if (received != ReceiveResult::received ||
                    !decode(wire.topic, wire.payload, m, error))
                    continue;
                if (m.header.publisher_id != "manipulator" || m.header.clock_id != local_clock_id())
                    continue;
                const auto now = monotonic_us();
                if (m.header.sample_mono_us > now ||
                    (m.header.valid && now - m.header.sample_mono_us >= config_.timeout_us))
                    continue;
                if (m.topic == Topic::hand_state) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    hand_body_ = m.body;
                    continue;
                }
                if (m.topic != Topic::arm_state ||
                    (m.header.session_id == last_arm_instance && m.header.sequence <= last_arm_seq))
                    continue;
                if (m.body.value("config_id", "") != config_.config_id)
                    continue;
                uint64_t status_sample = 0;
                if (m.body.contains("status_mono_us")) {
                    const auto& stamp = m.body.at("status_mono_us");
                    if (!stamp.is_number_unsigned() || stamp.get<uint64_t>() > max_json_integer ||
                        stamp.get<uint64_t>() > now)
                        continue;
                    status_sample = stamp.get<uint64_t>();
                }
                const auto instance_sample =
                    status_sample ? status_sample : m.header.sample_mono_us;
                if (m.header.session_id != last_arm_instance && last_arm_seq &&
                    instance_sample <= last_arm_sample)
                    continue;
                DeviceState state;
                for (int side = 0; side < 2; ++side) {
                    const auto& a = m.body.at("arms").at(side ? "right" : "left");
                    auto q = a.at("joint_position").get<std::array<double, 7>>();
                    std::array<double, 7> dq{};
                    if (!a.at("joint_velocity").is_null())
                        dq = a.at("joint_velocity").get<std::array<double, 7>>();
                    for (int j = 0; j < 7; ++j) {
                        if (!std::isfinite(q[j]) || !std::isfinite(dq[j]))
                            throw std::runtime_error("Nonfinite arm feedback");
                        state.q[7 * side + j] = q[j];
                        state.dq[7 * side + j] = dq[j];
                    }
                    state.enabled[side] = a.at("enabled");
                }
                const auto& e = m.body.at("execution");
                state.id = e.at("trajectory_id");
                state.cursor = e.at("tick");
                state.target = e.at("target").get<Joints>();
                state.fault = e.at("fault");
                state.error = e.at("error");
                const auto code = e.value("error_code", Json());
                // Only shared device-executor diagnoses are accepted from this field.
                state.error_code = code.is_number_integer() && code == 8210
                                       ? FaultCode::inverse_kinematics_failed
                                   : code.is_number_integer() && code == 8211
                                       ? FaultCode::trajectory_planning_failed
                                       : FaultCode::unmapped;
                state.stopping = e.at("stopping");
                state.servo_active = e.value("servo_active", false);
                state.servo_stopped = e.value("servo_stopped", false);
                state.servo_input_sample = e.value("servo_input_sample_mono_us", uint64_t(0));
                state.impedance_switching = e.value("impedance_switching", false);
                state.impedance_profile = e.value("impedance_profile", "default");
                state.locked = m.body.at("software_lock");
                state.angle = m.body.at("wheel_reference").at("angle");
                state.displacement = m.body.at("wheel_reference").at("displacement");
                std::lock_guard<std::mutex> lock(mutex_);
                if (state_.enabled[0] && state_.enabled[1] &&
                    (!state.enabled[0] || !state.enabled[1])) {
                    // Retire the old hold/stream as soon as drive power is lost.
                    // A subsequent enable must publish only its newly aligned target.
                    publishing_ = latest_mode_ = streaming_ = false;
                    trajectory_.reset();
                    stream_.clear();
                }
                state_ = state;
                feedback_valid_ = m.header.valid;
                arm_body_ = m.body;
                received_ = now;
                sample_ = m.header.sample_mono_us;
                status_sample_ = status_sample;
                last_arm_instance = m.header.session_id;
                last_arm_sample = instance_sample;
                last_arm_seq = m.header.sequence;
                changed_.notify_all();
            }
            const auto now = monotonic_us();
            if (now >= next) {
                next = next && now - next < config_.period_us ? next + config_.period_us
                                                              : now + config_.period_us;
                TrajectoryWindow w;
                bool send_window = false, send_servo = false;
                ServoCommand servo;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (publishing_ && latest_mode_) {
                        servo.goal = latest_goal_;
                        servo.id = trajectory_id_;
                        servo.sequence = ++command_seq;
                        servo.origin_sample = heartbeat_;
                        servo.sample = monotonic_us();
                        send_servo = true;
                    } else if (publishing_ && streaming_) {
                        trimStreamHistory();
                        w.streaming = true;
                        w.finished = stream_finished_;
                        w.id = trajectory_id_;
                        w.first = stream_first_;
                        w.total = stream_first_ + stream_.size() - 1;
                        // 80 ms span leaves room for history/feedback lag before the 50 ms
                        // watchdog.
                        w.count = std::min<size_t>(servo_window_points, stream_.size());
                        for (size_t k = 0; k < w.count; ++k)
                            w.frames[k] = stream_[k];
                        w.sequence = ++command_seq;
                        w.origin_sample = heartbeat_;
                        w.sample = monotonic_us();
                        w.start = start_ + w.first * 1000;
                        send_window = true;
                    } else if (publishing_ && trajectory_) {
                        w.id = trajectory_id_;
                        w.total = trajectory_->size() - 1;
                        const uint64_t cursor =
                            state_.id == w.id ? std::min(state_.cursor, w.total) : 0;
                        w.first = cursor > 4 ? ((cursor - 4) / 2) * 2 : 0;
                        w.count = std::min<uint64_t>(63, trajectory_->size() - w.first);
                        if (w.count < 3) {
                            w.first = w.first >= 2 ? w.first - 2 : 0;
                            w.count = 3;
                        }
                        for (size_t k = 0; k < w.count; ++k)
                            w.frames[k] = trajectory_->at(std::min<uint64_t>(w.first + k, w.total));
                        for (size_t k = 1; k < w.count; k += 2) {
                            for (size_t j = 0; j < 14; ++j)
                                w.frames[k].q[j] =
                                    (w.frames[k - 1].q[j] + w.frames[k + 1].q[j]) * .5;
                        }
                        w.sequence = ++command_seq;
                        w.origin_sample = heartbeat_;
                        w.sample = monotonic_us();
                        w.start = start_ + w.first * 1000;
                        send_window = true;
                    }
                }
                if (send_window || send_servo) {
                    // Serialize the final publication with cancellation. Once allowMotion(false)
                    // returns, no previously prepared ordinary window can be published.
                    std::lock_guard<std::mutex> lock(mutex_);
                    if ((!motion_allowed_ && !impedance_deadline_) || !publishing_ ||
                        trajectory_id_ != (send_servo ? servo.id : w.id) ||
                        latest_mode_ != send_servo)
                        continue;
                    const auto publish_time = monotonic_us();
                    const auto origin = send_servo ? servo.origin_sample : w.origin_sample;
                    auto m = motionMessage(Topic::arm_command, "aviator_core", session_,
                                           send_servo ? servo.sequence : w.sequence,
                                           motion_allowed_ && publish_time >= origin &&
                                               publish_time - origin < config_.origin_timeout_us);
                    m.header.sample_mono_us = send_servo ? servo.sample : w.sample;
                    m.body = send_servo ? encodeServo(servo, session_, epoch_)
                                        : encodeWindow(w, session_, epoch_);
                    m.body["config_id"] = config_.config_id;
                    publishMessage(pub, std::move(m));
                }
            }
            if (now >= flight_at) {
                flight_at = now + 20000;
                auto m = motionMessage(Topic::flight_state, "aviator_core", session_, ++flight_seq);
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    const bool fresh = feedback_valid_ && received_ &&
                                       now - received_ < config_.timeout_us &&
                                       now - sample_ < config_.timeout_us;
                    m.header.valid = fresh && !state_.fault;
                    std::string phase =
                        state_.fault
                            ? "ERROR"
                            : (phase_ == "APPROACHING"
                                   ? "GRASPING"
                                   : ((phase_ == "MOVING" || phase_ == "SERVO") ? "CONTROL"
                                                                                : "STANDBY"));
                    m.body["system"] = {
                        {"state", phase},
                        {"control_source", source_},
                        {"current_error_code",
                         state_.fault ? static_cast<uint16_t>(state_.error_code == FaultCode::none
                                                                  ? FaultCode::unmapped
                                                                  : state_.error_code)
                                      : 0},
                        {"last_error_code",
                         state_.fault ? static_cast<uint16_t>(state_.error_code == FaultCode::none
                                                                  ? FaultCode::unmapped
                                                                  : state_.error_code)
                                      : 0},
                        {"task_phase", phase_}};
                    if (!system_body_.is_null()) {
                        m.body["system"] = system_body_;
                        // Managed status can be trustworthy while disabled Rokae RT samples are
                        // unavailable. Arm sample usability is still reported in freshness.arm.
                        const auto owner_at = heartbeat_.load();
                        const auto status_now =
                            monotonic_us(); // Read after the concurrent owner heartbeat.
                        m.header.valid = received_ && status_sample_ && owner_at &&
                                         error_.empty() && status_now >= received_ &&
                                         status_now >= status_sample_ && status_now >= owner_at &&
                                         status_now - received_ < config_.timeout_us &&
                                         status_now - status_sample_ < config_.timeout_us &&
                                         status_now - owner_at < 100000;
                    }
                    m.body["arms"] = arm_body_.value("arms", Json::object());
                    m.body["hands"] = hand_body_.value("hands", Json::object());
                    m.body["vision"] = {
                        {"status", "OFFLINE"},
                        {"confidence", 0},
                        {"yoke", {{"detected", false}, {"roll", nullptr}, {"pitch", nullptr}}}};
                    m.body["freshness"]["arm"] = {
                        {"valid", fresh},
                        {"age_ms", sample_ ? Json(double(now - sample_) / 1000) : Json(nullptr)},
                        {"sequence", last_arm_seq}};
                    for (const char* group : {"hand", "camera"})
                        m.body["freshness"][group] = {
                            {"valid", false}, {"age_ms", nullptr}, {"sequence", nullptr}};
                    if (hand_.enabled()) {
                        const auto hand =
                            hand_.status(); // One coherent hand snapshot, timed under its own lock.
                        m.body["hands"] = hand.body.value("hands", Json::object());
                        m.body["freshness"]["hand"] = {{"valid", hand.fresh},
                                                       {"age_ms", hand.age_ms},
                                                       {"sequence", hand.sequence}};
                        m.body["hand_control"] = {
                            {"enabled", true},
                            {"error", hand.error},
                            {"target_version", hand.target_version},
                            {"grasp_verification", hand.body.at("grasp_verification")}};
                    }
                    // Only devices explicitly exporting a measurement qualify. Never use
                    // wheel_reference.
                    if (arm_body_.contains("wheel_measurement")) {
                        m.body["wheel_measurement"] = arm_body_.at("wheel_measurement");
                        m.body["wheel_measurement"]["valid"] = fresh;
                        m.body["wheel_measurement"]["sample_mono_us"] = sample_;
                    }
                    if (arm_body_.contains("wheel_joint_measurement") &&
                        arm_body_["wheel_joint_measurement"].is_object()) {
                        auto measurement = arm_body_.at("wheel_joint_measurement");
                        measurement["valid"] = fresh && state_.locked &&
                                               measurement.contains("valid") &&
                                               measurement["valid"] == true;
                        // Keep the actual joint sample timestamp, including invalid samples.
                        m.body["wheel_joint_measurement"] = std::move(measurement);
                    }
                    m.body["software_lock"] = state_.locked;
                    m.body["wheel_reference"] = {{"angle", state_.angle},
                                                 {"displacement", state_.displacement}};
                }
                publishMessage(pub, std::move(m));
            }
            if (now >= system_at) {
                system_at = now + 200000;
                auto m = motionMessage(Topic::system_state, "aviator_core", session_, ++system_seq);
                m.body = {{"node", "aviator_core"},
                          {"lifecycle", "RUNNING"},
                          {"ready", true},
                          {"uptime_ms", 0}};
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (!system_body_.is_null()) {
                        m.body["system"] = system_body_;
                        m.body["ready"] = system_body_.value("ready", false);
                    }
                }
                publishMessage(pub, std::move(m));
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    } catch (const std::exception& e) {
        std::lock_guard<std::mutex> lock(mutex_);
        error_ = e.what();
        if (hand_.enabled())
            hand_.fail("Core bus IO failed: " + error_);
        changed_.notify_all();
    }
}
} // namespace aviator
