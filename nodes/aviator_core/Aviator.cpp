#include "aviator/Aviator.hpp"
#include "GraspWheelInput.hpp"
#include "Logger.hpp"
#include "ServoBufferConfig.hpp"
#include "ServoPlanner.hpp"
#include "aviator/CollisionChecker.hpp"
#include "aviator/GraspTools.hpp"
#include "aviator/Kinematics.hpp"
#include "aviator/Pose.hpp"
#include "aviator/backend.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <future>
#include <iomanip>
#include <mutex>
#include <ruckig/ruckig.hpp>
#include <sstream>
#include <thread>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace aviator {

using Joints = std::array<double, 14>;

namespace {
[[noreturn]] void fail(const std::string& message) { throw std::runtime_error(message); }

void require(bool ok, const std::string& message, FaultCode code = FaultCode::unmapped) {
    if (!ok)
        throw CodedFault(code, message);
}

double smooth(double u) { return u * u * u * (10 + u * (-15 + 6 * u)); }

constexpr double radians = M_PI / 180.0;
constexpr double command_period = 0.001;

struct ServoTimeout : std::runtime_error {
    ServoTimeout() : std::runtime_error("Servo command timeout; holding position") {}
};

pinocchio::SE3 parseFrame(const YAML::Node& node) {
    const auto p = node["position"].as<std::vector<double>>();
    const auto q = node["quaternion"].as<std::vector<double>>();
    require(p.size() == 3 && q.size() == 4, "Invalid frame dimensions");
    for (double value : p)
        require(std::isfinite(value), "Nonfinite frame position");
    double norm = 0;
    for (double val : q)
        norm += val * val;
    require(std::abs(norm - 1) < 1e-6, "Quaternion must be normalized (wxyz)");
    return {Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized(),
            Eigen::Vector3d(p[0], p[1], p[2])};
}

} // namespace

// Aviator 实现类
class Aviator::Impl {
  public:
    Impl(std::unique_ptr<DataLink> datalink, std::unique_ptr<Kinematics> kinematics,
         std::unique_ptr<CollisionChecker> collision_checker, const std::string& config_file)
        : datalink_(std::move(datalink)), kinematics_(std::move(kinematics)),
          collision_checker_(std::move(collision_checker)), config_file_(config_file) {}

    ~Impl() {
        cancel_ = true;
        shutdown_ = true;
        servo_cv_.notify_all();
        if (servo_thread_.joinable())
            servo_thread_.join();
    }

    void init() {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        require(lock.owns_lock() && !servo_active_, "Another control operation is running");

        require(GetState() == "UNINITIALIZED", "Init may only be called once");
        // 加载配置
        YAML::Node config = YAML::LoadFile(config_file_);
        grasp_wheel_ = GraspWheelConfig::load(config);
        impedance_switch_enabled_ = config["impedance_switch_enabled"]
                                        ? config["impedance_switch_enabled"].as<bool>()
                                        : true;
        collision_check_enabled_ = config["collision_check_enabled"].as<bool>(true);
        aviator::Logger::info("Planning collision checks: {}",
                              (collision_check_enabled_ ? "enabled" : "disabled"));

        home_position_tolerance_ = config["home_position_tolerance"].as<double>(0.02);
        require(std::isfinite(home_position_tolerance_) && home_position_tolerance_ > 0 &&
                    home_position_tolerance_ <= 0.15,
                "Invalid home_position_tolerance (rad): expected (0, 0.15]");
        home_settle_speed_ = config["home_settle_speed"].as<double>(0.02);
        require(std::isfinite(home_settle_speed_) && home_settle_speed_ > 0,
                "Invalid home_settle_speed (rad/s): expected a finite positive value");
        home_speed_ = config["home_speed"].as<double>(0.1);
        approach_speed_ = config["approach_speed"].as<double>(0.1);
        joint_acceleration_ = config["joint_acceleration"].as<double>(0.2);
        joint_jerk_ = config["joint_jerk"].as<double>(1.0);
        final_approach_duration_ = config["final_approach_duration"].as<double>(3.0);
        planning_period_ = config["planning_period"].as<double>(0.02);
        joint_speed_ = config["joint_speed"].as<double>(1.9);
        stop_acceleration_ = config["stop_acceleration"].as<double>(2.0);
        settle_duration_ = config["settle_duration"].as<double>(1.5);
        wheel_angular_speed_ = config["wheel_angular_speed"].as<double>(0.4);
        wheel_linear_speed_ = config["wheel_linear_speed"].as<double>(0.08);
        servo_period_ = config["servo_period"].as<double>(0.02);
        servo_timeout_ = config["servo_timeout"].as<double>(0.25);
        wheel_acceleration_ = {config["wheel_angular_acceleration"].as<double>(0.05),
                               config["wheel_linear_acceleration"].as<double>(0.005)};
        wheel_jerk_ = {config["wheel_angular_jerk"].as<double>(0.05),
                       config["wheel_linear_jerk"].as<double>(0.005)};
        for (int i = 0; i < 2; ++i)
            require(std::isfinite(wheel_acceleration_[i]) && wheel_acceleration_[i] > 0 &&
                        std::isfinite(wheel_jerk_[i]) && wheel_jerk_[i] > 0,
                    "Invalid wheel acceleration/jerk");
        if (!datalink_->latestServoSupported()) {
            servo_buffer_ = ServoBufferConfig::load(config, servo_period_);
            aviator::Logger::info("Legacy Servo buffer: prefill_ms={} lookahead_ms={} block_ms={}",
                                  servo_buffer_.effective_prefill_ms, servo_buffer_.lookahead_ms,
                                  std::llround(servo_period_ * 1000));
        } else
            aviator::Logger::info(
                "Servo: latest target, device Ruckig at 1 ms, no prefill/lookahead");

        // 加载抓取配置
        std::string config_dir = std::filesystem::absolute(config_file_).parent_path().string();
        YAML::Node grasp = YAML::LoadFile(resolvePath(config, "grasp", config_dir));

        handles_[0] = parseFrame(grasp["left"]);
        handles_[1] = parseFrame(grasp["right"]);
        for (int side = 0; side < 2; ++side)
            tools_[side] = parseFrame(toolFrameConfig(grasp, side));
        wheel_origin_ = parseFrame(grasp["wheel_origin"]);
        approach_distance_ = grasp["approach_distance"].as<double>(); // Release retreat only.
        hand_closing_distance_ = grasp["hand_closing_distance"].as<double>(0.07);
        require(std::isfinite(hand_closing_distance_) && hand_closing_distance_ > 0,
                "hand_closing_distance must be positive and finite (m)");

        // 加载姿态配置
        YAML::Node posture = YAML::LoadFile(resolvePath(config, "posture", config_dir));

        auto left_home = posture["left_home_deg"].as<std::vector<double>>();
        auto right_home = posture["right_home_deg"].as<std::vector<double>>();
        require(left_home.size() == 7 && right_home.size() == 7, "Invalid home angles");

        for (int i = 0; i < 7; ++i) {
            home_[i] = left_home[i] * radians;
            home_[7 + i] = right_home[i] * radians;
        }

        auto left_seed = posture["left_approach_seed_deg"].as<std::vector<double>>();
        auto right_seed = posture["right_approach_seed_deg"].as<std::vector<double>>();
        require(left_seed.size() == 7 && right_seed.size() == 7, "Invalid approach seed angles");
        for (int i = 0; i < 7; ++i) {
            approach_seed_[i] = left_seed[i] * radians;
            approach_seed_[7 + i] = right_seed[i] * radians;
        }

        auto limits = posture["joint2_limits_deg"].as<std::vector<double>>();
        require(limits.size() == 2, "joint2_limits_deg must contain two values");
        joint2_min_ = limits[0] * radians;
        joint2_max_ = limits[1] * radians;
        joint2_margin_ = posture["joint2_planning_margin_deg"].as<double>() * radians;

        require(std::isfinite(planning_period_) && planning_period_ > 0 && planning_period_ <= 0.05,
                "planning_period must be in (0, 0.05]");
        require(std::isfinite(home_speed_) && home_speed_ > 0 && std::isfinite(approach_speed_) &&
                    approach_speed_ > 0 && std::isfinite(joint_acceleration_) &&
                    joint_acceleration_ > 0 && std::isfinite(joint_jerk_) && joint_jerk_ > 0 &&
                    std::isfinite(final_approach_duration_) && final_approach_duration_ >= 1 &&
                    std::isfinite(joint_speed_) && joint_speed_ > 0 &&
                    std::isfinite(stop_acceleration_) && stop_acceleration_ > 0 &&
                    std::isfinite(settle_duration_) && settle_duration_ >= 0,
                "Invalid duration, joint speed, acceleration or jerk");
        require(std::isfinite(joint2_margin_) && joint2_margin_ >= 0 &&
                    joint2_min_ + joint2_margin_ < joint2_max_ - joint2_margin_,
                "Invalid J2 limits/margin");
        require(std::isfinite(wheel_angular_speed_) && wheel_angular_speed_ > 0 &&
                    std::isfinite(wheel_linear_speed_) && wheel_linear_speed_ > 0 &&
                    std::isfinite(servo_period_) && servo_period_ >= 0.01 &&
                    servo_period_ <= 0.05 && std::isfinite(servo_timeout_) &&
                    servo_timeout_ >= 2 * servo_period_,
                "Invalid wheel speed or servo period/timeout");
        checkElbows(home_);
        checkElbows(approach_seed_);

        require(datalink_ != nullptr, "Core requires a ZMQ device connection");

        // 运动学与碰撞检测统一在这里创建（与后端选择无关）。
        // 已注入时跳过，便于测试替换。
        if (!kinematics_) {
            const std::string urdf = resolvePath(config, "urdf", config_dir);
            const double ik_lo = joint2_min_ + joint2_margin_;
            const double ik_hi = joint2_max_ - joint2_margin_;
            kinematics_ = makePinIkKinematics(urdf, ik_lo, ik_hi);
        }
        if (collision_check_enabled_ && !collision_checker_) {
            collision_checker_ =
                makePinocchioCollisionChecker(resolvePath(config, "urdf", config_dir));
        }

        last_target_ = measured();
        setState("INITIALIZED");
        servo_thread_ = std::thread([this] { servoLoop(); });
    }

    void enable() {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        require(lock.owns_lock() && !servo_active_, "Another control operation is running");
        require(GetState() == "INITIALIZED" || GetState() == "DISABLED" ||
                    GetState() == "REENABLING",
                "Invalid state for enable");

        cancel_ = false;
        backend_stop_requested_ = false;
        checkElbows(measured());

        try {
            datalink_->enable(Side::Left);
            datalink_->enable(Side::Right);
            require(datalink_->isEnabled(Side::Left) && datalink_->isEnabled(Side::Right),
                    "Drive enable failed");
        } catch (...) {
            auto error = std::current_exception();
            try {
                datalink_->disable(Side::Right);
            } catch (...) {
            }
            try {
                datalink_->disable(Side::Left);
            } catch (...) {
            }
            std::rethrow_exception(error);
        }

        // 后端首帧已对齐实测值，此后只沿指令轨迹衔接，不重新赋值为反馈位置。
        default_impedance_confirmed_ = true;
        last_target_ = datalink_->jointTargets();
        last_velocity_ = {};
        last_angle_velocity_ = last_displacement_velocity_ = 0;

        recovery_pose_known_ = true;
        setState(grasp().locked ? "LOCKED" : "ENABLED");
    }

    void reenable() {
        {
            std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
            require(lock.owns_lock() && !servo_active_, "Executor busy during re-enable");
            require((GetState() == "ENABLED" || GetState() == "DISABLED") &&
                        !approach_complete_ && !grasp().locked,
                    "Automatic re-enable requires idle, unlocked arms");
            setState("REENABLING");
        }
        // The device aligns its new hold target with measured joints. enable() also
        // rolls both arms back if either arm fails and restores the default profile.
        enable();
    }

    void disable() {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        require(lock.owns_lock() && !servo_active_, "Another control operation is running");
        if (grasp().locked || GetState() == "APPROACHED")
            command(GraspCommand::Unlock);

        stopDrives();

        setState("DISABLED");
    }

    void homeMotion(bool verify_position, bool skip_if_home = false) {
        bool at_home = skip_if_home;
        if (skip_if_home) {
            const auto actual = measured();
            for (size_t i = 0; i < home_.size(); ++i)
                at_home = at_home && std::isfinite(actual[i]) &&
                          std::abs(actual[i] - home_[i]) <= home_position_tolerance_ &&
                          std::abs(last_target_[i] - home_[i]) <= home_position_tolerance_;
        }
        if (!at_home)
            moveJoints(home_, home_speed_);
        const double deadline = datalink_->time() + 5.0;
        double stable_since = -1;
        double longest_stable = 0;
        Joints actual{}, velocity{};
        bool stopped = false;
        while (datalink_->time() < deadline) {
            datalink_->waitTick();
            checkCancelled();
            requireBackend(!grasp().fault, "Backend grasp fault while homing");
            require(datalink_->isEnabled(Side::Left) && datalink_->isEnabled(Side::Right),
                    "A drive is no longer enabled");
            actual = measured();
            checkElbows(actual);
            bool settled = true;
            for (int i = 0; i < 14; ++i) {
                require(std::isfinite(actual[i]), "Nonfinite joint feedback while homing");
                velocity[i] = datalink_->getJointVelocity(static_cast<Side>(i / 7), i % 7);
                require(std::isfinite(velocity[i]), "Nonfinite joint velocity while homing");
                settled = settled && std::abs(velocity[i]) < home_settle_speed_ &&
                          (!verify_position ||
                           std::abs(actual[i] - home_[i]) <= home_position_tolerance_);
            }
            const double now = datalink_->time();
            if (!settled)
                stable_since = -1;
            else if (stable_since < 0)
                stable_since = now;
            if (stable_since >= 0)
                longest_stable = std::max(longest_stable, now - stable_since);
            if (stable_since >= 0 && now - stable_since >= 0.15) {
                stopped = true;
                break;
            }
        }
        if (!stopped) {
            std::ostringstream detail;
            detail << std::fixed << std::setprecision(6)
                   << "Home settling timeout after 5 s: position_check=" << verify_position
                   << " position_tolerance_rad=" << home_position_tolerance_
                   << " speed_limit_rad_s=" << home_settle_speed_
                   << " required_stable_ms=150 longest_stable_ms="
                   << longest_stable * 1000 << "; final joint feedback:";
            // Include every joint: the final sample can pass even though the stable window did not.
            for (int i = 0; i < 14; ++i) {
                const double error = actual[i] - home_[i];
                detail << '\n'
                       << (i < 7 ? "left" : "right") << ".J" << i % 7 + 1
                       << " target_rad=" << home_[i] << " actual_rad=" << actual[i]
                       << " error_rad=" << error << " velocity_rad_s=" << velocity[i]
                       << " position_ok="
                       << (!verify_position || std::abs(error) <= home_position_tolerance_)
                       << " speed_ok=" << (std::abs(velocity[i]) < home_settle_speed_);
            }
            requireBackend(false, detail.str().c_str());
        }
    }

    void moveHome(bool skip_if_home = false) {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        require(lock.owns_lock() && !servo_active_, "Another control operation is running");
        require(GetState() == "ENABLED" && !grasp().locked && datalink_->isEnabled(Side::Left) &&
                    datalink_->isEnabled(Side::Right),
                "Home requires enabled, unlocked arms");
        cancel_ = false;
        setState("HOMING");
        try {
            homeMotion(true, skip_if_home);
            setState("ENABLED");
        } catch (const MotionCancelled&) {
            // A global RS422 return can interrupt HOMING. Preserve the stopped
            // target so its replacement can open the hands before replanning.
            hold();
            checkMotionState();
            setState("ENABLED");
            throw;
        } catch (const std::exception& e) {
            setMotionError(std::string("MoveHome: ") + e.what(), faultCode(e));
            stopSafely();
            setState("FAULT");
            throw;
        } catch (...) {
            stopSafely();
            setState("FAULT");
            throw;
        }
    }

    void approachHandles(bool from_home = false, const std::atomic<bool>* cancelled = nullptr) {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        require(lock.owns_lock() && !servo_active_, "Another control operation is running");
        auto f = grasp();
        requireBackend(!f.fault, "Backend grasp fault before ApproachHandles");
        require(f.locked == 0 && !f.fault && datalink_->isEnabled(Side::Left) &&
                    datalink_->isEnabled(Side::Right),
                "Enable both arms and unlock before approach");

        cancel_ = false;
        approach_complete_ = false;
        setState("APPROACHING");

        std::optional<Joints> approach_goal;
        const char* phase = "open hands";
        try {
            if (cancelled && *cancelled)
                throw MotionCancelled();
            checkCancelled();
            command(GraspCommand::Unlock,
                    &cancel_); // Also reopen after an unlatched/aborted approach.
            phase = "home trajectory";
            if (!from_home)
                homeMotion(false); // Preserve the Direct demo home stage.

            // One synchronized joint trajectory from home to the final grasp pose.
            auto wheel0 = grasp();
            if (grasp_wheel_.camera) {
                phase = "camera wheel acquisition";
                const auto observed =
                    datalink_->readCameraWheel(grasp_wheel_.camera_id, grasp_wheel_.freshness_us,
                                               grasp_wheel_.wait_us, [this] {
                                                   checkMotionState();
                                                   checkCancelled();
                                               });
                wheel0.angle = observed[0];
                wheel0.displacement = observed[1];
                require(std::isfinite(wheel0.angle) &&
                            std::abs(wheel0.angle) <= .8726646259971648 &&
                            std::isfinite(wheel0.displacement) && wheel0.displacement >= -.150 &&
                            wheel0.displacement <= 0,
                        "Invalid camera grasp wheel pose");
                aviator::Logger::info("Grasp camera={} angle={} rad displacement={} m",
                                      grasp_wheel_.camera_id, wheel0.angle, wheel0.displacement);
            }
            phase = "synchronized approach";
            const auto goal = [&] {
                const std::array<pinocchio::SE3, 2> targets{
                    target(0, wheel0.angle, wheel0.displacement),
                    target(1, wheel0.angle, wheel0.displacement)};
                constexpr int max_attempts = 3;
                for (int attempt = 1;; ++attempt) {
                    checkMotionState();
                    if (cancelled && *cancelled)
                        throw MotionCancelled();
                    checkCancelled();
                    try {
                        auto result = solve(targets, approach_seed_);
                        if (attempt > 1)
                            Logger::info("Grasp approach IK succeeded on attempt {}/{}",
                                         attempt, max_attempts);
                        return result;
                    } catch (const CodedFault& e) {
                        if (e.code() != FaultCode::inverse_kinematics_failed)
                            throw;
                        Logger::warn("Grasp approach IK failed on attempt {}/{}: {}",
                                     attempt, max_attempts, e.what());
                        if (attempt == max_attempts)
                            throw;
                    }
                }
            }();
            // Freeze this pose for IK, collision checks, hand closure and every wire frame.
            // Executing those frames also rebases the device's wheel reference.
            approach_goal = goal;
            recovery_pose_known_ = false; // An interrupted approach has no confirmed retreat start.
            moveJoints(goal, approach_speed_, true, &wheel0);
            phase = "approach complete";

            // 同步轮盘位形
            wheel_angle_ = wheel0.angle;
            wheel_displacement_ = wheel0.displacement;

            approach_complete_ = true;
            // The completed trajectory establishes the retreat start even when
            // subsequent tactile verification fails. This does not authorize control.
            recovery_pose_known_ = true;
            setState("APPROACHED");
        } catch (const MotionCancelled&) {
            // A requested stop is not a device fault. Preserve the stopped command
            // as the next planning start; never pretend the grasp endpoint was reached.
            hold();
            checkMotionState();
            // Arm motion can finish before the physical hand ACK. If cancellation
            // lands in that wait, the full endpoint still requires normal retreat.
            approach_complete_ = approach_goal.has_value();
            if (approach_goal)
                for (size_t j = 0; j < last_target_.size(); ++j)
                    approach_complete_ = approach_complete_ &&
                                         std::abs(last_target_[j] - (*approach_goal)[j]) < 1e-6;
            setState("ENABLED");
            throw;
        } catch (const std::exception& e) {
            const std::string error = std::string("ApproachHandles [") + phase + "]: " + e.what();
            setMotionError(error, faultCode(e));
            stopSafely();
            setState("FAULT");
            throw CodedFault(faultCode(e), error);
        } catch (...) {
            stopSafely();
            setState("FAULT");
            throw;
        }
    }

    void prepareGrasp() {
        if (GetState() == "INITIALIZED" || GetState() == "DISABLED") {
            enable(); // RemoteLink opens and confirms hands before enabling.
        } else {
            std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
            require(lock.owns_lock() && !servo_active_ && GetState() == "ENABLED",
                    "Grasp preparation requires a stable enabled executor");
            // approachHandles opens/confirms once before moving. Repeating it
            // here adds a second full hand timeout when feedback is unavailable.
        }
    }

    void lockHandles(const std::atomic<bool>* cancelled = nullptr) {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        require(lock.owns_lock() && !servo_active_, "Another control operation is running");
        require(GetState() == "APPROACHED" || GetState() == "LOCKED", "Approach before locking");
        command(GraspCommand::Lock, cancelled); // RemoteLink also waits for physical hand command
                                                // acceptance when configured.
        recovery_pose_known_ = true;
        setState("LOCKED");
    }

    // Plan once, stretch time to respect wheel AND joint velocity limits, then execute.
    void moveWheel(double angle, double displacement, double v) {
        validateWheelInput(angle, displacement, v);
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        require(lock.owns_lock() && !servo_active_, "Another control operation is running");
        require(GetState() == "LOCKED", "Lock handles before MoveWheel; clear faults first");
        cancel_ = false;
        setMotionError("");
        setState("MOVING");
        try {
            const double a0 = wheel_angle_, d0 = wheel_displacement_;
            // Sample by geometry at full speed; reducing v must not multiply memory/IK work.
            const double nominal =
                std::max({0.5, 1.875 * std::abs(angle - a0) / wheel_angular_speed_,
                          1.875 * std::abs(displacement - d0) / wheel_linear_speed_});
            const size_t steps = static_cast<size_t>(std::ceil(nominal / planning_period_));
            Path path{{planningStart(), a0, d0}};
            for (size_t k = 1; k <= steps; ++k) {
                const double u = smooth(double(k) / steps);
                const double a = a0 + u * (angle - a0), d = d0 + u * (displacement - d0);
                path.push_back({solve({target(0, a, d), target(1, a, d)}, path.back().q), a, d});
            }
            double duration = nominal / v;
            for (size_t k = 1; k < path.size(); ++k)
                duration = std::max(duration, jointTravelTime(path[k - 1].q, path[k].q, v) * steps);
            duration *= 1.001; // leave room for floating-point roundoff at the limit
            require(std::isfinite(duration), "Speed ratio is too small for a finite trajectory");
            validate(path, duration, v);
            execute(path, duration, true);
            dwell(settle_duration_);
            setState("LOCKED");
        } catch (const std::exception& error) {
            setMotionError(error.what(), faultCode(error));
            stopSafely();
            setState("FAULT");
            throw;
        }
    }

    // Only validate/publish a target here. Production Servo planning runs in the device executor.
    void servoWheel(double angle, double displacement, double v) {
        validateWheelInput(angle, displacement, v);
        std::lock_guard<std::mutex> mailbox(servo_mutex_);
        if (!servo_active_) {
            std::unique_lock<std::mutex> control(mutex_, std::try_to_lock);
            require(control.owns_lock(), "Another control operation is running");
            require(GetState() == "LOCKED", "Lock handles before ServoWheel; clear faults first");
            cancel_ = false;
            setMotionError("");
            servo_active_ = true;
            setState("SERVO");
        } else {
            require(!cancel_, "Servo is stopping; wait for LOCKED before restarting");
        }
        servo_target_ = {angle, displacement, v, std::chrono::steady_clock::now()};
        servo_cv_.notify_one();
    }

    void unlockHandles() {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        require(lock.owns_lock() && !servo_active_, "Another control operation is running");
        require(GetState() == "LOCKED" || GetState() == "APPROACHED" || GetState() == "FAULT",
                "No completed approach or software lock to release");

        command(GraspCommand::Unlock);
        setState("ENABLED");
    }

    void releaseHandles() {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        require(lock.owns_lock() && !servo_active_, "Another control operation is running");
        require(GetState() == "LOCKED" || GetState() == "ENABLED",
                "Release requires a stable enabled executor");
        requireBackend(!grasp().fault, "Backend fault before release");
        cancel_ = false;
        setMotionError("");
        setState("RELEASING");
        const char* phase = "planning start";
        try {
            auto seed = planningStart();
            auto wheel = grasp();
            Path path;
            if (approach_distance_ != 0) {
                phase = "forward kinematics";
                std::array<pinocchio::SE3, 2> from, to;
                for (int side = 0; side < 2; ++side) {
                    std::array<double, 7> q{};
                    std::copy_n(seed.begin() + side * 7, 7, q.begin());
                    require(kinematics_->solveFk(static_cast<Side>(side), q, from[side]),
                            "Release FK failed");
                    // Retreat from the synchronized hold, not a stale wheel reference.
                    to[side] = from[side];
                    to[side].translation() -=
                        from[side].rotation() * Eigen::Vector3d(0, 0, approach_distance_);
                }
                phase = "retreat inverse kinematics";
                const auto steps =
                    static_cast<size_t>(std::ceil(final_approach_duration_ / planning_period_));
                for (size_t k = 0; k <= steps; ++k) {
                    checkCancelled();
                    std::array<pinocchio::SE3, 2> targets;
                    for (int side = 0; side < 2; ++side)
                        targets[side] =
                            interpolatePose(from[side], to[side], smooth(double(k) / steps));
                    if (k)
                        seed = solve(targets, seed);
                    path.push_back({seed, wheel.angle, wheel.displacement});
                }
                phase = "retreat validation";
                validate(path, final_approach_duration_);
            }
            checkCancelled();
            phase = "open hands";
            recovery_pose_known_ = false;
            command(GraspCommand::Unlock);
            phase = "retreat execution";
            if (!path.empty())
                execute(path, final_approach_duration_, false);
            recovery_pose_known_ = true;
            approach_complete_ = false;
            setState("ENABLED");
        } catch (const std::exception& e) {
            const auto error = std::string("ReleaseHandles [") + phase + "]: " + e.what();
            // Publish the original cause before the owner observes FAULT.
            setMotionError(error, faultCode(e));
            stopSafely();
            setState("FAULT");
            throw CodedFault(faultCode(e), error);
        } catch (...) {
            setMotionError(std::string("ReleaseHandles [") + phase + "]: unknown exception");
            stopSafely();
            setState("FAULT");
            throw;
        }
    }

    // Serialized after the interrupted worker has drained. A partial synchronized
    // approach has no Cartesian retreat endpoint: open first, then validate a new
    // joint trajectory from the acknowledged stop target to home.
    void returnStandby(const std::atomic<bool>& cancelled) {
        const auto check = [&] {
            if (cancelled)
                throw MotionCancelled();
        };
        check();
        while (GetState() == "SERVO") {
            check();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        checkMotionState();
        cancel_ = false;
        const bool release = approach_complete_ || grasp().locked;
        // APPROACHED is a valid stable phase, but impedance expects ENABLED/LOCKED.
        if (GetState() == "APPROACHED")
            setState("ENABLED");
        setImpedanceProfile(false, cancelled);
        check();
        if (release)
            releaseHandles();
        else
            command(GraspCommand::Unlock); // Also cancels partial hand closure.
        check();
        moveHome(true);
        recovery_pose_known_ = true;
    }

    void resetFault() {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        require(lock.owns_lock() && !servo_active_, "Another control operation is running");
        command(GraspCommand::ResetFault);
        backend_stop_requested_ = false;
        cancel_ = false;
        setMotionError("");
        const bool enabled = datalink_->isEnabled(Side::Left) && datalink_->isEnabled(Side::Right);
        setState(enabled ? (grasp().locked == 3 ? "LOCKED" : "ENABLED") : "DISABLED");
    }

    bool recoveryPoseKnown() const { return recovery_pose_known_; }

    void acknowledgeFault() {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        require(lock.owns_lock() && !servo_active_, "Executor has not stopped");
        const auto feedback = grasp();
        require(!feedback.fault, "Device fault is still present");
        // Only retire the local latch after fresh, healthy device evidence.
        backend_stop_requested_ = false;
        last_target_ = datalink_->jointTargets();
        setMotionError("");
        if (GetState() == "FAULT") {
            const bool enabled =
                datalink_->isEnabled(Side::Left) && datalink_->isEnabled(Side::Right);
            setState(enabled ? (feedback.locked == 3 ? "LOCKED" : "ENABLED") : "DISABLED");
        }
        // The Core owns subsequent motion authorization; do not restart a trajectory here.
    }

    // Called only by the managed worker after the original task has stopped.
    void recoverError(const std::atomic<bool>& cancelled) {
        const auto check = [&] { require(!cancelled, "Error recovery cancelled"); };
        check();
        require(recoveryPoseKnown(), "Recovery pose is unknown");
        require(datalink_->isEnabled(Side::Left) && datalink_->isEnabled(Side::Right),
                "Error recovery requires both arms enabled");
        acknowledgeFault();
        check();
        const bool release = approach_complete_ || grasp().locked;
        // A completed but unverified grasp has no software lock. Preserve its
        // retreat requirement while normalizing the executor for impedance/release.
        if (GetState() == "APPROACHED")
            setState("ENABLED");
        setImpedanceProfile(false, cancelled);
        check();
        if (release) {
            releaseHandles();
            check();
        }
        moveHome();
    }

    bool needsDefaultImpedance() const {
        // Called by the owner only after the executor worker has been joined.
        return impedance_switch_enabled_ && !default_impedance_confirmed_;
    }

    void setImpedanceProfile(bool following, const std::atomic<bool>& cancelled) {
        // EXIT_CONTROL / direct release already requested the normal Servo deceleration. Wait for
        // it without blocking the Managed owner, which continues protection/heartbeats.
        while (GetState() == "SERVO") {
            if (cancelled)
                throw MotionCancelled();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        if (!following && default_impedance_confirmed_)
            return;
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        require(lock.owns_lock() && !servo_active_, "Executor busy during impedance update");
        if (cancelled)
            throw MotionCancelled();
        const auto previous = GetState();
        require(previous == "LOCKED" || previous == "ENABLED",
                "Impedance update requires stable enabled executor");
        if (!impedance_switch_enabled_)
            return; // Preserve stop/settling admission, without a profile RPC or RT restart.
        setState("STIFFNESS");
        try {
            // A cancelled request may have reached the device: require a confirmed
            // default restoration before the next home/release even if this call fails.
            default_impedance_confirmed_ = false;
            std::ostringstream target_log;
            target_log << std::setprecision(17)
                       << "Core impedance target profile=" << (following ? "following" : "default")
                       << " target_rad=[";
            const auto held = datalink_->jointTargets();
            for (size_t j = 0; j < held.size(); ++j)
                target_log << (j ? "," : "") << held[j];
            target_log << ']';
            Logger::info("{}", target_log.str());
            datalink_->setImpedanceProfile(following);
            if (cancelled)
                throw MotionCancelled();
            last_target_ = datalink_->jointTargets();
            const auto wheel = datalink_->graspState();
            wheel_angle_ = wheel.angle;
            wheel_displacement_ = wheel.displacement;
            last_velocity_ = {};
            default_impedance_confirmed_ = !following;
            setState(previous);
        } catch (const MotionCancelled&) {
            setState(previous); // The Managed protection path owns the stop/revoke.
            throw;
        } catch (const std::exception& e) {
            setMotionError(e.what(), faultCode(e));
            setState("FAULT");
            throw;
        }
    }

    void stop() noexcept { cancel_ = true; }

    Status GetStatus() {
        auto gs = grasp();
        Status status;
        status.open_loop = gs.open_loop;
        {
            std::lock_guard<std::mutex> lock(status_mutex_);
            status.motion_error = motion_error_;
            status.motion_error_code = motion_error_code_;
        }
        status.angle = gs.angle;
        status.displacement = gs.displacement;
        status.position_error[0] = gs.position_error[0];
        status.position_error[1] = gs.position_error[1];
        status.rotation_error[0] = gs.rotation_error[0];
        status.rotation_error[1] = gs.rotation_error[1];
        status.locked = gs.locked;
        status.ready = gs.ready;
        status.fault = gs.fault;
        status.ack = gs.ack;
        status.result = gs.result;
        return status;
    }

    std::string GetState() const {
        std::lock_guard<std::mutex> lock(status_mutex_);
        return state_;
    }
    void setState(const std::string& value) {
        std::lock_guard<std::mutex> lock(status_mutex_);
        if (state_ != value)
            aviator::Logger::info("Core executor from={} to={}", state_, value);
        state_ = value;
    }

  private:
    struct Sample {
        Joints q;
        double angle, translation;
    };
    using Path = std::vector<Sample>;
    struct ServoTarget {
        double angle = 0, displacement = 0, v = 0.5;
        std::chrono::steady_clock::time_point received;
    };

    static void validateWheelInput(double angle, double displacement, double v) {
        require(std::isfinite(angle) && angle >= -0.8726646259971648 &&
                    angle <= 0.8726646259971648 && std::isfinite(displacement) &&
                    displacement >= -0.150 && displacement <= 0 && std::isfinite(v) && v > 0 &&
                    v <= 1,
                "Wheel target out of range or speed ratio v not in (0, 1]");
    }

    void setMotionError(const std::string& error, FaultCode code = FaultCode::unmapped) {
        std::lock_guard<std::mutex> lock(status_mutex_);
        if (!error.empty() && motion_error_ != error)
            aviator::Logger::error("Core executor state={} motion failed: {}", state_, error);
        motion_error_ = error;
        motion_error_code_ = error.empty() ? FaultCode::none : code;
    }

    double jointTravelTime(const Joints& from, const Joints& to, double v) const {
        double duration = 0;
        for (int i = 0; i < 14; ++i) {
            const double limit =
                v *
                std::min(joint_speed_, datalink_->jointVelLimit(static_cast<Side>(i / 7), i % 7));
            duration = std::max(duration, std::abs(to[i] - from[i]) / limit);
        }
        return duration;
    }

    bool servoExpired() {
        std::lock_guard<std::mutex> lock(servo_mutex_);
        return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                             servo_target_.received)
                   .count() > servo_timeout_;
    }

    void runServo() {
        if (datalink_->latestServoSupported()) {
            bool timed_out = false;
            for (;;) {
                if (cancel_ || shutdown_ || servoExpired()) {
                    timed_out = !cancel_ && !shutdown_;
                    break;
                }
                ServoTarget command;
                {
                    std::lock_guard<std::mutex> lock(servo_mutex_);
                    command = servo_target_;
                }
                const auto stamp = std::chrono::duration_cast<std::chrono::microseconds>(
                                       command.received.time_since_epoch())
                                       .count();
                if (!datalink_->latestServo({command.angle, command.displacement, command.v,
                                             static_cast<uint64_t>(stamp), false})) {
                    timed_out = true;
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            datalink_->finishLatestServo();
            last_target_ = datalink_->jointTargets();
            last_velocity_ = {};
            const auto wheel = datalink_->graspState();
            wheel_angle_ = wheel.angle;
            wheel_displacement_ = wheel.displacement;
            if (timed_out)
                setMotionError(ServoTimeout().what());
            return;
        }
        JointFrame last{last_target_, wheel_angle_, wheel_displacement_};
        double takeover_speed_limit = joint_speed_;
        for (int i = 0; i < 14; ++i)
            takeover_speed_limit = std::min(
                takeover_speed_limit, datalink_->jointVelLimit(static_cast<Side>(i / 7), i % 7));
        ServoPlanner planner(
            *kinematics_, [this](int side, double a, double d) { return target(side, a, d); },
            [this](const JointFrame& f) { check(f.q, f.angle, f.displacement); }, wheel_origin_,
            last, servo_period_, {wheel_angular_speed_, wheel_linear_speed_}, wheel_acceleration_,
            wheel_jerk_, takeover_speed_limit);
        // Immutable future samples; the executor advances one shared dual-arm tick.
        // Refill below the configured lead; each append contributes one whole block.
        std::vector<JointFrame> prefill{last};
        bool started = false, stopping = false, timed_out = false;
        for (;;) {
            if (!stopping && (cancel_ || shutdown_ || servoExpired())) {
                stopping = true;
                timed_out = !cancel_ && !shutdown_;
            }
            if (started && datalink_->streamAhead() >= servo_buffer_.lookahead_ms) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            ServoTarget command;
            {
                std::lock_guard<std::mutex> lock(servo_mutex_);
                command = servo_target_;
            }
            auto frames = planner.advance(command.angle, command.displacement, command.v, stopping);
            last = frames.back();
            if (started)
                datalink_->appendStream(frames);
            else {
                prefill.insert(prefill.end(), frames.begin() + 1, frames.end());
                if (prefill.size() >= servo_buffer_.effective_prefill_ms + 1) {
                    datalink_->beginStream(prefill);
                    started = true;
                }
            }
            if (stopping && planner.stopped() && started) {
                datalink_->finishStream();
                last_target_ = last.q;
                last_velocity_ = {};
                wheel_angle_ = last.angle;
                wheel_displacement_ = last.displacement;
                if (timed_out)
                    setMotionError(ServoTimeout().what());
                return;
            }
        }
    }

    void servoLoop() {
        for (;;) {
            {
                std::unique_lock<std::mutex> mailbox(servo_mutex_);
                servo_cv_.wait(mailbox, [this] { return shutdown_ || servo_active_; });
                if (shutdown_)
                    return;
            }
            std::unique_lock<std::mutex> control(mutex_);
            std::string next_state = "LOCKED";
            try {
                runServo();
            } catch (const MotionCancelled& error) {
                setMotionError(error.what(), faultCode(error));
                if (stopSafely())
                    setMotionError("");
                else
                    next_state = "FAULT";
            } catch (const std::exception& error) {
                setMotionError(error.what(), faultCode(error));
                // Stop and stale commands hold in the current impedance mode. Other failures latch
                // FAULT.
                next_state = "FAULT";
                stopSafely();
            }
            std::lock_guard<std::mutex> mailbox(servo_mutex_);
            std::lock_guard<std::mutex> status(status_mutex_);
            servo_active_ = false;
            if (state_ != next_state)
                aviator::Logger::info("Core Servo from={} to={} reason={}", state_, next_state,
                                      motion_error_);
            state_ = next_state;
            control.unlock();
        }
    }

    // 配置里的相对路径按 YAML 所在目录解析（与原项目一致）。
    static std::string resolvePath(const YAML::Node& config, const char* key,
                                   const std::string& base_dir) {
        const std::string value = config[key].as<std::string>();
        if (!value.empty() && value[0] == '/')
            return value;
        return base_dir + "/" + value;
    }

    void checkElbows(const Joints& q) const {
        for (int side = 0; side < 2; ++side) {
            const double value = q[7 * side + 1];
            if (!(std::isfinite(value) && value >= joint2_min_ && value <= joint2_max_))
                fail(std::string(side == 0 ? "Left" : "Right") +
                     " joint 2 outside elbow-down range: " + std::to_string(value * 180 / M_PI) +
                     " deg, expected [" + std::to_string(joint2_min_ * 180 / M_PI) + ", " +
                     std::to_string(joint2_max_ * 180 / M_PI) + "] deg");
        }
    }

    GraspState grasp() {
        require(datalink_ != nullptr, "Call Init first");
        auto state = datalink_->graspState();
        const bool fresh =
            std::isfinite(state.heartbeat) && datalink_->time() - state.heartbeat < 0.5;
        if (!fresh || state.fault)
            backend_stop_requested_ = true;
        requireBackend(fresh, "Backend feedback timeout (>500 ms)");
        return state;
    }

    void requireBackend(bool ok, const char* message) {
        if (ok)
            return;
        std::string details;
        try {
            if (datalink_)
                details = datalink_->diagnostics();
        } catch (const std::exception& e) {
            details = std::string("Diagnostics unavailable: ") + e.what();
        }
        fail(std::string(message) + (details.empty() ? "" : "\n" + details));
    }

    Joints measured() {
        Joints q{};
        for (int side = 0; side < 2; ++side)
            for (int axis = 0; axis < 7; ++axis)
                q[side * 7 + axis] = datalink_->getJointPosition(static_cast<Side>(side), axis);
        return q;
    }

    void checkCancelled() {
        if (!cancel_)
            return;
        checkMotionState(); // A real device fault wins over ordinary cancellation.
        throw MotionCancelled();
    }

    void checkMotionState() {
        try {
            require(!backend_stop_requested_, "Backend stop required after an earlier fault");
            requireBackend(!grasp().fault, "Backend grasp fault");
            require(datalink_->isEnabled(Side::Left) && datalink_->isEnabled(Side::Right),
                    "A drive is no longer enabled");
            const auto actual = measured();
            checkElbows(actual);
            for (int i = 0; i < 14; ++i)
                if (!std::isfinite(actual[i]))
                    fail("Nonfinite joint feedback on axis " + std::to_string(i));
        } catch (...) {
            backend_stop_requested_ = true;
            throw;
        }
    }

    Joints planningStart() {
        checkMotionState();
        return last_target_;
    }

    void stopDrives() {
        std::exception_ptr error;
        for (Side side : {Side::Left, Side::Right}) {
            try {
                datalink_->disable(side);
            } catch (...) {
                if (!error)
                    error = std::current_exception();
            }
        }
        if (error)
            std::rethrow_exception(error);
    }

    // 按共同的速度比例制动双臂，保持最终指令；绝不跳回实测位置。
    // 反馈故障或制动路径不安全时，停止两臂 SDK 控制，不继续生成位置指令。
    void hold() {
        datalink_->stopTrajectory();
        last_target_ = datalink_->jointTargets();
        last_velocity_ = {};
        last_angle_velocity_ = last_displacement_velocity_ = 0;
    }

    bool stopSafely() {
        try {
            hold();
            return true;
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lock(status_mutex_);
            motion_error_ += std::string("; smooth stop unavailable: ") + e.what();
            return false;
        }
    }

    void command(GraspCommand cmd, const std::atomic<bool>* cancelled = nullptr) {
        uint64_t seq = datalink_->sendGraspCommand(cmd, cancelled);
        double until = datalink_->time() + 2;
        while (datalink_->time() < until) {
            if (cancelled && *cancelled)
                throw MotionCancelled();
            auto g = grasp();
            if (g.ack == seq) {
                require(g.result == GraspResult::Ok, "Backend rejected grasp command");
                return;
            }
            datalink_->waitTick();
        }
        fail("Grasp command acknowledgement timeout");
    }

    pinocchio::SE3 wheel(double angle, double translation) const {
        return wheel_origin_ *
               pinocchio::SE3(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix(),
                              Eigen::Vector3d(0, 0, translation));
    }

    pinocchio::SE3 target(int side, double angle, double translation, double retreat = 0) const {
        auto flange = wheel(angle, translation) * handles_[side] * tools_[side].inverse();
        flange.translation() -= flange.rotation() * Eigen::Vector3d(0, 0, retreat);
        return flange;
    }

    Joints solve(const std::array<pinocchio::SE3, 2>& targets, const Joints& seed) {
        Joints result{};
        for (int side = 0; side < 2; ++side) {
            checkCancelled();
            std::array<double, 7> initial{}, output{};
            for (int axis = 0; axis < 7; ++axis)
                initial[axis] = seed[side * 7 + axis];
            require(kinematics_->solveIk(static_cast<Side>(side), initial, targets[side], output),
                    std::string(side == 0 ? "Left" : "Right") + " arm IK failed",
                    FaultCode::inverse_kinematics_failed);
            for (int axis = 0; axis < 7; ++axis)
                result[side * 7 + axis] = output[axis];
        }
        return result;
    }

    void check(const Joints& q, double angle, double translation) {
        checkElbows(q);
        for (int i = 0; i < 14; ++i)
            require(std::isfinite(q[i]) &&
                        q[i] >= kinematics_->jointLower(static_cast<Side>(i / 7), i % 7) &&
                        q[i] <= kinematics_->jointUpper(static_cast<Side>(i / 7), i % 7),
                    "Joint limit violation on axis " + std::to_string(i));
        if (collision_check_enabled_)
            collision_checker_->check(q, angle, translation);
    }

    void validate(const Path& path, double duration, double v = 1.0) {
        require(path.size() >= 2, "Empty trajectory");
        double dt = duration / (path.size() - 1);
        for (size_t k = 0; k < path.size(); ++k) {
            checkCancelled();
            check(path[k].q, path[k].angle, path[k].translation);
            if (k == 0)
                continue;
            for (int axis = 0; axis < 14; ++axis)
                require(std::abs(path[k].q[axis] - path[k - 1].q[axis]) / dt <=
                            v * std::min(joint_speed_, datalink_->jointVelLimit(
                                                           static_cast<Side>(axis / 7), axis % 7)),
                        "Planned joint speed exceeds limit on axis " + std::to_string(axis));

            Joints mid{};
            for (int axis = 0; axis < 14; ++axis)
                mid[axis] = 0.5 * (path[k].q[axis] + path[k - 1].q[axis]);
            check(mid, 0.5 * (path[k].angle + path[k - 1].angle),
                  0.5 * (path[k].translation + path[k - 1].translation));
        }
    }

    // 两臂共用一条 Ruckig 轨迹。先完整规划/检查，运行时只按 1 ms 取样。
    void moveJoints(const Joints& goal, double speed, bool close_hands = false,
                    const GraspState* wheel_reference = nullptr) {
        ruckig::Ruckig<14> planner{command_period};
        ruckig::InputParameter<14> input;
        input.current_position = planningStart();
        input.current_velocity = last_velocity_;
        input.current_acceleration.fill(0); // 此接口只在使能保持或上一段停稳后调用。
        input.target_position = goal;
        input.target_velocity.fill(0);
        input.target_acceleration.fill(0);
        input.max_acceleration.fill(joint_acceleration_);
        input.max_jerk.fill(joint_jerk_);
        input.synchronization = ruckig::Synchronization::Time;
        input.duration_discretization = ruckig::DurationDiscretization::Discrete;
        for (int i = 0; i < 14; ++i)
            input.max_velocity[i] = std::min(
                {speed, joint_speed_, datalink_->jointVelLimit(static_cast<Side>(i / 7), i % 7)});

        ruckig::Trajectory<14> trajectory;
        const auto result = planner.calculate(input, trajectory);
        require(result >= 0, "Ruckig joint planning failed: " + std::to_string(int(result)),
                FaultCode::trajectory_planning_failed);
        const double duration = trajectory.get_duration();
        require(std::isfinite(duration) && duration >= 0, "Invalid Ruckig duration",
                FaultCode::trajectory_planning_failed);
        const auto w = wheel_reference ? *wheel_reference : grasp();
        // 沿实际曲线检查，包括原规划间隔的中点，不能用端点间直线替代。
        const size_t checks = std::max<size_t>(1, std::ceil(duration / (planning_period_ * 0.5)));
        Joints q{}, velocity{}, acceleration{};
        for (size_t k = 0; k <= checks; ++k) {
            checkCancelled();
            trajectory.at_time(duration * double(k) / checks, q, velocity, acceleration);
            check(q, w.angle, w.displacement);
        }
        const size_t ticks = static_cast<size_t>(std::llround(duration / command_period));
        require(ticks <= 3600000, "Trajectory exceeds one hour budget");
        std::vector<JointFrame> frames;
        frames.reserve(ticks + 1);
        for (size_t k = 0; k <= ticks; ++k) {
            trajectory.at_time(std::min(k * command_period, duration), q, velocity, acceleration);
            frames.push_back({q, w.angle, w.displacement});
        }
        if (close_hands) {
            const auto wheel_pose = wheel(w.angle, w.displacement);
            planHandClosure(frames, hand_closing_distance_, [&](int side, const JointFrame& frame) {
                checkCancelled();
                std::array<double, 7> joints{};
                std::copy_n(frame.q.begin() + side * 7, 7, joints.begin());
                pinocchio::SE3 flange;
                require(kinematics_->solveFk(static_cast<Side>(side), joints, flange), "FK failed");
                return ((flange * tools_[side]).translation() -
                        (wheel_pose * handles_[side]).translation())
                    .norm();
            });
        }
        datalink_->runTrajectory(frames, cancel_);
        last_target_ = frames.back().q;
        last_velocity_ = {};
    }

    void execute(const Path& path, double duration, bool) {
        for (int i = 0; i < 14; ++i)
            require(std::abs(path.front().q[i] - last_target_[i]) < 1e-10,
                    "Trajectory start differs from last command");
        const size_t ticks = std::max<size_t>(1, std::ceil(duration / command_period));
        require(ticks <= 3600000, "Trajectory exceeds one hour budget");
        std::vector<JointFrame> frames;
        frames.reserve(ticks + 1);
        for (size_t tick = 0; tick <= ticks; ++tick) {
            double u = double(tick) / ticks;
            const double coordinate = u * (path.size() - 1);
            const size_t k = std::min(size_t(coordinate), path.size() - 2);
            const double f = coordinate - k;
            JointFrame frame;
            for (int i = 0; i < 14; ++i)
                frame.q[i] = path[k].q[i] + f * (path[k + 1].q[i] - path[k].q[i]);
            frame.angle = path[k].angle + f * (path[k + 1].angle - path[k].angle);
            frame.displacement =
                path[k].translation + f * (path[k + 1].translation - path[k].translation);
            frames.push_back(frame);
        }
        datalink_->runTrajectory(frames, cancel_);
        last_target_ = frames.back().q;
        wheel_angle_ = frames.back().angle;
        wheel_displacement_ = frames.back().displacement;
        last_velocity_ = {};
        last_angle_velocity_ = last_displacement_velocity_ = 0;
    }

    void dwell(double seconds) {
        double until = datalink_->time() + seconds;
        while (datalink_->time() < until) {
            datalink_->waitTick();
            checkCancelled();
            auto g = grasp();
            requireBackend(!g.fault, "Grasp fault while settling");
            checkElbows(measured());
        }
    }

    std::unique_ptr<DataLink> datalink_;
    std::unique_ptr<Kinematics> kinematics_;
    std::unique_ptr<CollisionChecker> collision_checker_;
    bool approach_complete_ = false; // Serialized executor: full approach needs Cartesian retreat.
    bool default_impedance_confirmed_ = true; // Accessed only by the serialized executor worker.
    bool impedance_switch_enabled_ = true;
    bool collision_check_enabled_ = true;

    std::string config_file_;
    mutable std::mutex status_mutex_;
    double home_position_tolerance_ = 0.02;
    double home_settle_speed_ = 0.02;
    std::string state_ = "UNINITIALIZED";

    double home_speed_, approach_speed_, joint_acceleration_, joint_jerk_;
    double final_approach_duration_;
    double planning_period_;
    double joint_speed_;
    double stop_acceleration_;
    double settle_duration_;
    double wheel_angular_speed_, wheel_linear_speed_;
    double servo_period_, servo_timeout_;
    ServoBufferConfig servo_buffer_;
    std::array<double, 2> wheel_acceleration_, wheel_jerk_;
    double approach_distance_, hand_closing_distance_;

    double joint2_min_, joint2_max_, joint2_margin_;

    pinocchio::SE3 handles_[2]{pinocchio::SE3::Identity(), pinocchio::SE3::Identity()};
    std::array<pinocchio::SE3, 2> tools_{{pinocchio::SE3::Identity(), pinocchio::SE3::Identity()}};
    pinocchio::SE3 wheel_origin_ = pinocchio::SE3::Identity();
    Joints home_{}, approach_seed_{};
    Joints last_target_{};
    Joints last_velocity_{};
    double last_angle_velocity_ = 0, last_displacement_velocity_ = 0;

    GraspWheelConfig grasp_wheel_;
    std::atomic<double> wheel_angle_{0.0};
    std::atomic<double> wheel_displacement_{0.0};

    // One control owner; one small mailbox for nonblocking streaming commands.
    std::mutex servo_mutex_;
    std::condition_variable servo_cv_;
    ServoTarget servo_target_;
    std::thread servo_thread_;
    std::atomic<bool> servo_active_{false}, shutdown_{false};
    std::string motion_error_;
    FaultCode motion_error_code_ = FaultCode::none;
    std::atomic<bool> recovery_pose_known_{false};
    std::atomic<bool> cancel_{false};
    std::atomic<bool> backend_stop_requested_{false};
    mutable std::mutex mutex_;
};

namespace {
uint64_t managedNow() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}
} // namespace

// The FSM is owned by Aviator, not by the console or a worker thread.
class Aviator::Managed {
  public:
    Managed(Impl& executor, ManagedOptions options)
        : executor_(executor), options_(std::move(options)), owner_(std::this_thread::get_id()) {
        require(
            options_.snapshot && options_.allow_motion && options_.heartbeat &&
                options_.request_brake,
            "Managed Aviator requires live evidence, motion gate, heartbeat and brake adapters");
        require(!options_.auto_home ||
                    (options_.confirm_startup_hands && options_.check_startup_hands),
                "Automatic Home requires confirmed hand opening adapters");
        startup_home_pending_ = options_.auto_home;
        options_.allow_motion(false);
    }
    ~Managed() {
        cancelled_ = true;
        executor_.stop();
        try {
            options_.allow_motion(false);
        } catch (...) {
        }
        while (worker_.valid() &&
               worker_.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
            try {
                options_.heartbeat();
            } catch (...) {
            }
        }
        if (worker_.valid()) {
            try {
                worker_.get();
            } catch (...) {
            }
        }
    }
    void owner() const {
        require(owner_ == std::this_thread::get_id(),
                "Managed Aviator API must run on its owner thread");
    }
    fsm::Snapshot snapshot() const {
        auto s = options_.snapshot();
        s.executor_idle = !worker_.valid();
        const auto phase = executor_.GetState();
        s.settled = s.settled && s.executor_idle && phase != "REENABLING" &&
                    phase != "SERVO" && phase != "MOVING" &&
                    phase != "APPROACHING" && phase != "RELEASING" && phase != "HOMING";
        s.fault_cleared = s.fault_cleared && executor_.recoveryPoseKnown();
        if (phase == "FAULT") {
            // ERROR may acknowledge a local fault only after device recovery and
            // a known clear pose or confirmed retreat start. Interrupted motion stays ERROR.
            if (std::string(machine_.state()) != "ERROR" && machine_.job() != fsm::Job::recover) {
                s.ready = false;
                const auto diagnostic = executor_.GetStatus();
                if (s.fault.empty()) {
                    s.fault = diagnostic.motion_error;
                    s.fault_code = diagnostic.motion_error_code;
                    if (s.fault_code == FaultCode::none || s.fault_code == FaultCode::unmapped)
                        s.fault_code = restoring_default_ ? FaultCode::start_control_failed
                                                          : machine_.taskFaultCode();
                }
                if (s.fault.empty())
                    s.fault = "Executor entered FAULT without a diagnostic";
            }
        }
        if (machine_.acceptsControl() && !restoring_default_) {
            const auto now = managedNow();
            const auto last =
                input_at_ ? input_at_ : std::max(machine_.controlSince(), control_ready_at_);
            s.input_timed_out = now < last || now - last >= 100000;
            s.input_ready = s.input_ready && !s.input_timed_out;
        }
        return s;
    }
    SystemStatus status() const {
        owner();
        auto conditions = snapshot();
        // A transition is published before its worker starts. Pending tasks must
        // never briefly advertise a settled FOLLOWING state to service clients.
        conditions.executor_idle = conditions.executor_idle && machine_.job() == fsm::Job::none;
        conditions.settled = conditions.settled && conditions.executor_idle;
        return {machine_.state(),
                machine_.currentError(),
                machine_.lastError(),
                machine_.stateCode(),
                machine_.generation(),
                machine_.acceptsControl() && !restoring_default_ && conditions.ready &&
                    conditions.following_authorized && conditions.source_authorized &&
                    conditions.input_ready,
                brake_requested_,
                conditions,
                machine_.returningOnFault(),
                machine_.returningAfterGraspRejection(),
                machine_.currentErrorCode(),
                machine_.lastErrorCode()};
    }
    void init() {
        owner();
        require(!booted_, "Managed Init may only be called once; use EnterStandby to recover");
        booted_ = true;
        options_.heartbeat();
        machine_.boot(snapshot(), managedNow());
        if (options_.auto_home) {
            Logger::info(
                "Startup automatic Home requested; both hands must be confirmed open first");
            machine_.request(fsm::Operation::enter_standby, snapshot(), managedNow());
        }
        effects();
    }
    void update() {
        owner();
        require(booted_, "Call managed Init first");
        options_.heartbeat();
        machine_.supervise(snapshot(), managedNow()); // Fault/emergency precedes completion.
        if (worker_.valid() &&
            worker_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            if (restoring_default_) {
                try {
                    worker_.get();
                    if (restore_generation_ == machine_.generation() && machine_.acceptsControl()) {
                        control_ready_at_ = managedNow();
                        input_at_ = 0;
                    }
                } catch (const MotionCancelled& e) {
                    if (restore_generation_ == machine_.generation())
                        machine_.fault(e.what(), faultCode(e, FaultCode::start_control_failed));
                } catch (const std::exception& e) {
                    if (restore_generation_ == machine_.generation() ||
                        machine_.job() == fsm::Job::release)
                        machine_.fault(e.what(), faultCode(e, FaultCode::start_control_failed));
                } catch (...) {
                    if (restore_generation_ == machine_.generation() ||
                        machine_.job() == fsm::Job::release)
                        machine_.fault("Default impedance restoration failed",
                                       FaultCode::start_control_failed);
                }
                restoring_default_ = false;
            } else {
                try {
                    worker_.get();
                    completion_ = active_;
                } catch (const MotionCancelled& e) {
                    machine_.failed(active_->generation, e.what());
                } catch (const GraspNotConfirmed& e) {
                    machine_.graspRejected(active_->generation, snapshot(), managedNow(), e.what());
                } catch (const std::exception& e) {
                    // An old task may be superseded by a standby request, but a
                    // genuine failure while it drains must still stop the return.
                    if (active_->generation == machine_.generation() ||
                        machine_.job() == fsm::Job::release)
                        machine_.fault(e.what(), faultCode(e, machine_.taskFaultCode()));
                } catch (...) {
                    if (active_->generation == machine_.generation() ||
                        machine_.job() == fsm::Job::release)
                        machine_.fault("Unknown executor failure", machine_.taskFaultCode());
                }
                active_.reset();
            }
        }
        if (completion_) {
            if (completion_->generation != machine_.generation())
                completion_.reset();
            else {
                auto s = snapshot();
                if (s.settled || completion_->job == fsm::Job::grasp) {
                    const bool was_controlling = machine_.acceptsControl();
                    if (machine_.done(completion_->generation, s, managedNow())) {
                        completion_.reset();
                        if (!was_controlling && machine_.acceptsControl())
                            beginControl();
                    }
                }
            }
        }
        effects();
    }
    fsm::Reply request(fsm::Operation operation) {
        update();
        const auto reply = machine_.request(operation, snapshot(), managedNow());
        if (reply == fsm::Reply::completed && operation == fsm::Operation::start_control)
            beginControl();
        effects();
        if ((reply == fsm::Reply::accepted ||
             (reply == fsm::Reply::completed && (operation == fsm::Operation::reset_error ||
                                                 operation == fsm::Operation::start_control))) &&
            std::string(machine_.state()) == "ERROR")
            return fsm::Reply::capability_unavailable;
        return reply;
    }
    bool servo(double angle, double displacement, double speed, uint64_t sample) {
        update();
        const auto now = managedNow();
        const auto conditions = snapshot();
        if (!machine_.acceptsControl() || restoring_default_ || !conditions.ready ||
            !conditions.following_authorized || !conditions.source_authorized ||
            !conditions.input_ready ||
            sample < std::max(machine_.controlSince(), control_ready_at_) || sample > now ||
            now - sample >= 100000 || (input_at_ && sample <= input_at_))
            return false;
        try {
            executor_.servoWheel(angle, displacement, speed);
            input_at_ = sample; // Never refresh the lease with a replayed old target.
            ++timing_inputs_;
            if (!timing_input_at_)
                timing_input_at_ = now;
            if (now - timing_input_at_ >= 1000000) {
                const auto actual = executor_.GetStatus();
                Logger::info("Control timing input_hz={:.1f} input_age_ms={:.2f} "
                             "requested_angle_rad={:.5f} reference_angle_rad={:.5f} "
                             "requested_displacement_m={:.5f} reference_displacement_m={:.5f} "
                             "speed_ratio={:.3f}",
                             timing_inputs_ * 1e6 / (now - timing_input_at_),
                             (now - sample) / 1000.0, angle, actual.angle, displacement,
                             actual.displacement, speed);
                timing_inputs_ = 0;
                timing_input_at_ = now;
            }
            return true;
        } catch (const std::exception& e) {
            machine_.fault(e.what(), faultCode(e, machine_.taskFaultCode()));
            effects();
            return false;
        }
    }
    void emergency(const std::string& reason, FaultCode code) {
        owner();
        machine_.emergency(reason, code);
        effects();
    }

  private:
    void beginControl() {
        input_at_ = timing_input_at_ = timing_inputs_ = 0;
        control_ready_at_ = managedNow();
        if (!executor_.needsDefaultImpedance())
            return;
        // Only a previous FOLLOWING profile requires restoration. Direct grasp-to-control
        // keeps default stiffness and admits only targets sampled after completion.
        restoring_default_ = true;
        restore_generation_ = machine_.generation();
        cancelled_ = false;
        try {
            worker_ = std::async(std::launch::async,
                                 [this] { executor_.setImpedanceProfile(false, cancelled_); });
        } catch (const std::exception& e) {
            restoring_default_ = false;
            machine_.fault(e.what(), faultCode(e, FaultCode::start_control_failed));
        }
    }
    void report() {
        if (options_.report)
            options_.report(status());
    }
    void protection() {
        // Submit emergency power-off before allow_motion(false) can queue an ordinary stop.
        if (machine_.takeBrake()) {
            cancelled_ = true;
            executor_.stop();
            brake_requested_ = true;
            try {
                options_.request_brake();
            } catch (const std::exception& e) {
                machine_.fault(e.what(), faultCode(e, machine_.taskFaultCode()));
            }
        }
        if (machine_.takeStop()) {
            cancelled_ = true;
            executor_.stop();
            input_at_ = 0;
            if (machine_.job() != fsm::Job::following_impedance &&
                std::string(machine_.state()) != "FOLLOWING" &&
                std::string(machine_.state()) != "RELEASING")
                options_.allow_motion(false);
        }
    }
    void effects() {
        protection();
        report(); // Publish the transition before submitting a blocking executor task.
        // EXIT_CONTROL can cancel restoration and queue Following while it drains.
        const auto conditions = snapshot();
        if (worker_.valid() ||
            (!conditions.ready &&
             !(machine_.job() == fsm::Job::reenable && conditions.reenable_available)))
            return;
        if (auto task = machine_.takeTask()) {
            machine_.supervise(snapshot(), managedNow());
            if (task->generation != machine_.generation()) {
                protection();
                report();
                return;
            }
            if (worker_.valid()) {
                machine_.failed(task->generation, "Executor slot occupied");
                protection();
                report();
                return;
            }
            active_ = task;
            cancelled_ = false;
            const bool startup_home = task->job == fsm::Job::home && startup_home_pending_;
            if (startup_home)
                startup_home_pending_ = false;
            try {
                options_.allow_motion(true);
                worker_ = std::async(std::launch::async, [this, job = task->job, startup_home] {
                    const auto check = [&] {
                        if (cancelled_)
                            throw MotionCancelled();
                    };
                    check();
                    if (job == fsm::Job::initialize) {
                        if (executor_.GetState() == "UNINITIALIZED")
                            executor_.init();
                        check();
                        executor_.enable(); // Rokae prepare/start configures joint impedance and
                                            // holds current pose.
                        check();
                        if (options_.auto_home)
                            options_.confirm_startup_hands(cancelled_);
                        check();
                    } else if (job == fsm::Job::reenable) {
                        executor_.reenable();
                        check();
                    } else if (job == fsm::Job::home) {
                        if (executor_.GetState() == "INITIALIZED" ||
                            executor_.GetState() == "DISABLED") {
                            executor_.enable();
                            check();
                        }
                        executor_.setImpedanceProfile(false, cancelled_);
                        check();
                        if (startup_home)
                            options_.check_startup_hands();
                        check();
                        executor_.moveHome();
                    } else if (job == fsm::Job::grasp) {
                        executor_.prepareGrasp();
                        check();
                        executor_.approachHandles(true, &cancelled_);
                        check();
                        executor_.lockHandles(&cancelled_);
                    } else if (job == fsm::Job::following_impedance) {
                        executor_.setImpedanceProfile(true, cancelled_);
                    } else if (job == fsm::Job::recover) {
                        executor_.recoverError(cancelled_);
                    } else if (job == fsm::Job::release) {
                        executor_.returnStandby(cancelled_);
                    }
                });
            } catch (const std::exception& e) {
                active_.reset();
                machine_.failed(task->generation, e.what(), faultCode(e));
                protection();
                report();
            }
        }
    }
    Impl& executor_;
    ManagedOptions options_;
    const std::thread::id owner_;
    fsm::RobotStateMachine machine_;
    std::future<void> worker_;
    std::optional<fsm::Task> active_, completion_;
    std::atomic<bool> cancelled_{false};
    bool startup_home_pending_ = false;
    bool booted_ = false, brake_requested_ = false;
    bool restoring_default_ = false;
    uint64_t restore_generation_ = 0, control_ready_at_ = 0;
    uint64_t input_at_ = 0;
    uint64_t timing_input_at_ = 0, timing_inputs_ = 0;
};

Aviator::Aviator(std::unique_ptr<DataLink> datalink, std::unique_ptr<Kinematics> kinematics,
                 std::unique_ptr<CollisionChecker> collision_checker,
                 const std::string& config_file, std::optional<ManagedOptions> options)
    : impl_(std::make_unique<Impl>(std::move(datalink), std::move(kinematics),
                                   std::move(collision_checker), config_file)) {
    if (options)
        managed_ = std::make_unique<Managed>(*impl_, std::move(*options));
}
Aviator::~Aviator() = default;
void Aviator::requireDirect() const {
    require(!managed_, "Direct action is disabled on a managed Aviator");
}
Aviator::Managed& Aviator::managed() const {
    require(bool(managed_), "State-machine operation requires ManagedOptions");
    managed_->owner();
    return *managed_;
}
void Aviator::Init() { managed().init(); }
void Aviator::Update() { managed().update(); }
fsm::Reply Aviator::EnterStandby() { return managed().request(fsm::Operation::enter_standby); }
fsm::Reply Aviator::GraspWheel() { return managed().request(fsm::Operation::grasp_wheel); }
fsm::Reply Aviator::StartControl() { return managed().request(fsm::Operation::start_control); }
fsm::Reply Aviator::ExitControl() { return managed().request(fsm::Operation::exit_control); }
fsm::Reply Aviator::LeaveWheel() { return managed().request(fsm::Operation::leave_wheel); }
fsm::Reply Aviator::ResetError() { return managed().request(fsm::Operation::reset_error); }
bool Aviator::ServoWheel(double angle, double displacement, double speed, uint64_t sample) {
    return managed().servo(angle, displacement, speed, sample);
}
void Aviator::EmergencyStop(const std::string& reason, FaultCode code) {
    managed().emergency(reason, code);
}
SystemStatus Aviator::GetSystemStatus() const { return managed().status(); }
std::string Aviator::GetSystemState() const { return GetSystemStatus().state; }
void Aviator::init() {
    requireDirect();
    impl_->init();
}
void Aviator::enable() {
    requireDirect();
    impl_->enable();
}
void Aviator::disable() {
    requireDirect();
    impl_->disable();
}
void Aviator::approachHandles() {
    requireDirect();
    impl_->approachHandles();
}
void Aviator::lockHandles() {
    requireDirect();
    impl_->lockHandles();
}
void Aviator::moveWheel(double a, double d, double v) {
    requireDirect();
    impl_->moveWheel(a, d, v);
}
void Aviator::servoWheel(double a, double d, double v) {
    requireDirect();
    impl_->servoWheel(a, d, v);
}
void Aviator::unlockHandles() {
    requireDirect();
    impl_->unlockHandles();
}
void Aviator::releaseHandles() {
    requireDirect();
    impl_->releaseHandles();
}
void Aviator::resetFault() {
    requireDirect();
    impl_->resetFault();
}
void Aviator::acknowledgeFault() {
    requireDirect();
    impl_->acknowledgeFault();
}
void Aviator::stop() {
    requireDirect();
    impl_->stop();
}
Status Aviator::GetStatus() { return impl_->GetStatus(); }
std::string Aviator::GetState() const { return impl_->GetState(); }
} // namespace aviator
