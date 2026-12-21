#include "aviator/Aviator.hpp"
#include "aviator/GraspTools.hpp"
#include "aviator/backend.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <thread>
#ifdef AVIATOR_HAVE_MUJOCO
#include <mujoco/mujoco.h>
#include "DataLink_direct.hpp"
#endif

using namespace aviator;
namespace fs = std::filesystem;
void check(bool ok, const char *why) { if (!ok) throw std::runtime_error(why); }
pinocchio::SE3 frame(const YAML::Node &n) {
    auto p = n["position"].as<std::vector<double>>(), q = n["quaternion"].as<std::vector<double>>();
    return {Eigen::Quaterniond(q[0], q[1], q[2], q[3]), Eigen::Vector3d(p[0], p[1], p[2])};
}
void samePose(const pinocchio::SE3 &a, const pinocchio::SE3 &b) {
    check((a.translation() - b.translation()).norm() < 1e-10 && rotationError(a, b) < 1e-10,
          "Wrong per-arm tool pose");
}
struct RecordingIk : Kinematics {
    std::atomic<bool> fail_fk{false};
    std::vector<pinocchio::SE3> targets[2];
    bool solveIk(Side side, const std::array<double, 7> &seed, const pinocchio::SE3 &pose,
                 std::array<double, 7> &out) override {
        targets[int(side)].push_back(pose); out = seed; return true;
    }
    bool solveFk(Side side, const std::array<double, 7> &, pinocchio::SE3 &out) override {
        if (fail_fk) return false;
        out = targets[int(side)].empty() ? pinocchio::SE3::Identity() : targets[int(side)].back(); return true;
    }
    double jointLower(Side, int) const override { return -10; }
    double jointUpper(Side, int) const override { return 10; }
};
struct Device : DataLink {
    std::array<double, 14> q{};
    double feedback_velocity = 0;
    bool enabled[2]{};
    unsigned locked = 0;
    double now = 0, displacement = 0;
    std::vector<std::vector<JointFrame>> trajectories;
    std::vector<GraspCommand> commands;
    std::atomic<bool> fail_trajectory{false};
    void initializeHome(const YAML::Node& config) {
        const auto posture = YAML::LoadFile(config["posture"].as<std::string>());
        for (int side = 0; side < 2; ++side) {
            const auto home = posture[side ? "right_home_deg" : "left_home_deg"].as<std::vector<double>>();
            for (int j = 0; j < 7; ++j) q[side * 7 + j] = home[j] * M_PI / 180;
        }
    }
    double getJointPosition(Side s, int j) const override { return q[int(s)*7+j]; }
    double getJointVelocity(Side, int) const override { return feedback_velocity; }
    void setJointPositions(const std::array<double, 14> &v) override { q = v; }
    std::array<double, 14> jointTargets() const override { return q; }
    double jointVelLimit(Side, int) const override { return 10; }
    bool isEnabled(Side s) const override { return enabled[int(s)]; }
    void enable(Side s) override { enabled[int(s)] = true; }
    void disable(Side s) override { enabled[int(s)] = false; }
    void setImpedanceProfile(bool) override {}
    GraspState graspState() const override { GraspState g; g.heartbeat = now; g.displacement = displacement; g.locked = locked; return g; }
    uint64_t sendGraspCommand(GraspCommand c) override {
        commands.push_back(c);
        if (c == GraspCommand::Lock) locked = 3;
        if (c == GraspCommand::Unlock || c == GraspCommand::ResetFault) locked = 0;
        return 0;
    }
    void waitTick() override { now += .001; }
    double time() const override { return now; }
    void runTrajectory(const std::vector<JointFrame> &v, const std::atomic<bool> &) override {
        if (fail_trajectory) throw std::runtime_error("Injected retreat failure");
        trajectories.push_back(v);
        q = v.back().q; now += v.size() * .001;
    }
};
struct CameraDevice : Device {
    int reads = 0;
    bool fail_camera = false;
    double angle = 0;
    std::array<double, 2> observation{{.15, -.125}};
    std::function<void()> on_read;
    std::array<double, 2> readCameraWheel(const std::string& id, uint64_t age, uint64_t wait,
                                         const std::function<void()>& supervise) override {
        ++reads;
        check(id == "cockpit" && age == 200000 && wait == 2000000, "Lost camera request settings");
        supervise();
        if (on_read) on_read();
        if (fail_camera) throw std::runtime_error("Injected camera timeout");
        return observation;
    }
    GraspState graspState() const override {
        auto state = Device::graspState(); state.angle = angle; return state;
    }
    void runTrajectory(const std::vector<JointFrame>& frames, const std::atomic<bool>& cancel) override {
        Device::runTrajectory(frames, cancel);
        angle = frames.back().angle;
        displacement = frames.back().displacement;
    }
};
struct RecordingCollision : CollisionChecker {
    std::vector<std::array<double, 2>> poses;
    void check(const std::array<double, 14>&, double angle, double displacement) override {
        poses.push_back({angle, displacement});
    }
};
void cameraGrasp(const fs::path& dir, const YAML::Node& original, const YAML::Node& geometry) {
    for (const std::string mode : {"omitted", "wheel_initial", "camera", "failure"}) {
        auto config = YAML::Clone(original);
        config.remove("grasp_wheel");
        if (mode != "omitted") config["grasp_wheel"]["source"] = mode == "failure" ? "camera" : mode;
        config["collision_check_enabled"] = true;
        std::ofstream(dir / "camera-robot.yaml") << config;
        auto device = std::make_unique<CameraDevice>();
        auto* observed = device.get();
        observed->initializeHome(config);
        observed->displacement = -.085;
        observed->fail_camera = mode == "failure";
        auto ik = std::make_unique<RecordingIk>();
        auto* solver = ik.get();
        auto collision = std::make_unique<RecordingCollision>();
        auto* checked = collision.get();
        size_t camera_checks_begin = 0;
        observed->on_read = [&] { camera_checks_begin = checked->poses.size(); };
        Aviator core(std::move(device), std::move(ik), std::move(collision), (dir / "camera-robot.yaml").string());
        core.init(); core.enable();
        check(observed->reads == 0, "Camera sampled at initialization/enable");
        if (mode == "failure") {
            bool failed = false;
            try { core.approachHandles(); }
            catch (const std::exception& e) {
                failed = std::string(e.what()).find("Injected camera timeout") != std::string::npos;
            }
            check(failed && core.GetState() == "FAULT", "Camera failure silently fell back to wheel_initial");
            check(observed->trajectories.size() == 1 && solver->targets[0].empty(),
                  "Camera failure executed a grasp approach");
            continue;
        }
        for (int attempt = 0; attempt < 2; ++attempt) {
            const auto expected = mode == "camera" ? observed->observation :
                std::array<double, 2>{{observed->angle, observed->displacement}};
            core.approachHandles();
            check(observed->reads == (mode == "camera" ? attempt + 1 : 0), "Grasp source or re-acquisition incorrect");
            const auto wheel = frame(geometry["wheel_origin"]) * pinocchio::SE3(
                Eigen::AngleAxisd(expected[0], Eigen::Vector3d::UnitZ()).toRotationMatrix(),
                Eigen::Vector3d(0, 0, expected[1]));
            for (int side = 0; side < 2; ++side)
                samePose(solver->targets[side].back(), wheel * frame(geometry[side ? "right" : "left"]) *
                         frame(toolFrameConfig(geometry, side)).inverse());
            for (const auto& f : observed->trajectories.back())
                check(f.angle == expected[0] && f.displacement == expected[1], "Approach frame kept old wheel reference");
            if (mode == "camera") {
                check(checked->poses.size() > camera_checks_begin, "Missing approach collision checks");
                for (size_t i = camera_checks_begin; i < checked->poses.size(); ++i)
                    check(checked->poses[i] == expected, "Collision check used old wheel pose");
            }
            // A command to stay at the grasp pose must start at that same pose.
            // This catches updating the device reference but leaving Core's starting reference stale.
            core.lockHandles();
            core.moveWheel(expected[0], expected[1]);
            for (const auto& f : observed->trajectories.back())
                check(std::abs(f.angle - expected[0]) < 1e-12 && std::abs(f.displacement - expected[1]) < 1e-12,
                      "Post-grasp motion started at old wheel reference");
            check(core.GetStatus().angle == expected[0] && core.GetStatus().displacement == expected[1],
                  "Published grasp reference not synchronized");
            core.unlockHandles();
            observed->observation = {-.2, -.065};
            if (mode != "camera") { observed->angle = -.1; observed->displacement = -.1; }
        }
    }
}
void graspIkRetries(const fs::path& dir, const YAML::Node& original) {
    struct RetryIk : RecordingIk {
        int failing_side = 0, failures = 0;
        std::function<void()> before_solve;
        bool solveIk(Side side, const std::array<double, 7>& seed, const pinocchio::SE3& pose,
                     std::array<double, 7>& out) override {
            before_solve();
            RecordingIk::solveIk(side, seed, pose, out);
            if (int(side) == failing_side && failures > 0) { --failures; return false; }
            return true;
        }
    };
    auto config = YAML::Clone(original);
    config["grasp_wheel"]["source"] = "camera";
    const auto path = dir / "retry-robot.yaml";
    std::ofstream(path) << config;
    for (int side : {0, 1}) {
        for (const std::string mode : {"0", "1", "2", "3", "other_fault", "device_fault"}) {
            const bool other_fault = mode == "other_fault", device_fault = mode == "device_fault";
            const int failures = other_fault || device_fault ? 1 : std::stoi(mode);
            auto device = std::make_unique<CameraDevice>();
            auto* observed = device.get();
            observed->initializeHome(config);
            auto ik = std::make_unique<RetryIk>();
            auto* solver = ik.get();
            solver->failing_side = side;
            solver->failures = failures;
            ManagedOptions options;
            options.snapshot = [] {
                fsm::Snapshot s;
                s.ready = s.settled = s.clear_of_wheel = s.following_authorized = true;
                s.release_authorized = s.source_authorized = s.input_ready = true;
                s.fault_cleared = s.emergency_known = true;
                return s;
            };
            options.allow_motion = [](bool) {};
            options.heartbeat = [] {};
            options.request_brake = [] {};
            Aviator core(std::move(device), std::move(ik), nullptr, path.string(), options);
            const auto wait = [&](const char* expected) {
                const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
                do {
                    core.Update();
                    const auto status = core.GetSystemStatus();
                    if (status.state == expected && status.conditions.executor_idle) return;
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                } while (std::chrono::steady_clock::now() < until);
                throw std::runtime_error("IK retry did not reach " + std::string(expected) + " in " + mode);
            };
            core.Init(); wait("READY");
            check(core.EnterStandby() == fsm::Reply::accepted, "IK retry Home rejected");
            wait("STANDBY");
            const auto before = observed->trajectories.size();
            int calls = 0;
            solver->before_solve = [&] {
                ++calls;
                check(core.GetState() == "APPROACHING", "IK retry left APPROACHING early");
                check(observed->trajectories.size() == before, "IK retry executed partial arm motion");
                if (other_fault)
                    throw CodedFault(FaultCode::trajectory_planning_failed, "Injected non-IK failure");
                if (device_fault) observed->enabled[0] = false;
            };
            check(core.GraspWheel() == fsm::Reply::accepted, "IK retry grasp rejected");
            const bool failed = failures == 3 || other_fault || device_fault;
            wait(failed ? "ERROR" : "FOLLOWING");
            check(observed->reads == 1, "IK retry reacquired the camera pose");
            check(observed->trajectories.size() == before + (failed ? 0 : 1),
                  "IK retry executed an unexpected number of trajectories");
            if (other_fault) {
                check(calls == 1 && core.GetSystemStatus().current_error.find("Injected non-IK failure") != std::string::npos,
                      "Non-IK fault was retried or lost");
            } else if (device_fault) {
                check(solver->targets[side].size() == 1 &&
                          core.GetSystemStatus().current_error.find("A drive is no longer enabled") != std::string::npos,
                      "IK retry ignored device failure");
            } else {
                const auto attempts = size_t(std::min(failures + 1, 3));
                check(solver->targets[side].size() == attempts, "Wrong IK retry count");
                for (int arm : {0, 1})
                    for (const auto& target : solver->targets[arm])
                        samePose(target, solver->targets[arm].front());
                if (failed) {
                    const auto status = core.GetSystemStatus();
                    check(status.current_error_code == FaultCode::inverse_kinematics_failed,
                          "Exhausted IK retries lost fault code 8210");
                    check(status.current_error.find(side ? "Right arm IK failed" : "Left arm IK failed") != std::string::npos,
                          "Exhausted IK retries lost the original failure");
                }
            }
        }
    }
}
void releaseFromCurrentPose(const fs::path& dir, const YAML::Node& original, const YAML::Node& geometry) {
    struct ReleaseDevice : Device {
        bool releasing = false;
        void runTrajectory(const std::vector<JointFrame>& frames, const std::atomic<bool>& cancel) override {
            if (releasing) {
                check(locked == 0, "Retreat started before opening hands");
                check(frames.front().q == q, "Retreat did not start at the held joints");
            }
            Device::runTrajectory(frames, cancel);
        }
    };
    for (double distance : {0., .02}) {
        auto grasp = YAML::Clone(geometry);
        grasp["approach_distance"] = distance;
        std::ofstream(dir / "release-grasp.yaml") << grasp;
        auto config = YAML::Clone(original);
        config["grasp"] = (dir / "release-grasp.yaml").string();
        std::ofstream(dir / "release-robot.yaml") << config;
        auto device = std::make_unique<ReleaseDevice>();
        auto* observed = device.get();
        device->initializeHome(config);
        auto ik = std::make_unique<RecordingIk>();
        auto* solver = ik.get();
        Aviator core(std::move(device), std::move(ik), nullptr, (dir / "release-robot.yaml").string());
        core.init(); core.enable(); core.approachHandles(); core.lockHandles();
        // Model a changed held FK pose while leaving the wheel reference at grasp time.
        std::array<pinocchio::SE3, 2> current;
        std::array<size_t, 2> before_ik;
        for (int side = 0; side < 2; ++side) {
            current[side] = solver->targets[side].back();
            current[side].translation() += Eigen::Vector3d(.04, side ? -.03 : .03, -.02);
            current[side].rotation() *= Eigen::AngleAxisd(side ? -.2 : .3, Eigen::Vector3d::UnitY()).toRotationMatrix();
            solver->targets[side].back() = current[side];
            before_ik[side] = solver->targets[side].size();
        }
        const auto before_trajectories = observed->trajectories.size();
        observed->releasing = true;
        core.releaseHandles();
        check(core.GetState() == "ENABLED" && observed->locked == 0, "Release did not open hands");
        check(observed->trajectories.size() == before_trajectories + (distance != 0),
              "Zero retreat moved arms or positive retreat was skipped");
        for (int side = 0; side < 2; ++side) {
            if (distance == 0) {
                check(solver->targets[side].size() == before_ik[side], "Zero retreat still planned IK");
            } else {
                const auto& end = solver->targets[side].back();
                check(rotationError(end, current[side]) < 1e-10, "Retreat changed the held orientation");
                const Eigen::Vector3d local_delta = current[side].rotation().transpose() *
                    (end.translation() - current[side].translation());
                check((local_delta - Eigen::Vector3d(0, 0, -distance)).norm() < 1e-10,
                      "Retreat returned to the old grasp reference");
            }
        }
    }
}
// Let the executor enter FAULT before the owner consumes the failed future. This
// reproduces the release exception being masked by a secondary readiness failure.
void managedReleaseFailure(const fs::path& config, bool camera = false, bool during_retreat = false) {
    std::unique_ptr<Device> device;
    if (camera) device = std::make_unique<CameraDevice>();
    else device = std::make_unique<Device>();
    auto* raw_device = device.get();
    auto* observed = camera ? static_cast<CameraDevice*>(device.get()) : nullptr;
    device->initializeHome(YAML::LoadFile(config.string()));
    auto ik = std::make_unique<RecordingIk>();
    auto* solver = ik.get();
    bool allowed = false;
    ManagedOptions options;
    Aviator* instance = nullptr;
    options.snapshot = [&] {
        fsm::Snapshot s;
        s.ready = s.settled = s.clear_of_wheel = s.following_authorized = true;
        s.release_authorized = s.source_authorized = s.input_ready = s.fault_cleared = s.emergency_known = true;
        if (instance) {
            const auto phase = instance->GetState();
            s.clear_of_wheel = phase == "ENABLED" || phase == "INITIALIZED" || phase == "UNINITIALIZED";
        }
        return s;
    };
    options.allow_motion = [&](bool value) { allowed = value; };
    options.heartbeat = [] {};
    options.request_brake = [] {};
    Aviator core(std::move(device), std::move(ik), nullptr, config.string(), options);
    instance = &core;
    const auto wait = [&](const char* state) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while ((core.GetSystemState() != state || !core.GetSystemStatus().conditions.settled) && std::chrono::steady_clock::now() < deadline) {
            core.Update();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        check(core.GetSystemState() == state, "Managed release setup failed");
    };
    core.Init(); wait("READY");
    if (observed) check(observed->reads == 0, "Managed Init sampled camera");
    check(core.EnterStandby() == fsm::Reply::accepted, "Home was not accepted");
    wait("STANDBY");
    if (observed) check(observed->reads == 0, "Managed standby sampled camera before grasp request");
    check(core.GraspWheel() == fsm::Reply::accepted, "Grasp was not accepted");
    wait("FOLLOWING");
    if (observed) check(observed->reads == 1, "Managed grasp did not acquire camera pose");
    solver->fail_fk = !during_retreat;
    raw_device->fail_trajectory = during_retreat;
    check(core.LeaveWheel() == fsm::Reply::accepted, "Release was not accepted");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (core.GetState() != "FAULT" && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    check(core.GetState() == "FAULT", "Release FK failure was not injected");
    core.Update();
    check(core.GetSystemState() == "ERROR", "Release exception was masked by readiness loss");
    check(core.GetSystemStatus().current_error.find(during_retreat ? "Injected retreat failure" : "Release FK failed") != std::string::npos,
          "Release failure lost the original diagnostic");
    check(!allowed, "Release failure left commands authorized");
    solver->fail_fk = false;
    raw_device->fail_trajectory = false;
    if (during_retreat) {
        check(core.ResetError() == fsm::Reply::invalid_state, "Uncertain contact pose reset to READY");
        check(core.GetSystemState() == "ERROR", "Interrupted retreat escaped ERROR");
    } else {
        check(raw_device->enabled[0] && raw_device->enabled[1], "ERROR disabled arms");
        const auto before = raw_device->trajectories.size();
        check(core.ResetError() == fsm::Reply::accepted, "Known pose fault reset rejected");
        check(core.GetSystemState() == "RELEASING", "Reset skipped recovery");
        wait("STANDBY");
        check(raw_device->locked == 0 && raw_device->trajectories.size() > before, "Reset did not release/home");
        check(core.GetSystemStatus().current_error.empty(), "Recovery left current error");
    }
}
// Exercise the actual recovery worker, including physical-action ordering.
void managedErrorRecovery(const fs::path& config) {
    struct RecoveryDevice : Device {
        bool recovering = false, fail_open = false, fail_close = false, hands_closed = false;
        uint64_t sendGraspCommand(GraspCommand command) override {
            if (command == GraspCommand::Lock) {
                hands_closed = true;
                if (fail_close) throw std::runtime_error("Grasp verification failed: right insufficient palm contact");
            }
            if (fail_open && command == GraspCommand::Unlock)
                throw std::runtime_error("Injected hand opening failure");
            if (command == GraspCommand::Unlock) hands_closed = false;
            return Device::sendGraspCommand(command);
        }
        void runTrajectory(const std::vector<JointFrame>& frames, const std::atomic<bool>& cancel) override {
            if (recovering) check(locked == 0 && !hands_closed, "Recovery moved before opening hands");
            Device::runTrajectory(frames, cancel);
        }
    };
    for (const std::string mode : {"open", "grasped", "hand_failure", "home_failure", "device_fault",
                                   "unverified", "unverified_hand_failure", "approach_failure"}) {
        auto device = std::make_unique<RecoveryDevice>();
        auto* observed = device.get();
        device->initializeHome(YAML::LoadFile(config.string()));
        const auto home = observed->q;
        std::string fault;
        Aviator* instance = nullptr;
        ManagedOptions options;
        options.snapshot = [&] {
            fsm::Snapshot s;
            s.ready = s.settled = s.following_authorized = s.release_authorized = true;
            s.source_authorized = s.input_ready = s.emergency_known = true;
            s.fault = fault; s.fault_cleared = fault.empty();
            s.clear_of_wheel = instance && instance->GetState() == "ENABLED";
            return s;
        };
        options.allow_motion = [](bool) {};
        options.heartbeat = [] {};
        options.request_brake = [] {};
        Aviator core(std::move(device), std::make_unique<RecordingIk>(), nullptr, config.string(), options);
        instance = &core;
        const auto wait = [&](const char* expected) {
            const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            do {
                core.Update();
                const auto status = core.GetSystemStatus();
                if (status.state == expected && status.conditions.executor_idle) return;
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            } while (std::chrono::steady_clock::now() < until);
            throw std::runtime_error("Recovery worker did not reach " + std::string(expected) + " in " + mode);
        };
        core.Init(); wait("READY");
        core.EnterStandby(); wait("STANDBY");
        if (mode == "grasped" || mode == "hand_failure") {
            core.GraspWheel(); wait("FOLLOWING");
        }
        const bool unverified = mode == "unverified" || mode == "unverified_hand_failure";
        if (unverified || mode == "approach_failure") {
            observed->fail_close = unverified;
            observed->fail_trajectory = mode == "approach_failure";
            check(core.GraspWheel() == fsm::Reply::accepted, "Failure test grasp rejected");
            wait("ERROR");
            if (unverified) {
                check(core.GetState() == "APPROACHED" && observed->locked == 0,
                      "Verification failure did not preserve completed, unlocked approach");
                check(core.GetSystemStatus().current_error.find("insufficient palm contact") != std::string::npos,
                      "Verification failure diagnostic lost");
            }
        } else {
            fault = "Injected fault"; core.Update(); wait("ERROR");
        }
        check(observed->enabled[0] && observed->enabled[1], "Error disabled arms");
        const auto before = observed->trajectories.size();
        if (mode == "device_fault") {
            check(core.ResetError() != fsm::Reply::accepted, "Faulty device started recovery");
            check(observed->trajectories.size() == before, "Faulty device moved");
            continue;
        }
        if (mode == "approach_failure") {
            observed->fail_trajectory = false;
            check(core.ResetError() == fsm::Reply::invalid_state, "Interrupted approach allowed recovery");
            check(observed->trajectories.size() == before, "Unknown approach pose moved during reset");
            continue;
        }
        if (unverified) {
            fault = "Device feedback unavailable";
            check(core.ResetError() != fsm::Reply::accepted, "Completed approach bypassed device fault");
            check(observed->trajectories.size() == before, "Unhealthy device moved during reset");
        }
        fault.clear();
        observed->recovering = true;
        observed->fail_open = mode == "hand_failure" || mode == "unverified_hand_failure";
        observed->fail_trajectory = mode == "home_failure";
        check(core.ResetError() == fsm::Reply::accepted, "Recovery task rejected");
        if (observed->fail_open || mode == "home_failure") {
            wait("ERROR");
            check(observed->trajectories.size() == before, "Failed recovery continued moving");
            check(!core.GetSystemStatus().current_error.empty(), "Recovery lost failure");
        } else {
            wait("STANDBY");
            check(observed->locked == 0, "Recovery did not open hands");
            for (size_t j = 0; j < home.size(); ++j)
                check(std::abs(observed->q[j] - home[j]) < 1e-9, "Recovery did not reach home");
            check(observed->trajectories.size() > before, "Recovery skipped home");
            if (unverified)
                check(observed->trajectories.size() == before + 2, "Unverified grasp skipped retreat before home");
            check(core.GetSystemStatus().current_error.empty(), "Successful recovery retained error");
        }
    }
}
// A cancelled approach may stop partway, at the endpoint waiting for hand ACK,
// or fail for a real reason while the old worker drains. Exercise the actual worker.
void managedStandbyInterrupt(const fs::path& config) {
    struct InterruptedDevice : Device {
        std::atomic<bool> waiting{false};
        bool endpoint = false, fail = false;
        void runTrajectory(const std::vector<JointFrame>& frames, const std::atomic<bool>& cancel) override {
            if (frames.front().hand_closure[0] >= 0) {
                q = frames[endpoint ? frames.size() - 1 : frames.size() / 2].q;
                waiting = true;
                const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(2);
                while (!cancel && std::chrono::steady_clock::now() < until)
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                if (fail) throw std::runtime_error("Real failure during cancelled approach");
                if (!cancel) throw std::runtime_error("Test failed to cancel approach");
                throw MotionCancelled();
            }
            Device::runTrajectory(frames, cancel);
        }
    };
    for (const std::string mode : {"partial", "endpoint", "failure"}) for (bool leave : {false, true}) {
        auto device = std::make_unique<InterruptedDevice>();
        auto* observed = device.get();
        device->initializeHome(YAML::LoadFile(config.string()));
        const auto home = device->q;
        device->endpoint = mode == "endpoint";
        device->fail = mode == "failure";
        ManagedOptions options;
        options.snapshot = [] {
            fsm::Snapshot s;
            s.ready = s.settled = s.clear_of_wheel = s.following_authorized = true;
            s.release_authorized = s.source_authorized = s.input_ready = s.fault_cleared = s.emergency_known = true;
            return s;
        };
        options.allow_motion = [](bool) {};
        options.heartbeat = [] {};
        options.request_brake = [] {};
        Aviator core(std::move(device), std::make_unique<RecordingIk>(), nullptr, config.string(), options);
        const auto wait = [&](auto predicate) {
            const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            while (!predicate() && std::chrono::steady_clock::now() < until) {
                core.Update();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            check(predicate(), "Interrupted approach did not finish");
        };
        const auto settled = [&](const char* state) {
            return core.GetSystemState() == state && core.GetSystemStatus().conditions.executor_idle;
        };
        core.Init(); wait([&] { return settled("READY"); });
        core.EnterStandby(); wait([&] { return settled("STANDBY"); });
        const auto before = observed->trajectories.size();
        core.GraspWheel(); wait([&] { return observed->waiting.load(); });
        check((leave ? core.LeaveWheel() : core.EnterStandby()) == fsm::Reply::accepted,
              "Moving approach rejected standby");
        wait([&] { return settled(mode == "failure" ? "ERROR" : "STANDBY"); });
        if (mode == "failure") {
            check(core.GetSystemStatus().current_error.find("Real failure") != std::string::npos,
                  "Superseded worker hid real failure");
            check(observed->trajectories.size() == before, "Failure started return motion");
        } else {
            check(observed->trajectories.size() == before + (mode == "endpoint" ? 2 : 1),
                  "Wrong retreat path for interrupted approach progress");
            check(observed->locked == 0, "Interrupted approach left hands locked");
            for (size_t j = 0; j < home.size(); ++j)
                check(std::abs(observed->q[j] - home[j]) < 1e-9, "Interrupted approach did not reach home");
            check(core.GetSystemStatus().current_error.empty(), "Ordinary cancel became ERROR");
        }
    }
}

// Hold a profile RPC open to exercise CONTROL entry independently of SDK/hardware.
struct ReenableDevice : Device {
    std::atomic<bool> powered[2]{};
    std::atomic<int> enable_calls{0}, disable_calls{0};
    std::atomic<bool> allowed{true}, recovery{false}, fail_right{false};
    bool unconfirmed_right = false;
    bool isEnabled(Side s) const override { return powered[int(s)]; }
    void enable(Side s) override {
        ++enable_calls;
        if (recovery) std::this_thread::sleep_for(std::chrono::milliseconds(120));
        if (!allowed || (fail_right && s == Side::Right))
            throw std::runtime_error("Injected re-enable failure/revocation");
        if (unconfirmed_right && s == Side::Right) return;
        powered[int(s)] = true;
    }
    void disable(Side s) override { ++disable_calls; powered[int(s)] = false; }
};
void managedReenable(const fs::path& config, bool standby, const std::string& outcome) {
    auto device = std::make_unique<ReenableDevice>();
    auto* observed = device.get();
    device->initializeHome(YAML::LoadFile(config.string()));
    ManagedOptions options;
    options.snapshot = [&] {
        fsm::Snapshot s;
        const bool enabled = observed->isEnabled(Side::Left) && observed->isEnabled(Side::Right);
        s.ready = !observed->recovery || enabled;
        s.settled = s.ready;
        s.clear_of_wheel = s.following_authorized = s.release_authorized = true;
        s.source_authorized = s.fault_cleared = s.emergency_known = s.input_ready = true;
        s.drives_disabled = !enabled;
        s.reenable_available = observed->recovery;
        return s;
    };
    options.allow_motion = [&](bool allowed) { observed->allowed = allowed; };
    options.heartbeat = [] {};
    options.request_brake = [&] { observed->allowed = false;
        observed->disable(Side::Left); observed->disable(Side::Right); };
    Aviator core(std::move(device), std::make_unique<RecordingIk>(), nullptr, config.string(), options);
    const auto wait = [&](auto predicate) {
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        do {
            core.Update();
            check(std::chrono::steady_clock::now() < until, "automatic re-enable timed out");
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } while (!predicate());
    };
    core.Init(); wait([&] { return core.GetSystemState() == "READY" && core.GetSystemStatus().conditions.settled; });
    if (standby) {
        core.EnterStandby();
        wait([&] { return core.GetSystemState() == "STANDBY" && core.GetSystemStatus().conditions.settled; });
    }
    const auto moves = observed->trajectories.size();
    // Simulate a shifted pose while disabled. No home/grasp trajectory may be replayed.
    observed->q[0] += .01;
    const auto shifted = observed->q;
    observed->powered[0] = false;
    if (outcome == "both" || outcome == "unconfirmed") observed->powered[1] = false;
    observed->fail_right = outcome == "failure";
    observed->unconfirmed_right = outcome == "unconfirmed";
    observed->recovery = true;
    core.Update();
    check(core.StartControl() == fsm::Reply::busy, "control admitted during automatic enable");
    if (outcome == "emergency") core.EmergencyStop("re-enable interrupted");
    wait([&] { return core.GetSystemStatus().conditions.executor_idle; });
    const bool failed = outcome == "failure" || outcome == "unconfirmed";
    const auto expected = failed ? "ERROR" : outcome == "emergency" ? "EMERGENCY_STOP" :
                          standby ? "STANDBY" : "READY";
    check(core.GetSystemState() == expected, "re-enable changed the idle state or lost failure");
    check(observed->trajectories.size() == moves && observed->q == shifted,
          "re-enable executed a trajectory");
    if (failed || outcome == "emergency") {
        check(!observed->isEnabled(Side::Left) && !observed->isEnabled(Side::Right), "enable failure left an arm on");
        const auto attempts = observed->enable_calls.load();
        for (int i = 0; i < 5; ++i) core.Update();
        check(observed->enable_calls == attempts, "failed automatic enable retried");
    } else {
        check(observed->enable_calls == 4 && observed->isEnabled(Side::Left) && observed->isEnabled(Side::Right),
              "single/dual arm loss did not restore both drives");
        check(core.EnterStandby() != fsm::Reply::capability_unavailable, "restored executor cannot home");
        wait([&] { return core.GetSystemState() == "STANDBY" && core.GetSystemStatus().conditions.settled; });
    }
}
struct ProfileDevice : Device {
    std::atomic<int> following_calls{0}, following_completed{0}, default_calls{0};
    bool fail_default = false;
    bool reject_grasp = false;
    uint64_t sendGraspCommand(GraspCommand command) override {
        if (command == GraspCommand::Lock && reject_grasp)
            throw GraspNotConfirmed("Injected missing grasp contact");
        return Device::sendGraspCommand(command);
    }
    void setImpedanceProfile(bool following) override {
        if (following) {
            ++following_calls;
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
            ++following_completed;
            return;
        }
        ++default_calls;
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        if (fail_default) throw std::runtime_error("Injected default impedance failure");
    }
};
void managedDirectControl(const fs::path& config, bool switching, const std::string& outcome) {
    auto device = std::make_unique<ProfileDevice>();
    auto* observed = device.get();
    device->initializeHome(YAML::LoadFile(config.string()));
    device->reject_grasp = outcome == "rejected";
    ManagedOptions options;
    options.snapshot = [] { auto s = fsm::Snapshot{};
        s.ready = s.settled = s.clear_of_wheel = s.following_authorized = true;
        s.release_authorized = s.source_authorized = s.fault_cleared = s.emergency_known = s.input_ready = true;
        return s;
    };
    options.allow_motion = [](bool) {};
    options.heartbeat = [] {};
    options.request_brake = [] {};
    bool following_seen = false;
    options.report = [&](const SystemStatus& s) { following_seen |= s.state == "FOLLOWING"; };
    Aviator core(std::move(device), std::make_unique<RecordingIk>(), nullptr, config.string(), options);
    const auto wait = [&](const std::string& state) {
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (core.GetSystemState() != state || !core.GetSystemStatus().conditions.settled) {
            check(std::chrono::steady_clock::now() < until, "direct control timed out");
            core.Update(); std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    core.Init(); wait("READY"); core.EnterStandby(); wait("STANDBY");
    const auto old_sample = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    check(core.StartControl() == fsm::Reply::accepted, "direct start not accepted");
    check(core.GetSystemState() == "GRASPING" && !core.GetSystemStatus().accepts_control,
          "direct start skipped physical grasp");
    if (outcome == "cancel") core.EnterStandby();
    wait(outcome == "success" ? "CONTROL" : "STANDBY");
    check(!following_seen && observed->following_calls == 0 && observed->default_calls == 0,
          "direct grasp/control path switched stiffness");
    if (outcome != "success") {
        check(!core.GetSystemStatus().accepts_control, "cancelled/rejected grasp admitted control");
        return;
    }
    check(observed->locked == 3 && !observed->trajectories.empty(), "control started without grasp");
    check(core.GetSystemStatus().accepts_control, "direct control remained gated");
    check(!core.ServoWheel(0, 0, .5, old_sample), "replayed pre-grasp target");
    // Returning directly to standby must also retain the default stiffness.
    core.EnterStandby(); wait("STANDBY");
    check(observed->following_calls == 0 && observed->default_calls == 0, "direct return switched stiffness");
    core.GraspWheel(); wait("FOLLOWING");
    check(observed->following_calls == (switching ? 1 : 0), "wrong following switch policy");
    core.StartControl(); wait("CONTROL");
    check(observed->default_calls == (switching ? 1 : 0), "wrong default restoration policy");
    core.ExitControl(); wait("FOLLOWING");
    check(observed->following_calls == (switching ? 2 : 0), "wrong exit switch policy");
    core.EnterStandby(); wait("STANDBY");
    check(observed->default_calls == (switching ? 2 : 0), "wrong release switch policy");
}
void managedControlEntry(const fs::path& config, const std::string& outcome) {
    auto device = std::make_unique<ProfileDevice>();
    auto* observed = device.get();
    device->initializeHome(YAML::LoadFile(config.string()));
    device->fail_default = outcome == "failure";
    bool allowed = false, input_ready = true;
    int heartbeats = 0;
    ManagedOptions options;
    options.snapshot = [&] {
        fsm::Snapshot s;
        s.ready = s.settled = s.clear_of_wheel = s.following_authorized = true;
        s.release_authorized = s.source_authorized = s.fault_cleared = s.emergency_known = true;
        s.input_ready = input_ready;
        return s;
    };
    options.allow_motion = [&](bool value) { allowed = value; };
    options.heartbeat = [&] { ++heartbeats; };
    options.request_brake = [] {};
    options.report = [&](const SystemStatus& status) {
        if (status.state == "FOLLOWING") {
            check(observed->following_completed > 0 &&
                  observed->following_completed == observed->following_calls,
                  "FOLLOWING published before stiffness completed");
            check(status.conditions.settled, "FOLLOWING published before executor settled");
        }
    };
    Aviator core(std::move(device), std::make_unique<RecordingIk>(), nullptr, config.string(), options);
    const auto wait = [&](auto predicate) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (!predicate() && std::chrono::steady_clock::now() < deadline) {
            core.Update();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        check(predicate(), "Managed control entry timed out");
    };
    const auto settled = [&](const char* state) {
        return core.GetSystemState() == state && core.GetSystemStatus().conditions.settled;
    };
    core.Init(); wait([&] { return settled("READY"); });
    core.EnterStandby(); wait([&] { return settled("STANDBY"); });
    const auto home_target = observed->q;
    core.GraspWheel(); wait([&] { return observed->following_calls == 1; });
    check(core.GetSystemState() == "GRASPING", "Grasp advertised FOLLOWING during profile switch");
    check(!core.GetSystemStatus().conditions.settled, "Profile switch reported settled");
    check(core.StartControl() == fsm::Reply::busy, "Profile switch accepted START_CONTROL");
    wait([&] { return core.GetSystemState() == "FOLLOWING"; });
    check(settled("FOLLOWING"), "First FOLLOWING feedback was not settled");
    check(observed->following_calls == 1, "Following profile missing");
    const auto before_target = observed->q;
    const auto sample = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    const auto began = std::chrono::steady_clock::now();
    check(core.StartControl() == fsm::Reply::completed, "START_CONTROL reply changed");
    check(std::chrono::steady_clock::now() - began < std::chrono::milliseconds(100), "CONTROL entry blocked owner");
    check(core.GetSystemState() == "CONTROL", "START_CONTROL stayed in FOLLOWING");
    check(!core.GetSystemStatus().accepts_control, "Targets allowed during profile restoration");
    check(!core.ServoWheel(.1, 0, .5, sample), "Target accepted before default stiffness confirmation");
    // Ensure the call is in flight before injecting protection / an exit request.
    wait([&] { return observed->default_calls == 1; });
    const int before_heartbeats = heartbeats;
    if (outcome == "emergency") core.EmergencyStop("During profile restoration");
    if (outcome == "input_lost" || outcome == "transient") {
        input_ready = false; core.Update();
        check(core.GetSystemState() == "CONTROL" && allowed, "Transient loss cancelled CONTROL");
        if (outcome == "transient") {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            core.Update(); input_ready = true;
        }
    }
    if (outcome == "leave") {
        check(core.LeaveWheel() == fsm::Reply::accepted, "Leave during restoration rejected");
        check(core.GetSystemState() == "RELEASING", "Leave did not close CONTROL immediately");
    }
    if (outcome == "exit") {
        check(core.ExitControl() == fsm::Reply::accepted, "Exit during restoration rejected");
        check(core.GetSystemState() == "CONTROL", "Exit advertised FOLLOWING before profile completion");
        check(!core.GetSystemStatus().accepts_control && allowed, "Exit failed to close targets or revoked hold");
        input_ready = false; // An exited control session no longer needs continuous input.
    }
    if (outcome == "success" || outcome == "transient") {
        wait([&] { return core.GetSystemStatus().accepts_control; });
        check(core.GetSystemState() == "CONTROL", "Restoration changed CONTROL state");
        check(!core.ServoWheel(.1, 0, .5, sample), "Pre-restoration target replayed");
    } else if (outcome == "leave") {
        wait([&] { return settled("STANDBY"); });
        check(observed->following_calls == 1, "Direct leave unnecessarily entered FOLLOWING");
        check(!core.GetSystemStatus().accepts_control, "Leave kept control enabled");
    } else if (outcome == "exit") {
        wait([&] { return settled("FOLLOWING"); });
        check(observed->following_calls == 2, "Cancelled restoration lost Following update");
    } else {
        const auto expected = outcome == "emergency" ? "EMERGENCY_STOP" : "ERROR";
        wait([&] { return core.GetSystemState() == expected && core.GetSystemStatus().conditions.executor_idle; });
        check(!allowed && !core.GetSystemStatus().accepts_control, "Late restoration escaped protection");
    }
    check(heartbeats > before_heartbeats + 2, "Restoration blocked supervision/heartbeats");
    check(observed->default_calls == (outcome == "leave" ? 2 : 1), "Incorrect default restoration count");
    const auto& expected_target = outcome == "leave" ? home_target : before_target;
    for (size_t j = 0; j < expected_target.size(); ++j)
        check(std::abs(observed->q[j] - expected_target[j]) < 1e-9, "Wrong hold/home target");
}
// Check collision behavior independently of the real model's initial contacts.
void collisionModelRegression(const fs::path &dir) {
    const auto path = dir / "collision.urdf";
    std::ofstream out(path);
    const std::string sphere =
        "<collision><geometry><sphere radius='0.1'/></geometry></collision>";
    out << "<robot name='collision_fixture'><link name='aircraft'>" << sphere << "</link>";
    for (int side = 0; side < 2; ++side) {
        const std::string prefix = std::string("AR5-5_07") + (side ? "R" : "L") + "-W4C4A2";
        std::string parent = "aircraft";
        for (int j = 1; j <= 7; ++j) {
            const auto link = prefix + "_link" + std::to_string(j);
            out << "<link name='" << link << "'>" << (j >= 6 ? sphere : "") << "</link>"
                << "<joint name='" << prefix << "_joint_" << j << "' type='prismatic'>"
                << "<parent link='" << parent << "'/><child link='" << link << "'/>"
                << "<origin xyz='" << (j == 1 ? (side ? 2 : -2) : 0) << " 0 0'/>"
                << "<axis xyz='1 0 0'/><limit lower='-10' upper='10' effort='1' velocity='1'/>"
                << "</joint>";
            parent = link;
        }
    }
    // An extra moving joint exercises complete models with more than 16 DOFs.
    out << "<link name='finger'>" << sphere << "</link>"
        << "<joint name='finger_joint' type='revolute'><parent link='AR5-5_07R-W4C4A2_link7'/>"
        << "<child link='finger'/><origin xyz='0 1 0'/><axis xyz='0 0 1'/>"
        << "<limit lower='-1' upper='1' effort='1' velocity='1'/></joint>"
        << "<link name='dummy'/><link name='wheel'>" << sphere << "</link>"
        << "<joint name='roll_input_joint' type='revolute'><parent link='aircraft'/>"
        << "<child link='dummy'/><origin xyz='0 4 0'/><axis xyz='0 0 1'/>"
        << "<limit lower='-3' upper='3' effort='1' velocity='1'/></joint>"
        << "<joint name='pitch_input_joint' type='prismatic'><parent link='dummy'/>"
        << "<child link='wheel'/><axis xyz='0 1 0'/>"
        << "<limit lower='-10' upper='10' effort='1' velocity='1'/></joint></robot>";
    out.close();
    auto checker = makePinocchioCollisionChecker(path.string());
    std::array<double, 14> q{};
    checker->check(q, 0, 0); // Coincident adjacent link6/link7 are intentional.
    const auto mustCollide = [&](double wheel) {
        bool collided = false;
        try { checker->check(q, 0, wheel); }
        catch (const std::runtime_error &e) {
            collided = std::string(e.what()).find("Planned collision:") == 0;
        }
        check(collided, "Collision checker missed nonadjacent geometry");
    };
    q[6] = 2; mustCollide(0); // Left arm against aircraft.
    q[6] = 4; mustCollide(0); // Left arm against right arm.
    q[6] = 0; mustCollide(-4); // Wheel against aircraft; no legacy SRDF exclusion.
    checker->check(q, 0, 0); // Clear previous collision results on the next call.
}

int main(int argc, char **argv) try {
    check(argc == 2, "Expected project root");
    const fs::path root = argv[1];
    const auto dir = fs::temp_directory_path() / ("grasp-tools-" + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(dir);
    struct Cleanup { fs::path p; ~Cleanup() { fs::remove_all(p); } } cleanup{dir};
    auto grasp = YAML::LoadFile((root / "config/grasp.json").string());
    const auto shared = YAML::Clone(toolFrameConfig(grasp, 0));
    auto legacy = YAML::Clone(grasp);
    legacy["tool"] = shared;
    samePose(frame(toolFrameConfig(legacy, 0)), frame(toolFrameConfig(legacy, 1)));
    auto split = YAML::Clone(grasp);
    split["tool"].remove("position"); split["tool"].remove("quaternion");
    split["tool"]["left"] = YAML::Clone(shared);
    split["tool"]["right"] = YAML::Clone(shared);
    split["tool"]["left"]["position"] = std::vector<double>{.01, -.02, .14};
    split["tool"]["right"]["position"] = std::vector<double>{-.03, .06, .11};
    split["tool"]["right"]["quaternion"] = std::vector<double>{1, 0, 0, 0};
    for (bool mixed : {false, true}) {
        auto invalid = YAML::Clone(split);
        if (mixed) invalid["tool"]["position"] = std::vector<double>{0, 0, 0};
        else invalid["tool"].remove("right");
        bool rejected = false;
        try { toolFrameConfig(invalid, 0); } catch (const std::runtime_error &) { rejected = true; }
        check(rejected, "Ambiguous or incomplete tools accepted");
    }
    GraspGeometry geometry;
    geometry.wheel_origin = frame(split["wheel_origin"]);
    for (int s = 0; s < 2; ++s) {
        geometry.tools[s] = frame(toolFrameConfig(split, s));
        geometry.handles[s] = frame(split[s ? "right" : "left"]);
    }
    auto config = YAML::LoadFile((root / "config/robot.yaml").string());
    config.remove("impedance_switch_enabled"); // Exercise legacy switching independently of package defaults.
    config["posture"] = (root / "config/posture.json").string();
    config["grasp"] = (dir / "grasp.yaml").string();
    config["collision_check_enabled"] = false;
    config["grasp_wheel"]["source"] = "wheel_initial"; // Default mock has no camera adapter.
    auto runCore = [&](const YAML::Node &g) {
        std::ofstream(dir / "grasp.yaml") << g;
        std::ofstream(dir / "robot.yaml") << config;
        auto device = std::make_unique<Device>();
        device->initializeHome(config);
        auto *executed = device.get();
        auto ik = std::make_unique<RecordingIk>();
        auto *record = ik.get();
        Aviator core(std::move(device), std::move(ik), nullptr, (dir / "robot.yaml").string());
        core.init(); core.enable(); core.approachHandles();
        for (int s = 0; s < 2; ++s) {
            const auto expected = frame(g["wheel_origin"]) * frame(g[s ? "right" : "left"]) *
                                  frame(toolFrameConfig(g, s)).inverse();
            check(record->targets[s].size() == 1, "Approach retained an intermediate IK target");
            samePose(record->targets[s].back(), expected);
            const auto& trajectory = executed->trajectories.back();
            check(trajectory.front().hand_closure[s] == 0 && trajectory.back().hand_closure[s] == 1,
                  "Hand endpoints not synchronized with approach");
        }
        const auto before_disable = executed->commands.size();
        core.disable();
        check(executed->commands.size() == before_disable + 1 && executed->commands.back() == GraspCommand::Unlock,
              "Disable after approach did not open unlatched hands");
    };
    // Independent thresholds, quintic endpoints, configurable range and continuous progress.
    for (double threshold : {.07, .04}) {
        std::vector<JointFrame> frames(101);
        for (size_t k = 0; k < frames.size(); ++k) frames[k].q[0] = double(k) / 100;
        planHandClosure(frames, threshold, [](int side, const JointFrame& f) {
            return (side ? .1 : .2) * (1 - f.q[0]);
        });
        for (int side = 0; side < 2; ++side) {
            bool partial = false;
            for (size_t k = 0; k < frames.size(); ++k) {
                const auto progress = frames[k].hand_closure[side];
                if ((side ? .1 : .2) * (1 - frames[k].q[0]) > threshold)
                    check(progress == 0, "Hand closed outside configured tool distance");
                if (k) check(progress >= frames[k-1].hand_closure[side], "Hand progress reversed");
                partial |= progress > 0 && progress < 1;
            }
            check(partial && frames.back().hand_closure[side] == 1, "Missing smooth hand trajectory");
        }
        check(frames[70].hand_closure[1] > frames[70].hand_closure[0], "Hands shared a trigger");
    }
    for (double bad : {0., -.01, std::numeric_limits<double>::infinity()}) {
        bool rejected = false;
        std::vector<JointFrame> frames(2);
        try { planHandClosure(frames, bad, [](int, const JointFrame&) { return 0.; }); }
        catch (const std::runtime_error&) { rejected = true; }
        check(rejected, "Invalid closing distance accepted");
    }
    runCore(split); runCore(legacy);
    // Home completion uses the configured speed limit, including negative feedback.
    for (const auto speed : {.02, 2.0}) {
        auto speed_config = YAML::Clone(config);
        speed_config["home_settle_speed"] = speed;
        const auto path = dir / "home-speed.yaml";
        std::ofstream(path) << speed_config;
        auto device = std::make_unique<Device>();
        device->initializeHome(speed_config);
        device->feedback_velocity = -.03;
        Aviator core(std::move(device), std::make_unique<RecordingIk>(), nullptr, path.string());
        core.init(); core.enable();
        bool timeout = false;
        try { core.approachHandles(); }
        catch (const std::runtime_error& e) {
            const std::string message = e.what();
            timeout = message.find("Home settling timeout") != std::string::npos;
            check(timeout && message.find("speed_limit_rad_s=0.020000") != std::string::npos,
                  "Unexpected home speed failure or diagnostic threshold");
        }
        check(timeout == (speed == .02), "Home ignored configured speed threshold");
    }
    for (double bad : {0., -1., std::numeric_limits<double>::infinity(),
                       std::numeric_limits<double>::quiet_NaN()}) {
        auto invalid = YAML::Clone(config);
        invalid["home_settle_speed"] = bad;
        const auto path = dir / "invalid-home-speed.yaml";
        std::ofstream(path) << invalid;
        Aviator core(std::make_unique<Device>(), std::make_unique<RecordingIk>(), nullptr, path.string());
        bool rejected = false;
        try { core.init(); }
        catch (const std::runtime_error& e) {
            rejected = std::string(e.what()).find("Invalid home_settle_speed") != std::string::npos;
        }
        check(rejected, "Invalid home settling speed accepted");
    }
    cameraGrasp(dir, config, legacy);
    graspIkRetries(dir, config);
    releaseFromCurrentPose(dir, config, legacy);
    managedErrorRecovery(dir / "robot.yaml");
    for (bool standby : {false, true})
        for (const auto* outcome : {"single", "both", "failure", "unconfirmed", "emergency"})
            managedReenable(dir / "robot.yaml", standby, outcome);
    managedStandbyInterrupt(dir / "robot.yaml");
    managedReleaseFailure(dir / "robot.yaml");
    managedReleaseFailure(dir / "robot.yaml", false, true);
    auto camera_config = YAML::Clone(config);
    camera_config["grasp_wheel"]["source"] = "camera";
    std::ofstream(dir / "camera-managed.yaml") << camera_config;
    managedReleaseFailure(dir / "camera-managed.yaml", true);
    for (const auto* outcome : {"success", "failure", "emergency", "input_lost", "exit", "leave", "transient"})
        managedControlEntry(dir / "robot.yaml", outcome);
    for (bool switching : {true, false}) {
        auto direct = YAML::Clone(config);
        direct["impedance_switch_enabled"] = switching;
        std::ofstream(dir / "direct-control.yaml") << direct;
        for (const auto* outcome : {"success", "cancel", "rejected"})
            managedDirectControl(dir / "direct-control.yaml", switching, outcome);
    }
    {
        auto invalid = YAML::Clone(config);
        invalid["impedance_switch_enabled"] = "invalid";
        std::ofstream(dir / "invalid-switch.yaml") << invalid;
        Aviator core(std::make_unique<Device>(), std::make_unique<RecordingIk>(), nullptr,
                     (dir / "invalid-switch.yaml").string());
        bool rejected = false;
        try { core.init(); } catch (const YAML::BadConversion&) { rejected = true; }
        check(rejected, "invalid stiffness switch silently used a default");
    }
    // Real deployment geometry + Pinocchio FK/IK, without connecting any device.
    const auto posture = YAML::LoadFile((root / "config/posture.json").string());
    for (double threshold : {.07, .04}) {
        auto actual = YAML::Clone(grasp);
        actual["hand_closing_distance"] = threshold;
        std::ofstream(dir / "grasp.yaml") << actual;
        config["urdf"] = (root / "models/urdf/aviator.urdf").string();
        std::ofstream(dir / "robot.yaml") << config;
        auto device = std::make_unique<Device>();
        device->displacement = -.085;
        for (int side = 0; side < 2; ++side) {
            const auto home = posture[side ? "right_home_deg" : "left_home_deg"].as<std::vector<double>>();
            for (int j = 0; j < 7; ++j) device->q[side*7+j] = home[j]*M_PI/180;
        }
        auto *executed = device.get();
        const auto limits = posture["joint2_limits_deg"].as<std::vector<double>>();
        auto ik = makePinIkKinematics(config["urdf"].as<std::string>(), limits[0]*M_PI/180, limits[1]*M_PI/180);
        auto *fk = ik.get();
        Aviator core(std::move(device), std::move(ik), nullptr, (dir / "robot.yaml").string());
        core.init(); core.enable(); core.approachHandles();
        check(executed->trajectories.size() == 2, "Expected home and one continuous approach only");
        const auto& path = executed->trajectories.back();
        const auto wheel = frame(actual["wheel_origin"]) *
            pinocchio::SE3(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0,0,-.085));
        for (int side = 0; side < 2; ++side) {
            bool partial = false;
            for (size_t k = 0; k < path.size(); ++k) {
                std::array<double,7> q{};
                std::copy_n(path[k].q.begin()+side*7, 7, q.begin());
                pinocchio::SE3 flange;
                check(fk->solveFk(static_cast<Side>(side), q, flange), "Real FK failed");
                const auto distance = ((flange * frame(toolFrameConfig(actual, side))).translation() -
                                      (wheel * frame(actual[side ? "right" : "left"])).translation()).norm();
                if (distance > threshold) check(path[k].hand_closure[side] == 0, "Real tool closed outside range");
                partial |= path[k].hand_closure[side] > 0 && path[k].hand_closure[side] < 1;
                if (k + 1 == path.size()) check(distance < 1e-6, "Real tool did not reach grasp target");
            }
            check(partial && path.front().hand_closure[side] == 0 && path.back().hand_closure[side] == 1,
                  "Real arm/hand trajectory endpoints incorrect");
        }
        core.unlockHandles();
        check(core.GetState() == "ENABLED", "Unlatched approached hands could not be opened");
        core.disable();
    }
    collisionModelRegression(dir);
    // Load complete geometry without a legacy collision URDF or SRDF.
    makePinocchioCollisionChecker((root / "models/urdf/aviator.urdf").string());
#ifdef AVIATOR_HAVE_MUJOCO
    char error[1024]{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
        mj_loadXML((root / "models/mjcf/aviator.xml").c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
    check(bool(model), error);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    mj_resetDataKeyframe(model.get(), data.get(), mj_name2id(model.get(), mjOBJ_KEY, "aviator_home"));
    const int wheel = mj_name2id(model.get(), mjOBJ_JOINT, "pitch_input_joint");
    data->qpos[model->jnt_qposadr[wheel]] = -.085;
    const std::vector<mjtNum> initial(data->qpos, data->qpos + model->nq);
    SimulationTools sim_tools, sim_handles;
    for (int side = 0; side < 2; ++side) {
        const auto& t = geometry.tools[side];
        const Eigen::Quaterniond q(t.rotation());
        sim_tools[side].position = {t.translation()[0], t.translation()[1], t.translation()[2]};
        sim_tools[side].quaternion = {q.w(), q.x(), q.y(), q.z()};
        const auto& h = geometry.handles[side];
        const Eigen::Quaterniond hq(h.rotation());
        sim_handles[side].position = {h.translation()[0], h.translation()[1], h.translation()[2]};
        sim_handles[side].quaternion = {hq.w(), hq.x(), hq.y(), hq.z()};
    }
    configureSimulationHandles(model.get(), sim_handles);
    auto device = std::make_unique<MuJoCoDirectDataLink>(model.get(), data.get(),
                               (root / "models/urdf/aviator.urdf").string(), sim_tools,
                               config["rokae"]["joint_stiffness"].as<std::array<double, 7>>());
    device->setRealTime(false);
    std::lock_guard<std::mutex> lock(*device->physicsMutex());
    // Physics may have advanced a tick, so restore the known test posture under its lock.
    for (int i = 0; i < model->nq; ++i)
        check(std::abs(data->qpos[i] - initial[i]) < .01, "Tool setup reset home or wheel_initial");
    std::copy(initial.begin(), initial.end(), data->qpos);
    mj_forward(model.get(), data.get());
    for (int s = 0; s < 2; ++s) {
        const std::string name = s ? "right" : "left";
        const int tcp = mj_name2id(model.get(), mjOBJ_SITE, (name + "_tcp").c_str());
        const int flange = mj_name2id(model.get(), mjOBJ_BODY,
            (std::string("AR5-5_07") + (s ? "R" : "L") + "-W4C4A2_flan_link").c_str());
        Eigen::Matrix3d r, rt;
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) {
            r(i,j) = data->xmat[9*flange+3*i+j]; rt(i,j) = data->site_xmat[9*tcp+3*i+j];
        }
        samePose({rt, Eigen::Map<Eigen::Vector3d>(data->site_xpos+3*tcp)},
                 pinocchio::SE3(r, Eigen::Map<Eigen::Vector3d>(data->xpos+3*flange)) * geometry.tools[s]);
        const int handle = mj_name2id(model.get(), mjOBJ_SITE, (name + "_handle").c_str());
        const int wheel_body = mj_name2id(model.get(), mjOBJ_BODY, "steering_wheel");
        Eigen::Matrix3d wheel_rotation, handle_rotation;
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) {
            wheel_rotation(i,j) = data->xmat[9*wheel_body+3*i+j];
            handle_rotation(i,j) = data->site_xmat[9*handle+3*i+j];
        }
        samePose({handle_rotation, Eigen::Map<Eigen::Vector3d>(data->site_xpos+3*handle)},
                 pinocchio::SE3(wheel_rotation, Eigen::Map<Eigen::Vector3d>(data->xpos+3*wheel_body)) * geometry.handles[s]);
    }
#endif
    std::cout << "PASS independent tool positions/rotations, approach, legacy config, collision and simulation TCP\n";
    return 0;
} catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
