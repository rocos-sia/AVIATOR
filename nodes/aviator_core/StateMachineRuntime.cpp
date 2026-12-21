#include "StateMachineRuntime.hpp"
#include "Logger.hpp"
#include "ManagedGateway.hpp"
#include "ManagedReadiness.hpp"
#include "PhotoelectricEmergency.hpp"
#include "RemoteLink.hpp"
#include "aviator/Aviator.hpp"
#include "aviator/CollisionChecker.hpp"
#include "aviator/Kinematics.hpp"
#include "aviator/RobotStateMachine.hpp"
#include <deque>
#include <optional>
#include <poll.h>
#include <sstream>
#include <unistd.h>

namespace aviator {
int runStateMachine(const MotionConfig& config, const volatile std::sig_atomic_t& interrupted,
                    const ManagedGatewayOptions& gateway_options) {
    PhotoelectricEmergency photoelectric(config);
    std::unique_ptr<ManagedGateway> gateway;
    if (gateway_options.enabled)
        gateway = std::make_unique<ManagedGateway>(config, gateway_options);
    auto link = std::make_unique<RemoteLink>(config);
    auto* connection = link.get();
    aviator::Logger::info("Managed Core session={}", connection->session());
    Aviator* instance = nullptr;
    bool revoked = true;
    std::string last_state;
    ManagedOptions options;
    options.auto_home = config.auto_home;
    options.confirm_startup_hands = [&](const std::atomic<bool>& cancel) {
        connection->confirmOpenHands(cancel);
    };
    options.check_startup_hands = [&] { connection->checkOpenHands(); };
    options.snapshot = [&] {
        fsm::Snapshot s;
        const auto safety = photoelectric.snapshot();
        s.emergency_known = safety.healthy;
        s.emergency_latched = safety.latched;
        s.emergency_reason = safety.reason;
        s.emergency_code = safety.faultCode();
        s.following_authorized = s.release_authorized = true;
        s.source_authorized = !gateway || gateway->bound();
        s.input_ready = !gateway || gateway->fresh();
        s.rs422_monitoring = gateway && gateway->source() == "FLIGHT";
        s.rs422_input_lost = s.rs422_monitoring && !s.input_ready;
        if (s.rs422_input_lost)
            s.rs422_input_fault = gateway->inputFaultCode();
        bool fresh = false, status_fresh = false;
        const auto device = connection->snapshot(fresh, &status_fresh);
        const auto phase = instance ? instance->GetState() : "UNINITIALIZED";
        s.ready = managedResourcesReady(phase, device, fresh, status_fresh);
        s.reenable_available = managedReenableAvailable(phase, device, status_fresh);
        s.drives_disabled = status_fresh && (!device.enabled[0] || !device.enabled[1]);
        s.settled = s.ready && !device.stopping && !device.impedance_switching &&
                    (!revoked || device.id == 0);
        s.fault_cleared = fresh && !device.fault;
        if (device.fault) {
            s.fault = device.error.empty() ? "Manipulator blocking fault" : device.error;
            s.fault_code = device.error_code;
        }
        if (instance) {
            // Software phase/lock only; this does not measure physical wheel clearance.
            s.clear_of_wheel = s.ready && !device.locked &&
                               (phase == "UNINITIALIZED" || phase == "INITIALIZED" ||
                                phase == "ENABLED" || phase == "DISABLED");
        }
        return s;
    };
    options.heartbeat = [&] { connection->heartbeat(); };
    options.allow_motion = [&](bool allowed) {
        if (allowed && !photoelectric.snapshot().healthy)
            throw MotionCancelled();
        revoked = !allowed;
        connection->allowMotion(allowed);
    };
    options.request_brake = [&] { connection->emergencyDisable(); };
    options.report = [&](const SystemStatus& status) {
        const auto& s = status.conditions;
        const std::string source =
            gateway && gateway->fresh() && status.accepts_control ? gateway->source() : "NONE";
        connection->report(instance->GetState(), source);
        const auto power_off = connection->emergencyStatus();
        const auto safety = photoelectric.snapshot();
        // Power-off acknowledgement is distinct from a physical brake/STO confirmation.
        auto report =
            Json{{"state", status.state},
                 {"state_code", status.state_code},
                 {"ready", s.ready},
                 {"settled", s.settled},
                 {"control_source", source},
                 {"input_ready", s.input_ready},
                 {"source_authorized", s.source_authorized},
                 {"current_error", status.current_error},
                 {"last_error", status.last_error},
                 {"task_phase", instance->GetState()},
                 {"generation", status.generation},
                 {"returning_on_fault", status.returning_on_fault},
                 {"returning_after_grasp_rejection", status.returning_after_grasp_rejection},
                 {"brake_requested", status.brake_requested},
                 {"brake_confirmed", false},
                 {"brake_status", status.brake_requested ? "UNAVAILABLE" : "NOT_REQUESTED"},
                 {"emergency_power_off", power_off},
                 {"photoelectric",
                  {{"enabled", config.photoelectric.enabled},
                   {"healthy", safety.healthy},
                   {"latched", safety.latched},
                   {"reason", safety.reason},
                   {"cause", safety.causeName()},
                   {"sample_mono_us", safety.sample}}}};
        report["input_source"] = gateway ? gateway->source() : "NONE";
        report["current_error_code"] = static_cast<uint16_t>(status.current_error_code);
        report["last_error_code"] = static_cast<uint16_t>(status.last_error_code);
        connection->reportSystem(report);
        if (last_state != status.state) {
            last_state = status.state;
            aviator::Logger::info("system.state={} error={}", last_state, status.current_error);
        }
    };
    Aviator robot(std::move(link), nullptr, nullptr, config.robot.string(), std::move(options));
    instance = &robot;
    if (config.photoelectric.enabled)
        Logger::info("Waiting for fresh photoelectric X1=1 before initialization/power-on");
    while (!interrupted) {
        const auto safety = photoelectric.snapshot();
        if (safety.latched) {
            robot.EmergencyStop(safety.reason, safety.faultCode());
            break;
        }
        if (safety.healthy)
            break;
        connection->heartbeat();
        connection->reportSystem({{"state", "INIT"},
                                  {"state_code", 0},
                                  {"ready", false},
                                  {"photoelectric",
                                   {{"enabled", true},
                                    {"healthy", false},
                                    {"latched", false},
                                    {"reason", "Waiting for fresh X1=1"}}}});
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (interrupted)
        return 0;
    robot.Init();
    aviator::Logger::info(
        "Managed Aviator: ENTER_STANDBY | GRASP_WHEEL | START_CONTROL | EXIT_CONTROL | LEAVE_WHEEL "
        "| RESET_ERROR\n"
        "status | emergency | quit");
    if (!gateway)
        aviator::Logger::info("servo <angle_rad> <displacement_m> [v] (refresh <100 ms)");
    std::string pending;
    uint64_t pending_mono = 0;
    std::deque<std::pair<std::string, uint64_t>> commands;
    bool quit = false;
    bool console_open = true;
    while (!quit && !interrupted) {
        const auto safety = photoelectric.snapshot();
        if (safety.latched)
            robot.EmergencyStop(safety.reason, safety.faultCode());
        if (gateway)
            gateway->receiveInput();
        robot.Update();
        pollfd descriptor{STDIN_FILENO, POLLIN, 0};
        if (console_open && poll(&descriptor, 1, 0) > 0) {
            char buffer[512];
            const auto size = read(STDIN_FILENO, buffer, sizeof(buffer));
            if (size <= 0) {
                if (!gateway)
                    break;
                console_open = false; // Headless gateway control survives stdin EOF.
            }
            const auto arrival = monotonic_us();
            for (int i = 0; i < size; ++i) {
                if (pending.empty())
                    pending_mono = arrival;
                if (buffer[i] == '\n') {
                    if (pending == "emergency")
                        robot.EmergencyStop("Local emergency input");
                    else
                        commands.emplace_back(std::move(pending), pending_mono);
                    pending.clear();
                } else
                    pending.push_back(buffer[i]);
            }
            if (pending.size() > 4096 || commands.size() > 64) {
                pending.clear();
                commands.clear();
                aviator::Logger::warn("BUSY: console queue full");
            }
        }
        if (!commands.empty()) {
            auto [text, sample] = std::move(commands.front());
            commands.pop_front();
            std::istringstream line(text);
            std::string command, extra;
            line >> command;
            if (command == "quit")
                quit = true;
            else if (command == "emergency")
                robot.EmergencyStop("Local emergency input");
            else if (command == "status")
                aviator::Logger::info("state={} executor={}", robot.GetSystemState(),
                                      robot.GetState());
            else if (command == "servo") {
                if (gateway) {
                    aviator::Logger::warn(
                        "REJECTED: gateway mode accepts flight.command targets only");
                } else {
                    double a, d, v = .5;
                    if (!(line >> a >> d))
                        aviator::Logger::warn("Invalid target");
                    else {
                        line >> std::ws;
                        if ((!line.eof() && !(line >> v)) || (line >> extra))
                            aviator::Logger::warn("Invalid target arguments");
                        else if (!robot.ServoWheel(a, d, v, sample))
                            aviator::Logger::warn("INVALID_STATE: inactive/stale/invalid target");
                    }
                }
            } else if (!command.empty()) {
                using Operation = fsm::Reply (Aviator::*)();
                const std::pair<const char*, Operation> operations[] = {
                    {"ENTER_STANDBY", &Aviator::EnterStandby},
                    {"GRASP_WHEEL", &Aviator::GraspWheel},
                    {"START_CONTROL", &Aviator::StartControl},
                    {"EXIT_CONTROL", &Aviator::ExitControl},
                    {"LEAVE_WHEEL", &Aviator::LeaveWheel},
                    {"RESET_ERROR", &Aviator::ResetError}};
                bool known = false;
                for (const auto& [name, operation] : operations)
                    if (command == name) {
                        known = true;
                        if (line >> extra)
                            aviator::Logger::warn("INVALID_STATE: unexpected argument");
                        else {
                            const auto reply = (robot.*operation)();
                            aviator::Logger::info("{} {}", fsm::replyName(reply),
                                                  robot.GetSystemState());
                        }
                    }
                if (!known)
                    aviator::Logger::warn("INVALID_STATE: use the six FSM operations");
            }
        }
        if (gateway && !quit && !interrupted) {
            gateway->receiveRequests(robot, connection->session());
            gateway->drive(robot);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    // Managed destructor cancels, revokes output and joins the sole worker before destroying IO.
    return 0;
}
} // namespace aviator
