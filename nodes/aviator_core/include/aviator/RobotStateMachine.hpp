#pragma once
#include "aviator/FaultCode.hpp"
#include <boost/sml.hpp>
#include <cstdint>
#include <optional>
#include <string>
namespace aviator::fsm {
namespace sml = boost::sml;
struct INIT {};
struct INITIALIZING {};
struct READY {};
struct HOMING {};
struct STANDBY {};
struct GRASPING {};
struct FOLLOWING {};
struct CONTROL {};
struct RELEASING {};
struct ERROR {};
struct EMERGENCY_STOP {};
struct Boot {};
struct ENTER_STANDBY {};
struct GRASP_WHEEL {};
struct START_CONTROL {};
struct EXIT_CONTROL {};
struct LEAVE_WHEEL {};
struct RESET_ERROR {};
struct RETURN_STANDBY {};
struct ReturnOnInputFault {};
struct ReturnOnGraspRejection {};
struct Reenable {};
struct Done {
    std::uint64_t generation;
};
struct Fault {};
struct Emergency {};
enum class Job { none, initialize, home, grasp, release, following_impedance, recover, reenable };
struct Context {
    bool ready{}, following_authorized{}, source_authorized{}, input_ready{};
    bool settled{}, clear_of_wheel{}, fault_cleared{}, emergency_latched{};
    bool executor_idle{}, release_authorized{}, pending_job{}, stop_requested{};
    bool accepts_control{}, brake_requested{}, standby_requested{}, fault_return{}, grasp_return{};
    bool control_after_grasp{};
    Job job{Job::none};
    std::uint64_t generation{};
    void cancel() {
        grasp_return = fault_return = false;
        standby_requested = false;
        accepts_control = false;
        control_after_grasp = false;
        job = Job::none;
        pending_job = false;
        ++generation;
    }
    void begin(Job value) {
        cancel();
        job = value;
        pending_job = true;
    }
};
struct RobotMachine {
    auto operator()() const {
        using namespace sml;
        const auto free = [](const Context& c) {
            return c.job == Job::none && c.executor_idle && !c.emergency_latched;
        };
        const auto grasp_ok = [](const Context& c) {
            return c.ready && c.settled && c.following_authorized && c.job == Job::none &&
                   c.executor_idle;
        };
        const auto control_ok = [](const Context& c) {
            return c.ready && c.settled && c.following_authorized && c.source_authorized &&
                   c.input_ready && c.job == Job::none && c.executor_idle;
        };
        const auto leave_ok = [](const Context& c) {
            return c.ready && c.release_authorized && !c.emergency_latched;
        };
        const auto home_ok = [](const Context& c) {
            return c.ready && c.settled && c.clear_of_wheel && c.executor_idle;
        };
        const auto reset_ok = [](const Context& c) {
            return c.ready && c.fault_cleared && c.release_authorized && c.settled &&
                   c.executor_idle && !c.emergency_latched;
        };
        const auto init_done = [](const Done& e, const Context& c) {
            return e.generation == c.generation && c.job == Job::initialize && c.ready &&
                   c.settled && c.clear_of_wheel && c.executor_idle;
        };
        const auto reenable_done = [](const Done& e, const Context& c) {
            return e.generation == c.generation && c.job == Job::reenable && c.ready &&
                   c.settled && c.clear_of_wheel && c.executor_idle;
        };
        const auto home_done = [](const Done& e, const Context& c) {
            return e.generation == c.generation && c.job == Job::home && c.ready && c.settled &&
                   c.clear_of_wheel && c.executor_idle;
        };
        const auto grasp_done = [](const Done& e, const Context& c) {
            return e.generation == c.generation && c.job == Job::grasp && c.ready &&
                   c.following_authorized && c.executor_idle;
        };
        const auto release_done = [](const Done& e, const Context& c) {
            return e.generation == c.generation &&
                   (c.job == Job::release || c.job == Job::recover) && c.ready && c.settled &&
                   c.clear_of_wheel && c.executor_idle;
        };
        const auto following_done = [](const Done& e, const Context& c) {
            return e.generation == c.generation && c.job == Job::following_impedance && c.ready &&
                   c.settled && c.following_authorized && c.executor_idle;
        };
        const auto following = [](Context& c) { c.begin(Job::following_impedance); };
        const auto initialize = [](Context& c) { c.begin(Job::initialize); };
        const auto home = [](Context& c) { c.begin(Job::home); };
        const auto grasp = [](Context& c) { c.begin(Job::grasp); };
        const auto leave = [](Context& c) {
            c.begin(Job::release);
            c.settled = false;
            c.stop_requested = true;
        };
        const auto fault_return = [leave](Context& c) {
            leave(c);
            c.fault_return = true;
        };
        const auto reset = [](Context& c) { c.begin(Job::recover); };
        const auto finished = [](Context& c) {
            c.job = Job::none;
            c.grasp_return = false;
        };
        const auto enable = [](Context& c) {
            c.job = Job::none;
            c.control_after_grasp = false;
            c.accepts_control = true;
        };
        const auto disable = [](Context& c) {
            c.begin(Job::following_impedance);
            c.settled = false;
            c.stop_requested = true;
        };
        const auto stop = [](Context& c) {
            c.cancel();
            c.stop_requested = true;
        };
        const auto emergency = [](Context& c) {
            c.cancel();
            c.emergency_latched = true;
            c.brake_requested = true;
            c.stop_requested = true;
        };
        return make_transition_table(
            *state<INIT> + event<Boot>[free] / initialize = state<INITIALIZING>,
            state<INIT> + event<ReturnOnInputFault>[leave_ok] /
                              [initialize](Context& c) {
                                  initialize(c);
                                  c.fault_return = true;
                              } = state<INITIALIZING>,
            // Finish only the already running initialization before releasing. Do not
            // cancel enable() halfway through or replace its original deadline.
            state<INITIALIZING> + event<ReturnOnInputFault>[leave_ok] /
                                      [](Context& c) {
                                          c.fault_return = true;
                                          c.standby_requested = false;
                                      },
            state<INITIALIZING> + event<Done>[([init_done](const Done& e, const Context& c) {
                                      return init_done(e, c) && c.fault_return;
                                  })] /
                                      fault_return = state<RELEASING>,
            state<INIT> + event<RETURN_STANDBY>[free] /
                              [](Context& c) {
                                  c.begin(Job::initialize);
                                  c.standby_requested = true;
                              } = state<INITIALIZING>,
            state<INITIALIZING> +
                event<RETURN_STANDBY> / [](Context& c) { c.standby_requested = true; },
            state<INITIALIZING> + event<Done>[([init_done](const Done& e, const Context& c) {
                                      return init_done(e, c) && c.standby_requested;
                                  })] /
                                      home = state<HOMING>,
            state<INITIALIZING> + event<Done>[init_done] / finished = state<READY>,
            state<READY> + event<Reenable>[free] /
                               [](Context& c) { c.begin(Job::reenable); },
            state<STANDBY> + event<Reenable>[free] /
                                 [](Context& c) { c.begin(Job::reenable); },
            state<READY> + event<Done>[reenable_done] / finished,
            state<STANDBY> + event<Done>[reenable_done] / finished,
            state<READY> + event<RETURN_STANDBY>[home_ok] / home = state<HOMING>,
            state<READY> + event<RETURN_STANDBY>[leave_ok] / leave = state<RELEASING>,
            state<GRASPING> + event<RETURN_STANDBY>[leave_ok] / leave = state<RELEASING>,
            state<GRASPING> + event<ReturnOnGraspRejection>[leave_ok] /
                                  [leave](Context& c) {
                                      leave(c);
                                      c.grasp_return = true;
                                  } = state<RELEASING>,
            state<FOLLOWING> + event<RETURN_STANDBY>[leave_ok] / leave = state<RELEASING>,
            state<CONTROL> + event<RETURN_STANDBY>[leave_ok] / leave = state<RELEASING>,
            state<READY> + event<ReturnOnInputFault>[leave_ok] / fault_return = state<RELEASING>,
            state<STANDBY> + event<ReturnOnInputFault>[leave_ok] / fault_return = state<RELEASING>,
            state<HOMING> + event<ReturnOnInputFault>[leave_ok] / fault_return = state<RELEASING>,
            state<GRASPING> + event<ReturnOnInputFault>[leave_ok] / fault_return = state<RELEASING>,
            state<FOLLOWING> + event<ReturnOnInputFault>[leave_ok] / fault_return =
                state<RELEASING>,
            state<CONTROL> + event<ReturnOnInputFault>[leave_ok] / fault_return = state<RELEASING>,
            state<RELEASING> + event<ReturnOnInputFault>[leave_ok] /
                                   [](Context& c) {
                                       c.fault_return = true;
                                       c.grasp_return = false;
                                   },
            state<HOMING> + event<RETURN_STANDBY> / [] {},
            state<RELEASING> + event<RETURN_STANDBY> / [] {},
            state<STANDBY> + event<RETURN_STANDBY> / [] {},
            state<HOMING> + event<Done>[home_done] / finished = state<STANDBY>,
            state<STANDBY> + event<GRASP_WHEEL>[grasp_ok] / grasp = state<GRASPING>,
            state<STANDBY> + event<START_CONTROL>[control_ok] /
                                 [](Context& c) {
                                     c.begin(Job::grasp);
                                     c.control_after_grasp = true;
                                 } = state<GRASPING>,
            // Direct control still requires the complete grasp task and fresh admission evidence.
            state<GRASPING> + event<Done>[([grasp_done](const Done& e, const Context& c) {
                                      return grasp_done(e, c) && c.control_after_grasp &&
                                             c.settled && c.source_authorized && c.input_ready;
                                  })] / enable = state<CONTROL>,
            // FOLLOWING means its impedance task has completed and the executor is settled.
            state<GRASPING> + event<Done>[([grasp_done](const Done& e, const Context& c) {
                                      return grasp_done(e, c) && !c.control_after_grasp;
                                  })] / following,
            state<GRASPING> + event<Done>[following_done] / finished = state<FOLLOWING>,
            state<FOLLOWING> + event<START_CONTROL>[control_ok] / enable = state<CONTROL>,
            state<CONTROL> +
                event<EXIT_CONTROL>[([](const Context& c) { return c.following_authorized; })] /
                    disable,
            state<CONTROL> + event<Done>[following_done] / finished = state<FOLLOWING>,
            state<FOLLOWING> + event<EXIT_CONTROL> / [] {},
            state<RELEASING> + event<Done>[([release_done](const Done& e, const Context& c) {
                                   return release_done(e, c) && c.fault_return;
                               })] /
                                   stop = state<ERROR>,
            state<RELEASING> + event<Done>[([release_done](const Done& e, const Context& c) {
                                   return release_done(e, c) && !c.fault_return;
                               })] /
                                   finished = state<STANDBY>,
            state<ERROR> + event<RESET_ERROR>[reset_ok] / reset = state<RELEASING>,
            state<INIT> + event<Fault> / stop = state<ERROR>,
            state<INITIALIZING> + event<Fault> / stop = state<ERROR>,
            state<STANDBY> + event<Fault> / stop = state<ERROR>,
            state<READY> + event<Fault> / stop = state<ERROR>,
            state<HOMING> + event<Fault> / stop = state<ERROR>,
            state<GRASPING> + event<Fault> / stop = state<ERROR>,
            state<FOLLOWING> + event<Fault> / stop = state<ERROR>,
            state<CONTROL> + event<Fault> / stop = state<ERROR>,
            state<RELEASING> + event<Fault> / stop = state<ERROR>,
            state<INIT> + event<Emergency> / emergency = state<EMERGENCY_STOP>,
            state<INITIALIZING> + event<Emergency> / emergency = state<EMERGENCY_STOP>,
            state<STANDBY> + event<Emergency> / emergency = state<EMERGENCY_STOP>,
            state<READY> + event<Emergency> / emergency = state<EMERGENCY_STOP>,
            state<HOMING> + event<Emergency> / emergency = state<EMERGENCY_STOP>,
            state<GRASPING> + event<Emergency> / emergency = state<EMERGENCY_STOP>,
            state<FOLLOWING> + event<Emergency> / emergency = state<EMERGENCY_STOP>,
            state<CONTROL> + event<Emergency> / emergency = state<EMERGENCY_STOP>,
            state<RELEASING> + event<Emergency> / emergency = state<EMERGENCY_STOP>,
            state<ERROR> + event<Emergency> / emergency = state<EMERGENCY_STOP>);
    }
};
// Snapshot is supplied by the owner thread from actual executor/safety evidence.
struct Snapshot {
    bool ready{}, settled{}, clear_of_wheel{}, following_authorized{};
    bool source_authorized{}, input_ready{}, fault_cleared{}, executor_idle{};
    bool release_authorized{}, emergency_known{}, emergency_latched{};
    bool input_timed_out{};  // Explicit input lease expiry, distinct from transient invalid input.
    // Fresh device-status evidence for an idle, unlocked enable operation; never RT freshness.
    bool reenable_available{}, drives_disabled{};
    bool rs422_monitoring{}; // FLIGHT gateway configured, including before the first valid frame.
    bool rs422_input_lost{}; // Runtime evidence: FLIGHT source has no valid fresh input.
    FaultCode rs422_input_fault = FaultCode::unmapped; // Fresh gateway channel evidence only.
    std::string fault;
    FaultCode fault_code = FaultCode::unmapped;
    std::string emergency_reason;
    FaultCode emergency_code = FaultCode::unmapped;
};
enum class Operation {
    enter_standby,
    grasp_wheel,
    start_control,
    exit_control,
    leave_wheel,
    reset_error
};
enum class Reply { accepted, completed, busy, invalid_state, capability_unavailable };
struct Task {
    Job job;
    std::uint64_t generation, deadline;
};
struct Timeouts {
    std::uint64_t initialize = 30000000, grasp = 180000000, release = 180000000, home = 180000000,
                  recovery = 100000, rs422_startup = 5000000;
};
class RobotStateMachine {
  public:
    explicit RobotStateMachine(Timeouts = {});
    void boot(const Snapshot&, std::uint64_t now);
    void supervise(const Snapshot&, std::uint64_t now);
    Reply request(Operation, const Snapshot&, std::uint64_t now);
    // False means completion evidence is pending; retain the result and retry.
    bool done(std::uint64_t generation, const Snapshot&, std::uint64_t now = 0);
    void failed(std::uint64_t generation, const std::string&, FaultCode = FaultCode::unmapped);
    FaultCode taskFaultCode() const;
    void graspRejected(std::uint64_t generation, const Snapshot&, std::uint64_t now,
                       const std::string&);
    void fault(const std::string&, FaultCode = FaultCode::unmapped);
    void emergency(const std::string&, FaultCode = FaultCode::unmapped);
    std::optional<Task> takeTask();
    bool takeStop();
    bool takeBrake();
    const char* state() const;
    unsigned stateCode() const;
    bool acceptsControl() const {
        return machine_.is(sml::state<CONTROL>) && context_.accepts_control;
    }
    bool returningOnFault() const { return context_.fault_return; }
    bool returningAfterGraspRejection() const { return context_.grasp_return; }
    std::uint64_t controlSince() const { return control_since_; }
    std::uint64_t generation() const { return context_.generation; }
    Job job() const { return context_.job; }
    const std::string& currentError() const { return error_; }
    const std::string& lastError() const { return last_error_; }
    FaultCode currentErrorCode() const { return error_code_; }
    FaultCode lastErrorCode() const { return last_error_code_; }

  private:
    void snapshot(const Snapshot&);
    void deadline(std::uint64_t now);
    void inputFault(const Snapshot&, std::uint64_t now, const std::string& why);
    bool rs422Expired(const Snapshot&, std::uint64_t now);
    Context context_;
    sml::sm<RobotMachine> machine_{context_};
    Timeouts timeouts_;
    std::uint64_t deadline_ = 0, control_since_ = 0, last_now_ = 0;
    std::optional<std::uint64_t> resource_lost_, following_lost_, input_lost_;
    std::optional<std::uint64_t> rs422_started_, rs422_lost_;
    bool rs422_seen_ = false, rs422_fault_latched_ = false;
    std::string error_, last_error_, return_error_;
    std::string secondary_error_;
    std::string rs422_error_;
    FaultCode error_code_ = FaultCode::none, last_error_code_ = FaultCode::none;
    FaultCode return_error_code_ = FaultCode::none;
};
const char* replyName(Reply);
} // namespace aviator::fsm
