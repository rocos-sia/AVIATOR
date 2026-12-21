#include "aviator/RobotStateMachine.hpp"
#include "Logger.hpp"
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

namespace aviator::fsm {
namespace {
const char* operationName(Operation op) {
    switch (op) {
    case Operation::enter_standby:
        return "ENTER_STANDBY";
    case Operation::grasp_wheel:
        return "GRASP_WHEEL";
    case Operation::start_control:
        return "START_CONTROL";
    case Operation::exit_control:
        return "EXIT_CONTROL";
    case Operation::leave_wheel:
        return "LEAVE_WHEEL";
    case Operation::reset_error:
        return "RESET_ERROR";
    }
    return "UNKNOWN";
}
// Event-scoped observation covers early returns without changing the transition table.
struct TransitionLog {
    const RobotStateMachine& machine;
    const char* event;
    const char* before = machine.state();
    ~TransitionLog() noexcept {
        try {
            if (std::strcmp(before, machine.state()) != 0)
                Logger::info("Core FSM event={} state={} -> {} generation={} error={}", event,
                             before, machine.state(), machine.generation(), machine.currentError());
        } catch (...) {
        }
    }
};
} // namespace

RobotStateMachine::RobotStateMachine(Timeouts t) : timeouts_(t) {
    for (auto value : {t.initialize, t.grasp, t.release, t.home, t.recovery, t.rs422_startup})
        if (!value || value > 3600000000ULL)
            throw std::invalid_argument("Task timeout must be 1us..1h");
}
void RobotStateMachine::snapshot(const Snapshot& s) {
    context_.ready = s.ready;
    context_.settled = s.settled;
    context_.clear_of_wheel = s.clear_of_wheel;
    context_.following_authorized = s.following_authorized;
    context_.source_authorized = s.source_authorized;
    context_.input_ready = s.input_ready;
    context_.fault_cleared = s.fault_cleared && s.fault.empty();
    context_.executor_idle = s.executor_idle;
    context_.release_authorized = s.release_authorized;
}
void RobotStateMachine::deadline(std::uint64_t now) {
    const auto duration =
        (context_.job == Job::initialize || context_.job == Job::following_impedance ||
         context_.job == Job::reenable)
            ? timeouts_.initialize
        : context_.job == Job::grasp ? timeouts_.grasp
        : context_.job == Job::home  ? timeouts_.home
                                     : timeouts_.release;
    if (now > std::numeric_limits<std::uint64_t>::max() - duration) {
        fault("Monotonic deadline overflow");
        return;
    }
    deadline_ = now + duration;
}
void RobotStateMachine::boot(const Snapshot& s, std::uint64_t now) {
    const TransitionLog transition{*this, "Boot"};
    supervise(s, now);
    if (machine_.process_event(Boot{}))
        deadline(now);
}
bool RobotStateMachine::rs422Expired(const Snapshot& s, std::uint64_t now) {
    if (s.rs422_monitoring) {
        if (!rs422_started_)
            rs422_started_ = now;
        if (s.input_ready && !s.rs422_input_lost)
            rs422_seen_ = true;
    }
    if (!s.rs422_input_lost) {
        rs422_lost_.reset();
        return false;
    }
    if (!rs422_lost_)
        rs422_lost_ = now;
    if (rs422_fault_latched_)
        return false;
    // An active control lease retains its existing immediate expiry behavior.
    if (acceptsControl() && s.input_timed_out)
        return true;
    const bool starting = s.rs422_monitoring && !rs422_seen_;
    const auto since = starting ? *rs422_started_ : *rs422_lost_;
    const auto duration = starting ? timeouts_.rs422_startup : timeouts_.recovery;
    return now >= since && now - since >= duration;
}
void RobotStateMachine::supervise(const Snapshot& s, std::uint64_t now) {
    last_now_ = now;
    snapshot(s);
    const bool rs422_expired = rs422Expired(s, now);
    const auto record_input_fault = [&] {
        if (rs422_expired)
            inputFault(s, now, "RS422 input recovery deadline exceeded");
    };
    if (!s.emergency_known || s.emergency_latched) {
        emergency(s.emergency_reason.empty() ? "Emergency latched or evidence unavailable"
                                             : s.emergency_reason,
                  s.emergency_code);
        record_input_fault();
        return;
    }
    if (machine_.is(sml::state<EMERGENCY_STOP>)) {
        record_input_fault();
        return;
    }
    if (!s.fault.empty()) {
        fault(s.fault, (s.fault_code == FaultCode::none || s.fault_code == FaultCode::unmapped)
                           ? taskFaultCode()
                           : s.fault_code);
        record_input_fault();
        return;
    }
    if ((returningOnFault() || returningAfterGraspRejection()) &&
        ((!s.ready && context_.job != Job::initialize) || !s.release_authorized)) {
        fault("Fault return lost device feedback or release authorization", taskFaultCode());
        return;
    }
    if (context_.generation >= std::numeric_limits<std::uint64_t>::max() - 4) {
        emergency("Task generation exhausted; maintenance required");
        return;
    }
    if (context_.job != Job::none && now >= deadline_) {
        fault("Task deadline exceeded", taskFaultCode());
        record_input_fault();
        return;
    }
    // A healthy, idle READY/STANDBY may restore lost drive power. Actual faults,
    // emergency and communication recovery retain priority over automatic enable.
    if (s.drives_disabled && s.reenable_available && !s.rs422_input_lost && !rs422_expired &&
        machine_.process_event(Reenable{})) {
        deadline(now);
        Logger::info("Core automatic re-enable state={} generation={}", state(), generation());
    }
    const bool operating = !machine_.is(sml::state<INIT>) && !machine_.is(sml::state<ERROR>);
    const bool following = machine_.is(sml::state<GRASPING>) ||
                           machine_.is(sml::state<FOLLOWING>) || machine_.is(sml::state<CONTROL>);
    // EXIT_CONTROL closes input admission immediately, before the state changes.
    const bool controlling = acceptsControl();
    if (controlling && s.input_timed_out && !s.rs422_input_lost) {
        inputFault(s, now, "Control input deadline exceeded");
        return;
    }
    // Preserve the state, task and generation during a bounded recoverable loss.
    // Track causes independently so alternating losses cannot renew the deadline.
    const auto expired = [&](bool lost, std::optional<std::uint64_t>& since) {
        if (!lost) {
            since.reset();
            return false;
        }
        if (!since)
            since = now;
        return now >= *since && now - *since >= timeouts_.recovery;
    };
    const bool enabling = context_.job == Job::reenable && s.reenable_available;
    const bool resource_timeout = expired(operating && !s.ready && !enabling, resource_lost_);
    const bool following_timeout = expired(following && !s.following_authorized, following_lost_);
    const bool input_timeout =
        expired((controlling || context_.control_after_grasp) &&
                    (!s.source_authorized || !s.input_ready), input_lost_);
    if (resource_timeout) {
        fault("Required resource recovery deadline exceeded", taskFaultCode());
        record_input_fault();
    } else if (following_timeout) {
        fault("Following authorization recovery deadline exceeded", taskFaultCode());
        record_input_fault();
    } else if (rs422_expired)
        record_input_fault();
    else if (input_timeout && !s.rs422_input_lost)
        inputFault(s, now, "Control input/authorization recovery deadline exceeded");
}
void RobotStateMachine::inputFault(const Snapshot& s, std::uint64_t now, const std::string& why) {
    const TransitionLog transition{*this, "RS422 input fault return"};
    const auto code =
        s.rs422_input_lost && (s.rs422_input_fault == FaultCode::rs422_a_receive_timeout ||
                               s.rs422_input_fault == FaultCode::rs422_b_receive_timeout)
            ? s.rs422_input_fault
            : FaultCode::unmapped;
    const char* cause = code == FaultCode::rs422_a_receive_timeout   ? "RS422 A receive timeout: "
                        : code == FaultCode::rs422_b_receive_timeout ? "RS422 B receive timeout: "
                                                                     : "RS422 communication lost: ";
    const auto diagnostic = std::string(cause) + why;
    if (s.rs422_input_lost) {
        if (rs422_fault_latched_)
            return;
        rs422_fault_latched_ = true;
        rs422_error_ = diagnostic;
        // A communication failure must not clear a pre-existing device fault or
        // re-enable an emergency-stopped robot. Record it without motion.
        if (machine_.is(sml::state<ERROR>) || machine_.is(sml::state<EMERGENCY_STOP>)) {
            Logger::error("Core FSM additional communication fault code={}: {}",
                          static_cast<uint16_t>(code), diagnostic);
            error_ += "; " + diagnostic;
            last_error_ = error_;
            return;
        }
    }
    const auto generation = context_.generation;
    if (s.rs422_input_lost && machine_.process_event(ReturnOnInputFault{})) {
        error_ = last_error_ = return_error_ = diagnostic;
        error_code_ = last_error_code_ = code;
        return_error_code_ = code;
        resource_lost_.reset();
        following_lost_.reset();
        input_lost_.reset();
        if (context_.generation != generation)
            deadline(now);
        Logger::error(
            "RS422 communication lost; releasing hands and returning home before ERROR; code={}",
            static_cast<std::uint16_t>(code));
    } else
        fault(s.rs422_input_lost ? diagnostic : why, code);
}
Reply RobotStateMachine::request(Operation op, const Snapshot& s, std::uint64_t now) {
    const TransitionLog transition{*this, operationName(op)};
    const auto reply = [&](Reply result) {
        const auto level = result == Reply::accepted || result == Reply::completed
                               ? spdlog::level::info
                               : spdlog::level::warn;
        Logger::log(
            level,
            "Core FSM operation={} reply={} state={} generation={} "
            "ready={} settled={} executor_idle={} clear_of_wheel={} following_authorized={} "
            "source_authorized={} input_ready={} release_authorized={} fault_cleared={}",
            operationName(op), replyName(result), state(), generation(), s.ready, s.settled,
            s.executor_idle, s.clear_of_wheel, s.following_authorized, s.source_authorized,
            s.input_ready, s.release_authorized, s.fault_cleared);
        return result;
    };
    supervise(s, now); // Protection always precedes ordinary requests.
    if (machine_.is(sml::state<EMERGENCY_STOP>))
        return reply(Reply::invalid_state);
    if (returningOnFault() || returningAfterGraspRejection())
        return reply(Reply::busy);
    if (context_.job == Job::reenable)
        return reply(Reply::busy); // Never replace a partially completed dual-arm enable.
    if (op == Operation::reset_error && rs422_fault_latched_ &&
        (s.rs422_input_lost || !s.input_ready || !s.source_authorized))
        return reply(Reply::invalid_state);
    const bool leaving = op == Operation::leave_wheel || op == Operation::enter_standby;
    if (leaving) {
        if (machine_.is(sml::state<ERROR>))
            return reply(Reply::invalid_state);
        const auto generation = context_.generation;
        if (!machine_.process_event(RETURN_STANDBY{}))
            return reply(Reply::capability_unavailable);
        // Repeated requests acknowledge the existing job without extending its deadline.
        if (context_.generation != generation)
            deadline(now);
        return reply(context_.job == Job::none ? Reply::completed : Reply::accepted);
    }
    if (context_.job != Job::none)
        return reply(Reply::busy);
    bool accepted = false;
    switch (op) {
    case Operation::enter_standby:
        break;
    case Operation::grasp_wheel:
        accepted = machine_.process_event(GRASP_WHEEL{});
        break;
    case Operation::start_control:
        accepted = machine_.process_event(START_CONTROL{});
        break;
    case Operation::exit_control:
        accepted = machine_.process_event(EXIT_CONTROL{});
        break;
    case Operation::leave_wheel:
        break;
    case Operation::reset_error:
        accepted = machine_.process_event(RESET_ERROR{});
        break;
    }
    if (accepted) {
        if (op == Operation::reset_error) {
            rs422_fault_latched_ = false;
            rs422_lost_.reset();
            rs422_error_.clear();
            return_error_.clear();
            return_error_code_ = FaultCode::none;
            secondary_error_.clear();
        }
        if (context_.job != Job::none) {
            deadline(now);
            return reply(Reply::accepted);
        }
        if (op == Operation::start_control)
            control_since_ = now;
        if (op == Operation::reset_error) {
            error_.clear();
            error_code_ = FaultCode::none;
        }
        return reply(Reply::completed);
    }
    const bool permitted = (machine_.is(sml::state<STANDBY>) &&
                            (op == Operation::grasp_wheel || op == Operation::start_control)) ||
                           (machine_.is(sml::state<FOLLOWING>) && op == Operation::start_control) ||
                           (machine_.is(sml::state<ERROR>) && op == Operation::reset_error);
    if (!permitted)
        return reply(Reply::invalid_state);
    if (!s.executor_idle || !s.settled)
        return reply(Reply::busy);
    if (op == Operation::reset_error && !s.fault_cleared)
        return reply(Reply::invalid_state);
    return reply(Reply::capability_unavailable);
}
bool RobotStateMachine::done(std::uint64_t generation, const Snapshot& s, std::uint64_t now) {
    const TransitionLog transition{*this, "Done"};
    if (!now)
        now = last_now_;
    if (generation != context_.generation || context_.job == Job::none) {
        Logger::debug("Core FSM ignored completion generation={} active_generation={} job={}",
                      generation, context_.generation, static_cast<int>(context_.job));
        return true;
    }
    supervise(s, now); // Completion cannot beat an expired deadline or a blocking fault.
    if (generation != context_.generation || context_.job == Job::none)
        return true;
    const auto completed = context_.job;
    const bool fault_return = returningOnFault();
    // Keep the completion pending while recoverable postconditions settle. The
    // original task deadline remains in force; never resubmit the physical action.
    if (!machine_.process_event(Done{generation}))
        return false;
    if (completed == Job::grasp && acceptsControl())
        control_since_ = now;
    if (!fault_return && (completed == Job::initialize || completed == Job::home ||
                          completed == Job::release || completed == Job::recover)) {
        error_.clear();
        return_error_.clear();
        return_error_code_ = FaultCode::none;
        error_code_ = FaultCode::none;
    }
    if (fault_return && machine_.is(sml::state<ERROR>))
        Logger::error(
            "RS422 fault return reached home; entering ERROR with communication fault latched");
    if (context_.job != Job::none)
        deadline(now);
    return true;
}
void RobotStateMachine::failed(std::uint64_t generation, const std::string& why, FaultCode code) {
    if (context_.job != Job::none && generation == context_.generation)
        fault(why, code == FaultCode::unmapped || code == FaultCode::none ? taskFaultCode() : code);
}
FaultCode RobotStateMachine::taskFaultCode() const {
    switch (context_.job) {
    case Job::initialize:
    case Job::reenable:
        return FaultCode::initialization_failed;
    case Job::home:
        return FaultCode::standby_failed;
    case Job::grasp:
        return FaultCode::grasp_failed;
    case Job::release:
        return FaultCode::release_failed;
    case Job::recover:
        return FaultCode::recovery_failed;
    case Job::following_impedance:
        return machine_.is(sml::state<GRASPING>) ? FaultCode::grasp_failed
                                                 : FaultCode::exit_control_failed;
    case Job::none:
        return FaultCode::unmapped;
    }
    return FaultCode::unmapped;
}
void RobotStateMachine::graspRejected(std::uint64_t generation, const Snapshot& s,
                                      std::uint64_t now, const std::string& why) {
    const TransitionLog transition{*this, "Grasp not confirmed"};
    if (generation != context_.generation || context_.job != Job::grasp)
        return;
    supervise(s, now); // Device faults and emergency retain priority.
    if (generation != context_.generation || context_.job != Job::grasp)
        return;
    if (!machine_.process_event(ReturnOnGraspRejection{})) {
        fault(why, FaultCode::grasp_failed);
        return;
    }
    return_error_ = last_error_ = why;
    error_.clear();
    last_error_code_ = FaultCode::grasp_failed;
    error_code_ = FaultCode::none;
    deadline(now);
    Logger::warn("Grasp not confirmed; opening hands, retreating and returning home to STANDBY: {}",
                 why);
}
void RobotStateMachine::fault(const std::string& why, FaultCode code) {
    const TransitionLog transition{*this, "Fault"};
    // A draining worker or failed power-off acknowledgement must not replace the
    // original emergency diagnostic. Its own logs retain the secondary failure.
    if (machine_.is(sml::state<EMERGENCY_STOP>)) {
        Logger::error("Core FSM secondary fault while emergency latched: {}", why);
        return;
    }
    auto diagnostic = return_error_.empty() || why == return_error_
                          ? why
                          : return_error_ + "; return failed: " + why;
    if (!rs422_error_.empty() && diagnostic.find(rs422_error_) == std::string::npos)
        diagnostic += "; " + rs422_error_;
    // Once the task is cancelled, subsequent supervision no longer has its
    // phase. An untyped repeated/secondary report must not erase a known latch.
    if (machine_.is(sml::state<ERROR>) && error_code_ != FaultCode::none &&
        error_code_ != FaultCode::unmapped &&
        (code == FaultCode::none || code == FaultCode::unmapped)) {
        if (error_ != diagnostic && secondary_error_ != why) {
            Logger::error("Core FSM unclassified secondary fault while code={} latched: {}",
                          static_cast<uint16_t>(error_code_), why);
            secondary_error_ = why;
        }
        return;
    }
    // Retain the primary RS422 diagnosis throughout return and ERROR. A failed
    // return has its own logged code; it must not erase the cause of the return.
    if (return_error_code_ != FaultCode::none && return_error_code_ != FaultCode::unmapped) {
        if (error_ != diagnostic)
            Logger::error("Core fault return secondary code={} reason={}; primary code={}",
                          static_cast<uint16_t>(code), why,
                          static_cast<uint16_t>(return_error_code_));
        code = return_error_code_;
    }
    if (error_ != diagnostic || !machine_.is(sml::state<ERROR>))
        Logger::error("Core FSM fault state={} job={} generation={} deadline_us={} reason={}",
                      state(), static_cast<int>(context_.job), generation(), deadline_, diagnostic);
    resource_lost_.reset();
    following_lost_.reset();
    input_lost_.reset();
    error_ = last_error_ = diagnostic;
    error_code_ = last_error_code_ = code == FaultCode::none ? FaultCode::unmapped : code;
    machine_.process_event(Fault{}); // ERROR updates diagnostics only; no second stop.
}
void RobotStateMachine::emergency(const std::string& why, FaultCode code) {
    const TransitionLog transition{*this, "Emergency"};
    if (machine_.process_event(Emergency{})) {
        error_ = last_error_ = return_error_.empty() ? why : return_error_ + "; emergency: " + why;
        if (!rs422_error_.empty() && error_.find(rs422_error_) == std::string::npos)
            error_ = last_error_ = error_ + "; " + rs422_error_;
        error_code_ = last_error_code_ = code == FaultCode::none ? FaultCode::unmapped : code;
        Logger::critical("Core FSM emergency latched generation={} reason={}", generation(), why);
    }
}
std::optional<Task> RobotStateMachine::takeTask() {
    if (!context_.pending_job)
        return std::nullopt;
    Logger::info("Core FSM task dispatched job={} generation={} deadline_us={}",
                 static_cast<int>(context_.job), context_.generation, deadline_);
    context_.pending_job = false;
    return Task{context_.job, context_.generation, deadline_};
}
bool RobotStateMachine::takeStop() { return std::exchange(context_.stop_requested, false); }
bool RobotStateMachine::takeBrake() { return std::exchange(context_.brake_requested, false); }
const char* RobotStateMachine::state() const {
#define STATE(s)                                                                                   \
    if (machine_.is(sml::state<s>))                                                                \
    return #s
    STATE(INIT);
    STATE(INITIALIZING);
    STATE(READY);
    STATE(HOMING);
    STATE(STANDBY);
    STATE(GRASPING);
    STATE(FOLLOWING);
    STATE(CONTROL);
    STATE(RELEASING);
    STATE(ERROR);
    STATE(EMERGENCY_STOP);
#undef STATE
    throw std::logic_error("Unknown SML state");
}
unsigned RobotStateMachine::stateCode() const {
    if (machine_.is(sml::state<INITIALIZING>))
        return 10;
    if (machine_.is(sml::state<READY>))
        return 11;
    if (machine_.is(sml::state<HOMING>))
        return 12;
    // Preserve protocol numbers: retired SAFE=5 remains an unused slot.
    const char* states[] = {"INIT", "STANDBY", "GRASPING",       "FOLLOWING", "CONTROL",
                            "",     "ERROR",   "EMERGENCY_STOP", "RELEASING"};
    for (unsigned i = 0; i < 9; ++i)
        if (std::string(state()) == states[i])
            return i;
    throw std::logic_error("Unknown state code");
}
const char* replyName(Reply reply) {
    switch (reply) {
    case Reply::accepted:
        return "ACCEPTED";
    case Reply::completed:
        return "COMPLETED";
    case Reply::busy:
        return "BUSY";
    case Reply::invalid_state:
        return "INVALID_STATE";
    case Reply::capability_unavailable:
        return "CAPABILITY_UNAVAILABLE";
    }
    return "INVALID_STATE";
}
} // namespace aviator::fsm
