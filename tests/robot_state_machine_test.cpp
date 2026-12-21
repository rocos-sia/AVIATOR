#include "aviator/RobotStateMachine.hpp"
#include <iostream>
#include <stdexcept>
using namespace aviator::fsm;
using aviator::FaultCode;
void check(bool value, const char* why) { if (!value) throw std::runtime_error(why); }
Snapshot healthy() {
    Snapshot s;
    s.ready = s.settled = s.clear_of_wheel = s.following_authorized = true;
    s.source_authorized = s.input_ready = s.fault_cleared = s.executor_idle = true;
    s.release_authorized = s.emergency_known = true;
    return s;
}
void state(const RobotStateMachine& m, const char* expected) { check(std::string(m.state()) == expected, expected); }
void finish(RobotStateMachine& m, Snapshot s = healthy()) {
    auto task = m.takeTask(); check(bool(task), "missing task");
    check(!m.takeTask(), "task submitted twice"); m.done(task->generation, s);
    if (m.job() == Job::following_impedance) {
        state(m, "GRASPING");
        auto profile = m.takeTask(); check(bool(profile), "missing following impedance task");
        check(!m.acceptsControl(), "following impedance enabled control");
        m.done(profile->generation, s);
    }
}
void following(RobotStateMachine& m) {
    m.boot(healthy(), 1); finish(m);
    check(m.request(Operation::enter_standby, healthy(), 2) == Reply::accepted, "home rejected");
    finish(m);
    check(m.request(Operation::grasp_wheel, healthy(), 2) == Reply::accepted, "grasp rejected");
    finish(m); state(m, "FOLLOWING");
}
int main() try {
    for (bool standby : {false, true}) {
        for (const std::string outcome : {"success", "failure", "timeout", "emergency", "fault",
                                          "stale", "input_lost"}) {
            RobotStateMachine m;
            m.boot(healthy(), 1); finish(m);
            if (standby) { m.request(Operation::enter_standby, healthy(), 2); finish(m); }
            auto s = healthy();
            s.ready = s.settled = false;
            s.drives_disabled = s.reenable_available = true;
            if (outcome == "stale") s.reenable_available = false;
            if (outcome == "input_lost") s.rs422_input_lost = true;
            if (outcome == "fault") s.fault = "device fault";
            if (outcome == "emergency") s.emergency_latched = true;
            m.supervise(s, 10);
            auto task = m.takeTask();
            if (outcome == "stale" || outcome == "input_lost" || outcome == "fault" || outcome == "emergency") {
                check(!task, "unsafe evidence automatically enabled drives");
                continue;
            }
            check(task && task->job == Job::reenable, "idle disabled drives not re-enabled");
            state(m, standby ? "STANDBY" : "READY");
            for (auto op : {Operation::enter_standby, Operation::leave_wheel, Operation::grasp_wheel,
                            Operation::start_control})
                check(m.request(op, s, 11) == Reply::busy, "command replaced pending re-enable");
            m.supervise(s, 200010); // Enable may take longer than normal resource recovery.
            check(m.job() == Job::reenable && !m.takeTask(), "enable repeated or expired too early");
            check(!m.done(task->generation, s, 200011), "disabled drives completed enable");
            if (outcome == "failure") m.failed(task->generation, "enable failed");
            if (outcome == "timeout") m.supervise(s, task->deadline);
            m.done(task->generation, healthy(), 200012);
            state(m, outcome == "success" ? (standby ? "STANDBY" : "READY") : "ERROR");
            m.supervise(outcome == "success" ? healthy() : s, 200013);
            check(!m.takeTask() && !m.acceptsControl(), "re-enable retried or admitted control");
        }
    }
    // A single START_CONTROL from standby must finish grasping without a FOLLOWING task.
    for (const std::string outcome : {"success", "unsettled", "input", "source", "lost", "failure",
                                      "rejected", "home", "leave", "emergency"}) {
        RobotStateMachine direct;
        auto evidence = healthy();
        direct.boot(evidence, 1); finish(direct);
        direct.request(Operation::enter_standby, evidence, 2); finish(direct);
        auto unavailable = evidence; unavailable.input_ready = false;
        check(direct.request(Operation::start_control, unavailable, 3) == Reply::capability_unavailable,
              "standby admitted control without input");
        check(direct.request(Operation::start_control, evidence, 4) == Reply::accepted,
              "standby START_CONTROL rejected");
        state(direct, "GRASPING");
        check(!direct.acceptsControl(), "control admitted before grasp");
        auto grasp = direct.takeTask();
        check(grasp && grasp->job == Job::grasp, "direct control skipped grasp");
        check(direct.request(Operation::start_control, evidence, 5) == Reply::busy,
              "duplicate start replaced grasp");
        if (outcome == "unsettled" || outcome == "input" || outcome == "source") {
            if (outcome == "unsettled") evidence.settled = false;
            if (outcome == "input") evidence.input_ready = false;
            if (outcome == "source") evidence.source_authorized = false;
            check(!direct.done(grasp->generation, evidence, 6), "control ignored completion evidence");
            state(direct, "GRASPING");
            check(!direct.takeTask(), "completion replayed grasp or queued stiffness");
        } else if (outcome == "lost") {
            evidence.input_ready = false;
            direct.supervise(evidence, 6); direct.supervise(evidence, 100006);
        } else if (outcome == "failure") direct.failed(grasp->generation, "grasp failure");
        else if (outcome == "rejected") direct.graspRejected(grasp->generation, evidence, 6, "no contact");
        else if (outcome == "home" || outcome == "leave")
            direct.request(outcome == "home" ? Operation::enter_standby : Operation::leave_wheel, evidence, 6);
        else if (outcome == "emergency") direct.emergency("test");
        direct.done(grasp->generation, healthy(), 7);
        if (outcome == "success" || outcome == "unsettled" || outcome == "input" || outcome == "source") {
            state(direct, "CONTROL");
            check(direct.acceptsControl() && direct.controlSince() == 7, "wrong control admission time");
            check(!direct.takeTask(), "direct control scheduled stiffness switching");
        } else {
            check(!direct.acceptsControl(), "cancelled/failed grasp entered control");
            if (outcome == "rejected" || outcome == "home" || outcome == "leave") {
                finish(direct); state(direct, "STANDBY");
                direct.request(Operation::grasp_wheel, healthy(), 8); finish(direct);
                state(direct, "FOLLOWING"); // No stale direct-control intent.
            } else state(direct, outcome == "emergency" ? "EMERGENCY_STOP" : "ERROR");
        }
    }
    // Task deadlines and executor failures retain the operation, including the
    // two meanings of following_impedance (grasp completion vs EXIT_CONTROL).
    for (const std::string phase : {"initialize", "home", "grasp", "grasp_profile", "exit", "release", "recover"})
    for (const std::string failure : {"deadline", "worker", "snapshot", "specific"}) {
        RobotStateMachine r;
        FaultCode expected = FaultCode::initialization_failed;
        if (phase == "initialize") r.boot(healthy(), 1);
        else if (phase == "home" || phase == "grasp" || phase == "grasp_profile") {
            r.boot(healthy(), 1); finish(r);
            r.request(Operation::enter_standby, healthy(), 2);
            expected = FaultCode::standby_failed;
            if (phase != "home") {
                finish(r); r.request(Operation::grasp_wheel, healthy(), 3);
                expected = FaultCode::grasp_failed;
                if (phase == "grasp_profile") {
                    auto task = r.takeTask(); r.done(task->generation, healthy(), 4);
                }
            }
        } else {
            following(r);
            if (phase == "exit") {
                r.request(Operation::start_control, healthy(), 3);
                r.request(Operation::exit_control, healthy(), 4);
                expected = FaultCode::exit_control_failed;
            } else if (phase == "release") {
                r.request(Operation::leave_wheel, healthy(), 4);
                expected = FaultCode::release_failed;
            } else {
                r.fault("original", FaultCode::rs422_a_receive_timeout);
                r.request(Operation::reset_error, healthy(), 4);
                expected = FaultCode::recovery_failed;
            }
        }
        auto task = r.takeTask(); check(bool(task), "missing fault mapping task");
        if (failure == "deadline") r.supervise(healthy(), task->deadline);
        else if (failure == "worker") r.failed(task->generation, "worker failed");
        else {
            auto evidence = healthy(); evidence.fault = "executor diagnostic";
            if (failure == "specific") expected = evidence.fault_code = FaultCode::inverse_kinematics_failed;
            r.supervise(evidence, 5);
        }
        state(r, "ERROR");
        check(r.currentErrorCode() == expected && r.lastErrorCode() == expected, "task fault code lost");
        r.done(task->generation, healthy(), 6);
        check(r.currentErrorCode() == expected, "late completion erased task failure");
        auto repeated = healthy(); repeated.fault = r.currentError();
        r.supervise(repeated, 7);
        check(r.currentErrorCode() == expected && r.lastErrorCode() == expected,
              "untyped repeated feedback erased known code after task cancellation");
        r.fault("unclassified secondary fault");
        check(r.currentErrorCode() == expected && r.lastErrorCode() == expected,
              "unclassified secondary failure erased assigned code");
    }
    auto s = healthy(); RobotStateMachine m;
    state(m, "INIT"); m.boot(s, 1); state(m, "INITIALIZING"); check(m.stateCode() == 10, "init code");
    check(m.request(Operation::grasp_wheel, s, 2) == Reply::busy, "transition not busy");
    auto job = m.takeTask(); m.done(job->generation + 1, s); state(m, "INITIALIZING");
    m.done(job->generation, s); state(m, "READY");
    check(!m.takeTask(), "initialization automatically started home");
    check(m.request(Operation::grasp_wheel, s, 2) == Reply::invalid_state, "grasp before home accepted");
    check(m.request(Operation::enter_standby, s, 2) == Reply::accepted, "external home rejected");
    state(m, "HOMING"); check(m.stateCode() == 12, "home state code");
    check(m.request(Operation::grasp_wheel, s, 2) == Reply::busy, "grasp during home accepted");
    finish(m); state(m, "STANDBY");
    check(m.request(Operation::enter_standby, s, 4) == Reply::completed && !m.takeTask(), "standby idempotence");
    s.following_authorized = false;
    check(m.request(Operation::grasp_wheel, s, 5) == Reply::capability_unavailable, "guard");
    s = healthy(); m.request(Operation::grasp_wheel, s, 6); finish(m); state(m, "FOLLOWING");
    check(m.request(Operation::start_control, s, 7) == Reply::completed, "control no longer transitions directly");
    state(m, "CONTROL"); check(m.acceptsControl(), "gate disabled");
    check(!m.takeTask(), "START_CONTROL created an extra FSM task");
    check(m.controlSince() == 7, "input boundary");
    m.request(Operation::exit_control, s, 9); state(m, "CONTROL");
    check(!m.acceptsControl() && m.takeStop(), "exit must decelerate");
    s.settled = false;
    check(m.request(Operation::start_control, s, 10) == Reply::busy, "unsettled control");
    m.request(Operation::exit_control, s, 11); check(!m.takeStop(), "idempotent exit repeated stop");
    s = healthy(); finish(m); state(m, "FOLLOWING");
    m.request(Operation::leave_wheel, s, 12); state(m, "RELEASING"); finish(m); state(m, "STANDBY");
    m.fault("first"); state(m, "ERROR"); check(m.takeStop(), "fault stop");
    m.fault("second"); check(!m.takeStop() && m.lastError() == "second", "fault repeat");
    s.fault_cleared = false;
    check(m.request(Operation::reset_error, s, 13) == Reply::invalid_state, "uncleared reset");
    s = healthy(); check(m.request(Operation::reset_error, s, 14) == Reply::accepted, "reset not async");
    state(m, "RELEASING"); finish(m); state(m, "STANDBY");
    check(m.currentError().empty() && m.lastError() == "second", "error history");
    check(m.currentErrorCode() == FaultCode::none && m.lastErrorCode() == FaultCode::unmapped,
          "reset did not clear current code and retain historical code");
    check(m.request(Operation::enter_standby, s, 15) == Reply::completed, "reset did not reach standby");
    RobotStateMachine failure; failure.boot(s, 1); auto old = failure.takeTask(); failure.failed(old->generation, "submit failed");
    failure.done(old->generation, s); state(failure, "ERROR");
    RobotStateMachine timeout({10,10,10}); timeout.boot(s, 1); auto stale = timeout.takeTask();
    timeout.supervise(s, 11); timeout.done(stale->generation, s); state(timeout, "ERROR");
    // Completion evidence may recover without executing the action twice.
    RobotStateMachine post; post.boot(s, 1); auto pending = post.takeTask();
    s.clear_of_wheel = false;
    check(!post.done(pending->generation, s, 2), "invalid postcondition accepted");
    state(post, "INITIALIZING"); check(!post.takeTask(), "completion resubmitted task");
    s.clear_of_wheel = true;
    check(post.done(pending->generation, s, 3), "recovered completion lost"); state(post, "READY");
    RobotStateMachine stuck({10, 10, 10, 10}); stuck.boot(s, 1); pending = stuck.takeTask();
    s.clear_of_wheel = false; stuck.done(pending->generation, s, 2);
    stuck.done(pending->generation, healthy(), 11); state(stuck, "ERROR");
    RobotStateMachine transient; following(transient); s = healthy();
    const auto generation = transient.generation();
    s.following_authorized = false; transient.supervise(s, 10); state(transient, "FOLLOWING");
    check(!transient.takeStop() && transient.generation() == generation, "recoverable loss cancelled task");
    s.following_authorized = true; transient.supervise(s, 100009); state(transient, "FOLLOWING");
    s.following_authorized = false; transient.supervise(s, 100010);
    transient.supervise(s, 200009); state(transient, "FOLLOWING");
    transient.supervise(s, 200010); state(transient, "ERROR");
    check(transient.takeStop(), "persistent loss failed to stop");
    RobotStateMachine input_lost; following(input_lost); s = healthy();
    input_lost.request(Operation::start_control, s, 3); s.input_ready = false;
    input_lost.supervise(s, 4); state(input_lost, "CONTROL");
    s = healthy(); input_lost.supervise(s, 5); state(input_lost, "CONTROL");
    s.input_timed_out = true; input_lost.supervise(s, 6); state(input_lost, "ERROR");
    check(!input_lost.acceptsControl(), "expired input left execution enabled");
    s = healthy(); s.clear_of_wheel = false;
    check(input_lost.request(Operation::reset_error, s, 7) == Reply::accepted, "grasped reset rejected");
    state(input_lost, "RELEASING");
    check(!input_lost.currentError().empty(), "error cleared before home");
    check(input_lost.request(Operation::reset_error, s, 8) == Reply::busy, "duplicate recovery accepted");
    check(input_lost.request(Operation::start_control, s, 8) == Reply::busy, "reset resumed control");
    finish(input_lost); state(input_lost, "STANDBY");
    check(input_lost.currentError().empty() && !input_lost.lastError().empty(), "recovery error history");
    // Failed tactile admission returns to standby, without ever entering ERROR.
    for (const std::string outcome : {"success", "failure", "timeout", "feedback", "emergency", "device"}) {
        RobotStateMachine r; s = healthy(); r.boot(s, 1); finish(r);
        r.request(Operation::enter_standby, s, 2); finish(r);
        r.request(Operation::grasp_wheel, s, 3); auto grasp = r.takeTask();
        check(bool(grasp), "grasp task absent");
        s.clear_of_wheel = false;
        r.graspRejected(grasp->generation+1, s, 4, "stale rejection"); state(r, "GRASPING");
        r.graspRejected(grasp->generation, s, 5, "Grasp verification failed: empty hand");
        state(r, "RELEASING");
        check(r.returningAfterGraspRejection() && !r.returningOnFault() && r.currentError().empty(),
              "grasp rejection used fault return/error state");
        check(r.currentErrorCode() == FaultCode::none && r.lastErrorCode() == FaultCode::grasp_failed,
              "grasp rejection history must identify grasp failure");
        auto release = r.takeTask(); check(release && release->job == Job::release, "missing return task");
        check(r.takeStop() && !r.acceptsControl(), "grasp return left control enabled");
        check(r.request(Operation::start_control, s, 6) == Reply::busy, "return admitted control");
        check(r.request(Operation::grasp_wheel, s, 6) == Reply::busy, "return retried grasp");
        r.done(grasp->generation, s, 6); state(r, "RELEASING");
        if (outcome == "success") {
            check(!r.done(release->generation, s, 7), "return completed before clearance/home");
            r.done(release->generation, healthy(), 8); state(r, "STANDBY");
            check(!r.returningAfterGraspRejection() && r.currentError().empty() &&
                  r.lastError().find("empty hand") != std::string::npos, "standby diagnostics incorrect");
            check(r.request(Operation::grasp_wheel, healthy(), 9) == Reply::accepted, "retry needs reset");
        } else {
            if (outcome == "failure") r.failed(release->generation, "home failed");
            if (outcome == "timeout") r.supervise(s, release->deadline);
            if (outcome == "feedback") { s.ready = false; r.supervise(s, 7); }
            if (outcome == "device") { s.fault = "device fault"; r.supervise(s, 7); }
            if (outcome == "emergency") { s.emergency_latched = true; r.supervise(s, 7); }
            r.done(release->generation, healthy(), 8);
            state(r, outcome == "emergency" ? "EMERGENCY_STOP" : "ERROR");
            check(r.takeStop() && !r.takeTask(), "failed return did not stop");
        }
    }
    // Active CONTROL retains both the input lease and recovery-window triggers.
    for (auto code : {FaultCode::rs422_a_receive_timeout, FaultCode::rs422_b_receive_timeout, FaultCode::unmapped})
    for (bool lease_expiry : {false, true}) for (bool input_recovers : {false, true}) {
        RobotStateMachine r; following(r); s = healthy();
        r.request(Operation::start_control, s, 3);
        s.input_ready = false; s.rs422_input_lost = true; s.rs422_input_fault = code;
        s.settled = s.executor_idle = s.clear_of_wheel = false;
        r.supervise(s, 4); state(r, "CONTROL");
        check(!r.takeTask() && !r.takeStop(), "transient input loss started return");
        s.input_timed_out = lease_expiry;
        const uint64_t now = lease_expiry ? 5 : 100004;
        r.supervise(s, now); state(r, "RELEASING");
        check(r.returningOnFault() && !r.acceptsControl() && r.takeStop(), "fault return gate/stop");
        const auto task = r.takeTask();
        check(task && task->job == Job::release, "RS422 fault must reuse release/home worker");
        const auto cause = r.currentError();
        check(r.currentErrorCode() == code && r.lastErrorCode() == code, "timeout code lost during return");
        check(cause.find("RS422") != std::string::npos, "fault cause missing during return");
        for (auto op : {Operation::enter_standby, Operation::leave_wheel, Operation::start_control,
                        Operation::exit_control, Operation::reset_error, Operation::grasp_wheel})
            check(r.request(op, s, now+1) == Reply::busy, "ordinary request changed fault return");
        if (input_recovers) { s.input_ready = true; s.rs422_input_lost = s.input_timed_out = false; }
        r.supervise(s, now+200000);
        check(r.generation() == task->generation && !r.takeTask() && !r.takeStop(), "return restarted after input change");
        check(!r.done(task->generation, s, now+200001), "return completed without home evidence");
        s.settled = s.executor_idle = s.clear_of_wheel = true;
        check(r.done(task->generation, s, now+200002), "home completion rejected");
        state(r, "ERROR");
        check(!r.returningOnFault() && r.takeStop() && r.currentError() == cause && r.lastError() == cause,
              "home completion cleared communication fault or failed to revoke motion");
        r.supervise(healthy(), now+200003); state(r, "ERROR");
        check(r.currentErrorCode() == code && r.lastErrorCode() == code, "link recovery cleared latched code");
        check(r.request(Operation::reset_error, healthy(), now+200004) == Reply::accepted, "explicit reset rejected");
        finish(r); state(r, "STANDBY");
        check(r.currentError().empty() && r.lastError() == cause, "reset lost fault history");
        check(r.currentErrorCode() == FaultCode::none && r.lastErrorCode() == code, "reset did not preserve timeout history");
    }
    // Device faults and emergencies preempt the return, preserving both causes.
    for (auto code : {FaultCode::rs422_a_receive_timeout, FaultCode::rs422_b_receive_timeout})
    for (const std::string outcome : {"release", "home", "timeout", "feedback", "authorization", "device", "emergency"}) {
        RobotStateMachine r; following(r); s = healthy(); r.request(Operation::start_control, s, 3);
        s.input_ready = false; s.rs422_input_lost = s.input_timed_out = true;
        s.rs422_input_fault = code;
        r.supervise(s, 4); auto task = r.takeTask(); check(bool(task), "fault return task absent"); r.takeStop();
        if (outcome == "timeout") r.supervise(s, task->deadline);
        else if (outcome == "feedback") { s.ready = false; r.supervise(s, 5); }
        else if (outcome == "authorization") { s.release_authorized = false; r.supervise(s, 5); }
        else if (outcome == "device") { s.fault = "device failed"; r.supervise(s, 5); }
        else if (outcome == "emergency") { s.emergency_latched = true; s.emergency_code = FaultCode::emergency_brake; r.supervise(s, 5); }
        else r.failed(task->generation, outcome + " failed");
        check(r.takeStop(), "failed return did not stop");
        check(r.currentError().find("RS422") != std::string::npos && r.currentError().find(';') != std::string::npos,
              "return failure lost original or secondary cause");
        r.done(task->generation, healthy(), 6);
        state(r, outcome == "emergency" ? "EMERGENCY_STOP" : "ERROR");
        check(!r.acceptsControl() && !r.takeTask(), "late completion restarted motion");
        const auto retained = outcome == "emergency" ? FaultCode::emergency_brake : code;
        check(r.currentErrorCode() == retained && r.lastErrorCode() == retained, "secondary fault erased primary code");
        r.fault("late planning failure", FaultCode::trajectory_planning_failed);
        check(r.currentErrorCode() == retained, "late coded failure erased primary code");
        if (outcome != "emergency") {
            r.request(Operation::reset_error, healthy(), 7);
            auto reset = r.takeTask(); check(bool(reset), "reset missing");
            r.failed(reset->generation, "recovery failed");
            check(r.currentErrorCode() == FaultCode::recovery_failed, "new recovery failure kept old RS422 code");
        }
    }
    for (const std::string unavailable : {"device", "feedback", "authorization", "emergency"}) {
        RobotStateMachine r; following(r); s = healthy(); r.request(Operation::start_control, s, 3);
        s.rs422_input_lost = s.input_timed_out = true; s.input_ready = false;
        if (unavailable == "device") s.fault = "device fault";
        if (unavailable == "feedback") s.ready = false;
        if (unavailable == "authorization") s.release_authorized = false;
        if (unavailable == "emergency") s.emergency_latched = true;
        r.supervise(s, 4); state(r, unavailable == "emergency" ? "EMERGENCY_STOP" : "ERROR");
        check(!r.takeTask(), "unsafe return dispatched");
    }
    {
        RobotStateMachine r; following(r); s = healthy();
        s.rs422_input_lost = s.input_timed_out = true; s.input_ready = false;
        r.supervise(s, 1000000); state(r, "FOLLOWING");
        check(!r.takeTask(), "transient communication loss started return");
        r.supervise(s, 1100000); state(r, "RELEASING");
        check(r.returningOnFault(), "FOLLOWING loss did not start fault return");
    }
    // Every operating state participates, including partially completed jobs.
    for (const std::string phase : {"INIT", "INITIALIZING", "READY", "HOMING", "STANDBY",
                                   "GRASPING", "grasp_profile", "FOLLOWING", "CONTROL", "exit",
                                   "RELEASING", "grasp_return", "recover"}) {
        RobotStateMachine r;
        s = healthy();
        if (phase != "INIT") {
            r.boot(s, 1);
            if (phase != "INITIALIZING") {
                finish(r);
                if (phase != "READY") {
                    r.request(Operation::enter_standby, s, 2);
                    if (phase != "HOMING") {
                        finish(r);
                        if (phase != "STANDBY") {
                            r.request(Operation::grasp_wheel, s, 3);
                            if (phase == "grasp_return") {
                                auto task = r.takeTask();
                                r.graspRejected(task->generation, s, 4, "empty grasp");
                            } else if (phase == "grasp_profile") {
                                auto task = r.takeTask(); r.done(task->generation, s, 4);
                            } else if (phase != "GRASPING") {
                                finish(r);
                                if (phase == "CONTROL" || phase == "exit") {
                                    r.request(Operation::start_control, s, 4);
                                    if (phase == "exit") r.request(Operation::exit_control, s, 5);
                                } else if (phase == "RELEASING") r.request(Operation::leave_wheel, s, 5);
                                else if (phase == "recover") {
                                    r.fault("prior failure"); r.request(Operation::reset_error, s, 5);
                                }
                            }
                        }
                    }
                }
            }
        }
        auto old_task = r.takeTask(); r.takeStop();
        const bool continuing = phase == "INITIALIZING" || phase == "RELEASING" ||
                                phase == "grasp_return" || phase == "recover";
        const auto old_generation = r.generation();
        s.rs422_input_lost = true; s.input_ready = false;
        s.rs422_input_fault = FaultCode::rs422_b_receive_timeout;
        r.supervise(s, 10);
        r.supervise(s, 100009);
        check(!r.returningOnFault(), "fault before recovery window elapsed");
        r.supervise(s, 100010);
        check(r.returningOnFault() && !r.acceptsControl(), "state missed RS422 fault return");
        check(r.currentErrorCode() == FaultCode::rs422_b_receive_timeout, "B fault code lost");
        if (continuing) {
            check(r.generation() == old_generation && !r.takeTask() && !r.takeStop(),
                  "existing initialization/return was restarted");
        } else if (old_task) {
            r.done(old_task->generation, healthy(), 100011);
            state(r, "RELEASING");
        }
        auto task = continuing ? old_task : r.takeTask();
        check(bool(task), "missing fault task");
        if (phase == "INIT" || phase == "INITIALIZING") {
            state(r, "INITIALIZING");
            check(task->job == Job::initialize, "startup return skipped initialize");
            r.done(task->generation, s, 100012);
            state(r, "RELEASING");
            check(r.returningOnFault(), "initialization cleared fault return");
            task = r.takeTask(); check(task && task->job == Job::release, "no release after initialization");
        }
        r.takeStop();
        r.supervise(s, 300010);
        check(!r.takeStop() && !r.takeTask() && r.generation() == task->generation,
              "persistent loss resubmitted fault return");
        r.done(task->generation, s, 300011); state(r, "ERROR");
        r.takeStop();
        r.supervise(s, 500011);
        check(!r.takeStop() && !r.takeTask(), "persistent loss restarted from ERROR");
        check(r.request(Operation::reset_error, s, 500012) == Reply::invalid_state,
              "reset allowed before communication recovered");
        s = healthy();
        check(r.request(Operation::reset_error, s, 500013) == Reply::accepted, "reset after recovery rejected");
        finish(r); state(r, "STANDBY");
        s.rs422_input_lost = true; s.input_ready = false;
        r.supervise(s, 500014); r.supervise(s, 600014); state(r, "RELEASING");
        check(r.returningOnFault(), "reset did not rearm monitoring");
    }
    // Never wait forever for the first frame, nor renew startup time on state changes.
    for (bool initialized : {false, true}) {
        RobotStateMachine r;
        s = healthy(); s.rs422_monitoring = s.rs422_input_lost = true; s.input_ready = false;
        r.boot(s, 1); auto init = r.takeTask(); check(bool(init), "startup init missing");
        if (initialized) r.done(init->generation, s, 2);
        r.supervise(s, 5000000);
        check(!r.returningOnFault(), "startup grace ended early");
        r.supervise(s, 5000001);
        check(r.returningOnFault(), "startup without valid input never timed out");
        state(r, initialized ? "RELEASING" : "INITIALIZING");
        if (!initialized) {
            r.supervise(s, init->deadline); state(r, "ERROR");
            check(!r.takeTask(), "startup fault renewed initialization deadline");
        }
    }
    {
        RobotStateMachine r; s = healthy(); s.rs422_monitoring = true;
        r.boot(s, 1); finish(r, s);
        s.rs422_input_lost = true; s.input_ready = false;
        r.supervise(s, 3); r.supervise(s, 100003); state(r, "RELEASING");
        check(r.returningOnFault(), "first valid frame did not end startup grace");
    }
    for (bool emergency : {false, true}) {
        RobotStateMachine r; following(r);
        if (emergency) r.emergency("existing emergency", FaultCode::emergency_brake);
        else r.fault("existing drive fault", FaultCode::trajectory_planning_failed);
        const auto code = r.currentErrorCode(); const auto generation = r.generation(); r.takeStop();
        s = healthy(); s.rs422_input_lost = true; s.input_ready = false;
        r.supervise(s, 10); r.supervise(s, 100010);
        state(r, emergency ? "EMERGENCY_STOP" : "ERROR");
        check(r.currentErrorCode() == code && r.generation() == generation && !r.takeTask() && !r.takeStop(),
              "RS422 failure overrode existing fault protection");
        check(r.currentError().find("RS422") != std::string::npos, "secondary communication fault not recorded");
        if (!emergency) {
            r.fault("existing drive fault", code);
            check(r.currentError().find("RS422") != std::string::npos,
                  "repeated device fault erased communication diagnostic");
        }
    }
    {
        RobotStateMachine r; following(r); s = healthy();
        s.rs422_monitoring = true; s.rs422_input_fault = FaultCode::rs422_a_receive_timeout;
        r.supervise(s, 10); r.supervise(s, 6000010); state(r, "FOLLOWING");
        check(!r.takeTask() && !r.returningOnFault(), "single-channel fault with valid input started return");
        s.rs422_input_lost = true; s.input_ready = false;
        r.supervise(s, 6000011);
        s.rs422_input_lost = false; s.input_ready = true;
        r.supervise(s, 6100010); state(r, "FOLLOWING");
        s.rs422_input_lost = true; s.input_ready = false;
        r.supervise(s, 6100011);
        // An ordinary leave does not reset the independent loss timer.
        r.request(Operation::leave_wheel, s, 6150011);
        auto release = r.takeTask(); check(bool(release), "ordinary release missing"); r.takeStop();
        r.supervise(s, 6200011);
        check(r.returningOnFault() && !r.takeTask() && !r.takeStop(), "state change reset loss timer");
        r.supervise(s, release->deadline);
        state(r, "ERROR");
        check(r.currentError().find("Task deadline exceeded") != std::string::npos,
              "conversion extended existing release deadline");
    }
    // Faults, timeout and emergency cancel recovery; late completion cannot escape.
    for (const std::string outcome : {"hand", "arm", "timeout", "emergency"}) {
        RobotStateMachine recovery; following(recovery); recovery.fault("original");
        recovery.takeStop(); s = healthy();
        s.fault = "device cannot move";
        check(recovery.request(Operation::reset_error, s, 4) != Reply::accepted,
              "device fault started recovery");
        check(!recovery.takeTask(), "fault dispatched motion");
        s = healthy();
        check(recovery.request(Operation::reset_error, s, 5) == Reply::accepted, "healthy reset rejected");
        auto task = recovery.takeTask(); check(task && task->job == Job::recover, "wrong recovery task");
        if (outcome == "timeout") recovery.supervise(s, task->deadline);
        else if (outcome == "emergency") recovery.emergency("emergency during reset");
        else recovery.failed(task->generation, outcome + " failed during recovery");
        check(recovery.takeStop(), "recovery failure missed stop");
        recovery.done(task->generation, s, 6);
        state(recovery, outcome == "emergency" ? "EMERGENCY_STOP" : "ERROR");
        check(!recovery.currentError().empty(), "recovery failure lost error");
    }
    // Both operations accept one-step leave from FOLLOWING/CONTROL, including motion.
    for (bool control : {false, true}) for (auto op : {Operation::leave_wheel, Operation::enter_standby}) {
        RobotStateMachine leave; following(leave); s = healthy();
        if (control) leave.request(Operation::start_control, s, 3);
        s.settled = false; s.executor_idle = false; s.release_authorized = false;
        check(leave.request(op, s, 4) != Reply::accepted, "unauthorized release accepted");
        s.release_authorized = true;
        check(leave.request(op, s, 5) == Reply::accepted, "direct moving release rejected");
        state(leave, "RELEASING"); check(leave.takeStop() && !leave.acceptsControl(), "leave missed stop/gate");
        check(leave.request(op, s, 6) == Reply::accepted, "duplicate release rejected");
        finish(leave); state(leave, "STANDBY");
    }
    RobotStateMachine switching; following(switching); s = healthy();
    switching.request(Operation::start_control, s, 3);
    switching.request(Operation::exit_control, s, 4); auto cancelled = switching.takeTask();
    s.settled = s.executor_idle = false;
    check(switching.request(Operation::leave_wheel, s, 5) == Reply::accepted, "impedance prevented leave");
    switching.done(cancelled->generation, healthy(), 6); state(switching, "RELEASING");
    finish(switching); state(switching, "STANDBY");
    // Neither entry path may advertise FOLLOWING before stiffness completion.
    for (bool from_control : {false, true}) {
        for (const std::string outcome : {"success", "failure", "timeout", "emergency", "leave", "home"}) {
            RobotStateMachine pending_profile; s = healthy();
            if (from_control) {
                following(pending_profile);
                pending_profile.request(Operation::start_control, s, 3);
                pending_profile.request(Operation::exit_control, s, 4);
            } else {
                pending_profile.boot(s, 1); finish(pending_profile);
                pending_profile.request(Operation::enter_standby, s, 2); finish(pending_profile);
                pending_profile.request(Operation::grasp_wheel, s, 3);
                auto grasp = pending_profile.takeTask();
                pending_profile.done(grasp->generation, s, 4);
            }
            const auto before = from_control ? "CONTROL" : "GRASPING";
            state(pending_profile, before);
            auto profile = pending_profile.takeTask();
            check(profile && profile->job == Job::following_impedance, "missing profile task");
            check(!pending_profile.acceptsControl(), "profile switch admitted motion");
            s.settled = s.executor_idle = false;
            check(pending_profile.request(Operation::start_control, s, 5) == Reply::busy,
                  "profile switch allowed START_CONTROL");
            check(!pending_profile.done(profile->generation, s, 6), "unsettled completion accepted");
            state(pending_profile, before);
            s.input_ready = s.source_authorized = false; s.input_timed_out = true;
            pending_profile.supervise(s, 7);
            pending_profile.supervise(s, 100008);
            state(pending_profile, before); // EXIT_CONTROL no longer needs continuous input.
            if (outcome == "success") {
                s = healthy();
                check(pending_profile.done(profile->generation, s, 100009), "profile completion rejected");
                state(pending_profile, "FOLLOWING");
                check(pending_profile.request(Operation::start_control, s, 100010) == Reply::completed,
                      "first START_CONTROL after FOLLOWING rejected");
            } else if (outcome == "leave" || outcome == "home") {
                check(pending_profile.request(outcome == "leave" ? Operation::leave_wheel : Operation::enter_standby,
                                              s, 100009) == Reply::accepted, "profile switch prevented release");
                pending_profile.done(profile->generation, healthy(), 100010);
                state(pending_profile, "RELEASING");
                finish(pending_profile); state(pending_profile, "STANDBY");
            } else {
                if (outcome == "failure") pending_profile.failed(profile->generation, "profile failed");
                if (outcome == "timeout") pending_profile.supervise(s, profile->deadline);
                if (outcome == "emergency") pending_profile.emergency("profile interrupted");
                pending_profile.done(profile->generation, healthy(), 100010);
                state(pending_profile, outcome == "emergency" ? "EMERGENCY_STOP" : "ERROR");
                check(!pending_profile.acceptsControl(), "late completion enabled motion");
            }
        }
    }
    // A transient resource loss must preserve an active job and its generation.
    RobotStateMachine working; working.boot(healthy(), 1); pending = working.takeTask();
    s = healthy(); s.ready = false; working.supervise(s, 2);
    check(working.generation() == pending->generation && !working.takeStop(), "transient cancelled initialization");
    working.done(pending->generation, healthy(), 3); state(working, "READY");
    working.fault("device"); s = healthy(); s.ready = false;
    check(working.request(Operation::reset_error, s, 4) != Reply::completed, "reset without resources");
    state(working, "ERROR");
    // 0x10 and 0x50 cover every ordinary state, including active grasp and init.
    for (auto op : {Operation::enter_standby, Operation::leave_wheel}) {
        for (const std::string wanted : {"INIT", "INITIALIZING", "READY", "HOMING", "STANDBY",
                                         "GRASPING", "FOLLOWING", "CONTROL", "RELEASING", "ERROR"}) {
            RobotStateMachine r; s = healthy();
            if (wanted != "INIT") r.boot(s, 1);
            if (wanted != "INIT" && wanted != "INITIALIZING") finish(r);
            if (wanted != "INIT" && wanted != "INITIALIZING" && wanted != "READY") {
                r.request(Operation::enter_standby, s, 2);
                if (wanted != "HOMING") finish(r);
            }
            if (wanted == "GRASPING" || wanted == "FOLLOWING" || wanted == "CONTROL" || wanted == "RELEASING") {
                r.request(Operation::grasp_wheel, s, 3);
                if (wanted != "GRASPING") finish(r);
            }
            if (wanted == "CONTROL") r.request(Operation::start_control, s, 4);
            if (wanted == "RELEASING") r.request(Operation::leave_wheel, s, 4);
            if (wanted == "ERROR") r.fault("blocked");
            state(r, wanted.c_str());
            const auto old_generation = r.generation();
            if (wanted == "GRASPING") s.executor_idle = s.settled = false;
            const auto result = r.request(op, s, 5);
            if (wanted == "ERROR") {
                check(result == Reply::invalid_state, "ERROR accepted ordinary standby");
                continue;
            }
            check(result == (wanted == "STANDBY" ? Reply::completed : Reply::accepted), "standby request rejected");
            if (wanted == "STANDBY") { check(!r.takeTask(), "standby restarted motion"); continue; }
            if (wanted == "GRASPING") {
                check(r.generation() != old_generation && r.takeStop(), "active grasp not cancelled");
                r.done(old_generation, healthy(), 6);
                r.failed(old_generation, "stale completion");
                state(r, "RELEASING");
            }
            const auto generation = r.generation();
            auto task = r.takeTask(); check(bool(task), "return task missing");
            check(r.request(Operation::enter_standby, s, 7) == Reply::accepted &&
                  r.request(Operation::leave_wheel, s, 8) == Reply::accepted, "duplicate return rejected");
            check(r.generation() == generation && !r.takeTask(), "duplicate return restarted task");
            r.done(task->generation, healthy(), 9);
            if (wanted == "INIT" || wanted == "INITIALIZING") { state(r, "HOMING"); finish(r); }
            state(r, "STANDBY");
        }
        RobotStateMachine timed({10, 10, 10, 10}); timed.boot(healthy(), 1);
        check(timed.request(op, healthy(), 9) == Reply::accepted, "init standby rejected");
        timed.request(op, healthy(), 10);
        timed.supervise(healthy(), 11); state(timed, "ERROR"); // No deadline renewal.
        RobotStateMachine faulty; following(faulty); s = healthy(); s.fault = "real fault";
        check(faulty.request(op, s, 5) == Reply::invalid_state, "standby beat fault");
        state(faulty, "ERROR");
    }
    // Every non-emergency state has an emergency edge and no normal exit afterwards.
    for (const std::string wanted : {"INIT", "INITIALIZING", "READY", "HOMING", "STANDBY", "GRASPING", "FOLLOWING", "CONTROL", "RELEASING", "ERROR"}) {
        RobotStateMachine e; s = healthy();
        if (wanted != "INIT") e.boot(s, 1);
        if (wanted != "INIT" && wanted != "INITIALIZING") finish(e);
        if (wanted != "INIT" && wanted != "INITIALIZING" && wanted != "READY") {
            e.request(Operation::enter_standby, s, 2);
            if (wanted != "HOMING") finish(e);
        }
        if (wanted == "GRASPING" || wanted == "FOLLOWING" || wanted == "CONTROL" || wanted == "RELEASING") {
            e.request(Operation::grasp_wheel, s, 3);
            if (wanted != "GRASPING") finish(e);
        }
        if (wanted == "CONTROL") { e.request(Operation::start_control, s, 4); }
        if (wanted == "RELEASING") e.request(Operation::leave_wheel, s, 4);
        if (wanted == "ERROR") e.fault("fault");
        state(e, wanted.c_str());
        auto generation = e.generation(); e.emergency("hardware latch", FaultCode::emergency_brake); state(e, "EMERGENCY_STOP");
        check(e.takeBrake(), "no independent brake request"); e.emergency("again"); check(!e.takeBrake(), "brake repeated");
        for (auto op : {Operation::enter_standby,Operation::grasp_wheel,Operation::start_control,
                        Operation::exit_control,Operation::leave_wheel,Operation::reset_error})
            check(e.request(op, s, 5) == Reply::invalid_state, "emergency escaped");
        e.done(generation,s); e.fault("brake failure"); e.boot(s,6); state(e,"EMERGENCY_STOP");
        check(e.currentError() == "hardware latch" && e.lastError() == "hardware latch" &&
              e.currentErrorCode() == FaultCode::emergency_brake && e.lastErrorCode() == FaultCode::emergency_brake,
              "secondary fault or reset replaced original emergency diagnostic");
    }
    // The supervision snapshot must carry the same diagnostic even if it sees
    // the optical edge before the runtime's explicit EmergencyStop call.
    RobotStateMachine snapshot_emergency;
    s = healthy(); s.emergency_latched = true; s.emergency_known = false;
    s.emergency_reason = "Photoelectric X1=0"; s.emergency_code = FaultCode::emergency_brake;
    snapshot_emergency.boot(s, 1);
    check(snapshot_emergency.currentErrorCode() == FaultCode::emergency_brake &&
          snapshot_emergency.currentError() == s.emergency_reason, "snapshot lost emergency diagnostic");
    RobotStateMachine unknown; s = healthy(); s.emergency_known = false; unknown.boot(s,1);
    state(unknown,"EMERGENCY_STOP"); check(!unknown.takeTask(), "boot preceded latch evidence");
    check(unknown.currentErrorCode() == FaultCode::unmapped, "unknown emergency classified as physical brake");
    std::cout << "Robot state machine tests passed (no hardware)\n";
    return 0;
} catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
