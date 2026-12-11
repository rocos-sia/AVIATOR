#include "HandControl.hpp"
#include "Logger.hpp"
#include <algorithm>
#include <cmath>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace aviator {
void HandControl::configure(const std::filesystem::path& path) {
    const auto root = YAML::LoadFile(path.string());
    const auto node = root["core_hand"];
    event_delivery_ = root["xcore_sdk_hand"] && root["xcore_sdk_hand"]["enabled"].as<bool>(true);
    enabled_ = node && node["enabled"].as<bool>(false);
    if (!enabled_)
        return;
    if (node["grasp_verification_config"]) {
        if (node["grasp_verification"])
            throw std::runtime_error(
                "Use only core_hand.grasp_verification_config; remove inline grasp_verification");
        const auto name = node["grasp_verification_config"].as<std::string>();
        if (name.empty())
            throw std::runtime_error("Empty core_hand.grasp_verification_config");
        const auto file = (path.parent_path() / name).lexically_normal();
        const auto settings = YAML::LoadFile(file.string())["grasp_verification"];
        if (!settings || !settings.IsMap())
            throw std::runtime_error(file.string() + ": missing grasp_verification map");
        for (const char* key : {"finger_count", "palm_points", "palm_sum", "palm_peak"})
            if (!settings[key])
                throw std::runtime_error(file.string() + ": missing grasp_verification." + key);
        grasp_verification_.configure(settings);
        Logger::info("Core grasp verification config={} thresholds={}", file.string(),
                     grasp_verification_.status().at("thresholds").dump());
    } else {
        // Compatibility for older system files; deployed profiles migrate to the external file.
        grasp_verification_.configure(node["grasp_verification"]);
    }
    publisher_ = node["publisher_id"].as<std::string>("inspire_hand");
    const int timeout = node["completion_timeout_ms"].as<int>(5000);
    const int feedback = node["feedback_timeout_ms"].as<int>(500);
    const int recovery = node["recovery_timeout_ms"].as<int>(3000);
    tolerance_ = node["open_tolerance"].as<double>(.03);
    startup_open_tolerance_ = node["startup_open_tolerance"].as<double>(.5);
    if (publisher_.empty() || timeout < 500 || timeout > 30000 || feedback < 200 ||
        feedback > 1000 || recovery < 1000 || recovery > 60000 || !std::isfinite(tolerance_) ||
        tolerance_ <= 0 || tolerance_ > 1.1 || !std::isfinite(startup_open_tolerance_) ||
        startup_open_tolerance_ < 0 || startup_open_tolerance_ > 1.0)
        throw std::runtime_error("Invalid core_hand timing/publisher/open_tolerance");
    timeout_ = uint64_t(timeout) * 1000;
    feedback_timeout_ = uint64_t(feedback) * 1000;
    recovery_timeout_ = uint64_t(recovery) * 1000;
    auto pose = [&](const YAML::Node& p, Pose& out) {
        for (int side = 0; side < 2; ++side) {
            const auto values = p[side ? "right" : "left"];
            if (!values.IsSequence() || values.size() != 6)
                throw std::runtime_error(
                    "core_hand pose requires left/right arrays of six normalized values");
            for (int j = 0; j < 6; ++j) {
                const auto value = values[j].as<double>();
                if (!std::isfinite(value) || value < 0 || value > 1)
                    throw std::runtime_error("core_hand positions must be in [0,1]");
                out[side][j] = value;
            }
        }
    };
    if (node["open"])
        pose(node["open"], open_);
    closing_start_ = open_; // Older configurations keep their original interpolation.
    if (node["closing_start"] && !node["closing_start"].IsNull())
        pose(node["closing_start"], closing_start_);
    if (node["close"] && !node["close"].IsNull()) {
        pose(node["close"], close_);
        has_close_ = true;
    }
}
void HandControl::request(bool close, uint64_t now) {
    grasp_verification_.reset();
    if (close && !has_close_)
        throw std::runtime_error("Missing core_hand.close: configure calibrated left/right "
                                 "normalized targets in system.yaml");
    active_ = true;
    revoking_ = delivery_ack_ = false;
    action_id_ = new_session_id();
    delivery_first_ = command_sequence_ + 1;
    delivery_started_ = now;
    synchronized_ = endpoint_ = endpoint_acknowledged_ = false;
    closing_ = close;
    target_ = close ? close_ : open_;
    requested_ = now;
    completion_started_ = now;
    first_sequence_ = command_sequence_ + 1;
    next_ = 0;
    accepted_at_ = 0;
    progress_at_ = progress_sequence_ = 0;
    acknowledged_ = false;
    opening_ack_ = false;
    error_.clear();
}
void HandControl::beginApproach(uint64_t now) {
    if (!has_close_)
        throw std::runtime_error("Missing core_hand.close for synchronized grasp");
    request(false, now);
    synchronized_ = true;
    closing_ = true;
}
void HandControl::approachProgress(const std::array<double, 2>& progress, uint64_t now) {
    if (!active_ || !synchronized_)
        throw std::runtime_error("No active synchronized hand trajectory");
    for (auto u : progress)
        if (!std::isfinite(u) || u < 0 || u > 1)
            throw std::runtime_error("Invalid hand trajectory progress");
    const auto previous_target = target_;
    for (int side = 0; side < 2; ++side)
        for (int j = 0; j < 6; ++j)
            // Zero progress also denotes the approach segment outside the closing range.
            // Only enter the configured starting pose once this hand begins closing.
            target_[side][j] =
                progress[side] == 0
                    ? open_[side][j]
                    : closing_start_[side][j] +
                          progress[side] * (close_[side][j] - closing_start_[side][j]);
    if (target_ != previous_target) {
        delivery_ack_ = false;
        delivery_first_ = command_sequence_ + 1;
        delivery_started_ = now;
    }
    if (!endpoint_ && progress[0] == 1 && progress[1] == 1) {
        endpoint_ = true;
        requested_ = now;
        completion_started_ = now;
        first_sequence_ = command_sequence_ + 1; // A partial-target ACK cannot complete the grasp.
        next_ = 0; // Publish the exact endpoint without waiting for the next 50 Hz slot.
    }
}
void HandControl::revoke() {
    if (grasp_verification_.failure().empty())
        grasp_verification_.reset();
    if (event_delivery_ && active_) {
        revoking_ = true;
        delivery_ack_ = false;
        delivery_first_ = command_sequence_ + 1;
        delivery_started_ = 0;
        next_ = 0;
    }
    active_ = false; // Protective revocation is not itself a new device fault.
}
void HandControl::emergencyStop() {
    emergency_stopped_ = true;
    revoke();
    revoking_ = false;
}
void HandControl::fail(const std::string& reason) {
    revoke();
    error_ = reason;
}
bool HandControl::fresh(uint64_t now) const { return valid_ && feedbackFresh(now); }
bool HandControl::feedbackFresh(uint64_t now) const {
    // Device validity does not determine whether command transport is alive.
    return feedback_timely_ && received_ && now >= received_ && now >= sample_ &&
           now - received_ < feedback_timeout_ && now - sample_ < feedback_timeout_;
}
std::string HandControl::messageFault(uint64_t now) const {
    // Message presence is independent of hand validity, ACKs and active targets.
    // Revoking motion on ERROR must not clear this fault before messages resume.
    const auto last = received_ ? received_ : monitor_started_;
    if (enabled_ && monitor_started_ && now > last && now - last > 1000000)
        return "hand.state message timeout (>1000 ms): publisher=" + publisher_;
    return {};
}
FaultDiagnostic HandControl::blockingDiagnostic(uint64_t now) const {
    if (auto error = messageFault(now); !error.empty())
        return {error, FaultCode::bus_communication};
    if (!enabled_ || !monitor_started_)
        return {};
    for (int side = 0; side < 2; ++side) {
        if (clear_failed_[side])
            return {std::string("Hand unavailable: ") + (side ? "right" : "left") +
                        " device error clear failed after 3 attempts",
                    health_codes_[side]};
        auto since = unhealthy_since_[side];
        // A fresh envelope must not keep old physical measurements alive.
        if (!since) {
            if (healthy_sample_[side] && now >= healthy_sample_[side] &&
                now - healthy_sample_[side] < feedback_timeout_)
                continue;
            since = healthy_sample_[side] ? healthy_sample_[side] + feedback_timeout_
                                          : monitor_started_;
        }
        if (now >= since && now - since >= recovery_timeout_)
            return {std::string("Hand unavailable: ") + (side ? "right" : "left") +
                        " recovery timeout (" + std::to_string(recovery_timeout_ / 1000) +
                        " ms): " +
                        (health_reason_[side].empty() ? "no fresh valid feedback"
                                                      : health_reason_[side]),
                    health_reason_[side].empty() ? (side ? FaultCode::right_hand_feedback_timeout
                                                         : FaultCode::left_hand_feedback_timeout)
                                                 : health_codes_[side]};
    }
    return {};
}
void HandControl::receive(const Message& m, uint64_t now, const std::string& core_session) {
    if (m.topic != Topic::hand_state || m.header.publisher_id != publisher_ ||
        m.header.clock_id != local_clock_id() || m.header.sample_mono_us > now ||
        now - m.header.sample_mono_us >= feedback_timeout_)
        return;
    const bool restarted = m.header.session_id != node_session_;
    if ((!restarted && m.header.sequence <= state_sequence_) ||
        (restarted && state_sequence_ && m.header.sample_mono_us <= sample_))
        return;
    try {
        // Validate before consuming the sequence or binding the feedback session.
        const bool readonly = m.body.at("feedback_only").get<bool>();
        const bool accepted = m.body.at("command_valid").get<bool>();
        const auto& ack = m.body.at("accepted_command");
        std::string publisher;
        uint64_t seq = 0, stamp = 0;
        if (!ack.is_null()) {
            publisher = ack.at("publisher_id").get<std::string>();
            seq = ack.at("sequence").get<uint64_t>();
            stamp = ack.at("sample_mono_us").get<uint64_t>();
        } else if (accepted)
            return; // A valid command must have an acknowledgement.
        // hold_control_error is historical, latched device diagnostics. It cannot
        // invalidate recovered measurements or prevent an open target completing.
        // Live validity, position, timestamps and command ACKs remain authoritative.
        bool valid = m.header.valid;
        bool timely = true;
        std::array<uint64_t, 2> healthy_samples{};
        std::array<std::string, 2> reasons{};
        std::array<FaultCode, 2> codes{FaultCode::unmapped, FaultCode::unmapped};
        std::array<bool, 2> clear_failed{};
        int index = 0;
        for (const char* side : {"left", "right"}) {
            const auto& hand = m.body.at("hands").at(side);
            bool clearing = false;
            if (hand.contains("error_recovery")) {
                const auto& recovery = hand.at("error_recovery");
                const auto phase = recovery.at("phase").get<std::string>();
                const auto& attempts = recovery.at("attempts");
                if (!attempts.is_number_integer() || attempts < 0 || attempts > 3 ||
                    recovery.at("max_attempts") != 3 ||
                    (phase != "idle" && phase != "clearing" && phase != "recovered" &&
                     phase != "failed") ||
                    (phase == "failed" && attempts != 3))
                    return;
                clear_failed[index] = phase == "failed";
                clearing = phase == "clearing";
                if (clearing || clear_failed[index])
                    valid = false;
            }
            if (hand.contains("release_writes_remaining")) {
                const auto& remaining = hand.at("release_writes_remaining");
                if (!remaining.is_number_integer() || remaining < 0 || remaining > 10)
                    return;
            }
            const bool side_valid = hand.at("valid").get<bool>();
            uint64_t sample = 0;
            if (!side_valid)
                valid = false;
            else {
                sample = hand.at("sample_mono_us").get<uint64_t>();
                if (!sample || sample > now || now - sample >= feedback_timeout_)
                    valid = timely = false;
                const auto values =
                    hand.at("drive_position_normalized").get<std::array<double, 6>>();
                for (auto v : values)
                    if (!std::isfinite(v) || v < 0 || v > 1)
                        return;
            }
            auto& reason = reasons[index];
            const auto status = hand.value("status", "");
            if (!side_valid || !hand.value("feedback_available", true) || !sample || sample > now ||
                now - sample >= feedback_timeout_)
                reason = "no fresh valid feedback";
            else if (status == "ERROR" || status == "OFFLINE" || status == "STALE")
                reason = "device status=" + status;
            else if (hand.value("error_code", 0) != 0)
                reason = "device error_code=" + hand.at("error_code").dump();
            // Use device fields, not the prose above, to identify a confirmed
            // offline hand or missing feedback. Vendor error bits remain unmapped.
            if (status == "OFFLINE")
                codes[index] = index ? FaultCode::right_hand_offline : FaultCode::left_hand_offline;
            else if (status != "ERROR" && hand.value("error_code", 0) == 0 &&
                     (!side_valid || !hand.value("feedback_available", true) || !sample ||
                      sample > now || now - sample >= feedback_timeout_ || status == "STALE"))
                codes[index] = index ? FaultCode::right_hand_feedback_timeout
                                     : FaultCode::left_hand_feedback_timeout;
            if (hand.contains("error_codes")) {
                const auto vendor_codes = hand.at("error_codes").get<std::vector<int>>();
                if (std::any_of(vendor_codes.begin(), vendor_codes.end(),
                                [](int code) { return code != 0; })) {
                    reason = "device error_codes=" + hand.at("error_codes").dump();
                    codes[index] = FaultCode::unmapped;
                    // RH56FTP register bits, also decoded by rh56ftp_node.py:
                    // 1=stall, 2=overtemperature, 4=overcurrent. Require all six
                    // channels and no unknown/motor/internal-communication bits.
                    // The scalar error_code is a maximum, not a bitwise aggregate.
                    int bits = 0;
                    for (int value : vendor_codes)
                        bits |= value;
                    if (vendor_codes.size() == 6 && bits > 0 && (bits & ~7) == 0) {
                        if (bits & 2)
                            codes[index] = index ? FaultCode::right_hand_overtemperature
                                                 : FaultCode::left_hand_overtemperature;
                        else if (bits & 5)
                            codes[index] = index ? FaultCode::right_hand_overcurrent
                                                 : FaultCode::left_hand_overcurrent;
                    }
                }
            }
            if (clearing)
                reason = "device error clearing in progress";
            if (clear_failed[index])
                reason = "device error clear failed after 3 attempts";
            if (reason.empty() && unhealthy_since_[index] && sample <= healthy_sample_[index])
                reason = "no newer healthy feedback";
            if (reason.empty())
                healthy_samples[index] = sample;
            ++index;
        }
        // An invalid aggregate may describe just one bad hand. Preserve the
        // healthy side's evidence and identify the side that actually failed.
        if (!m.header.valid && reasons[0].empty() && reasons[1].empty()) {
            reasons = {"hand.state invalid", "hand.state invalid"};
            healthy_samples = {};
        }
        // Commit health only after the entire message has been validated. New
        // commands, revocation, error-code changes and publisher restarts cannot
        // renew the recovery window; only fresh healthy measurements can.
        for (int side = 0; side < 2; ++side) {
            // Do not let a malformed/older or still-unhealthy report erase a
            // terminal result; require new healthy measurements to recover.
            const bool retain_clear_cause = (clear_failed_[side] || clear_failed[side]) &&
                                            !healthy_samples[side] &&
                                            codes[side] == FaultCode::unmapped;
            clear_failed_[side] =
                clear_failed[side] || (clear_failed_[side] && !healthy_samples[side]);
            if (healthy_samples[side]) {
                healthy_sample_[side] = healthy_samples[side];
                unhealthy_since_[side] = 0;
            } else if (!unhealthy_since_[side]) {
                const auto expired = healthy_sample_[side]
                                         ? healthy_sample_[side] + feedback_timeout_
                                         : monitor_started_;
                unhealthy_since_[side] = expired ? std::min(now, expired) : now;
            }
            health_reason_[side] = reasons[side];
            if (!retain_clear_cause)
                health_codes_[side] = codes[side];
        }
        // Give recovered measurements a full completion window without changing
        // the original target/ACK identity or replay checks.
        if (active_ && received_ && !valid_ && valid)
            completion_started_ = now;
        node_session_ = m.header.session_id;
        state_sequence_ = m.header.sequence;
        received_ = now;
        sample_ = m.header.sample_mono_us;
        valid_ = valid;
        feedback_timely_ = timely;
        body_ = m.body;
        const bool event_ack_match =
            event_delivery_ && !ack.is_null() && publisher == "aviator_core" &&
            ack.value("session_id", "") == core_session &&
            ack.value("control_epoch", "") == epoch_ && ack.value("action_id", "") == action_id_ &&
            seq >= delivery_first_ && seq <= command_sequence_;
        opening_ack_ = !readonly && accepted && !ack.is_null() && publisher == "aviator_core" &&
                       ack.value("session_id", "") == core_session &&
                       ack.value("control_epoch", "") == epoch_ &&
                       ack.value("action_id", "") == action_id_ && seq >= first_sequence_ &&
                       seq <= command_sequence_ && stamp >= requested_ && stamp <= now;
        if (event_ack_match && (revoking_ ? !accepted : accepted)) {
            delivery_ack_ = true;
            if (revoking_)
                revoking_ = false;
        }
        if (!active_)
            return;
        if (readonly) {
            fail("aviator_hand is feedback-only; restart it in control mode");
            return;
        }
        if (accepted && publisher != "aviator_core") {
            fail("aviator_hand bound to another publisher; restart aviator_hand and Core");
            return;
        }
        // Serial writes can complete near the 100 ms command deadline, before
        // the next 60 ms state publication. A newer completed ACK still proves
        // execution progress, even if command_valid has expired by publication.
        // Repeated ACKs never renew this timer. Completion below still requires
        // a live command ACK and the exact endpoint/position checks.
        if (publisher == "aviator_core" && seq >= first_sequence_ && seq <= command_sequence_ &&
            seq > progress_sequence_ && stamp >= requested_ && stamp <= now &&
            now - stamp < feedback_timeout_) {
            progress_sequence_ = seq;
            progress_at_ = now;
        }
        if (accepted && publisher == "aviator_core" && seq >= first_sequence_ &&
            seq <= command_sequence_ && stamp >= requested_ && stamp <= now &&
            (event_delivery_ ? event_ack_match : now - stamp < 100000)) {
            accepted_at_ = now;
            acknowledged_ = true;
            if (synchronized_ && endpoint_)
                endpoint_acknowledged_ = true;
        }
        const bool grasp_ack =
            !readonly && accepted && closing_ && (!synchronized_ || endpoint_) && !ack.is_null() &&
            publisher == "aviator_core" && ack.value("session_id", "") == core_session &&
            ack.value("control_epoch", "") == epoch_ && ack.value("action_id", "") == action_id_ &&
            seq >= first_sequence_ && seq <= command_sequence_ && stamp >= requested_ &&
            stamp <= now && (event_delivery_ || now - stamp < feedback_timeout_);
        grasp_verification_.observe(m, now, grasp_ack, reasons);
    } catch (const Json::exception&) {
        return;
    }
}
void HandControl::beginGraspVerification(uint64_t now) {
    if (!enabled_ || !active_ || !closing_ || !has_close_ || (synchronized_ && !endpoint_) ||
        failed())
        throw std::runtime_error(
            "Grasp verification unavailable: hand disabled or final close target missing; " +
            fault(now));
    grasp_verification_.begin(now, action_id_);
}
bool HandControl::complete(uint64_t now) const {
    if (!active_ || !acknowledged_ || !fresh(now) || now - accepted_at_ >= feedback_timeout_)
        return false;
    if (synchronized_ && (!endpoint_ || !endpoint_acknowledged_))
        return false;
    if (closing_)
        return true; // CAN write acknowledgement, never a claim of physical grasp.
    for (int side = 0; side < 2; ++side) {
        const auto& hand = body_.at("hands").at(side ? "right" : "left");
        // A reached pose cannot finish/revoke the ten-frame release early.
        if (hand.value("release_writes_remaining", 0) != 0)
            return false;
        if (hand.at("sample_mono_us").get<uint64_t>() < requested_)
            return false;
        const auto actual = hand.at("drive_position_normalized").get<std::array<double, 6>>();
        for (int j = 0; j < 6; ++j)
            if (std::abs(actual[j] - target_[side][j]) > tolerance_)
                return false;
    }
    return true;
}
FaultDiagnostic HandControl::openDiagnostic(uint64_t now) const {
    if (!enabled_ || !active_ || closing_ || synchronized_ || failed())
        return {"Hand opening unavailable: disabled, revoked, superseded or failed",
                FaultCode::unmapped};
    if (!opening_ack_ || !fresh(now))
        return {"Hand opening requires fresh feedback and acknowledgement of this session/action",
                FaultCode::unmapped};
    for (int side = 0; side < 2; ++side) {
        const std::string name = side ? "right" : "left";
        const auto& hand = body_.at("hands").at(name);
        const auto sample = hand.at("sample_mono_us").get<uint64_t>();
        if (!health_reason_[side].empty() || clear_failed_[side])
            return {name + " hand unhealthy: " + health_reason_[side], health_codes_[side]};
        if (sample <= requested_ || sample > now || now - sample >= feedback_timeout_)
            return {name + " hand opening feedback predates request or has expired",
                    side ? FaultCode::right_hand_feedback_timeout
                         : FaultCode::left_hand_feedback_timeout};
        if (hand.value("release_writes_remaining", 0) != 0)
            return {name + " hand release writes incomplete", FaultCode::unmapped};
        const auto actual = hand.at("drive_position_normalized").get<std::array<double, 6>>();
        for (int joint = 0; joint < 6; ++joint)
            if (std::abs(actual[joint] - open_[side][joint]) > startup_open_tolerance_)
                return {name + " hand not open: channel=" + std::to_string(joint) +
                            " actual=" + std::to_string(actual[joint]) +
                            " target=" + std::to_string(open_[side][joint]) +
                            " tolerance=" + std::to_string(startup_open_tolerance_),
                        FaultCode::unmapped};
    }
    return {};
}
std::string HandControl::fault(uint64_t now) const {
    if (!error_.empty())
        return error_;
    if (!active_)
        return {};
    const auto acknowledgement_at = event_delivery_ && delivery_ack_ ? accepted_at_ : progress_at_;
    if (progress_at_ && (!feedbackFresh(now) || now - acknowledgement_at >= feedback_timeout_))
        return "hand.state feedback/command acknowledgement expired";
    // Missing ACKs and a valid-but-unreached target remain failures. Invalid
    // measurements only prevent completion; they must not revoke publication.
    if (waitExpired(now) && (!acknowledged_ || valid_))
        return "Hand target timeout: check CAN, pose, feedback and publisher binding";
    return {};
}
bool HandControl::waitExpired(uint64_t now) const {
    return active_ && (!synchronized_ || endpoint_ || !progress_at_) && !complete(now) &&
           now >= completion_started_ && now - completion_started_ >= timeout_;
}
std::optional<Message> HandControl::command(uint64_t now, uint64_t heartbeat,
                                            const std::string& session) {
    if (emergency_stopped_)
        return {};
    if (!enabled_ || (!active_ && !revoking_))
        return {};
    if (!revoking_) {
        if (!heartbeat)
            fail("Core heartbeat missing");
        else if (now < heartbeat)
            fail("Core heartbeat clock order invalid: ahead_us=" + std::to_string(heartbeat - now));
        else if (now - heartbeat >= 100000)
            fail("Core heartbeat expired: age_us=" + std::to_string(now - heartbeat) +
                 " limit_us=100000");
        if (!active_ && !revoking_)
            return {};
    }
    if (event_delivery_) {
        if (delivery_ack_)
            return {};
        if (!delivery_started_)
            delivery_started_ = now;
        if (now - delivery_started_ >= timeout_)
            return {}; // bounded delivery retries
    }
    if (now < next_)
        return {};
    next_ = now + 20000; // Rate ceiling for changed targets and unacknowledged retries.
    auto m = motionMessage(Topic::hand_command, "aviator_core", session, ++command_sequence_);
    m.header.sample_mono_us = now;
    m.header.valid = !revoking_;
    m.body = {{"control_epoch", epoch_},
              {"mode", "NORMALIZED_POSITION"},
              {"origin",
               {{"publisher_id", "aviator_core"},
                {"session_id", session},
                {"sequence", command_sequence_},
                {"sample_mono_us", revoking_ ? now : heartbeat},
                {"clock_id", local_clock_id()}}}};
    // Streaming retries retain the ID; a new request can resume an equal paused target.
    m.body["action_id"] = action_id_;
    m.body["hold_after_motion"] =
        closing_; // Release keeps its position target; no automatic pause.
    for (int side = 0; side < 2; ++side)
        m.body["hands"][side ? "right" : "left"]["drive_position_normalized"] = target_[side];
    return m;
}
} // namespace aviator
