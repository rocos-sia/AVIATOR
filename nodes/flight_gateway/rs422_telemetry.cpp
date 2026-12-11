#include "rs422_runtime.hpp"
#include <cmath>
namespace flight_gateway {
namespace {
constexpr uint64_t photoelectric_reporting_timeout_us = 500000;
void wheelPosition(double angle, double displacement, int16_t& roll, int16_t& pitch) {
    using namespace aviator::wheel;
    const double r = aviator::wheel::roll(angle), p = aviator::wheel::pitch(displacement);
    // Only tolerate floating-point roundoff, never clip actual out-of-range measurements.
    if (std::isfinite(r) && std::abs(r) <= feedback_roll_limit_deg + 1e-9)
        roll = encodeFeedbackRoll(std::clamp(r, -feedback_roll_limit_deg, feedback_roll_limit_deg));
    if (std::isfinite(p) && p >= feedback_pitch_min_mm - 1e-9 && p <= feedback_pitch_max_mm + 1e-9)
        pitch = encodeFeedbackPitch(std::clamp(p, feedback_pitch_min_mm, feedback_pitch_max_mm));
}
aviator::InputPolicy cameraPolicy(std::string clock, const std::string& publisher) {
    aviator::InputPolicy p;
    p.topic = aviator::Topic::camera_detection;
    p.publisher_id = publisher;
    p.clock_id = std::move(clock);
    p.timeout_us = 100000;
    return p;
}
aviator::InputPolicy photoelectricPolicy(std::string clock, const std::string& publisher) {
    aviator::InputPolicy p;
    p.topic = aviator::Topic::photoelectric_state;
    p.publisher_id = publisher;
    p.clock_id = std::move(clock);
    p.timeout_us = photoelectric_reporting_timeout_us;
    return p;
}
} // namespace
PhotoelectricTelemetry::PhotoelectricTelemetry(std::string clock, std::string publisher)
    : publisher_(std::move(publisher)), guard_(photoelectricPolicy(std::move(clock), publisher_)) {}
bool PhotoelectricTelemetry::accept(const aviator::Message& message, uint64_t now) {
    if (message.topic != aviator::Topic::photoelectric_state ||
        message.header.publisher_id != publisher_ || !message.body.is_object() ||
        !message.body.contains("channel") || message.body["channel"] != "X1")
        return false;
    const auto reject = [&] {
        brake_ = rs422::unknown;
        invalid_since_.reset();
        return false;
    };
    std::string error;
    const bool previously_expired = guard_.expired(now);
    auto envelope = message;
    if (!message.header.valid) {
        // Invalid notifications intentionally retain an old (or zero) physical
        // sample time. Authenticate their clock/publisher/sequence as receipts;
        // never renew sample_ or treat their numeric value as a measurement.
        envelope.header.valid = true;
        envelope.header.sample_mono_us = now;
    }
    if (!guard_.accept(envelope, now, error))
        return reject();
    if (!message.header.valid) {
        // An invalid receipt cannot resurrect a value already lost to silence.
        if (previously_expired)
            brake_ = rs422::unknown;
        if (!invalid_since_)
            invalid_since_ = now;
        return false;
    }
    if (!message.header.sample_mono_us || message.header.sample_mono_us < sample_)
        return reject();
    const auto value = message.body.find("value");
    if (value == message.body.end() || !value->is_number_integer() || (*value != 0 && *value != 1))
        return reject();
    const int current = value->get<int>();
    if (message.header.sample_mono_us == sample_ && current != value_)
        return reject();
    sample_ = message.header.sample_mono_us;
    value_ = current;
    invalid_since_.reset();
    // Wire byte 12 is the logical trigger, not the raw electrical level.
    brake_ = current == 0 ? 0x01 : 0x00;
    return true;
}
void PhotoelectricTelemetry::populate(rs422::Uplink& up, uint64_t now) const {
    const bool invalid_expired =
        invalid_since_ &&
        (now < *invalid_since_ || now - *invalid_since_ >= photoelectric_reporting_timeout_us);
    up.brake = guard_.expired(now) || invalid_expired ? rs422::unknown : brake_;
}
CameraTelemetry::CameraTelemetry(std::string clock, std::string camera_id, std::string publisher)
    : camera_id_(std::move(camera_id)), publisher_(std::move(publisher)),
      guard_(cameraPolicy(std::move(clock), publisher_)) {}
bool CameraTelemetry::accept(const aviator::Message& message, uint64_t now) {
    if (message.topic != aviator::Topic::camera_detection ||
        message.header.publisher_id != publisher_ || !message.body.is_object() ||
        !message.body.contains("camera_id") || message.body["camera_id"] != camera_id_)
        return false;
    // A rejected observation from our source must not keep an older healthy value alive.
    roll_ = pitch_ = rs422::invalid_position;
    try {
        std::string error;
        auto envelope = message;
        envelope.header.valid = true;
        if (!guard_.accept(envelope, now, error) || message.header.sample_mono_us <= sample_)
            return false;
        sample_ = message.header.sample_mono_us;
        const auto& wheel = message.body.at("steering_wheel");
        if (!message.header.valid || wheel.at("valid") != true)
            return false;
        const auto& theta = wheel.at("theta_rad");
        const auto& travel = wheel.at("translation_along_axis_m");
        if (!theta.is_number() || !travel.is_number())
            return false;
        wheelPosition(-theta.get<double>(), -travel.get<double>() - .080, roll_, pitch_);
        return roll_ != rs422::invalid_position || pitch_ != rs422::invalid_position;
    } catch (const nlohmann::json::exception&) {
        return false;
    }
}
void CameraTelemetry::populate(rs422::Uplink& up, uint64_t now) const {
    up.roll = up.pitch = rs422::invalid_position;
    if (!guard_.expired(now)) {
        up.roll = roll_;
        up.pitch = pitch_;
    }
}
void populateTelemetry(rs422::Uplink& up, const aviator::Message& state, uint64_t now) {
    up.joint_roll = up.joint_pitch = rs422::invalid_position;
    if (!state.header.valid || now < state.header.sample_mono_us ||
        now - state.header.sample_mono_us >= 100000)
        return;
    try {
        const auto& sys = state.body.at("system");
        up.state = rs422::stateCode(sys.at("state").get<std::string>());
        const auto fault = [&](const char* key) {
            const auto v = sys.find(key);
            if (v == sys.end() || !v->is_number_integer() || *v < 0 || *v > 65535)
                return rs422::diagnostic_fault;
            const auto code = v->get<uint16_t>();
            return rs422::knownFault(code) ? code : rs422::diagnostic_fault;
        };
        up.fault = fault("current_error_code");
        up.last_fault = fault("last_error_code");
        // Preserve the actual Core state and a decodable alarm, including after
        // recovery when only the historical diagnostic remains unmapped.
        up.severity = up.fault ? uint8_t(((up.fault / 100) % 10 + 1) * 16) : 0;
        const auto fresh = [&](const nlohmann::json& item) {
            const auto t = item.at("sample_mono_us").get<uint64_t>();
            return item.at("valid") == true && t && t <= now && now - t < 100000;
        };
        // FK feedback has its own validity/time. Simulation wheel truth and commanded
        // wheel_reference are not joint measurements and cannot populate these bytes.
        if (state.body.contains("wheel_joint_measurement")) {
            try {
                const auto& m = state.body.at("wheel_joint_measurement");
                if (state.body.value("software_lock", false) && m.at("source") == "joint_fk" &&
                    fresh(m))
                    wheelPosition(m.at("angle").get<double>(), m.at("displacement").get<double>(),
                                  up.joint_roll, up.joint_pitch);
            } catch (const nlohmann::json::exception&) { /* Keep unrelated feedback available. */
            }
        }
        // Rear arrival stays at the fixed uplink value 0x00, independent of discrete inputs.
    } catch (const nlohmann::json::exception&) {
        // Malformed optional data cannot fabricate healthy measurements.
    }
}
} // namespace flight_gateway
