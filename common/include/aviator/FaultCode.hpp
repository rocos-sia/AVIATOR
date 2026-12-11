#pragma once
#include <cstdint>
#include <stdexcept>
#include <string>

namespace aviator {
// Only assigned business codes belong here. Unmapped retains the legacy internal
// diagnostic until an agreed business code exists; the RS422 gateway emits 8212.
enum class FaultCode : std::uint16_t {
    none = 0,
    left_hand_feedback_timeout = 3101,
    left_hand_overtemperature = 3201,
    left_hand_overcurrent = 3203,
    left_hand_offline = 3301,
    right_hand_feedback_timeout = 4101,
    right_hand_overtemperature = 4201,
    right_hand_overcurrent = 4203,
    right_hand_offline = 4301,
    camera_detection_timeout = 5101,
    emergency_communication = 6301,
    emergency_brake = 6302,
    rs422_a_receive_timeout = 7101,
    rs422_b_receive_timeout = 7102,
    bus_communication = 7107,
    initialization_failed = 8202,
    standby_failed = 8203,
    grasp_failed = 8204,
    start_control_failed = 8205,
    exit_control_failed = 8206,
    release_failed = 8207,
    recovery_failed = 8208,
    inverse_kinematics_failed = 8210,
    trajectory_planning_failed = 8211,
    unmapped = 28673,
};

// Preserve the source diagnosis through worker futures, contextual wrappers and
// device feedback. Do not infer codes by matching translated error strings.
class CodedFault : public std::runtime_error {
  public:
    CodedFault(FaultCode code, const std::string& reason)
        : std::runtime_error(reason), code_(code) {}
    FaultCode code() const { return code_; }

  private:
    FaultCode code_;
};
inline FaultCode faultCode(const std::exception& error, FaultCode fallback = FaultCode::unmapped) {
    const auto* coded = dynamic_cast<const CodedFault*>(&error);
    return coded && coded->code() != FaultCode::none && coded->code() != FaultCode::unmapped
               ? coded->code()
               : fallback;
}
struct FaultDiagnostic {
    std::string reason;
    FaultCode code = FaultCode::unmapped;
};
} // namespace aviator
