#pragma once
#include "aviator/DataLink.hpp"
#include "aviator/FaultCode.hpp"
#include "runtime.hpp"
#include "transport.hpp"
#include <array>
#include <filesystem>

namespace aviator {
using Json = nlohmann::json;
using Joints = std::array<double, 14>;
// Shared client/server budget: settling, SDK pause/restart and result delivery.
inline constexpr uint64_t kImpedanceServiceDeadlineMs = 20000;
struct PhotoelectricEmergencyConfig {
    bool enabled = false;
    std::string publisher = "aviator_photoelectric", channel = "X1";
    uint64_t timeout_us = 500000;
};
struct MotionConfig {
    std::filesystem::path system, robot;
    std::string publish, subscribe, service, config_id;
    std::string flight_source = "JOYSTICK";
    bool auto_home = true; // Managed runtime startup; direct tools retain explicit motion.
    unsigned period_us = 10000, timeout_us = 50000, origin_timeout_us = 100000;
    PhotoelectricEmergencyConfig photoelectric;
};
MotionConfig loadMotionConfig(const std::filesystem::path& file);
struct WheelReference {
    double angle = 0, displacement = 0;
};
WheelReference loadInitialWheel(const std::filesystem::path& robot_file);
// ICD pitch in mm to model displacement: -80 -> 0, 0 -> -0.080, +70 -> -0.150 m.
double joystickWheelDisplacement(double pitch);
std::filesystem::path defaultSystemConfig();
Message motionMessage(Topic, const std::string& publisher, const std::string& session,
                      uint64_t sequence, bool valid = true);
void publishMessage(zmq::socket_t&, const Message&);
// Consumes the message even if encoding or sending fails.
void publishMessage(zmq::socket_t&, Message&&);
Json parseService(std::string_view); // Same size, depth, duplicate/numeric rules as bus JSON.
Json serviceRequest(const std::string& session, const std::string& operation,
                    const Json& parameters);
Json callService(zmq::context_t&, const MotionConfig&, const Json& request);

// Fixed capacity transport window. Only typed data crosses into the executor.
// Tick cursor, not wall-clock catch-up, is authoritative for both arms.
inline constexpr size_t servo_window_points = 81;
inline constexpr size_t servo_queue_points = 251; // 250 ms plus the shared starting sample.
inline constexpr size_t servo_history_ticks = 4;
struct TrajectoryWindow {
    bool streaming = false, finished = false;
    // Streaming first/total are cumulative 1 ms indices across rolling windows;
    // only finite, preplanned trajectories have a one-hour total-tick budget.
    uint64_t id = 0, first = 0, total = 0, count = 0, sequence = 0;
    uint64_t sample = 0, origin_sample = 0, start = 0;
    std::array<JointFrame, servo_window_points> frames{};
};
Json encodeWindow(const TrajectoryWindow&, const std::string& session, const std::string& epoch);
TrajectoryWindow decodeWindow(const Message&, const Joints& lower, const Joints& upper,
                              const Joints& max_velocity);
struct ServoCommand {
    ServoGoal goal;
    uint64_t id = 0, sequence = 0, sample = 0, origin_sample = 0;
};
Json encodeServo(const ServoCommand&, const std::string& session, const std::string& epoch);
ServoCommand decodeServo(const Message&);
struct DeviceState {
    Joints q{}, dq{}, target{};
    std::array<double, 14> tcp{}; // each side: x,y,z,qx,qy,qz,qw
    std::array<uint64_t, 2> sampled{};
    std::array<bool, 2> enabled{};
    uint64_t id = 0, cursor = 0, sequence = 0;
    double angle = 0, displacement = 0;
    double measured_angle = 0, measured_displacement = 0;
    bool locked = false, fault = false, stopping = false;
    bool servo_active = false, servo_stopped = false;
    uint64_t servo_input_sample = 0;
    bool impedance_switching = false;
    std::string impedance_profile = "default";
    std::string error;
    FaultCode error_code = FaultCode::none;
};
} // namespace aviator
