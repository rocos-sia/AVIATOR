#include "DeviceServo.hpp"
#include "Logger.hpp"
#include "aviator/GraspTools.hpp"
#include "aviator/backend.hpp"
#include "device_server.hpp"
#include "rokae_sdk.hpp"
#include <cmath>
using namespace aviator;
namespace {
volatile std::sig_atomic_t interrupted = 0;
void signalHandler(int) { interrupted = 1; }
void require(bool ok, const std::string& why) {
    if (!ok)
        throw std::runtime_error(why);
}
pinocchio::SE3 frame(const YAML::Node& n) {
    auto p = n["position"].as<std::vector<double>>(), q = n["quaternion"].as<std::vector<double>>();
    require(p.size() == 3 && q.size() == 4, "Invalid wxyz pose");
    for (double value : p)
        require(std::isfinite(value), "Invalid pose translation");
    Eigen::Quaterniond rotation(q[0], q[1], q[2], q[3]);
    require(std::isfinite(rotation.norm()) && std::abs(rotation.norm() - 1) < 1e-6,
            "Invalid quaternion");
    return {rotation, Eigen::Vector3d(p[0], p[1], p[2])};
}
} // namespace
int main(int argc, char** argv) try {
    // waitTick() logs on the executor that refreshes arm feedback. Disk/pipe
    // backpressure must not stall that executor and expire Core's watchdog.
    Logger::configureControl();
    auto file = defaultSystemConfig();
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help") {
            aviator::Logger::info("manipulator [--config system.yaml]\nRokae arms start disabled; "
                                  "hands run in xCoreSDK_hand.");
            return 0;
        }
        if (arg == "--config" && i + 1 < argc)
            file = argv[++i];
        else
            throw std::runtime_error("Unknown or incomplete option: " + arg);
    }
    const auto config = loadMotionConfig(file);
    const DeviceSettings settings(config);
    auto path = [&](const char* key) { return settings.path(key); };
    auto g = YAML::LoadFile(path("grasp").string());
    GraspGeometry geometry;
    for (int side = 0; side < 2; ++side)
        geometry.tools[side] = frame(toolFrameConfig(g, side));
    geometry.wheel_origin = frame(g["wheel_origin"]);
    geometry.handles[0] = frame(g["left"]);
    geometry.handles[1] = frame(g["right"]);
    RokaeConfig rk;
    rk.hold_speed = settings.robot["joint_speed"].as<double>(1.9);
    rk.hold_acceleration = settings.robot["joint_acceleration"].as<double>(.2);
    rk.hold_jerk = settings.robot["joint_jerk"].as<double>(1.0);
    rk.impedance_hold_duration = settings.robot["impedance_hold_duration"].as<double>(.5);
    auto r = settings.robot["rokae"];
    if (r["calibrate_on_unlocked_reset"])
        rk.calibrate_on_unlocked_reset = r["calibrate_on_unlocked_reset"].as<bool>();
    rk.grasp_mode = r["grasp_mode"].as<std::string>();
    rk.left_ip = r["left_ip"].as<std::string>();
    rk.right_ip = r["right_ip"].as<std::string>();
    rk.left_local_ip = r["left_local_ip"].as<std::string>();
    rk.right_local_ip = r["right_local_ip"].as<std::string>();
    auto stiffness = r["joint_stiffness"].as<std::vector<double>>();
    require(stiffness.size() == 7, "Seven stiffness values required");
    std::copy(stiffness.begin(), stiffness.end(), rk.joint_stiffness.begin());

    Logger::info("Manipulator starting config={} left_ip={} right_ip={} grasp_mode={} (disabled)",
                 file.string(), rk.left_ip, rk.right_ip, rk.grasp_mode);
    auto device = makeRokaeDataLink(path("urdf").string(), rk, geometry);
    device->setWheelReference(settings.initial_wheel.angle, settings.initial_wheel.displacement);
    std::signal(SIGINT, signalHandler);
    std::signal(SIGTERM, signalHandler);
    DeviceServerOptions options;
    configureDeviceServo(options, settings);
    const int result = runDeviceServer(*device, config, settings, options, interrupted);
    Logger::info("Manipulator stopped result={}", result);
    return result;
} catch (const std::exception& e) {
    aviator::Logger::error("manipulator: {}", e.what());
    return 1;
}
