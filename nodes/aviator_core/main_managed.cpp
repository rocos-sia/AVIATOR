#include "HandControl.hpp"
#include "Logger.hpp"
#include "StateMachineRuntime.hpp"
namespace {
volatile std::sig_atomic_t interrupted = 0;
void interrupt(int) { interrupted = 1; }
} // namespace
int main(int argc, char** argv) try {
    // stdout may be a disk file or a backpressured pipe. Keep its writes off
    // the owner/servo threads that refresh the 100/200 ms watchdogs.
    aviator::Logger::configureControl();
    auto config = aviator::defaultSystemConfig();
    aviator::ManagedGatewayOptions gateway;
    gateway.enabled = true;
    bool check_config = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc)
            config = argv[++i];
        else if (arg == "--check-config")
            check_config = true;
        else if (arg == "--flight-gateway")
            gateway.enabled = true;
        else if (arg == "--console")
            gateway.enabled = false;
        else if (arg == "--gateway-session" && i + 1 < argc)
            gateway.session = argv[++i];
        else if (arg == "--operation-service" && i + 1 < argc)
            gateway.endpoint = argv[++i];
        else if (arg == "--help") {
            aviator::Logger::info(
                "aviator_core_managed [--config system.yaml] [--check-config]\n"
                "--check-config validates Core hand configuration without connecting to devices.\n"
                "Default: Gateway buttons + flight.command; guards use device feedback and input "
                "freshness.\n"
                "Advanced: --console | --gateway-session <ignored> | --operation-service "
                "tcp://127.0.0.1:5559\n"
                "Session pinning is disabled; publisher, freshness and request checks remain.\n"
                "Six operations through Aviator's FSM; this entry CAN operate configured devices.\n"
                "Use aviator_core_sml for device-free tests. No safety evidence file is required.");
            return 0;
        } else
            throw std::runtime_error("Unknown or incomplete option: " + arg);
    }
    if (!gateway.enabled &&
        (!gateway.session.empty() || gateway.endpoint != "tcp://127.0.0.1:5559"))
        throw std::runtime_error("Gateway options cannot be used with --console");
    if (check_config) {
        aviator::HandControl hand;
        hand.configure(config);
        aviator::Logger::info("Core hand configuration OK");
        return 0;
    }
    std::signal(SIGINT, interrupt);
    std::signal(SIGTERM, interrupt);
    return aviator::runStateMachine(aviator::loadMotionConfig(config), interrupted, gateway);
} catch (const std::exception& e) {
    aviator::Logger::error("Error: {}", e.what());
    return 1;
}
