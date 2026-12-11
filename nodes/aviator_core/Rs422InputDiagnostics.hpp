#pragma once
#include "aviator/FaultCode.hpp"
#include "runtime.hpp"

namespace aviator {
// Diagnostic evidence only: this guard must never renew the control-input lease.
// Invalid flight.command snapshots still contain the gateway's channel health.
class Rs422InputDiagnostics {
  public:
    explicit Rs422InputDiagnostics(InputPolicy policy) : guard_(std::move(policy)) {}
    void observe(const Message& message, std::uint64_t now) {
        if (!message.body.is_object() || !message.body.contains("source") ||
            message.body.at("source") != "FLIGHT")
            return;
        auto envelope = message;
        envelope.header.valid = true;
        std::string error;
        if (!guard_.accept(envelope, now, error))
            return;
        code_ = FaultCode::unmapped;
        try {
            const auto& observation = message.body.at("rs422");
            if (observation.at("format") != "aviator-downlink-32-v1")
                return;
            const auto& channels = observation.at("channels");
            if (!channels.is_array() || channels.size() != 2)
                return;
            bool healthy[2]{};
            for (unsigned i = 0; i < 2; ++i) {
                const auto& channel = channels.at(i);
                if (channel.at("channel") != (i ? "B" : "A") || !channel.at("healthy").is_boolean())
                    return;
                healthy[i] = channel.at("healthy").get<bool>();
            }
            // Match the wire's existing A-priority rule for simultaneous loss.
            if (!healthy[0])
                code_ = FaultCode::rs422_a_receive_timeout;
            else if (!healthy[1])
                code_ = FaultCode::rs422_b_receive_timeout;
        } catch (const nlohmann::json::exception&) { /* No usable channel evidence. */
        }
    }
    FaultCode faultCode(std::uint64_t now) const {
        return guard_.expired(now) ? FaultCode::unmapped : code_;
    }

  private:
    InputGuard guard_;
    FaultCode code_ = FaultCode::unmapped;
};
} // namespace aviator
