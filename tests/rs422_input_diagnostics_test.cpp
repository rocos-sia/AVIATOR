#include "Rs422InputDiagnostics.hpp"
#include <stdexcept>
#include <iostream>
using namespace aviator;
void check(bool ok, const char* why) { if (!ok) throw std::runtime_error(why); }
int main() {
    InputPolicy policy;
    policy.publisher_id = "flight_gateway";
    policy.clock_id = "clock";
    policy.source = "FLIGHT";
    policy.timeout_us = 100000;
    std::uint64_t now = 1000000;
    Message message;
    message.topic = Topic::flight_command;
    message.header = {"1.0", 1, 1, now, "clock", "flight_gateway", "session", true};
    message.body = {{"source", "FLIGHT"}, {"control", {{"roll_deg", 0}, {"pitch_mm", 0}}},
        {"rs422", {{"format", "aviator-downlink-32-v1"}, {"channels", nlohmann::json::array({
            {{"channel", "A"}, {"healthy", true}}, {{"channel", "B"}, {"healthy", true}}})}}}};
    for (unsigned mask = 0; mask < 4; ++mask) {
        Rs422InputDiagnostics diagnostics(policy);
        InputGuard control(policy);
        std::string error;
        auto m = message;
        check(control.accept(m, now, error), "initial control input");
        m.header.valid = false;
        m.header.sequence++;
        m.body["rs422"]["channels"][0]["healthy"] = !(mask & 1);
        m.body["rs422"]["channels"][1]["healthy"] = !(mask & 2);
        diagnostics.observe(m, now);
        const auto expected = mask & 1 ? FaultCode::rs422_a_receive_timeout :
            mask & 2 ? FaultCode::rs422_b_receive_timeout : FaultCode::unmapped;
        check(diagnostics.faultCode(now) == expected, "A/B timeout evidence and A priority");
        check(!control.accept(m, now, error) && control.expired(now), "diagnostics renewed control lease");
        check(diagnostics.faultCode(now + 100000) == FaultCode::unmapped, "stale evidence reused");
        // A fresh authenticated message without metadata supersedes old evidence.
        m.header.sequence++;
        m.body.erase("rs422");
        diagnostics.observe(m, now);
        check(diagnostics.faultCode(now) == FaultCode::unmapped, "missing evidence guessed a channel");
    }
    for (const char* variant : {"publisher", "clock", "source", "old", "future", "duplicate", "malformed"}) {
        Rs422InputDiagnostics diagnostics(policy);
        diagnostics.observe(message, now);
        auto m = message;
        m.header.valid = false;
        m.header.sequence++;
        m.body["rs422"]["channels"][0]["healthy"] = false;
        const std::string v = variant;
        if (v == "publisher") m.header.publisher_id = "other";
        if (v == "clock") m.header.clock_id = "other";
        if (v == "source") m.body["source"] = "JOYSTICK";
        if (v == "old") m.header.sample_mono_us = now - 100000;
        if (v == "future") m.header.sample_mono_us = now + 1;
        if (v == "duplicate") m.header.sequence = message.header.sequence;
        if (v == "malformed") m.body["rs422"]["channels"][1]["healthy"] = "false";
        diagnostics.observe(m, now);
        check(diagnostics.faultCode(now) == FaultCode::unmapped, "untrusted evidence classified as timeout");
    }
    std::cout << "RS422 timeout evidence never authorizes control; stale/malformed evidence rejected\n";
}
