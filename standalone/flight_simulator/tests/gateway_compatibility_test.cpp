#include "rs422.hpp"
#include <nodes/flight_gateway/rs422.hpp>
#include <iostream>
#include <stdexcept>
#include <string>

namespace sim = flight_simulator::rs422;
namespace peer = flight_gateway::rs422;

void check(bool ok, const char* message) {
    if (!ok)
        throw std::runtime_error(message);
}

int main() try {
    check(sim::encode(sim::Downlink{}) == peer::encode(peer::Downlink{}), "neutral target differs");
    sim::Uplink startup;
    check(sim::encode(startup) == peer::encode(peer::Uplink{}), "default unavailable telemetry differs");
    check(sim::decode(peer::encode(peer::Uplink{}), startup), "gateway startup telemetry rejected");
    for (int raw = -32767; raw <= 32767; ++raw) {
        check(sim::decodeRoll(raw) == peer::decodeRoll(raw) &&
              sim::decodePitch(raw) == peer::decodePitch(raw), "command scaling differs");
        check(sim::decodeFeedbackRoll(raw) == peer::decodeFeedbackRoll(raw) &&
              sim::decodeFeedbackPitch(raw) == peer::decodeFeedbackPitch(raw), "feedback scaling differs");
    }

    // Simulator commands must be accepted by the actual gateway and dispatched once.
    for (uint8_t operation : {0x10, 0x20, 0x30, 0x40, 0x50, 0x60}) {
        sim::CommandSender sender;
        peer::CommandGate gate;
        check(sender.request(operation), "operation request rejected");
        unsigned dispatched = 0;
        for (unsigned i = 0; i < 10; ++i) {
            sim::Downlink input{uint8_t(252 + i), sender.next(), -32767, 32767};
            const auto wire = sim::encode(input);
            peer::Downlink decoded;
            check(peer::decode(wire, decoded), "gateway rejected simulator command");
            check(peer::encode(decoded) == wire, "downlink fields differ");
            const auto result = gate.update(decoded, i != 0, 1000000 + i * sim::period_us);
            check(result == (i == 4 ? operation : 0), "gateway command confirmation differs");
            dispatched += result != 0;
        }
        check(dispatched == 1 && sender.next() == 0, "operation did not finish after ten frames");
    }

    // Independently built gateway frames exercise every feedback field, including
    // emergency stop, without using the simulator's encoder.
    peer::Uplink feedback;
    feedback.counter = 255;
    feedback.selected = 1;
    feedback.communication = 2;
    feedback.operation = 0x60;
    feedback.roll_echo = -12345;
    feedback.pitch_echo = 2184;
    feedback.rear = 1;
    feedback.brake = 0;
    feedback.roll = -32767;
    feedback.pitch = 32767;
    feedback.joint_roll = 32767;
    feedback.joint_pitch = -32767;
    feedback.fault = 8201;
    feedback.last_fault = 1301;
    feedback.severity = 0x30;
    feedback.version = 0x0201;
    feedback.checksum = 0xabcd;
    for (unsigned state = 0; state < 256; ++state) {
        check(std::string(sim::stateName(state)) == peer::stateName(state), "shared state label differs");
        feedback.state = uint8_t(state);
        feedback.fault = state == 0xfe ? 0 : 8201;
        feedback.severity = state == 0xfe ? 0 : 0x30;
        const auto wire = peer::encode(feedback);
        sim::Uplink decoded;
        peer::Uplink peer_decoded;
        const bool accepted = peer::decode(wire, peer_decoded);
        check(sim::decode(wire, decoded) == accepted, "state acceptance differs");
        if (accepted)
            check(sim::encode(decoded) == wire, "uplink fields differ");
    }

    // The gateway now emits 8212 for unmapped Core diagnostics. The five Core
    // transport alarms remain simulator-only until the rest of ICD 1127 is adapted.
    const auto added = [](unsigned code) { return code >= 7202 && code <= 7206; };
    for (unsigned code = 0; code <= 0xffff; ++code)
        check(sim::knownFault(code) == (peer::knownFault(code) || added(code)), "unexpected dictionary difference");
    for (uint16_t code : {7202, 7203, 7204, 7205, 7206, 8212}) {
        feedback.state = 0x10; feedback.fault = code; feedback.last_fault = code; feedback.severity = 0x30;
        const auto wire = peer::encode(feedback);
        sim::Uplink decoded;
        check(sim::decode(wire, decoded) && sim::encode(decoded) == wire, "new alarm wire layout differs");
    }

    // Failed grasp -> recovery -> standby: an unmapped historical diagnostic
    // must not leave the UI stuck on the last accepted GRASPING frame.
    sim::Parser parser(true);
    for (uint8_t state : {0x13, 0x10, 0x14, 0x05}) {
        feedback.state = state;
        feedback.operation = state == 0x13 ? 0x20 : 0x60;
        feedback.fault = state == 0x10 ? 8212 : 0;
        feedback.last_fault = state == 0x13 ? 0 : 8212;
        feedback.severity = feedback.fault ? 0x30 : 0;
        const auto wire = peer::encode(feedback);
        const auto frames = parser.feed(wire.data(), wire.size());
        sim::Uplink decoded;
        check(frames.size() == 1 && sim::decode(frames.front(), decoded), "recovery feedback rejected");
        check(decoded.state == state && decoded.last_fault == feedback.last_fault &&
                  decoded.operation == feedback.operation, "recovery feedback remained stale");
    }
    check(parser.rejected == 0, "valid diagnostic frames counted as bad bytes");

    // Exhaust all diagnostic values independently against the actual gateway.
    for (bool history : {false, true}) {
        for (unsigned code = 0; code <= 0xffff; ++code) {
            feedback.state = peer::unknown_state;
            feedback.fault = history ? 0 : code;
            feedback.last_fault = history ? code : 0;
            feedback.severity = peer::unknown;
            const auto wire = peer::encode(feedback);
            sim::Uplink decoded;
            peer::Uplink peer_decoded;
            check(sim::decode(wire, decoded) == (peer::decode(wire, peer_decoded) || added(code)),
                  "diagnostic acceptance differs");
        }
    }

    // Compare field validation, including state, severity and every reserved byte.
    feedback.state = 7; feedback.fault = feedback.last_fault = 0; feedback.severity = 0;
    for (bool uplink : {false, true}) {
        const auto baseline = uplink ? peer::encode(feedback) : sim::encode(sim::Downlink{});
        for (size_t offset = 2; offset < baseline.size() - 1; ++offset) {
            // All states/grades and sentinels must match; only 7202..7206 are extensions.
            if (uplink && offset >= 17 && offset <= 20) continue;
            for (unsigned value = 0; value < 256; ++value) {
                auto wire = baseline;
                wire[offset] = uint8_t(value);
                wire.back() = peer::checksum(wire.data() + 2, wire.size() - 3);
                sim::Uplink su;
                peer::Uplink pu;
                sim::Downlink sd;
                peer::Downlink pd;
                const bool a = uplink ? sim::decode(wire, su) : sim::decode(wire, sd);
                const bool b = uplink ? peer::decode(wire, pu) : peer::decode(wire, pd);
                check(a == b, "field validation differs");
                if (a)
                    check((uplink ? sim::encode(su) : sim::encode(sd)) ==
                              (uplink ? peer::encode(pu) : peer::encode(pd)),
                          "decoded field layout differs");
            }
        }
    }
    std::cout << "PASS: current gateway layout/commands/feedback scaling/unknown telemetry and dictionary extensions\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
