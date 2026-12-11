#include "rs422.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace flight_simulator::rs422 {
namespace {
uint16_t u16(const Bytes& b, size_t p) { return uint16_t(b[p]) | uint16_t(b[p + 1]) << 8; }
int16_t i16(const Bytes& b, size_t p) {
    const auto v = u16(b, p);
    return static_cast<int16_t>(v <= 32767 ? int(v) : int(v) - 65536);
}
void put(Bytes& b, size_t p, uint16_t v) {
    b[p] = v & 255;
    b[p + 1] = v >> 8;
}
const std::array<const char*, 7> operations{{"", "enter_standby", "grasp_wheel", "start_control",
                                             "exit_control", "leave_wheel", "reset_error"}};
const std::array<std::pair<uint8_t, const char*>, 12> states{{{unknown_state, "UNKNOWN"},
                                                              {0xff, "EMERGENCY_STOP"},
                                                              {1, "INIT"},
                                                              {3, "READY"},
                                                              {5, "STANDBY"},
                                                              {7, "FOLLOWING"},
                                                              {8, "CONTROL"},
                                                              {0x10, "ERROR"},
                                                              {0x11, "INITIALIZING"},
                                                              {0x12, "HOMING"},
                                                              {0x13, "GRASPING"},
                                                              {0x14, "RELEASING"}}};
bool envelope(const Bytes& b, size_t n) {
    return b.size() == n && b[0] == 0xeb && b[1] == 0x90 &&
           b[n - 1] == checksum(b.data() + 2, n - 3);
}
} // namespace
uint8_t checksum(const uint8_t* p, size_t n) {
    unsigned sum = 0;
    for (size_t i = 0; i < n; ++i)
        sum += p[i];
    return uint8_t(sum);
}
const char* operationName(uint8_t c) {
    return c && c % 16 == 0 && c <= 0x60 ? operations[c / 16] : "";
}
uint8_t operationCode(const std::string& s) {
    for (unsigned i = 1; i < operations.size(); ++i)
        if (s == operations[i])
            return i * 16;
    return 0;
}
uint8_t stateCode(const std::string& s) {
    for (auto [v, n] : states)
        if (s == n)
            return v;
    throw std::invalid_argument("unsupported RS422 state: " + s);
}
const char* stateName(uint8_t c) {
    for (auto [v, n] : states)
        if (c == v)
            return n;
    return "UNKNOWN";
}
bool knownFault(uint16_t c) {
    if (!c)
        return true;
    const int cat = c / 1000, tail = c % 1000;
    return ((cat == 1 || cat == 2) && ((tail >= 201 && tail <= 206) || tail == 301)) ||
           ((cat == 3 || cat == 4) &&
            (tail == 101 || (tail >= 201 && tail <= 203) || tail == 301)) ||
           (cat == 5 && (tail == 101 || tail == 102 || tail == 301)) ||
           (cat == 6 && tail >= 301 && tail <= 303) ||
           (cat == 7 && ((tail >= 101 && tail <= 108) || (tail >= 202 && tail <= 206))) ||
           (cat == 8 && (tail == 1 || tail == 2 || (tail >= 201 && tail <= 208) ||
                         (tail >= 210 && tail <= 212)));
}
const char* faultName(uint16_t c) {
    switch (c) {
    case unknown_fault:
        return "未知 / unknown";
    case 7202:
        return "Core 状态反馈超时";
    case 7203:
        return "Core 状态数据明确无效";
    case 7204:
        return "Core 状态报文格式错误";
    case 7205:
        return "Core 运行状态值不支持";
    case 7206:
        return "Core 状态时间基准异常";
    case 8212:
        return "Core 诊断编码异常";
    default:
        return "";
    }
}
bool samePayload(const Downlink& a, const Downlink& b) {
    return a.operation == b.operation && a.roll == b.roll && a.pitch == b.pitch;
}
Bytes encode(const Downlink& f) {
    if ((f.operation && !*operationName(f.operation)) || f.roll == invalid_position ||
        f.pitch == invalid_position)
        throw std::invalid_argument("invalid RS422 downlink");
    Bytes b(downlink_size, 0); // Reserved bytes 8..30 are transmitted as zero.
    b[0] = 0xeb;
    b[1] = 0x90;
    b[2] = f.counter;
    b[3] = f.operation;
    put(b, 4, f.roll);
    put(b, 6, f.pitch);
    b[downlink_checksum_offset] = checksum(b.data() + 2, downlink_checksum_offset - 2);
    return b;
}
Bytes encode(const Uplink& f) {
    Bytes b(uplink_size, 0); // Reserved bytes 30..62 are transmitted as zero.
    b[0] = 0xeb;
    b[1] = 0x90;
    b[2] = f.counter;
    b[3] = f.selected;
    b[4] = f.communication;
    b[5] = f.operation;
    put(b, 6, f.roll_echo);
    put(b, 8, f.pitch_echo);
    b[10] = f.state;
    b[11] = f.rear;
    b[12] = f.brake;
    put(b, 13, f.roll);
    put(b, 15, f.pitch);
    put(b, 17, f.fault);
    put(b, 19, f.last_fault);
    b[21] = f.severity;
    put(b, 22, f.version);
    put(b, 24, f.checksum);
    put(b, 26, f.joint_roll);
    put(b, 28, f.joint_pitch);
    b[uplink_checksum_offset] = checksum(b.data() + 2, uplink_checksum_offset - 2);
    return b;
}
bool decode(const Bytes& b, Downlink& f) {
    if (!envelope(b, downlink_size))
        return false;
    Downlink v{b[2], b[3], i16(b, 4), i16(b, 6)};
    if ((v.operation && !*operationName(v.operation)) || v.roll == invalid_position ||
        v.pitch == invalid_position)
        return false;
    f = v;
    return true;
}
bool decode(const Bytes& b, Uplink& f) {
    if (!envelope(b, uplink_size))
        return false;
    if ((b[3] > 1 && b[3] != unknown) || b[4] > 3 || (b[5] && !*operationName(b[5])) ||
        std::none_of(states.begin(), states.end(),
                     [&](const auto& state) { return state.first == b[10]; }) ||
        (b[11] > 1 && b[11] != unknown) || (b[12] > 1 && b[12] != unknown) ||
        (b[21] != unknown && (b[21] > 0x40 || b[21] % 16)))
        return false;
    // Every int16 position is representable; -32768 is the explicit invalid sentinel.
    for (size_t p : {size_t(17), size_t(19)})
        if (!knownFault(u16(b, p)) && u16(b, p) != unknown_fault)
            return false;
    // Match gateway field validation: unknown state/fault/grade are independent.
    // Do not turn unavailable diagnostics into healthy values or reject fresh telemetry.
    f = {b[2],       b[3],  b[4],       b[5],       i16(b, 6),  i16(b, 8),
         b[10],      b[11], b[12],      i16(b, 13), i16(b, 15), u16(b, 17),
         u16(b, 19), b[21], u16(b, 22), u16(b, 24), i16(b, 26), i16(b, 28)};
    return true;
}
std::vector<Bytes> Parser::feed(const uint8_t* data, size_t n) {
    std::vector<Bytes> out;
    Bytes frame; // Contiguous scratch for the existing decoder; reused within this feed.
    for (size_t i = 0; i < n; ++i) {
        // The previous iteration leaves count_ < size_ <= buffer_.size().
        buffer_[(head_ + count_) % buffer_.size()] = data[i];
        ++count_;
        while (count_) {
            if (peek(0) != 0xeb || (count_ > 1 && peek(1) != 0x90)) {
                consume(1);
                ++rejected;
                continue;
            }
            if (count_ < size_)
                break;
            frame.resize(size_);
            for (size_t j = 0; j < size_; ++j)
                frame[j] = peek(j);
            Downlink down;
            Uplink up;
            if (size_ == downlink_size ? decode(frame, down) : decode(frame, up)) {
                out.push_back(frame);
                consume(size_);
            } else {
                consume(1);
                ++rejected;
            }
        }
    }
    return out;
}
bool CommandSender::request(uint8_t op) {
    if (!*operationName(op) || remaining_)
        return false;
    // Separate adjacent clicks of the same code with one idle frame.
    separator_ = last_emitted_ == op;
    operation_ = op;
    remaining_ = 10;
    return true;
}
uint8_t CommandSender::next() {
    if (separator_) {
        separator_ = false;
        return last_emitted_ = 0;
    }
    if (remaining_) {
        --remaining_;
        return last_emitted_ = operation_;
    }
    return last_emitted_ = 0;
}
} // namespace flight_simulator::rs422
