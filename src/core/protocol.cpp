#include "motor_stream/protocol.hpp"
#include <string.h>

namespace motor_stream {
namespace {
uint16_t get16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0] | (uint16_t(p[1]) << 8));
}
uint32_t get32(const uint8_t* p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
void put16(uint8_t* p, uint16_t v) {
    p[0] = uint8_t(v);
    p[1] = uint8_t(v >> 8);
}
void put32(uint8_t* p, uint32_t v) {
    for (unsigned i = 0; i < 4; ++i) p[i] = uint8_t(v >> (8 * i));
}
bool zeros(const uint8_t* p, size_t size) {
    for (size_t i = 0; i < size; ++i) if (p[i]) return false;
    return true;
}
}

uint16_t crc16(const uint8_t* data, size_t size) {
    uint16_t crc = 0xFFFF;
    while (size--) {
        crc ^= uint16_t(*data++) << 8;
        for (unsigned bit = 0; bit < 8; ++bit) {
            const uint16_t polynomial = (crc & 0x8000) ? 0x1021 : 0;
            crc = uint16_t(crc << 1) ^ polynomial;
        }
    }
    return crc;
}

void encode(const Frame& f, uint8_t* b) {
    b[0] = 0xAA;
    b[1] = 0x55;
    b[2] = 1;
    b[3] = uint8_t(f.kind);
    put32(b + 4, f.session);
    put32(b + 8, f.sequence);
    memcpy(b + 12, f.payload, 16);
    put16(b + 28, 0);
    put16(b + 30, crc16(b + 2, 28));
}

Error decode(const uint8_t* b, Frame& f) {
    if (b[0] != 0xAA || b[1] != 0x55) return Error::Format;
    if (crc16(b + 2, 28) != get16(b + 30)) return Error::Crc;
    if (b[2] != 1 || b[28] || b[29]) return Error::Format;
    f.kind = static_cast<Kind>(b[3]);
    f.session = get32(b + 4);
    f.sequence = get32(b + 8);
    memcpy(f.payload, b + 12, 16);
    const auto* p = f.payload;
    if (!f.session) return Error::Format;
    switch (f.kind) {
    case Kind::Hello: case Kind::StatusReq: case Kind::Abort: case Kind::Reset:
        return !f.sequence && zeros(p, 16) ? Error::None : Error::Format;
    case Kind::Arm:
        return !f.sequence && p[0] <= 1 && zeros(p + 1, 15) ? Error::None : Error::Format;
    case Kind::End:
        return f.sequence <= max_sequence && zeros(p, 16) ? Error::None : Error::Format;
    case Kind::Move:
        return f.sequence && f.sequence <= max_sequence && zeros(p + 12, 4) ? Error::None : Error::Format;
    case Kind::HelloAck: case Kind::Status: case Kind::Error:
        return f.sequence && p[12] <= uint8_t(State::FaultStopped) && p[13] < error_count &&
               ((f.kind == Kind::Error) == (p[13] != 0)) && zeros(p + 14, 2)
               ? Error::None : Error::Format;
    }
    return Error::Format;
}

Frame control(Kind kind, uint32_t session, uint32_t seq) {
    return {kind, session, seq, {}};
}
Frame move_frame(uint32_t session, uint32_t seq, const MotionCommand& c) {
    auto f = control(Kind::Move, session, seq);
    put32(f.payload, uint32_t(c.steps));
    put32(f.payload + 4, c.max_speed_sps);
    put32(f.payload + 8, c.accel_sps2);
    return f;
}
MotionCommand motion(const Frame& f) {
    const uint32_t bits = get32(f.payload);
    const int64_t value = bits <= uint32_t(INT32_MAX) ? int64_t(bits) : int64_t(bits) - 4294967296LL;
    return {int32_t(value), get32(f.payload + 4), get32(f.payload + 8)};
}
Frame status_frame(Kind kind, uint32_t session, uint32_t seq, const Status& s) {
    auto f = control(kind, session, seq);
    put32(f.payload, s.accepted);
    put32(f.payload + 4, s.completed);
    put16(f.payload + 8, s.capacity);
    put16(f.payload + 10, s.inflight);
    f.payload[12] = uint8_t(s.state);
    f.payload[13] = uint8_t(s.error);
    return f;
}
Status status(const Frame& f) {
    const auto* p = f.payload;
    return {get32(p), get32(p + 4), get16(p + 8), get16(p + 10),
            static_cast<State>(p[12]), static_cast<Error>(p[13])};
}
bool valid(const MotionCommand& c, const Limits& limits) {
    return c.steps && c.steps != INT32_MIN && c.max_speed_sps && c.accel_sps2 &&
           c.max_speed_sps <= max_exact_parameter && c.accel_sps2 <= max_exact_parameter &&
           c.max_speed_sps <= limits.speed && c.accel_sps2 <= limits.acceleration;
}
const char* error_name(Error e) {
    static const char* const names[] = {"NONE", "ABORTED", "CRC", "FORMAT", "RANGE", "ORDER",
        "OVERFLOW", "STATE", "SESSION", "TIMEOUT", "DRIVER", "SEQUENCE_LIMIT"};
    return names[uint8_t(e)];
}
const char* state_name(State s) {
    static const char* const names[] = {"DISARMED", "READY", "ARMED", "DRAINING", "FINISHED",
        "STOPPING", "FAULT_STOPPED"};
    return names[uint8_t(s)];
}

Parser::Result Parser::feed(uint8_t byte, motor_stream::Frame& f, Error& error) {
    if (size_ == 0 && byte != 0xAA) return Result::Pending;
    if (size_ == 1 && byte != 0x55) {
        size_ = byte == 0xAA ? 1 : 0;
        return Result::Pending;
    }
    bytes_[size_++] = byte;
    if (size_ < frame_size) return Result::Pending;
    error = decode(bytes_, f);
    size_ = 0;
    if (error == Error::None) return Result::Frame;
    for (size_t i = 1; i + 1 < frame_size; ++i) {
        if (bytes_[i] == 0xAA && bytes_[i + 1] == 0x55) {
            size_ = frame_size - i;
            memmove(bytes_, bytes_ + i, size_);
            break;
        }
    }
    if (!size_ && bytes_[frame_size - 1] == 0xAA) {
        bytes_[0] = 0xAA;
        size_ = 1;
    }
    return Result::Invalid;
}
}
