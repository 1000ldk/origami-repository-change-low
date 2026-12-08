#pragma once
#include <stddef.h>
#include <stdint.h>

namespace motor_stream {

constexpr size_t frame_size = 32;
constexpr uint32_t max_sequence = 0xFFFFFFFEUL;
constexpr uint16_t max_capacity = 1024;
constexpr uint32_t max_exact_parameter = 16777215;

struct MotionCommand {
    int32_t steps;
    uint32_t max_speed_sps;
    uint32_t accel_sps2;
};
struct Limits {
    uint32_t speed = 2000;
    uint32_t acceleration = 20000;
};
enum class Kind : uint8_t {
    Hello = 1, Arm, Move, End, StatusReq, Abort, Reset,
    HelloAck = 0x81, Status, Error
};
enum class State : uint8_t { Disarmed, Ready, Armed, Draining, Finished, Stopping, FaultStopped };
enum class Error : uint8_t {
    None, Aborted, Crc, Format, Range, Order, Overflow, State, Session, Timeout, Driver, SequenceLimit
};
constexpr size_t error_count = 12;

struct Frame {
    Kind kind;
    uint32_t session;
    uint32_t sequence;
    uint8_t payload[16];
};
struct Status {
    uint32_t accepted;
    uint32_t completed;
    uint16_t capacity;
    uint16_t inflight;
    State state;
    Error error;
};

uint16_t crc16(const uint8_t* data, size_t size);
void encode(const Frame& frame, uint8_t* bytes);
Error decode(const uint8_t* bytes, Frame& frame);
Frame control(Kind kind, uint32_t session, uint32_t seq = 0);
Frame move_frame(uint32_t session, uint32_t seq, const MotionCommand& command);
Frame status_frame(Kind kind, uint32_t session, uint32_t seq, const Status& status);
MotionCommand motion(const Frame& frame);
Status status(const Frame& frame);
bool valid(const MotionCommand& command, const Limits& limits);
const char* error_name(Error error);
const char* state_name(State state);

// Each input byte produces at most one frame or one invalid candidate.
class Parser {
public:
    enum class Result { Pending, Frame, Invalid };
    Result feed(uint8_t byte, motor_stream::Frame& frame, Error& error);
private:
    uint8_t bytes_[frame_size]{};
    size_t size_ = 0;
};

}
