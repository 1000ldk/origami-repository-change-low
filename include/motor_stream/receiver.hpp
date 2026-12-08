#pragma once
#include "motor_stream/protocol.hpp"

namespace motor_stream {

enum class DriveResult { Idle, Running, Completed, Interrupted, Failed };
class Motor {
public:
    virtual ~Motor() {}
    virtual bool start(const MotionCommand& command, uint32_t now) = 0;
    virtual void poll(uint32_t now) = 0;
    virtual DriveResult result() const = 0;
    virtual void request_stop() = 0;
    virtual int64_t position() const = 0;
};

struct ReceiverSettings {
    Limits limits;
    uint32_t timeout_us = 1000000;
    uint32_t notice_us = 20000;
    bool enable_motion = false;
};
struct ReceiverMetrics {
    uint32_t discarded = 0;
    uint32_t duplicates = 0;
    uint32_t errors[error_count]{};
    uint16_t high_water = 0;
    uint32_t idle_count = 0;
    uint64_t idle_us = 0;
    uint32_t max_loop_us = 0;
    uint32_t max_receive_batch_us = 0;
};

class Receiver {
public:
    Receiver(MotionCommand* queue, uint16_t capacity, Motor& dummy, Motor& motor,
             const ReceiverSettings& config);
    void receive(uint8_t byte, uint32_t now);
    void tick(uint32_t now);
    // Caller consumes only the bytes accepted by the nonblocking transport.
    const uint8_t* output(uint32_t now, size_t& size);
    void consume(size_t size);
    void record_receive_batch(uint32_t elapsed);
    Status snapshot() const;
    const ReceiverMetrics& metrics() const { return metrics_; }
private:
    bool live() const;
    void process(const Frame& f, uint32_t now);
    void changed(uint32_t now);
    void reject(Error error, uint32_t now);
    void stop(Error error, uint32_t now);
    void begin_session(uint32_t session, uint32_t now);

    MotionCommand* queue_;
    const uint16_t capacity_;
    Motor& dummy_;
    Motor& motor_;
    Motor* drive_;
    ReceiverSettings config_;
    ReceiverMetrics metrics_;
    Parser parser_;
    uint16_t head_ = 0, count_ = 0;
    uint32_t session_ = 0, retired_ = 0, accepted_ = 0, completed_ = 0, notice_seq_ = 0;
    uint32_t last_input_ = 0, last_tick_ = 0, last_notice_ = 0;
    uint32_t dirty_since_ = 0, tx_since_ = 0, idle_since_ = 0;
    State state_ = State::Disarmed;
    Error fault_ = Error::None, reply_error_ = Error::None;
    bool active_ = false, mode_set_ = false, motion_ = false, seen_tick_ = false;
    bool idle_ = false, pending_ = false, hello_ = false, reset_ = false, tx_reset_ = false;
    uint8_t tx_[frame_size]{};
    size_t sent_ = frame_size;
};
}
