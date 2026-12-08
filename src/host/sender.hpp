#pragma once
#include "host/csv.hpp"

namespace motor_stream {
class ByteChannel {
public:
    virtual ~ByteChannel() = default;
    // Bytes transferred, zero for would-block, -1 for disconnect or I/O error.
    virtual ptrdiff_t read(uint8_t* data, size_t size) = 0;
    virtual ptrdiff_t write(const uint8_t* data, size_t size) = 0;
};
struct SenderSettings {
    uint32_t session = 1;
    uint16_t window = 32;
    uint64_t heartbeat_us = 200000;
    uint64_t timeout_us = 1000000;
    bool execute = false;
};
struct SenderMetrics {
    uint64_t tx_bytes = 0, rx_bytes = 0, window_wait_us = 0;
    uint32_t reserved = 0, sent = 0, stale_notices = 0;
    uint16_t max_outstanding = 0;
    uint32_t errors[error_count]{};
};
class Sender {
public:
    Sender(CommandSource& source, const SenderSettings& settings);
    void tick(ByteChannel& channel, uint64_t now, bool cancel = false);
    bool done() const { return phase_ == Phase::Done || phase_ == Phase::Failed; }
    bool succeeded() const { return phase_ == Phase::Done; }
    const std::string& diagnostic() const { return diagnostic_; }
    const SenderMetrics& metrics() const { return metrics_; }
    const Status& progress() const { return progress_; }
    bool confirmed_stopped() const { return confirmed_stopped_; }
private:
    enum class Phase { Hello, Arm, Stream, Reset, Aborting, Done, Failed };
    void handle(const Frame& frame, uint64_t now);
    void fail(std::string message, uint64_t now, bool can_abort = true);
    void queue(Kind kind, uint32_t seq = 0);
    void finish_wait(uint64_t now);
    void choose_output(uint64_t now);

    CommandSource& source_;
    SenderSettings config_;
    SenderMetrics metrics_;
    Parser parser_;
    Status progress_{};
    Phase phase_ = Phase::Hello;
    uint64_t last_rx_ = 0, last_heartbeat_ = 0, failure_at_ = 0, wait_started_ = 0;
    uint32_t last_notice_ = 0;
    bool started_ = false, control_sent_ = false, end_sent_ = false, waiting_ = false;
    bool confirmed_stopped_ = false;
    Kind writing_ = Kind::Hello;
    uint8_t tx_[frame_size]{};
    size_t offset_ = frame_size;
    std::string diagnostic_;
};
}
