#include "sim/simulation.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <optional>
#include <stdexcept>

namespace motor_stream {
namespace {
using Clock = std::chrono::steady_clock;

class Wire {
public:
    Wire(uint32_t baud, uint32_t delay, Injection injection, uint32_t fault_frame, bool forward)
        : baud_(baud), delay_(uint64_t(delay) * baud), injection_(injection), fault_frame_(fault_frame),
          forward_(forward) {}
    size_t write(const uint8_t* data, size_t n, uint64_t now) {
        if (cut_) return n;
        size_t used = 0;
        while (used < n && pending_.size() - count_ >= frame_size + 2) {
            const uint8_t byte = data[used++];
            building_[offset_] = byte;
            if (offset_ == 3) {
                const bool candidate = forward_ ? byte == uint8_t(Kind::Move) : byte == uint8_t(Kind::Status);
                inject_ = candidate && ++frames_ == fault_frame_;
            }
            if (offset_ < 3 && injection_ == Injection::DropStatus) {
                // Delay the sync and version until the kind of the response is known.
            } else if (injection_ == Injection::DropStatus) {
                if (!inject_) {
                    if (offset_ == 3) for (size_t i = 0; i < 3; ++i) enqueue(building_[i], now);
                    enqueue(byte, now);
                }
            } else {
                if (inject_ && offset_ == 15 && injection_ == Injection::InsertByte) enqueue(0xEF, now);
                if (!(inject_ && offset_ == 15 && injection_ == Injection::DropByte)) {
                    enqueue(inject_ && offset_ == 15 && injection_ == Injection::Corrupt ? byte ^ 1 : byte, now);
                }
            }
            if (++offset_ == frame_size) {
                if (inject_ && injection_ == Injection::Duplicate) {
                    for (const auto b : building_) enqueue(b, now);
                }
                if (inject_ && injection_ == Injection::StaleStatus && previous_valid_) {
                    for (const auto b : previous_) enqueue(b, now);
                }
                previous_ = building_;
                previous_valid_ = true;
                offset_ = 0;
                inject_ = false;
            }
        }
        return used;
    }
    size_t read(uint8_t* data, size_t n, uint64_t now) {
        size_t read = 0;
        const uint64_t time = now * baud_;
        while (read < n && count_ && pending_[head_].arrival <= time) {
            data[read++] = pending_[head_].value;
            head_ = (head_ + 1) % pending_.size();
            --count_;
            ++delivered_;
        }
        return read;
    }
    void cut() { cut_ = true; count_ = 0; }
    uint64_t delivered() const { return delivered_; }
private:
    struct Byte { uint64_t arrival; uint8_t value; };
    void enqueue(uint8_t b, uint64_t now) {
        departure_ = std::max(departure_, now * baud_) + 10000000; // 10 bit times
        pending_[(head_ + count_) % pending_.size()] = {departure_ + delay_, b};
        ++count_;
    }
    std::array<Byte, 512> pending_{};
    std::array<uint8_t, frame_size> building_{}, previous_{};
    size_t head_ = 0, count_ = 0, offset_ = 0;
    uint64_t departure_ = 0, delivered_ = 0;
    uint32_t baud_, frames_ = 0;
    uint64_t delay_;
    Injection injection_;
    uint32_t fault_frame_;
    bool forward_, inject_ = false, previous_valid_ = false, cut_ = false;
};

class Endpoint final : public ByteChannel {
public:
    Endpoint(Wire& in, Wire& out, size_t read_chunk, size_t write_chunk, const uint64_t& now)
        : in_(in), out_(out), read_chunk_(read_chunk), write_chunk_(write_chunk), now_(now) {}
    ptrdiff_t read(uint8_t* data, size_t size) override {
        return ptrdiff_t(in_.read(data, std::min(size, read_chunk_), now_));
    }
    ptrdiff_t write(const uint8_t* data, size_t size) override {
        return ptrdiff_t(out_.write(data, std::min(size, write_chunk_), now_));
    }
private:
    Wire& in_;
    Wire& out_;
    size_t read_chunk_, write_chunk_;
    const uint64_t& now_;
};

class SimMotor final : public Motor {
public:
    SimMotor(uint32_t duration, const Observer& observer) : duration_(duration), observer_(observer) {}
    bool start(const MotionCommand& c, uint32_t now) override {
        if (result_ == DriveResult::Running) return false;
        command_ = c;
        started_at_ = now;
        stop_ = false;
        result_ = DriveResult::Running;
        ++starts_;
        emit(DriveEvent::Start);
        return true;
    }
    void poll(uint32_t now) override {
        if (result_ != DriveResult::Running) return;
        if (stop_) {
            if (!stop_timed_) { stop_at_ = now; stop_timed_ = true; }
            if (uint32_t(now - stop_at_) < 1000) return;
            result_ = DriveResult::Interrupted;
            emit(DriveEvent::Interrupted);
        } else if (uint32_t(now - started_at_) >= duration_) {
            position_ += command_.steps;
            result_ = DriveResult::Completed;
            emit(DriveEvent::Complete);
        }
    }
    void request_stop() override { stop_ = true; stop_timed_ = false; }
    void power_loss() {
        if (result_ == DriveResult::Running) emit(DriveEvent::Interrupted);
        result_ = DriveResult::Idle;
    }
    DriveResult result() const override { return result_; }
    int64_t position() const override { return position_; }
    uint32_t starts() const { return starts_; }
private:
    void emit(DriveEvent event) const { if (observer_) observer_(event, starts_, command_, position_); }
    const uint32_t duration_;
    const Observer& observer_;
    MotionCommand command_{};
    DriveResult result_ = DriveResult::Idle;
    uint32_t started_at_ = 0, stop_at_ = 0, starts_ = 0;
    int64_t position_ = 0;
    bool stop_ = false, stop_timed_ = false;
};
}

SimResult simulate(CommandSource& source, const SenderSettings& config, const SimSettings& s,
                   const Observer& observer, const std::function<bool()>& cancelled) {
    if (!s.capacity || s.capacity > max_capacity || !s.baud || !s.tick_us ||
        !s.read_chunk || !s.write_chunk || s.tick_us >= s.receiver.timeout_us)
        throw std::invalid_argument("invalid simulation settings");
    const auto start = Clock::now();
    SimResult result;
    Sender sender(source, config);
    uint64_t now = 0, done_at = 0;
    bool cut = false, reset = false, recorded_done = false;
    const bool reverse_fault = s.injection == Injection::StaleStatus || s.injection == Injection::DropStatus;
    Wire forward(s.baud, s.forward_delay_us, reverse_fault ? Injection::None : s.injection, s.fault_frame, true);
    Wire backward(s.return_baud ? s.return_baud : s.baud, s.return_delay_us,
                  reverse_fault ? s.injection : Injection::None, s.fault_frame, false);
    Endpoint pc(backward, forward, s.read_chunk, s.write_chunk, now);
    Endpoint mcu(forward, backward, s.read_chunk, s.write_chunk, now);
    SimMotor motor(s.consume_us, observer);
    std::array<MotionCommand, max_capacity> storage{};
    std::optional<Receiver> receiver;
    auto settings = s.receiver;
    settings.enable_motion = true;
    receiver.emplace(storage.data(), s.capacity, motor, motor, settings);

    for (;; now += s.tick_us) {
        if (!cut && s.cut_us && now >= s.cut_us) { forward.cut(); backward.cut(); cut = true; }
        if (!reset && s.reset_us && now >= s.reset_us) {
            motor.power_loss();
            result.receiver = receiver->metrics();
            receiver.emplace(storage.data(), s.capacity, motor, motor, settings);
            reset = true;
        }
        sender.tick(pc, now, (s.abort_us && now >= s.abort_us) || (cancelled && cancelled()));
        const auto time = uint32_t(now);
        // Give the watchdog a turn before potentially accepting new input.
        receiver->tick(time);
        uint8_t bytes[64];
        const auto n = mcu.read(bytes, sizeof bytes);
        if (n) {
            const auto rx_start = Clock::now();
            for (ptrdiff_t i = 0; i < n; ++i) receiver->receive(bytes[i], time);
            const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - rx_start);
            result.max_host_rx_ns = std::max(result.max_host_rx_ns, uint64_t(elapsed.count()));
        }
        size_t available = 0;
        const auto* output = receiver->output(time, available);
        if (available) receiver->consume(size_t(mcu.write(output, available)));

        if (!sender.done()) continue;
        if (!recorded_done) { done_at = now; recorded_done = true; }
        const auto state = receiver->snapshot().state;
        if (sender.succeeded() || state == State::FaultStopped || state == State::Disarmed ||
            state == State::Finished || state == State::Ready ||
            now - done_at > uint64_t(settings.timeout_us) + 2000) break;
    }
    const auto after = receiver->metrics();
    result.receiver.discarded += after.discarded;
    result.receiver.duplicates += after.duplicates;
    for (size_t i = 0; i < error_count; ++i) result.receiver.errors[i] += after.errors[i];
    result.receiver.high_water = std::max(result.receiver.high_water, after.high_water);
    result.receiver.idle_count += after.idle_count;
    result.receiver.idle_us += after.idle_us;
    result.receiver.max_loop_us = std::max(result.receiver.max_loop_us, after.max_loop_us);
    result.final_status = receiver->snapshot();
    result.sender = sender.metrics();
    result.success = sender.succeeded();
    result.confirmed_stopped = sender.confirmed_stopped();
    result.diagnostic = sender.diagnostic();
    result.model_us = done_at;
    result.observed_us = now;
    result.forward_bytes = forward.delivered();
    result.return_bytes = backward.delivered();
    result.starts = motor.starts();
    result.position = motor.position();
    result.host_us = uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - start).count());
    return result;
}
}
