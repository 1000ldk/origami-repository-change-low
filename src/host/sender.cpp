#include "host/sender.hpp"
#include <algorithm>
#include <utility>

namespace motor_stream {
Sender::Sender(CommandSource& source, const SenderSettings& settings) : source_(source), config_(settings) {
    if (!config_.window || config_.window > max_capacity || !config_.session ||
        !config_.heartbeat_us || config_.heartbeat_us >= config_.timeout_us) {
        fail("invalid sender settings", 0, false);
    }
}
void Sender::finish_wait(uint64_t now) {
    if (waiting_) metrics_.window_wait_us += now - wait_started_;
    waiting_ = false;
}
void Sender::fail(std::string message, uint64_t now, bool can_abort) {
    if (diagnostic_.empty()) diagnostic_ = std::move(message);
    finish_wait(now);
    if (!can_abort) phase_ = Phase::Failed;
    else if (phase_ != Phase::Aborting) {
        phase_ = Phase::Aborting;
        failure_at_ = now;
        control_sent_ = false;
        if (offset_ == 0) offset_ = frame_size;
    }
}
void Sender::queue(Kind kind, uint32_t seq) {
    auto f = control(kind, config_.session, seq);
    if (kind == Kind::Arm) f.payload[0] = config_.execute ? 1 : 0;
    encode(f, tx_);
    offset_ = 0;
    writing_ = kind;
}
void Sender::handle(const Frame& f, uint64_t now) {
    if (f.session != config_.session) {
        ++metrics_.errors[uint8_t(Error::Session)];
        fail("unexpected receiver session", now);
        return;
    }
    if (f.kind != Kind::HelloAck && f.kind != Kind::Status && f.kind != Kind::Error) {
        ++metrics_.errors[uint8_t(Error::Format)];
        fail("unexpected frame direction", now);
        return;
    }
    if (f.sequence <= last_notice_) {
        ++metrics_.stale_notices;
        return;
    }
    const auto s = status(f);
    const bool normal = s.state == State::Armed || s.state == State::Draining || s.state == State::Finished;
    if (s.completed > s.accepted || s.accepted > metrics_.reserved || !s.capacity ||
        s.capacity > max_capacity || s.inflight > s.capacity ||
        (progress_.capacity && s.capacity != progress_.capacity) ||
        s.accepted < progress_.accepted || s.completed < progress_.completed ||
        (normal && s.inflight != uint64_t(s.accepted) - s.completed) ||
        (s.state == State::Finished && (s.inflight || s.completed != metrics_.sent))) {
        ++metrics_.errors[uint8_t(Error::Format)];
        fail("invalid receiver counters", now);
        return;
    }
    last_rx_ = now;
    last_notice_ = f.sequence;
    progress_ = s;
    if (s.error != Error::None) {
        const auto code = uint8_t(s.error);
        if (!metrics_.errors[code]) ++metrics_.errors[code];
        fail(std::string("receiver: ") + error_name(s.error), now);
    }
    if (phase_ == Phase::Aborting) {
        if (s.state == State::FaultStopped && !s.inflight) {
            confirmed_stopped_ = true;
            phase_ = Phase::Failed;
        }
        return;
    }
    if (phase_ == Phase::Hello) {
        if (f.kind == Kind::HelloAck && s.state == State::Ready && !s.accepted && !s.inflight && control_sent_) {
            phase_ = Phase::Arm;
            control_sent_ = false;
        } else fail("invalid HELLO acknowledgement", now);
    } else if (phase_ == Phase::Arm) {
        if (s.state == State::Armed && control_sent_ && !s.accepted && !s.inflight) {
            phase_ = Phase::Stream;
        } else if (s.state != State::Ready) fail("invalid ARM acknowledgement", now);
    } else if (phase_ == Phase::Stream) {
        if (end_sent_ && s.state == State::Finished && s.completed == metrics_.reserved) {
            confirmed_stopped_ = true;
            phase_ = Phase::Reset;
            control_sent_ = false;
        } else if (s.state != State::Armed && !(end_sent_ && s.state == State::Draining)) {
            fail("unexpected receiver state", now);
        }
    } else if (phase_ == Phase::Reset) {
        if (s.state == State::Disarmed && control_sent_ && !s.inflight) phase_ = Phase::Done;
        else if (s.state != State::Finished) fail("invalid RESET acknowledgement", now);
    }
}
void Sender::choose_output(uint64_t now) {
    if (phase_ == Phase::Aborting) {
        if (!control_sent_) queue(Kind::Abort);
        else if (now - last_heartbeat_ >= config_.heartbeat_us) queue(Kind::StatusReq);
        return;
    }
    if (!control_sent_) {
        if (phase_ == Phase::Hello) { queue(Kind::Hello); return; }
        if (phase_ == Phase::Arm) { queue(Kind::Arm); return; }
        if (phase_ == Phase::Reset) { queue(Kind::Reset); return; }
    }
    if (now - last_heartbeat_ >= config_.heartbeat_us) {
        queue(Kind::StatusReq);
        return;
    }
    if (phase_ != Phase::Stream || end_sent_) return;
    const uint64_t outstanding = uint64_t(metrics_.reserved) - progress_.completed;
    if (outstanding >= std::min(config_.window, progress_.capacity)) {
        if (!waiting_) wait_started_ = now;
        waiting_ = true;
        return;
    }
    finish_wait(now);
    MotionCommand command{};
    switch (source_.next(command)) {
    case ReadResult::Invalid:
        fail(source_.diagnostic(), now);
        return;
    case ReadResult::End:
        queue(Kind::End, metrics_.reserved);
        return;
    case ReadResult::Skip:
        return;
    case ReadResult::Command:
        if (metrics_.reserved == max_sequence) {
            ++metrics_.errors[uint8_t(Error::SequenceLimit)];
            fail("MOVE sequence limit reached", now);
            return;
        }
        ++metrics_.reserved;
        metrics_.max_outstanding = std::max(metrics_.max_outstanding, uint16_t(outstanding + 1));
        writing_ = Kind::Move;
        encode(move_frame(config_.session, metrics_.reserved, command), tx_);
        offset_ = 0;
        return;
    }
}
void Sender::tick(ByteChannel& channel, uint64_t now, bool cancel) {
    if (done()) return;
    if (!started_) {
        started_ = true;
        last_rx_ = last_heartbeat_ = now;
    }
    if (cancel) fail("interrupted by user", now);
    uint8_t input[128];
    const auto read = channel.read(input, sizeof input);
    if (read < 0) { fail("serial/transport read failed", now, false); return; }
    metrics_.rx_bytes += uint64_t(read);
    for (ptrdiff_t i = 0; i < read; ++i) {
        Frame f{};
        Error e = Error::None;
        const auto result = parser_.feed(input[i], f, e);
        if (result == Parser::Result::Invalid) {
            ++metrics_.errors[uint8_t(e)];
            fail(std::string("invalid response: ") + error_name(e), now);
        } else if (result == Parser::Result::Frame) handle(f, now);
        if (done()) return;
    }
    if (phase_ != Phase::Aborting && now - last_rx_ >= config_.timeout_us) {
        ++metrics_.errors[uint8_t(Error::Timeout)];
        fail("receiver response timeout", now);
    }
    if (phase_ == Phase::Aborting && now - failure_at_ >= config_.timeout_us) {
        phase_ = Phase::Failed;
        return;
    }
    if (offset_ == frame_size) choose_output(now);
    if (offset_ == frame_size) return;
    const auto written = channel.write(tx_ + offset_, frame_size - offset_);
    if (written < 0) { fail("serial/transport write failed", now, false); return; }
    offset_ += size_t(written);
    metrics_.tx_bytes += uint64_t(written);
    if (offset_ != frame_size) return;
    switch (writing_) {
    case Kind::Hello: case Kind::Arm: case Kind::Reset: case Kind::Abort:
        if (phase_ != Phase::Aborting || writing_ == Kind::Abort) control_sent_ = true;
        break;
    case Kind::Move: ++metrics_.sent; break;
    case Kind::End: end_sent_ = true; break;
    default: break;
    }
    if (writing_ == Kind::StatusReq) last_heartbeat_ = now;
}
}
