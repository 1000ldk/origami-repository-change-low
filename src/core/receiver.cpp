#include "motor_stream/receiver.hpp"

namespace motor_stream {

Receiver::Receiver(MotionCommand* queue, uint16_t capacity, Motor& dummy, Motor& motor,
                   const ReceiverSettings& config)
    : queue_(queue), capacity_(queue && capacity <= max_capacity ? capacity : 0),
      dummy_(dummy), motor_(motor), drive_(&dummy), config_(config) {}

bool Receiver::live() const {
    return state_ == State::Armed || state_ == State::Draining;
}
Status Receiver::snapshot() const {
    return {accepted_, completed_, capacity_, count_, state_, fault_};
}
void Receiver::changed(uint32_t now) {
    if (!pending_) dirty_since_ = now;
    pending_ = true;
}
void Receiver::begin_session(uint32_t session, uint32_t now) {
    session_ = session;
    state_ = State::Ready;
    head_ = count_ = 0;
    accepted_ = completed_ = notice_seq_ = 0;
    fault_ = reply_error_ = Error::None;
    active_ = mode_set_ = motion_ = idle_ = false;
    last_input_ = now;
    hello_ = true;
    changed(now);
}
void Receiver::stop(Error error, uint32_t now) {
    if (state_ == State::Stopping || state_ == State::FaultStopped) return;
    fault_ = error;
    idle_ = false;
    const uint16_t retained = active_ ? 1 : 0;
    metrics_.discarded += count_ - retained;
    count_ = retained;
    state_ = State::Stopping;
    if (active_) drive_->request_stop();
    changed(now);
}
void Receiver::reject(Error error, uint32_t now) {
    ++metrics_.errors[uint8_t(error)];
    if (live()) stop(error, now);
    else if (session_) {
        if (reply_error_ == Error::None) reply_error_ = error;
        changed(now);
    }
}

void Receiver::receive(uint8_t byte, uint32_t now) {
    Frame f{};
    Error error = Error::None;
    const auto result = parser_.feed(byte, f, error);
    if (result == Parser::Result::Invalid) reject(error, now);
    if (result == Parser::Result::Frame) process(f, now);
}

void Receiver::process(const Frame& f, uint32_t now) {
    if (reset_ || !capacity_) return;
    if (!session_) {
        if (f.kind == Kind::Hello && f.session != retired_) begin_session(f.session, now);
        return;
    }
    if (f.session != session_) {
        reject(Error::Session, now);
        return;
    }
    switch (f.kind) {
    case Kind::Hello:
        if (state_ == State::Ready && fault_ == Error::None) hello_ = true;
        break;
    case Kind::Arm: {
        const bool execute = f.payload[0] == 1;
        if (mode_set_ && motion_ == execute) break;
        if (state_ != State::Ready || (execute && !config_.enable_motion)) {
            reject(Error::State, now);
            return;
        }
        mode_set_ = true;
        motion_ = execute;
        drive_ = motion_ ? &motor_ : &dummy_;
        state_ = State::Armed;
        break;
    }
    case Kind::Move: {
        if (f.sequence <= accepted_) {
            ++metrics_.duplicates;
            break;
        }
        if (state_ != State::Armed) { reject(Error::State, now); return; }
        if (uint64_t(f.sequence) != uint64_t(accepted_) + 1) { reject(Error::Order, now); return; }
        const auto command = motion(f);
        if (!valid(command, config_.limits)) { reject(Error::Range, now); return; }
        if (count_ == capacity_) { reject(Error::Overflow, now); return; }
        if (idle_) {
            metrics_.idle_us += uint32_t(now - idle_since_);
            ++metrics_.idle_count;
            idle_ = false;
        }
        queue_[(head_ + count_) % capacity_] = command;
        accepted_ = f.sequence;
        ++count_;
        if (count_ > metrics_.high_water) metrics_.high_water = count_;
        break;
    }
    case Kind::End:
        if (!live() && state_ != State::Finished) { reject(Error::State, now); return; }
        if (f.sequence != accepted_) { reject(Error::Order, now); return; }
        if (state_ == State::Armed) state_ = State::Draining;
        idle_ = false;
        break;
    case Kind::StatusReq:
        break;
    case Kind::Abort:
        if (live() || state_ == State::Ready) {
            ++metrics_.errors[uint8_t(Error::Aborted)];
            stop(Error::Aborted, now);
        } else if (state_ != State::Stopping && state_ != State::FaultStopped) {
            reject(Error::State, now);
            return;
        }
        break;
    case Kind::Reset:
        if (active_ || (state_ != State::Ready && state_ != State::Finished && state_ != State::FaultStopped)) {
            reject(Error::State, now);
            return;
        }
        reset_ = true;
        break;
    default:
        reject(Error::Format, now);
        return;
    }
    last_input_ = now;
    changed(now);
}

void Receiver::tick(uint32_t now) {
    if (seen_tick_) {
        const uint32_t gap = now - last_tick_;
        if (gap > metrics_.max_loop_us) metrics_.max_loop_us = gap;
    }
    seen_tick_ = true;
    last_tick_ = now;
    if (live() && (uint32_t(now - last_input_) >= config_.timeout_us ||
        (pending_ && uint32_t(now - dirty_since_) >= config_.timeout_us) ||
        (sent_ < frame_size && uint32_t(now - tx_since_) >= config_.timeout_us))) {
        reject(Error::Timeout, now);
    }
    if (active_) {
        drive_->poll(now);
        const auto result = drive_->result();
        if (result != DriveResult::Running) {
            active_ = false;
            --count_;
            if (live() && result == DriveResult::Completed) {
                head_ = (head_ + 1) % capacity_;
                ++completed_;
                if (!count_ && state_ == State::Armed) {
                    idle_since_ = now;
                    idle_ = true;
                }
            } else {
                ++metrics_.discarded;
                if (live()) reject(Error::Driver, now);
            }
            changed(now);
        }
    }
    if (state_ == State::Stopping && !active_) {
        state_ = State::FaultStopped;
        changed(now);
    }
    if (live() && count_ && !active_) {
        if (drive_->start(queue_[head_], now)) active_ = true;
        else reject(Error::Driver, now);
    }
    if (state_ == State::Draining && !count_) {
        state_ = State::Finished;
        changed(now);
    }
}

const uint8_t* Receiver::output(uint32_t now, size_t& size) {
    if (sent_ == frame_size && pending_ && session_ && notice_seq_ < UINT32_MAX &&
        (hello_ || reset_ || fault_ != Error::None || reply_error_ != Error::None ||
         uint32_t(now - last_notice_) >= config_.notice_us)) {
        if (!reset_ && notice_seq_ == UINT32_MAX - 1) {
            ++metrics_.errors[uint8_t(Error::SequenceLimit)];
            stop(Error::SequenceLimit, now);
            reply_error_ = Error::SequenceLimit;
        }
        auto s = snapshot();
        tx_reset_ = reset_;
        if (tx_reset_) {
            s.state = State::Disarmed;
            s.error = Error::None;
        } else if (reply_error_ != Error::None && s.error == Error::None) {
            s.error = reply_error_;
        }
        const auto kind = s.error != Error::None ? Kind::Error : (hello_ && !reset_ ? Kind::HelloAck : Kind::Status);
        encode(status_frame(kind, session_, ++notice_seq_, s), tx_);
        sent_ = 0;
        tx_since_ = last_notice_ = now;
        pending_ = hello_ = false;
        reply_error_ = Error::None;
    }
    size = frame_size - sent_;
    return tx_ + sent_;
}
void Receiver::consume(size_t size) {
    if (size > frame_size - sent_) return;
    sent_ += size;
    if (sent_ == frame_size && tx_reset_) {
        retired_ = session_;
        session_ = 0;
        state_ = State::Disarmed;
        fault_ = Error::None;
        reset_ = tx_reset_ = pending_ = false;
    }
}
void Receiver::record_receive_batch(uint32_t elapsed) {
    if (elapsed > metrics_.max_receive_batch_us) metrics_.max_receive_batch_us = elapsed;
}
}
