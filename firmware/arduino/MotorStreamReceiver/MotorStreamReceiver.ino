#include <Arduino.h>
#include <AccelStepper.h>
#include <MotorStream.h>
#include <limits.h>
#include "config.h"

using namespace motor_stream;
static_assert(machine::capacity >= 1 && machine::capacity <= max_capacity, "invalid queue capacity");
static_assert(machine::notice_us < machine::timeout_us && machine::timeout_us < 0x80000000UL,
              "invalid receiver timing");
static_assert(machine::max_speed_sps >= 1 && machine::max_speed_sps <= 2000,
              "reference adapter supports a maximum setting of 2000 step/s");
static_assert(machine::max_accel_sps2 >= 1 && machine::max_accel_sps2 <= max_exact_parameter,
              "invalid acceleration setting");

class DummyMotor final : public Motor {
public:
    bool start(const MotionCommand& c, uint32_t) override {
        steps_ = c.steps;
        result_ = DriveResult::Running;
        return true;
    }
    void poll(uint32_t) override {
        if (result_ != DriveResult::Running) return;
        position_ += steps_;
        result_ = DriveResult::Completed;
    }
    DriveResult result() const override { return result_; }
    void request_stop() override { result_ = DriveResult::Interrupted; }
    int64_t position() const override { return position_; }
private:
    int32_t steps_ = 0;
    int64_t position_ = 0;
    DriveResult result_ = DriveResult::Idle;
};

class StepperMotor final : public Motor {
public:
    bool start(const MotionCommand& c, uint32_t) override {
        if (!machine::enable_motion || result_ == DriveResult::Running) return false;
        const auto current = position();
        const auto target = current + c.steps;
        const int64_t speed = c.max_speed_sps;
        const int64_t stop_margin = speed * speed / (2LL * c.accel_sps2) + 2;
        if (c.steps < -machine::position_limit || c.steps > machine::position_limit ||
            target < -machine::position_limit || target > machine::position_limit ||
            current < -machine::position_limit - stop_margin ||
            current > machine::position_limit + stop_margin ||
            target < int64_t(LONG_MIN) + stop_margin || target > int64_t(LONG_MAX) - stop_margin) return false;
        if (!enabled_) {
            stepper_.setPinsInverted(machine::invert_direction, false, false);
            stepper_.setMinPulseWidth(machine::pulse_width_us);
            stepper_.enableOutputs();
            enabled_ = true;
        }
        stepper_.setMaxSpeed(float(c.max_speed_sps));
        stepper_.setAcceleration(float(c.accel_sps2));
        start_position_ = long(current);
        stepper_.move(long(c.steps));
        stopping_ = false;
        result_ = DriveResult::Running;
        return true;
    }
    void poll(uint32_t) override {
        if (result_ != DriveResult::Running) return;
        stepper_.run();
        if (!stepper_.isRunning()) result_ = stopping_ ? DriveResult::Interrupted : DriveResult::Completed;
    }
    DriveResult result() const override { return result_; }
    void request_stop() override {
        if (result_ != DriveResult::Running || stopping_) return;
        stopping_ = true;
        // move() may set a planned speed before the first STEP pulse.
        const long current = stepper_.currentPosition();
        if (current == start_position_ || stepper_.speed() == 0.0f) {
            stepper_.setCurrentPosition(current);
            result_ = DriveResult::Interrupted;
        } else {
            stepper_.stop();
        }
    }
    int64_t position() const override { return stepper_.currentPosition(); }
private:
    mutable AccelStepper stepper_{AccelStepper::DRIVER, machine::step_pin, machine::dir_pin, 0, 0, false};
    DriveResult result_ = DriveResult::Idle;
    long start_position_ = 0;
    bool enabled_ = false;
    bool stopping_ = false;
};

ReceiverSettings receiver_settings() {
    ReceiverSettings settings;
    settings.limits.speed = machine::max_speed_sps;
    settings.limits.acceleration = machine::max_accel_sps2;
    settings.notice_us = machine::notice_us;
    settings.timeout_us = machine::timeout_us;
    settings.enable_motion = machine::enable_motion;
    return settings;
}

MotionCommand queue_storage[machine::capacity];
DummyMotor dummy;
StepperMotor stepper_motor;
Receiver receiver(queue_storage, machine::capacity, dummy, stepper_motor, receiver_settings());

void setup() {
    Serial.begin(machine::baud);
}

void loop() {
    const uint32_t now = micros();
    receiver.tick(now);
    for (uint8_t i = 0; i < machine::receive_budget && Serial.available() > 0; ++i) {
        const int byte = Serial.read();
        if (byte >= 0) receiver.receive(uint8_t(byte), micros());
    }
    const uint32_t after_rx = micros();
    receiver.record_receive_batch(after_rx - now);
    size_t remaining = 0;
    const auto* bytes = receiver.output(after_rx, remaining);
    if (!remaining) return;
    const int room = Serial.availableForWrite();
    if (room > 0) {
        const size_t amount = size_t(room) < remaining ? size_t(room) : remaining;
        receiver.consume(Serial.write(bytes, amount));
    }
}
