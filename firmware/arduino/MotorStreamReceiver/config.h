#pragma once
#include <stdint.h>

namespace machine {
// These are example settings. Confirm them for the driver and board before enabling motion.
constexpr bool enable_motion = false;
constexpr uint8_t step_pin = 9;
constexpr uint8_t dir_pin = 8;
constexpr bool invert_direction = false;
constexpr unsigned pulse_width_us = 3;
constexpr unsigned long baud = 115200;
constexpr uint16_t capacity = 32;
constexpr uint8_t receive_budget = 16;
constexpr uint32_t max_speed_sps = 2000;
constexpr uint32_t max_accel_sps2 = 20000;
constexpr uint32_t notice_us = 20000;
constexpr uint32_t timeout_us = 1000000;
// Keep considerable headroom below both long limits and intermediate distances.
constexpr int64_t position_limit = 100000000;
}
