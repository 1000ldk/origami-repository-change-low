#pragma once
#include "host/sender.hpp"
#include "motor_stream/receiver.hpp"
#include <functional>

namespace motor_stream {
enum class Injection { None, Corrupt, DropByte, InsertByte, Duplicate, StaleStatus, DropStatus };
struct SimSettings {
    ReceiverSettings receiver;
    uint16_t capacity = 32;
    uint32_t baud = 115200, return_baud = 0;
    uint32_t forward_delay_us = 0, return_delay_us = 0, tick_us = 100;
    uint32_t consume_us = 1000;
    size_t read_chunk = 64, write_chunk = 32;
    Injection injection = Injection::None;
    uint32_t fault_frame = 1;
    uint64_t cut_us = 0, reset_us = 0, abort_us = 0;
};
struct SimResult {
    bool success = false, confirmed_stopped = false;
    std::string diagnostic;
    SenderMetrics sender;
    ReceiverMetrics receiver;
    Status final_status{};
    uint64_t model_us = 0, observed_us = 0, host_us = 0;
    uint64_t forward_bytes = 0, return_bytes = 0, max_host_rx_ns = 0;
    uint32_t starts = 0;
    int64_t position = 0;
};
enum class DriveEvent { Start, Complete, Interrupted };
using Observer = std::function<void(DriveEvent, uint32_t, const MotionCommand&, int64_t)>;
SimResult simulate(CommandSource& source, const SenderSettings& sender_config, const SimSettings& settings,
                   const Observer& observer = {}, const std::function<bool()>& cancelled = {});
}
