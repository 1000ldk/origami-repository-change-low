#pragma once
#include "host/sender.hpp"
#include <memory>
namespace motor_stream {
std::unique_ptr<ByteChannel> open_serial(const std::string& port, unsigned baud);
}
