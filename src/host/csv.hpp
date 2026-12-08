#pragma once
#include "motor_stream/protocol.hpp"
#include <istream>
#include <string>

namespace motor_stream {
enum class ReadResult { Command, Skip, End, Invalid };
class CommandSource {
public:
    virtual ~CommandSource() = default;
    virtual ReadResult next(MotionCommand& command) = 0;
    virtual std::string diagnostic() const = 0;
};
class CsvSource final : public CommandSource {
public:
    CsvSource(std::istream& input, Limits limits);
    ReadResult next(MotionCommand& command) override;
    std::string diagnostic() const override { return error_; }
private:
    ReadResult line();
    std::istream& input_;
    Limits limits_;
    std::string error_;
    char buffer_[257]{};
    size_t size_ = 0;
    uint64_t row_ = 0;
};
MotionCommand generated_command(uint32_t index, bool long_moves);
}
