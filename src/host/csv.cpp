#include "host/csv.hpp"
#include <charconv>
#include <string_view>

namespace motor_stream {
namespace {
bool ascii_space(char c) {
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' || c == '\v';
}
std::string_view trim(std::string_view value) {
    while (!value.empty() && ascii_space(value.front())) value.remove_prefix(1);
    while (!value.empty() && ascii_space(value.back())) value.remove_suffix(1);
    return value;
}
template<class Int>
bool number(std::string_view token, Int& out) {
    token = trim(token);
    if (token.empty()) return false;
    if (token.front() == '+') {
        token.remove_prefix(1);
        if (token.empty() || token.front() < '0' || token.front() > '9') return false;
    }
    const auto end = token.data() + token.size();
    const auto parsed = std::from_chars(token.data(), end, out, 10);
    return parsed.ec == std::errc{} && parsed.ptr == end;
}
}

CsvSource::CsvSource(std::istream& input, Limits limits) : input_(input), limits_(limits) {
    if (line() != ReadResult::Command ||
        std::string_view(buffer_, size_) != "steps,max_speed_sps,accel_sps2") {
        if (error_.empty()) error_ = "line 1: expected steps,max_speed_sps,accel_sps2";
    }
}
ReadResult CsvSource::line() {
    size_ = 0;
    ++row_;
    bool newline = false;
    for (;;) {
        const int ch = input_.get();
        if (ch == '\n') { newline = true; break; }
        if (ch == std::char_traits<char>::eof()) break;
        if (size_ == sizeof buffer_) {
            error_ = "line " + std::to_string(row_) + ": exceeds 256 bytes";
            return ReadResult::Invalid;
        }
        buffer_[size_++] = char(ch);
    }
    if (input_.bad() || (input_.fail() && !input_.eof())) {
        error_ = "line " + std::to_string(row_) + ": read failed";
        return ReadResult::Invalid;
    }
    if (!size_ && !newline) return ReadResult::End;
    if (size_ && buffer_[size_ - 1] == '\r') --size_;
    if (size_ > 256) {
        error_ = "line " + std::to_string(row_) + ": exceeds 256 bytes";
        return ReadResult::Invalid;
    }
    return ReadResult::Command;
}
ReadResult CsvSource::next(MotionCommand& command) {
    if (!error_.empty()) return ReadResult::Invalid;
    const auto result = line();
    if (result != ReadResult::Command) return result;
    std::string_view row(buffer_, size_);
    // Yield on blank lines as well so long runs of them cannot starve I/O.
    if (trim(row).empty()) return ReadResult::Skip;
    const size_t first = row.find(',');
    const size_t second = first == row.npos ? row.npos : row.find(',', first + 1);
    if (second == row.npos || !number(row.substr(0, first), command.steps) ||
        !number(row.substr(first + 1, second - first - 1), command.max_speed_sps) ||
        !number(row.substr(second + 1), command.accel_sps2) || !valid(command, limits_)) {
        error_ = "line " + std::to_string(row_) + ": invalid command or out of range";
        return ReadResult::Invalid;
    }
    return ReadResult::Command;
}
MotionCommand generated_command(uint32_t index, bool long_moves) {
    const int32_t steps = (long_moves ? 1000 : 1) + int32_t(index % 31);
    return {index % 2 ? steps : -steps, 300 + index % 201, 1000 + index % 1001};
}
}
