#include "sim/simulation.hpp"
#include <algorithm>
#include <array>
#include <cstdio>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <vector>

using namespace motor_stream;
namespace {
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error(std::string(#expr) + " at line " + std::to_string(__LINE__)); } while (false)
using Bytes = std::array<uint8_t, frame_size>;
constexpr char header[] = "steps,max_speed_sps,accel_sps2";
constexpr Bytes positive{0xaa,0x55,0x01,0x03,0x78,0x56,0x34,0x12,0x01,0,0,0,0xe8,0x03,0,0,
                         0xf4,0x01,0,0,0xd0,0x07,0,0,0,0,0,0,0,0,0x9d,0xd7};
constexpr Bytes negative{0xaa,0x55,0x01,0x03,0x78,0x56,0x34,0x12,0x01,0,0,0,0x56,0xff,0xff,0xff,
                         0xf4,0x01,0,0,0xd0,0x07,0,0,0,0,0,0,0,0,0xb4,0xc2};
Bytes bytes(const Frame& f) {
    Bytes out{};
    encode(f, out.data());
    return out;
}
bool same(MotionCommand a, MotionCommand b) {
    return a.steps == b.steps && a.max_speed_sps == b.max_speed_sps && a.accel_sps2 == b.accel_sps2;
}
void fix_crc(Bytes& b) {
    const auto crc = crc16(b.data() + 2, 28);
    b[30] = uint8_t(crc);
    b[31] = uint8_t(crc >> 8);
}
void codec() {
    CHECK(crc16(reinterpret_cast<const uint8_t*>("123456789"), 9) == 0x29B1);
    for (const auto fixture : {positive, negative}) {
        Frame f{};
        const MotionCommand expected{fixture == positive ? 1000 : -170, 500, 2000};
        CHECK(decode(fixture.data(), f) == Error::None);
        CHECK(f.session == 0x12345678 && f.sequence == 1 && f.kind == Kind::Move);
        CHECK(same(motion(f), expected));
        CHECK(bytes(move_frame(0x12345678, 1, expected)) == fixture);
    }
    for (size_t split = 0; split <= frame_size; ++split) {
        Parser p;
        Frame f{};
        Error e{};
        size_t found = 0;
        auto feed = [&](auto begin, auto end) {
            for (; begin != end; ++begin) {
                const auto r = p.feed(*begin, f, e);
                CHECK(r != Parser::Result::Invalid);
                if (r == Parser::Result::Frame) {
                    CHECK(motion(f).steps == (found ? -170 : 1000));
                    ++found;
                }
            }
        };
        feed(positive.begin(), positive.begin() + split);
        CHECK(found == (split == frame_size ? 1u : 0u));
        feed(positive.begin() + split, positive.end());
        feed(negative.begin(), negative.end());
        CHECK(found == 2);
    }
    const auto embedded = bytes(move_frame(5, 2, {0x55AA, 300, 1000}));
    for (int variant = 0; variant < 3; ++variant) {
        Parser p;
        Error e{};
        Frame f{};
        for (int i = 0; i < 100000; ++i) CHECK(p.feed(0xAA, f, e) == Parser::Result::Pending);
        auto damaged = std::vector<uint8_t>(embedded.begin(), embedded.end());
        if (variant == 0) damaged[18] ^= 1;
        if (variant == 1) damaged.erase(damaged.begin() + 18);
        if (variant == 2) damaged.insert(damaged.begin() + 18, 0x15);
        unsigned corrupt = 0, found = 0;
        damaged.insert(damaged.end(), positive.begin(), positive.end());
        damaged.insert(damaged.end(), embedded.begin(), embedded.end());
        for (auto b : damaged) {
            const auto r = p.feed(b, f, e);
            if (r == Parser::Result::Invalid) ++corrupt;
            if (r == Parser::Result::Frame) {
                CHECK(motion(f).steps == (found ? 0x55AA : 1000));
                ++found;
            }
        }
        CHECK(corrupt && found == 2);
    }
    for (size_t offset : {2, 3, 24, 25, 28, 29}) {
        auto f = positive;
        f[offset] = 0xFE;
        fix_crc(f);
        Frame decoded{};
        CHECK(decode(f.data(), decoded) == Error::Format);
    }
    for (const auto* row : {"2147483648,1,1", "-2147483648,1,1", "0,1,1", "1,-1,2",
                            "1,2,0", "1,2,3,4", "1,2.5,3", "1,4294967296,3",
                            "1,16777216,3", "1,2001,3", "1,1,+-3"}) {
        std::istringstream input(std::string(header) + '\n' + row);
        CsvSource source(input, {});
        MotionCommand c{};
        CHECK(source.next(c) == ReadResult::Invalid);
    }
    {
        std::istringstream input(std::string(header) + '\n' + std::string(400000, '1'));
        CsvSource source(input, {});
        MotionCommand c{};
        CHECK(source.next(c) == ReadResult::Invalid);
        CHECK(input.tellg() == std::streamoff(sizeof header + 258));
    }
    {
        std::istringstream input(std::string(header) + "\r\n\r\n -2147483647, +2 , 3\r\n");
        CsvSource source(input, {});
        MotionCommand c{};
        CHECK(source.next(c) == ReadResult::Skip);
        CHECK(source.next(c) == ReadResult::Command && same(c, {-2147483647, 2, 3}));
        CHECK(source.next(c) == ReadResult::End);
    }
    {
        std::istringstream input("steps,accel_sps2,max_speed_sps\n1,2,3");
        CsvSource source(input, {});
        CHECK(!source.diagnostic().empty());
    }
}

class ManualMotor final : public Motor {
public:
    bool start(const MotionCommand& c, uint32_t) override {
        CHECK(state != DriveResult::Running);
        if (fail) return false;
        started.push_back(c);
        state = DriveResult::Running;
        return true;
    }
    void poll(uint32_t) override { ++polls; }
    DriveResult result() const override { return state; }
    void request_stop() override { ++stops; }
    int64_t position() const override { return 0; }
    DriveResult state = DriveResult::Idle;
    std::vector<MotionCommand> started;
    unsigned polls = 0, stops = 0;
    bool fail = false;
};
struct Rig {
    explicit Rig(uint16_t capacity = 2, bool motion_enabled = true)
        : receiver(queue.data(), capacity, dummy, motor, settings(motion_enabled)) {}
    static ReceiverSettings settings(bool enabled) {
        ReceiverSettings s;
        s.notice_us = 20;
        s.timeout_us = 1000;
        s.enable_motion = enabled;
        return s;
    }
    void feed(const Bytes& frame) { for (auto b : frame) receiver.receive(b, now); }
    void feed(Frame frame) { feed(bytes(frame)); }
    Frame notice(size_t chunk = frame_size) {
        Frame result{};
        Bytes b{};
        for (size_t i = 0; i < b.size();) {
            size_t available = 0;
            const auto* data = receiver.output(now, available);
            CHECK(available == b.size() - i);
            const auto n = std::min(chunk, available);
            std::copy_n(data, n, b.begin() + i);
            receiver.consume(n);
            i += n;
        }
        CHECK(decode(b.data(), result) == Error::None);
        return result;
    }
    void arm(bool motion = true) {
        feed(control(Kind::Hello, 7));
        CHECK(notice().kind == Kind::HelloAck);
        auto frame = control(Kind::Arm, 7);
        frame.payload[0] = motion;
        feed(frame);
        now += 20;
    }
    std::array<MotionCommand, 2> queue{};
    ManualMotor dummy, motor;
    Receiver receiver;
    uint32_t now = 100;
};

void receiver() {
    const MotionCommand a{42,300,1100}, b{-17,400,1200};
    {
        Rig r;
        r.arm();
        CHECK(status(r.notice(1)).state == State::Armed);
        r.feed(move_frame(7, 1, a));
        r.receiver.tick(r.now);
        r.feed(move_frame(7, 2, b));
        r.feed(move_frame(7, 2, a)); // same identity, no replacement
        auto repeated = control(Kind::Arm, 7);
        repeated.payload[0] = 1;
        r.feed(repeated);
        r.feed(control(Kind::End, 7, 2));
        r.receiver.tick(++r.now);
        CHECK(r.receiver.snapshot().state == State::Draining && r.receiver.snapshot().inflight == 2);
        CHECK(r.motor.started.size() == 1 && same(r.motor.started[0], a));
        r.motor.state = DriveResult::Completed;
        r.receiver.tick(++r.now);
        CHECK(r.motor.started.size() == 2 && same(r.motor.started[1], b));
        CHECK(r.receiver.snapshot().completed == 1);
        r.motor.state = DriveResult::Completed;
        r.receiver.tick(++r.now);
        CHECK(r.receiver.snapshot().state == State::Finished && r.receiver.snapshot().completed == 2);
        CHECK(r.receiver.metrics().duplicates == 1 && r.dummy.started.empty());
        r.feed(control(Kind::Reset, 7));
        const auto ack = r.notice(3);
        CHECK(ack.session == 7 && status(ack).state == State::Disarmed && status(ack).completed == 2);
        r.feed(control(Kind::Hello, 7));
        CHECK(r.receiver.snapshot().state == State::Disarmed);
        r.feed(control(Kind::Hello, 8));
        CHECK(r.notice().session == 8 && r.receiver.snapshot().accepted == 0);
    }
    for (const auto expected : {Error::Overflow, Error::Order, Error::Crc, Error::Timeout,
                               Error::Aborted, Error::State, Error::Session, Error::Range}) {
        Rig r(1);
        r.now = UINT32_MAX - 100;
        r.arm();
        r.feed(move_frame(7, 1, a));
        r.receiver.tick(r.now);
        switch (expected) {
        case Error::Overflow: r.feed(move_frame(7, 2, b)); break;
        case Error::Order: r.feed(move_frame(7, 3, b)); break;
        case Error::Crc: {
            auto corrupt = bytes(move_frame(7, 2, b));
            corrupt[15] ^= 1;
            r.feed(corrupt);
            break;
        }
        case Error::Timeout: r.now += 1001; r.receiver.tick(r.now); break;
        case Error::Aborted: r.feed(control(Kind::Abort, 7)); break;
        case Error::State: r.feed(control(Kind::Arm, 7)); break;
        case Error::Session: r.feed(control(Kind::Hello, 8)); break;
        case Error::Range: // a validated frame with an invalid value is rejected before queuing
            r.feed(move_frame(7, 2, {INT32_MIN, 1, 1})); break;
        default: throw std::runtime_error("bad test case");
        }
        CHECK(r.receiver.snapshot().state == State::Stopping);
        CHECK(r.receiver.snapshot().error == expected && r.motor.stops == 1);
        r.feed(control(Kind::Reset, 7));
        r.feed(move_frame(7, 2, b));
        r.receiver.tick(++r.now);
        CHECK(r.motor.polls > 0 && r.receiver.snapshot().state == State::Stopping);
        r.motor.state = DriveResult::Interrupted;
        r.receiver.tick(++r.now);
        CHECK(r.receiver.snapshot().state == State::FaultStopped && r.receiver.snapshot().completed == 0);
        CHECK(r.receiver.snapshot().accepted == 1 && r.motor.started.size() == 1);
        CHECK(r.receiver.metrics().discarded == 1);
        r.feed(control(Kind::Reset, 7));
        CHECK(status(r.notice()).state == State::Disarmed);
        r.feed(control(Kind::Hello, 8));
        CHECK(r.notice().session == 8 && r.receiver.snapshot().state == State::Ready);
    }
    {
        Rig r(2, false);
        r.arm(false);
        r.feed(move_frame(7, 1, a));
        r.receiver.tick(r.now);
        CHECK(r.motor.started.empty() && same(r.dummy.started.at(0), a));
    }
    {
        Rig r;
        r.arm();
        r.motor.fail = true;
        r.feed(move_frame(7, 1, a));
        r.receiver.tick(r.now);
        CHECK(r.receiver.snapshot().error == Error::Driver && r.receiver.snapshot().completed == 0);
        r.receiver.tick(++r.now);
        CHECK(r.receiver.snapshot().state == State::FaultStopped);
    }
    {
        Rig r;
        r.arm();
        size_t size = 0;
        const auto* data = r.receiver.output(r.now, size);
        CHECK(size == frame_size);
        const std::vector<uint8_t> original(data, data + size);
        r.receiver.consume(3);
        r.feed(move_frame(7, 1, a));
        data = r.receiver.output(++r.now, size);
        CHECK(size == 29 && std::equal(data, data + size, original.begin() + 3));
        r.feed(control(Kind::StatusReq, 7));
        r.now += 1001;
        r.receiver.tick(r.now);
        CHECK(r.receiver.snapshot().error == Error::Timeout && r.motor.started.empty());
    }
}

// Generate a real CSV stream without holding its previous rows in memory.
class GeneratedCsv final : public std::streambuf {
public:
    explicit GeneratedCsv(uint32_t count) : count_(count) {}
protected:
    int_type underflow() override {
        if (index_ > count_) return traits_type::eof();
        int n;
        if (!index_) n = std::snprintf(row_, sizeof row_, "%s\n", header);
        else {
            const auto c = generated_command(index_, false);
            n = std::snprintf(row_, sizeof row_, "%ld,%lu,%lu\n", long(c.steps),
                              static_cast<unsigned long>(c.max_speed_sps), static_cast<unsigned long>(c.accel_sps2));
        }
        ++index_;
        setg(row_, row_, row_ + n);
        return traits_type::to_int_type(*gptr());
    }
private:
    uint32_t count_, index_ = 0;
    char row_[64]{};
};

SimResult generated_run(uint32_t count, const SimSettings& settings, uint16_t window, bool check_data = false) {
    GeneratedCsv buffer(count);
    std::istream input(&buffer);
    CsvSource source(input, {});
    SenderSettings sender;
    sender.window = window;
    uint32_t started = 0, completed = 0;
    int64_t position = 0;
    Observer observer;
    if (check_data) observer = [&](DriveEvent event, uint32_t seq, const MotionCommand& c, int64_t pos) {
        CHECK(same(c, generated_command(seq, false)));
        if (event == DriveEvent::Start) {
            CHECK(seq == ++started && completed + 1 == started);
        } else if (event == DriveEvent::Complete) {
            CHECK(seq == ++completed && started == completed);
            position += c.steps;
            CHECK(position == pos);
        }
    };
    auto result = simulate(source, sender, settings, observer);
    if (check_data && result.success) CHECK(completed == count && started == count && position == result.position);
    if (result.success) {
        CHECK(result.final_status.accepted == count && result.final_status.completed == count);
        CHECK(result.starts == count && result.receiver.high_water <= settings.capacity);
        CHECK(result.sender.max_outstanding <= std::min(window, settings.capacity));
    }
    return result;
}
class ScriptedChannel final : public ByteChannel {
public:
    ptrdiff_t read(uint8_t* data, size_t size) override {
        if (disconnected) return -1;
        if (!available) return 0;
        CHECK(size >= reply.size());
        std::copy(reply.begin(), reply.end(), data);
        available = false;
        return ptrdiff_t(reply.size());
    }
    ptrdiff_t write(const uint8_t* data, size_t size) override {
        CHECK(size == frame_size);
        Frame f{};
        CHECK(decode(data, f) == Error::None);
        sent.push_back(f.kind);
        return ptrdiff_t(size);
    }
    void deliver(Kind kind, uint32_t notice, Status s) {
        CHECK(!available);
        reply = bytes(status_frame(kind, 1, notice, s));
        available = true;
    }
    bool disconnected = false;
    std::vector<Kind> sent;
private:
    Bytes reply{};
    bool available = false;
};
void sender_status() {
    std::istringstream input(std::string(header) + "\n10,500,1000\n-10,500,1000\n");
    CsvSource source(input, {});
    Sender sender(source, SenderSettings{});
    ScriptedChannel link;
    sender.tick(link, 0);
    CHECK(link.sent.back() == Kind::Hello);
    link.deliver(Kind::HelloAck, 1, {0, 0, 1, 0, State::Ready, Error::None});
    sender.tick(link, 100);
    CHECK(link.sent.back() == Kind::Arm);
    link.deliver(Kind::Status, 2, {0, 0, 1, 0, State::Armed, Error::None});
    sender.tick(link, 200);
    CHECK(sender.metrics().sent == 1);
    const Status accepted{1, 0, 1, 1, State::Armed, Error::None};
    link.deliver(Kind::Status, 3, accepted);
    sender.tick(link, 300);
    link.deliver(Kind::Status, 3, accepted);
    sender.tick(link, 400);
    link.deliver(Kind::Status, 2, {0, 0, 1, 0, State::Armed, Error::None});
    sender.tick(link, 500);
    CHECK(sender.metrics().sent == 1 && sender.metrics().stale_notices == 2);
    // The newer notice is inconsistent: the cumulative accepted count went backwards.
    link.deliver(Kind::Status, 4, {0, 0, 1, 0, State::Armed, Error::None});
    sender.tick(link, 600);
    CHECK(link.sent.back() == Kind::Abort && sender.metrics().sent == 1);
    CHECK(sender.diagnostic() == "invalid receiver counters");
    link.disconnected = true;
    sender.tick(link, 700);
    CHECK(sender.done() && !sender.succeeded() && !sender.confirmed_stopped());
}
void simulation() {
    sender_status();
    SimSettings s;
    CHECK(generated_run(0, s, 1, true).success);
    CHECK(generated_run(1000, s, 32, true).success);
    s.capacity = 1;
    s.read_chunk = s.write_chunk = 1;
    s.return_delay_us = 240000;
    s.consume_us = 1250000;
    CHECK(generated_run(3, s, 32, true).success);
    CHECK(generated_run(12, s, 1, true).success);
    s = SimSettings{};
    s.injection = Injection::Duplicate;
    auto duplicate = generated_run(32, s, 4, true);
    CHECK(duplicate.success && duplicate.receiver.duplicates == 1);
    s.injection = Injection::StaleStatus;
    auto stale = generated_run(32, s, 1, true);
    CHECK(stale.success && stale.sender.stale_notices == 1);
    s.injection = Injection::DropStatus;
    s.fault_frame = 2; // keep the ARM acknowledgement
    CHECK(generated_run(32, s, 4, true).success);
    s.consume_us = 2000000;
    for (auto fault : {Injection::Corrupt, Injection::DropByte, Injection::InsertByte}) {
        s.injection = fault;
        const auto run = generated_run(32, s, 4, true);
        CHECK(!run.success && run.starts == 1 && run.final_status.completed == 0);
        CHECK(run.receiver.errors[uint8_t(Error::Crc)] >= 1 && run.confirmed_stopped);
    }
    s.injection = Injection::None;
    s.cut_us = 60000;
    const auto cut = generated_run(30, s, 4, true);
    CHECK(!cut.success && !cut.confirmed_stopped && cut.starts == 1);
    CHECK(cut.final_status.state == State::FaultStopped && cut.final_status.completed == 0);
    CHECK(cut.receiver.errors[uint8_t(Error::Timeout)] == 1);
    s.cut_us = 0;
    s.reset_us = 60000;
    const auto reset = generated_run(30, s, 4, true);
    CHECK(!reset.success && !reset.confirmed_stopped && reset.starts == 1);
    CHECK(reset.final_status.state == State::Disarmed);
    s.reset_us = 0;
    s.abort_us = 60000;
    const auto abort = generated_run(30, s, 4, true);
    CHECK(!abort.success && abort.confirmed_stopped && abort.starts == 1);
    CHECK(abort.final_status.completed == 0 && abort.final_status.error == Error::Aborted);

    s.abort_us = 0;
    std::istringstream invalid(std::string(header) + "\n10,500,1000\nnot,a,move\n");
    CsvSource invalid_source(invalid, {});
    const auto bad_csv = simulate(invalid_source, SenderSettings{}, s);
    CHECK(!bad_csv.success && bad_csv.diagnostic.find("line 3") != std::string::npos);
    CHECK(bad_csv.final_status.completed == 0 && bad_csv.confirmed_stopped);
}
void million() {
    SimSettings s;
    s.baud = 921600;
    s.capacity = 4;
    s.receiver.notice_us = 500;
    s.consume_us = 0;
    const auto small = generated_run(1000, s, 4, true);
    const auto large = generated_run(1000000, s, 4, true);
    CHECK(small.success && large.success);
    CHECK(small.sender.max_outstanding == large.sender.max_outstanding);
    CHECK(small.receiver.high_water == large.receiver.high_water);
    std::cout << "commands=" << large.final_status.completed << " high_water=" << large.receiver.high_water
              << " outstanding=" << large.sender.max_outstanding << " host_us=" << large.host_us << '\n';
}
}

int main(int argc, char** argv) {
    try {
        const std::string target = argc == 2 ? argv[1] : "";
        if (target == "codec") codec();
        else if (target == "receiver") receiver();
        else if (target == "simulation") simulation();
        else if (target == "million") million();
        else throw std::runtime_error("expected test name");
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
