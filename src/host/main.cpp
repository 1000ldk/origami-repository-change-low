#include "sim/simulation.hpp"
#include "transport/serial.hpp"
#include <algorithm>
#include <charconv>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <random>
#include <stdexcept>
#include <string_view>
#include <thread>

namespace {
using namespace motor_stream;
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;
void on_interrupt(int) { interrupted = 1; }

constexpr const char* help = R"(motor-stream v1
  generate  --output FILE --count N [--pattern short|long]
  validate  --input FILE [--max-speed N --max-accel N]
  simulate  --input FILE [--capacity N --window N --baud N --consume-us N]
            [--return-baud N --delay-us N --return-delay-us N --notice-us N]
            [--read-chunk N --write-chunk N --tick-us N]
            [--fault corrupt|drop|insert|duplicate|stale|drop-status --fault-frame N]
            [--cut-us N --reset-us N --abort-us N --trace FILE --report FILE]
            [--heartbeat-us N --timeout-us N --max-speed N --max-accel N]
  benchmark --mode codec [--count N --report FILE]
  send      --input FILE --port PORT [--baud N --window N]
            [--mode receive-bench|motion --execute --report FILE]
            [--link uart|usb-uart|usb-cdc|unknown --board NAME --library-version VERSION]
            [--notice-us N --heartbeat-us N --timeout-us N --max-speed N --max-accel N]
  reset     --port PORT --session ID [--baud N --timeout-us N]
  --help
)";

class Options {
public:
    Options(int argc, char** argv) {
        for (int i = 2; i < argc; ++i) {
            std::string key = argv[i];
            if (key.rfind("--", 0) != 0) throw std::runtime_error("expected option: " + key);
            const bool flag = key == "--execute";
            if (!flag && (i + 1 == argc || std::string_view(argv[i + 1]).substr(0, 2) == "--"))
                throw std::runtime_error("missing value: " + key);
            if (!values_.emplace(key, flag ? "yes" : argv[++i]).second)
                throw std::runtime_error("duplicate option: " + key);
        }
    }
    std::string get(const char* key, std::string fallback = {}) {
        const auto i = values_.find(key);
        if (i == values_.end()) return fallback;
        auto result = i->second;
        values_.erase(i);
        return result;
    }
    std::string require(const char* key) {
        auto value = get(key);
        if (value.empty()) throw std::runtime_error(std::string("missing ") + key);
        return value;
    }
    uint32_t number(const char* key, uint32_t fallback, uint32_t low, uint32_t high) {
        const auto value = get(key, std::to_string(fallback));
        uint32_t result = 0;
        const auto parsed = std::from_chars(value.data(), value.data() + value.size(), result);
        if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() || result < low || result > high)
            throw std::runtime_error(std::string("out of range: ") + key);
        return result;
    }
    void check() const {
        if (!values_.empty()) throw std::runtime_error("unknown option for this command: " + values_.begin()->first);
    }
private:
    std::map<std::string, std::string> values_;
};

std::ofstream output_file(const std::string& path) {
    const auto file = std::filesystem::u8path(path);
    if (file.has_parent_path()) std::filesystem::create_directories(file.parent_path());
    std::ofstream out(file, std::ios::binary);
    if (!out) throw std::runtime_error("cannot write " + path);
    out.exceptions(std::ios::badbit | std::ios::failbit);
    return out;
}
void distinct_files(const std::string& first, const std::string& second) {
    if (first.empty() || second.empty()) return;
    std::error_code error;
    const auto a = std::filesystem::u8path(first);
    const auto b = std::filesystem::u8path(second);
    if (std::filesystem::weakly_canonical(a) == std::filesystem::weakly_canonical(b) ||
        std::filesystem::equivalent(a, b, error)) throw std::runtime_error("input, trace and report must be distinct");
}
class Report {
public:
    explicit Report(const std::string& path) {
        if (path.empty()) return;
        file_ = output_file(path);
        file_ << "source,metric,value\n";
        put("config", "os", MS_BUILD_OS);
        put("config", "compiler", MS_COMPILER);
        put("config", "build_config", MS_BUILD_CONFIG);
    }
    template<class T>
    void put(const char* type, const char* name, T value) {
        if (file_.is_open()) file_ << type << ',' << name << ',' << value << '\n';
    }
    void put(const char* type, const char* name, const std::string& value) {
        if (!file_.is_open()) return;
        file_ << type << ',' << name << ",\"";
        for (char c : value) {
            if (c == '"') file_ << '"';
            file_ << c;
        }
        file_ << "\"\n";
    }
    void close() { if (file_.is_open()) file_.close(); }
private:
    std::ofstream file_;
};
void error_metrics(Report& out, const char* kind, const uint32_t* counts) {
    for (size_t i = 1; i < error_count; ++i)
        out.put(kind, error_name(static_cast<Error>(i)), counts[i]);
}
uint64_t elapsed_us(Clock::time_point start) {
    return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - start).count());
}
void throughput(Report& out, const char* kind, const Status& state, uint64_t us) {
    out.put(kind, "accepted", state.accepted);
    out.put(kind, "completed", state.completed);
    if (us) {
        out.put(kind, "accepted_per_s", state.accepted * 1000000.0 / double(us));
        out.put(kind, "completed_per_s", state.completed * 1000000.0 / double(us));
    }
}
void host_metrics(Report& out, const char* kind, const SenderMetrics& m) {
    out.put(kind, "input_read", m.reserved);
    out.put(kind, "move_sent", m.sent);
    out.put(kind, "host_tx_bytes", m.tx_bytes);
    out.put(kind, "host_rx_bytes", m.rx_bytes);
    out.put(kind, "window_wait_us", m.window_wait_us);
    out.put(kind, "max_outstanding", m.max_outstanding);
    out.put(kind, "stale_notices", m.stale_notices);
}
void theory(Report& report, uint32_t baud) {
    report.put("theoretical_uart_8n1", "bytes_per_s_one_direction", baud / 10.0);
    report.put("theoretical_uart_8n1", "moves_per_s_one_direction", baud / (10.0 * frame_size));
}
void print_result(const Status& status, bool success, bool stopped, const std::string& reason) {
    std::ostream& stream = success ? std::cout : std::cerr;
    stream << (success ? "FINISHED" : "FAILED") << " accepted=" << status.accepted << " completed="
           << status.completed << " last_state=" << state_name(status.state);
    if (!success) stream << " stop_confirmed=" << (stopped ? "yes" : "no") << " reason=" << reason;
    stream << '\n';
}
int generate(Options& o) {
    const auto path = o.require("--output");
    const auto count = o.number("--count", 1000, 0, max_sequence);
    const auto pattern = o.get("--pattern", "short");
    o.check();
    if (pattern != "short" && pattern != "long") throw std::runtime_error("invalid pattern");
    auto out = output_file(path);
    out << "steps,max_speed_sps,accel_sps2\n";
    for (uint64_t i = 1; i <= count; ++i) {
        const auto c = generated_command(uint32_t(i), pattern == "long");
        out << c.steps << ',' << c.max_speed_sps << ',' << c.accel_sps2 << '\n';
    }
    out.close();
    std::cout << "generated=" << count << '\n';
    return 0;
}
int benchmark(Options& o) {
    if (o.get("--mode", "codec") != "codec") throw std::runtime_error("expected --mode codec");
    const auto count = o.number("--count", 1000000, 1, max_sequence);
    const auto path = o.get("--report");
    o.check();
    uint8_t bytes[frame_size]{};
    uint64_t checksum = 0;
    const auto start = Clock::now();
    for (uint64_t i = 1; i <= count; ++i) {
        const auto c = generated_command(uint32_t(i), false);
        encode(move_frame(1, uint32_t(i), c), bytes);
        Frame f{};
        if (decode(bytes, f) != Error::None) throw std::runtime_error("codec benchmark decode failed");
        checksum += f.sequence + motion(f).max_speed_sps;
    }
    const uint64_t us = elapsed_us(start);
    Report report(path);
    report.put("measured_host", "codec_round_trips", count);
    report.put("measured_host", "elapsed_us", us);
    report.put("measured_host", "checksum", checksum);
    if (us) report.put("measured_host", "codec_round_trips_per_s", count * 1000000.0 / double(us));
    report.close();
    std::cout << "codec_round_trips=" << count << " host_us=" << us << " checksum=" << checksum << '\n';
    return 0;
}
Injection injection(const std::string& name) {
    if (name.empty()) return Injection::None;
    if (name == "corrupt") return Injection::Corrupt;
    if (name == "drop") return Injection::DropByte;
    if (name == "insert") return Injection::InsertByte;
    if (name == "duplicate") return Injection::Duplicate;
    if (name == "stale") return Injection::StaleStatus;
    if (name == "drop-status") return Injection::DropStatus;
    throw std::runtime_error("unknown fault: " + name);
}
int run_simulation(Options& o, CommandSource& source, const SenderSettings& sender, SimSettings s,
                   const std::string& input, const std::string& report_path) {
    s.capacity = uint16_t(o.number("--capacity", 32, 1, max_capacity));
    s.return_baud = o.number("--return-baud", s.baud, 1200, 12000000);
    s.consume_us = o.number("--consume-us", 1000, 0, INT32_MAX);
    s.tick_us = o.number("--tick-us", 100, 1, 10000);
    s.read_chunk = o.number("--read-chunk", 64, 1, 128);
    s.write_chunk = o.number("--write-chunk", 32, 1, 32);
    s.forward_delay_us = o.number("--delay-us", 0, 0, INT32_MAX);
    s.return_delay_us = o.number("--return-delay-us", 0, 0, INT32_MAX);
    const auto fault = o.get("--fault");
    s.injection = injection(fault);
    s.fault_frame = o.number("--fault-frame", 1, 1, max_sequence);
    s.cut_us = o.number("--cut-us", 0, 0, UINT32_MAX);
    s.reset_us = o.number("--reset-us", 0, 0, UINT32_MAX);
    s.abort_us = o.number("--abort-us", 0, 0, UINT32_MAX);
    const auto trace = o.get("--trace");
    o.check();
    distinct_files(input, trace);
    distinct_files(report_path, trace);
    std::ofstream log;
    Observer observe;
    if (!trace.empty()) {
        log = output_file(trace);
        log << "event,sequence,steps,max_speed_sps,accel_sps2,logical_position\n";
        observe = [&log](DriveEvent event, uint32_t seq, const MotionCommand& c, int64_t pos) {
            const char* name = event == DriveEvent::Start ? "start" :
                (event == DriveEvent::Complete ? "complete" : "interrupted");
            log << name << ',' << seq << ',' << c.steps << ',' << c.max_speed_sps << ','
                << c.accel_sps2 << ',' << pos << '\n';
        };
    }
    Report report(report_path);
    const auto r = simulate(source, sender, s, observe, [] { return interrupted != 0; });
    report.put("config", "board", "virtual");
    report.put("config", "library_version", "simulated_timer");
    report.put("config", "link", "virtual_uart_8n1");
    report.put("config", "baud", s.baud);
    report.put("config", "return_baud", s.return_baud);
    report.put("config", "forward_delay_us", s.forward_delay_us);
    report.put("config", "return_delay_us", s.return_delay_us);
    report.put("config", "window", sender.window);
    report.put("config", "capacity", s.capacity);
    report.put("config", "notice_us", s.receiver.notice_us);
    report.put("config", "heartbeat_us", sender.heartbeat_us);
    report.put("config", "timeout_us", sender.timeout_us);
    report.put("config", "consume_us", s.consume_us);
    report.put("config", "tick_us", s.tick_us);
    report.put("config", "read_chunk", s.read_chunk);
    report.put("config", "write_chunk", s.write_chunk);
    report.put("config", "fault", fault);
    report.put("config", "fault_frame", s.fault_frame);
    report.put("config", "cut_us", s.cut_us);
    report.put("config", "reset_us", s.reset_us);
    report.put("config", "abort_us", s.abort_us);
    report.put("simulated", "success", r.success);
    report.put("simulated", "stop_confirmed_by_host", r.confirmed_stopped);
    report.put("simulated", "diagnostic", r.diagnostic);
    report.put("simulated", "host_exit_model_us", r.model_us);
    report.put("simulated", "receiver_observed_model_us", r.observed_us);
    report.put("simulated", "forward_delivered_bytes", r.forward_bytes);
    report.put("simulated", "return_delivered_bytes", r.return_bytes);
    host_metrics(report, "simulated", r.sender);
    throughput(report, "simulated", r.final_status, r.success ? r.model_us : 0);
    report.put("simulated", "started", r.starts);
    report.put("simulated", "discarded", r.receiver.discarded);
    report.put("simulated", "duplicates", r.receiver.duplicates);
    report.put("simulated", "queue_high_water", r.receiver.high_water);
    report.put("simulated", "idle_count", r.receiver.idle_count);
    report.put("simulated", "idle_us", r.receiver.idle_us);
    report.put("simulated", "max_loop_us", r.receiver.max_loop_us);
    report.put("simulated", "logical_position", r.position);
    error_metrics(report, "simulated_receiver_error", r.receiver.errors);
    error_metrics(report, "simulated_sender_error", r.sender.errors);
    report.put("measured_host", "simulation_wall_us", r.host_us);
    report.put("measured_host", "max_sim_receive_batch_ns", r.max_host_rx_ns);
    report.put("not_measured", "mcu_and_step_timing", "no_hardware");
    theory(report, s.baud);
    if (log.is_open()) log.close();
    report.close();
    print_result(r.final_status, r.success, r.confirmed_stopped, r.diagnostic);
    std::cout << "model_us=" << r.model_us << " host_us=" << r.host_us
              << " peak_inflight=" << r.receiver.high_water << " position=" << r.position << '\n';
    return r.success ? 0 : 1;
}
int send(Options& o, CommandSource& source, SenderSettings config, const SimSettings& s, const std::string& path) {
    const auto port = o.require("--port");
    const auto mode = o.get("--mode", "receive-bench");
    const bool allowed = o.get("--execute") == "yes";
    const auto link = o.get("--link", "unknown");
    const auto board = o.get("--board", "unknown");
    const auto library = o.get("--library-version", "unknown");
    o.check();
    if (mode != "receive-bench" && mode != "motion") throw std::runtime_error("unknown send mode");
    config.execute = mode == "motion";
    if (config.execute != allowed) throw std::runtime_error("use --execute together with --mode motion");
    if (link != "uart" && link != "usb-uart" && link != "usb-cdc" && link != "unknown")
        throw std::runtime_error("unknown link type");
    std::random_device rng;
    do { config.session = uint32_t(rng()); } while (!config.session);
    auto channel = open_serial(port, s.baud);
    Report report(path);
    Sender sender(source, config);
    std::cout << "session=" << config.session << std::endl;
    const auto start = Clock::now();
    uint64_t next_progress = 1000000;
    while (!sender.done()) {
        const auto now = elapsed_us(start);
        sender.tick(*channel, now, interrupted != 0);
        if (now >= next_progress) {
            std::cout << "sent=" << sender.metrics().sent << " accepted=" << sender.progress().accepted
                      << " completed=" << sender.progress().completed << '\n';
            next_progress = now + 1000000;
        }
        if (!sender.done()) std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
    const auto us = elapsed_us(start);
    report.put("config", "board", board);
    report.put("config", "library_version", library);
    report.put("config", "link", link);
    report.put("config", "mode", mode);
    report.put("config", "session", config.session);
    report.put("config", "baud_setting", s.baud);
    report.put("config", "window", config.window);
    if (sender.progress().capacity) report.put("reported_mcu", "capacity", sender.progress().capacity);
    else report.put("not_measured", "capacity", "no_valid_status");
    report.put("config", "expected_notice_us", s.receiver.notice_us);
    report.put("config", "heartbeat_us", config.heartbeat_us);
    report.put("config", "timeout_us", config.timeout_us);
    report.put("measured_host", "elapsed_us", us);
    report.put("measured_host", "success", sender.succeeded());
    report.put("measured_host", "stop_confirmed_by_host", sender.confirmed_stopped());
    report.put("measured_host", "diagnostic", sender.diagnostic());
    host_metrics(report, "measured_host", sender.metrics());
    error_metrics(report, "observed_host_error", sender.metrics().errors);
    if (sender.progress().capacity) throughput(report, "reported_mcu_host_elapsed", sender.progress(), us);
    else report.put("not_measured", "accepted_and_completed", "no_valid_status");
    report.put("not_measured", "mcu_queue_peak_idle_discard_duplicates_and_error_counts", "not_on_v1_wire");
    report.put("not_measured", "mcu_loop_rx_timing_and_driver_overruns", "not_on_v1_wire");
    report.put("not_measured", "step_pulse_timing", "requires_external_instrument");
    if (link == "uart" || link == "usb-uart") theory(report, s.baud);
    report.close();
    print_result(sender.progress(), sender.succeeded(), sender.confirmed_stopped(), sender.diagnostic());
    return sender.succeeded() ? 0 : 1;
}

int reset_session(Options& o) {
    const auto port = o.require("--port");
    const auto session = o.number("--session", 0, 1, UINT32_MAX);
    const auto baud = o.number("--baud", 115200, 1200, 12000000);
    const auto timeout = o.number("--timeout-us", 1000000, 1, INT32_MAX);
    o.check();
    auto channel = open_serial(port, baud);
    const auto start = Clock::now();
    Parser parser;
    uint8_t request[frame_size]{};
    encode(control(Kind::Reset, session), request);
    size_t sent = 0;
    while (elapsed_us(start) < timeout) {
        if (sent < frame_size) {
            const auto n = channel->write(request + sent, frame_size - sent);
            if (n < 0) throw std::runtime_error("RESET write failed");
            sent += size_t(n);
        }
        uint8_t incoming[128];
        const auto n = channel->read(incoming, sizeof incoming);
        if (n < 0) throw std::runtime_error("RESET read failed");
        for (ptrdiff_t i = 0; i < n; ++i) {
            Frame f{};
            Error error = Error::None;
            if (parser.feed(incoming[i], f, error) != Parser::Result::Frame || f.session != session) continue;
            const auto s = status(f);
            if (f.kind == Kind::Status && s.state == State::Disarmed && s.inflight == 0 && sent == frame_size) {
                std::cout << "DISARMED session=" << session << '\n';
                return 0;
            }
        }
        std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
    std::cerr << "RESET not confirmed; check the session ID and whether the receiver is stopped\n";
    return 1;
}
}

int main(int argc, char** argv) {
    try {
        if (argc < 2 || std::string_view(argv[1]) == "--help" ||
            (argc == 3 && std::string_view(argv[2]) == "--help")) {
            std::cout << help;
            return 0;
        }
        const std::string command = argv[1];
        Options options(argc, argv);
        if (command == "generate") return generate(options);
        if (command == "benchmark") return benchmark(options);
        if (command == "reset") return reset_session(options);
        if (command != "validate" && command != "send" && command != "simulate")
            throw std::runtime_error("unknown command: " + command);
        const auto path = options.require("--input");
        Limits limits;
        limits.speed = options.number("--max-speed", limits.speed, 1, max_exact_parameter);
        limits.acceleration = options.number("--max-accel", limits.acceleration, 1, max_exact_parameter);
        if (!std::filesystem::is_regular_file(std::filesystem::u8path(path)))
            throw std::runtime_error("input must be a regular CSV file");
        std::ifstream input(std::filesystem::u8path(path), std::ios::binary);
        if (!input) throw std::runtime_error("cannot read " + path);
        CsvSource source(input, limits);
        if (!source.diagnostic().empty()) throw std::runtime_error(source.diagnostic());
        if (command == "validate") {
            options.check();
            uint64_t count = 0;
            for (;;) {
                MotionCommand c{};
                const auto result = source.next(c);
                if (result == ReadResult::Invalid) throw std::runtime_error(source.diagnostic());
                if (result == ReadResult::End) break;
                if (result == ReadResult::Command && ++count > max_sequence)
                    throw std::runtime_error("MOVE sequence limit reached");
            }
            std::cout << "valid=" << count << '\n';
            return 0;
        }
        std::signal(SIGINT, on_interrupt);
        SenderSettings sender;
        SimSettings sim;
        sender.window = uint16_t(options.number("--window", 32, 1, max_capacity));
        sender.heartbeat_us = options.number("--heartbeat-us", 200000, 1, INT32_MAX);
        sender.timeout_us = options.number("--timeout-us", 1000000, 2, INT32_MAX);
        if (sender.heartbeat_us >= sender.timeout_us) throw std::runtime_error("heartbeat must be shorter than timeout");
        sim.receiver.timeout_us = uint32_t(sender.timeout_us);
        sim.receiver.notice_us = options.number("--notice-us", 20000, 1, uint32_t(sender.timeout_us - 1));
        sim.receiver.limits = limits;
        sim.baud = options.number("--baud", 115200, 1200, 12000000);
        const auto report = options.get("--report");
        distinct_files(path, report);
        if (command == "simulate") return run_simulation(options, source, sender, sim, path, report);
        return send(options, source, sender, sim, report);
    } catch (const std::exception& e) {
        std::cerr << "motor-stream: " << e.what() << '\n';
        return 2;
    }
}
