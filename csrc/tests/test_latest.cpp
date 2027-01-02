// A read of what the loop publishes is never empty and never torn (latest.h).
//
// It was once: a reader that looked 100 times while the loop was writing got zeros, and a
// teleoperation ended because every motor of a healthy arm read as "disabled".
//
// Readers that never pause run against a writer. A test ends after a fixed number of
// published values, not after a time, and what it asserts holds at any speed of the machine.

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

// Without latest.h (an older tree, to show that the loop's own test finds the fault there)
// only the loop is tested.
#if __has_include("latest.h")
#include "latest.h"
#define HAS_LATEST 1
#endif
#include "control_loop.h"
#include "fake_motors.h"

using namespace trlc;
using namespace trlc_test;

static constexpr int READERS = 3;

#ifdef HAS_LATEST
struct Value {
    uint64_t n = 7;             // what a reader gets before the first publish
    std::array<uint64_t, 24> same = {7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7};
    uint8_t tail = 7;           // a size that is no multiple of a word
};

static Value value_of(uint64_t n) {
    Value v;
    v.n = n;
    v.same.fill(n);
    v.tail = static_cast<uint8_t>(n);
    return v;
}

static bool whole(const Value& v) {
    for (uint64_t x : v.same) if (x != v.n) return false;
    return v.tail == static_cast<uint8_t>(v.n);
}

static void test_default_until_published_then_the_newest() {
    Latest<Value, 3> latest;
    assert(latest.read().n == 7 && whole(latest.read()));
    for (uint64_t n = 100; n < 200; ++n) {
        latest.publish(value_of(n));
        assert(latest.read().n == n && whole(latest.read()));
    }
    std::printf("  default until published, then the newest: PASS\n");
}

// A reader that is overtaken in the middle of its copy, without threads: after one word of
// the copy, whichever it is, `during` more values are published. The writer comes back to the
// slot being copied with the 8th, so up to 6 leave the copy as it is, and from 7 on (the 8th
// may be under way by then) the reader copies the newest instead.
static void test_overtaken_during_a_copy() {
    constexpr size_t WORDS = (sizeof(Value) + 7) / 8;
    constexpr uint64_t KEPT = 6;
    // start: the slot the copy is in, once around all eight.
    for (uint64_t start = 1; start <= 8; ++start) {
        for (size_t at = 0; at < WORDS; ++at) {
            for (uint64_t during = 0; during <= 20; ++during) {
                // overtaken: in how many copies in a row.
                for (int overtaken = 1; overtaken <= 3; ++overtaken) {
                    Latest<Value, 8> latest;
                    uint64_t n = 100;
                    for (uint64_t i = 0; i < start; ++i) latest.publish(value_of(++n));
                    const uint64_t before = n;
                    int copies = 0;
                    const Value v = latest.read([&](size_t word) {
                        if (word == 0) ++copies;
                        if (word != at || copies > overtaken) return;
                        for (uint64_t i = 0; i < during; ++i) latest.publish(value_of(++n));
                    });
                    assert(whole(v));
                    assert(copies == (during <= KEPT ? 1 : overtaken + 1));
                    assert(v.n == (during <= KEPT ? before : n));
                }
            }
        }
    }
    std::printf("  overtaken in the middle of a copy: up to 6 values keep it, 7 or more copy again: PASS\n");
}

// The writer publishes without a pause, far faster than any loop.
template <size_t SLOTS>
static void test_no_torn_or_old_value(uint64_t publishes) {
    Latest<Value, SLOTS> latest;
    std::atomic<bool> done{false};
    std::atomic<int> reading{0};
    std::array<uint64_t, READERS> reads = {}, torn = {}, backwards = {}, empty = {};
    latest.publish(value_of(1000));
    std::vector<std::thread> readers;
    for (size_t r = 0; r < READERS; ++r) {
        readers.emplace_back([&, r] {
            uint64_t last = 0;
            reading.fetch_add(1);
            do {
                const Value v = latest.read();
                ++reads[r];
                if (!whole(v)) ++torn[r];
                if (v.n < 1000) ++empty[r];
                if (v.n < last) ++backwards[r];
                last = v.n;
            } while (!done.load());
        });
    }
    while (reading.load() < READERS) std::this_thread::yield();
    for (uint64_t i = 1; i <= publishes; ++i) latest.publish(value_of(1000 + i));
    done.store(true);
    for (auto& t : readers) t.join();
    uint64_t all = 0;
    for (size_t r = 0; r < READERS; ++r) {
        assert(reads[r] > 0 && torn[r] == 0 && empty[r] == 0 && backwards[r] == 0);
        all += reads[r];
    }
    assert(latest.read().n == 1000 + publishes);
    std::printf("  %zu slots, %llu publishes, %llu reads, none torn, empty or older than the last: PASS\n",
                SLOTS, static_cast<unsigned long long>(publishes), static_cast<unsigned long long>(all));
}
#endif

// The loop itself, every reader of its state and health, with seven motors that are on and
// stand at 0.1 rad. Returns the reads that were empty or did not fit together.
static uint64_t bad_reads_of_a_running_loop(double hz, uint64_t cycles) {
    auto s = dk1_motors();
    for (size_t id = 1; id <= 7; ++id) s->motor[id].tau = 0.5f;
    RtLoopConfig cfg = dk1_config();
    cfg.loop_hz = hz;
    // The gripper is left alone, so it stands at 0.1 rad like the joints.
    cfg.gripper_home_at_start = false;
    RtControlLoop loop(cfg, std::make_unique<FakeMotorBus>(s));
    loop.start();
    std::atomic<bool> done{false};
    std::array<std::atomic<uint64_t>, 5> reads = {}, bad = {};
    const auto there = [](double x, double at) { return std::fabs(x - at) < 0.02; };
    const auto reader = [&](size_t kind, auto read_is_good) {
        return std::thread([&, kind, read_is_good]() mutable {
            do {
                if (!read_is_good()) bad[kind].fetch_add(1);
                reads[kind].fetch_add(1);
            } while (!done.load());
        });
    };
    std::vector<std::thread> readers;
    uint64_t last_cycle = 0;
    bool past_warmup = false;
    readers.push_back(reader(0, [&]() {
        const HealthState h = loop.get_health();
        // Before the first cycle there is no health yet, and a motor's first answers come later.
        if (!past_warmup) {
            past_warmup = h.loop_count > 20;
            return true;
        }
        bool good = h.loop_count >= last_cycle;
        last_cycle = std::max(last_cycle, h.loop_count);
        for (size_t i = 0; i < 7; ++i) {
            good = good && h.motor_state_code[i] == 1 && !h.motor_stale[i];
            // Every motor answers in every cycle.
            good = good && h.motor_last_seen_cycle[i] == h.motor_last_seen_cycle[0];
        }
        return good;
    }));
    readers.push_back(reader(1, [&]() {
        const JointState j = loop.get_joint_state();
        bool good = true;
        for (size_t i = 0; i < 6; ++i) good = good && there(j.pos[i], 0.1) && there(j.torque[i], 0.5);
        return good;
    }));
    readers.push_back(reader(2, [&]() {
        const GripperState g = loop.get_gripper_motor_state();
        return there(g.pos, 0.1) && there(g.torque, 0.5);
    }));
    readers.push_back(reader(3, [&]() {
        // The gripper range is 0 to -4.7 rad: 0.1 rad is open, the torque tells an empty read.
        return there(loop.get_gripper_state().torque, 0.5);
    }));
    readers.push_back(reader(4, [&]() {
        // The newest sample, and a time before the first one: a full ring is searched to its end.
        TimedJointSnapshot snap;
        bool good = !loop.get_state_at(1, snap);
        if (loop.get_state_at(std::numeric_limits<uint64_t>::max(), snap)) {
            good = good && snap.ts_mono_ns > 0 && there(snap.gripper.torque, 0.5);
            for (size_t i = 0; i < 6; ++i) good = good && there(snap.joints.pos[i], 0.1);
        }
        return good;
    }));
    while (loop.get_perf().loop_count < cycles) std::this_thread::yield();
    done.store(true);
    for (auto& t : readers) t.join();
    assert(loop.stop());
    uint64_t all_bad = 0;
    std::printf("  the loop at %.0f Hz, %llu cycles, bad reads/reads: ", hz, static_cast<unsigned long long>(cycles));
    const char* names[5] = {"health", "joints", "gripper motor", "gripper", "state at a time"};
    for (size_t k = 0; k < 5; ++k) {
        assert(reads[k].load() > 0);
        all_bad += bad[k].load();
        std::printf("%s %llu/%llu%s", names[k], static_cast<unsigned long long>(bad[k].load()),
                    static_cast<unsigned long long>(reads[k].load()), k < 4 ? ", " : "\n");
    }
    return all_bad;
}

// Motors in memory that call back whenever the loop's start opens their bus.
class CallingBus : public FakeMotorBus {
public:
    CallingBus(std::shared_ptr<Shared> s, std::function<void()> on_open)
        : FakeMotorBus(std::move(s)), on_open_(std::move(on_open)) {}
    bool open(const std::string& device) override {
        on_open_();
        return FakeMotorBus::open(device);
    }

private:
    std::function<void()> on_open_;
};

// A loop that is started again shows nothing of its last run, neither during the start nor
// with its first cycles.
static void test_a_restart_shows_nothing_of_the_last_run() {
    auto s = dk1_motors();
    RtLoopConfig cfg = dk1_config();
    cfg.gripper_home_at_start = false;
    RtControlLoop* self = nullptr;
    std::vector<HealthState> at_open;
    RtControlLoop loop(cfg, std::make_unique<CallingBus>(s, [&] { at_open.push_back(self->get_health()); }));
    self = &loop;
    loop.start();
    while (loop.get_health().loop_count < 50) std::this_thread::yield();
    {
        // The bus dies: the run ends with a lost bus and motors that did not answer.
        std::lock_guard<std::mutex> g(s->mu);
        for (auto& m : s->motor) m.silent = true;
    }
    while (!loop.get_health().comm_loss) std::this_thread::yield();
    assert(loop.stop());
    const HealthState last = loop.get_health();
    assert(last.comm_loss && last.loop_count >= 50);  // after the stop it still tells how the run ended
    {
        std::lock_guard<std::mutex> g(s->mu);
        for (auto& m : s->motor) m.silent = false;
    }
    loop.start();
    HealthState h = loop.get_health();
    while (h.loop_count == 0) {
        assert(!h.comm_loss && h.total_tx_frames == 0);
        std::this_thread::yield();
        h = loop.get_health();
    }
    assert(!h.comm_loss && h.total_rx_bytes < last.total_rx_bytes);
    for (size_t i = 0; i < 7; ++i) assert(!h.motor_stale[i] && h.motor_last_seen_cycle[i] <= h.loop_count);
    assert(loop.stop());
    assert(at_open.size() == 2);
    for (const HealthState& o : at_open) {
        assert(o.loop_count == 0 && !o.comm_loss && o.total_rx_bytes == 0);
        for (size_t i = 0; i < 7; ++i) assert(!o.motor_stale[i] && o.motor_state_code[i] == 0);
    }
    std::printf("  a restart shows nothing of the last run: PASS\n");
}

int main(int argc, char** argv) {
    // More cycles for a long run by hand: test_latest 250000
    const uint64_t cycles = argc > 1 ? std::stoull(argv[1]) : 20000;
    std::printf("latest value tests:\n");
#ifdef HAS_LATEST
    test_default_until_published_then_the_newest();
    test_overtaken_during_a_copy();
    test_no_torn_or_old_value<3>(300000);
    test_no_torn_or_old_value<8>(300000);
#endif
    test_a_restart_shows_nothing_of_the_last_run();
    assert(bad_reads_of_a_running_loop(250.0, cycles / 40) == 0);
    assert(bad_reads_of_a_running_loop(10000.0, cycles) == 0);
    std::printf("All latest value tests passed!\n");
    return 0;
}
