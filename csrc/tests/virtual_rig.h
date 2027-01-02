// The loop without a device and without real time, for tests that must give the same result
// on every run (test_dk1_frames.cpp, test_start_timing.cpp). Include it in exactly one source
// file of a test program, and do not link serial_port.cpp:
//  - SerialPort (serial_port.h) is defined here. A write is answered by seven scripted
//    Damiao motors, in the loop's own thread.
//  - The clock is virtual. clock_gettime, clock_nanosleep and nanosleep are defined here and
//    take the place of the C library's for the whole program: a sleep or a wait for an
//    answer moves the virtual clock and returns at once, and nothing else moves it. The loop's thread is the only one that moves the clock
//    while it lives (pthread_create and pthread_join are wrapped to know when that is).
//  - vclock::at_cycle_end runs inside the loop thread's cycle sleep, so whatever a test does
//    there happens at the same point of the same cycle on every run.
// It uses only what the loop had at commit 190b09e. Linux only: the clock functions of a
// program cannot be replaced this way elsewhere.
#pragma once

#include <dlfcn.h>
#include <poll.h>
#include <pthread.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <cassert>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "control_loop.h"
#include "dm_protocol.h"
#include "serial_port.h"

using namespace trlc;

// --- the virtual clock ---------------------------------------------------------

namespace vclock {
std::atomic<uint64_t> now{1000000000ULL};   // ns
std::atomic<bool> loop_thread_lives{false};
pthread_t main_thread;
std::atomic<int> cycle{-1};                 // cycle sleeps of the loop thread so far
std::function<void(int)> at_cycle_end;      // the script, run in the loop thread
std::atomic<bool> script_done{false};
std::atomic<int> main_calls_after_done{0};
std::atomic<int> reads_without_a_wait{0};

bool is_main() { return pthread_equal(pthread_self(), main_thread) != 0; }
// The one thread that may move the clock: the loop's while it lives, else the main thread.
bool drives() { return loop_thread_lives.load() ? !is_main() : is_main(); }

void real_pause() { ::poll(nullptr, 0, 1); }

void sleep_for(uint64_t ns) {
    if (drives()) {
        reads_without_a_wait.store(0);
        now.fetch_add(ns);
    } else {
        if (script_done.load()) main_calls_after_done.fetch_add(1);
        real_pause();
    }
}

void sleep_until(uint64_t target) {
    if (!drives()) {
        if (script_done.load()) main_calls_after_done.fetch_add(1);
        real_pause();
        return;
    }
    reads_without_a_wait.store(0);
    if (target > now.load()) now.store(target);
    if (!is_main()) {
        const int c = cycle.fetch_add(1) + 1;
        if (at_cycle_end) at_cycle_end(c);
    }
}
}  // namespace vclock

extern "C" {

int clock_gettime(clockid_t id, struct timespec* ts) noexcept {
    if (id != CLOCK_MONOTONIC) return static_cast<int>(::syscall(SYS_clock_gettime, id, ts));
    // Reading the clock takes no time: the clock moves only when the code waits. The one
    // exception ends a loop that watches the clock without ever waiting.
    if (vclock::drives() && vclock::reads_without_a_wait.fetch_add(1) > 100000) vclock::now.fetch_add(1000);
    const uint64_t t = vclock::now.load();
    if (!vclock::drives() && vclock::script_done.load()) vclock::main_calls_after_done.fetch_add(1);
    ts->tv_sec = static_cast<time_t>(t / 1000000000ULL);
    ts->tv_nsec = static_cast<long>(t % 1000000000ULL);
    return 0;
}

int clock_nanosleep(clockid_t, int flags, const struct timespec* req, struct timespec*) {
    const uint64_t t = static_cast<uint64_t>(req->tv_sec) * 1000000000ULL + static_cast<uint64_t>(req->tv_nsec);
    if (flags & TIMER_ABSTIME) {
        vclock::sleep_until(t);
    } else {
        vclock::sleep_for(t);
    }
    return 0;
}

int nanosleep(const struct timespec* req, struct timespec*) {
    vclock::sleep_for(static_cast<uint64_t>(req->tv_sec) * 1000000000ULL + static_cast<uint64_t>(req->tv_nsec));
    return 0;
}

using ThreadFn = void* (*)(void*);
int pthread_create(pthread_t* t, const pthread_attr_t* attr, ThreadFn fn, void* arg) noexcept {
    static const auto real = reinterpret_cast<int (*)(pthread_t*, const pthread_attr_t*, ThreadFn, void*)>(
        ::dlsym(RTLD_NEXT, "pthread_create"));
    vclock::loop_thread_lives.store(true);  // before the thread exists: the main thread stops moving the clock
    return real(t, attr, fn, arg);
}

int pthread_join(pthread_t t, void** ret) {
    static const auto real = reinterpret_cast<int (*)(pthread_t, void**)>(::dlsym(RTLD_NEXT, "pthread_join"));
    const int r = real(t, ret);
    vclock::loop_thread_lives.store(false);  // only now the main thread moves the clock again
    return r;
}

}  // extern "C"

// --- seven scripted DK1 motors behind the serial board -------------------------

namespace board {

struct Sent {
    bool from_loop_thread;
    int cycle;
    uint64_t t_ns;
    uint32_t can_id;
    uint8_t data[8];
};

struct Motor {
    float q_max = 12.5f, dq_max = 30.0f, tau_max = 10.0f;
    uint8_t code = 0;
    bool silent = false;
    uint32_t mode = 1;
    float pos = 0.1f, vel = 0.0f, tau = 0.0f;
    bool blocked = false;       // the gripper: a part between the fingers
    float block_at = 0.0f;
};

Motor motor[8];
struct Reply {
    uint64_t ready_ns;
    std::vector<uint8_t> packet;
};
std::deque<Reply> rx;
std::vector<std::string> log;   // one line per frame the loop wrote
std::vector<Sent> sent;         // the same, taken apart
// How long a motor takes to answer. 0: at once. More: the loop has to wait for every answer,
// as with the slowest motor it still accepts.
uint64_t reply_delay_ns = 0;
// A bus that is slow to take a switch-on frame: the write of each one lasts this long.
uint64_t slow_switch_on_ns = 0;
// An adapter that takes no frame: every write fails and nothing reaches a motor.
std::atomic<bool> refuse_writes{false};
// An adapter that stops in the middle of a cycle: it takes no frame to this motor or to one
// after it (1 to 7). 0: it takes them all.
std::atomic<int> refuse_from_motor{0};
int refused = 0;

// Seven motors as after power-up, nothing sent yet, for a second run in the same program.
void reset() {
    for (auto& m : motor) m = Motor{};
    rx.clear();
    log.clear();
    sent.clear();
    reply_delay_ns = 0;
    slow_switch_on_ns = 0;
    refuse_writes.store(false);
    refuse_from_motor.store(0);
    refused = 0;
    vclock::cycle.store(-1);
}

void reply(uint32_t id, const uint8_t* data8) {
    std::vector<uint8_t> p(16, 0);
    p[0] = 0xAA;
    p[1] = 0x11;
    p[3] = id & 0xFF;
    p[4] = (id >> 8) & 0xFF;
    std::memcpy(p.data() + 7, data8, 8);
    p[15] = 0x55;
    rx.push_back({vclock::now.load() + reply_delay_ns, p});
}

void reply_state(uint8_t id) {
    const Motor& m = motor[id];
    if (m.silent) return;
    const uint16_t q = float_to_uint(m.pos, -m.q_max, m.q_max, 16);
    const uint16_t dq = float_to_uint(m.vel, -m.dq_max, m.dq_max, 12);
    const uint16_t t = float_to_uint(m.tau, -m.tau_max, m.tau_max, 12);
    uint8_t d[8];
    d[0] = static_cast<uint8_t>(id | (m.code << 4));
    d[1] = q >> 8;
    d[2] = q & 0xFF;
    d[3] = dq >> 4;
    d[4] = static_cast<uint8_t>(((dq & 0xF) << 4) | ((t >> 8) & 0xF));
    d[5] = t & 0xFF;
    d[6] = 30;
    d[7] = 31;
    reply(0x10u + id, d);
}

void handle(uint32_t can_id, const uint8_t* d) {
    if (can_id == 0x7FF) {   // registers and refresh
        const uint8_t id = d[0];
        if (id < 1 || id > 7) return;
        Motor& m = motor[id];
        if (d[2] == 0xCC) {
            reply_state(id);
        } else if (d[2] == 0x55 || d[2] == 0x33 || d[2] == 0xAA) {
            if (d[2] == 0x55 && d[3] == 10) m.mode = d[4];
            if (m.silent) return;
            uint8_t ack[8];
            std::memcpy(ack, d, 8);
            if (d[3] == 10) {
                ack[4] = static_cast<uint8_t>(m.mode);
                ack[5] = ack[6] = ack[7] = 0;
            }
            reply(0x10u + id, ack);
        }
        return;
    }
    const uint8_t id = static_cast<uint8_t>(can_id & 0xFF);
    if (id < 1 || id > 7) return;
    Motor& m = motor[id];
    static const uint8_t ff7[7] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    if (can_id < 0x100 && std::memcmp(d, ff7, 7) == 0 && d[7] >= 0xFB) {
        if (d[7] == 0xFC && m.code < 8) m.code = 1;
        if (d[7] == 0xFD && m.code < 8) m.code = 0;
        if (d[7] == 0xFE) m.pos = 0.0f;
        if (d[7] == 0xFB && m.code >= 8) m.code = 0;
        reply_state(id);
        return;
    }
    if (can_id >= 0x300) {            // position with a current limit: the gripper in a run
        if (m.mode == 4 && m.code == 1) {
            float target;
            std::memcpy(&target, d, 4);
            float step = target - m.pos;
            if (step > 0.03f) step = 0.03f;
            if (step < -0.03f) step = -0.03f;
            float next = m.pos + step;
            const bool held = m.blocked && next < m.block_at;   // closing is towards negative
            if (held) next = m.block_at;
            m.vel = (next - m.pos) * 250.0f;
            m.pos = next;
            m.tau = held ? -0.75f : 0.0f;
        }
    } else if (can_id >= 0x200) {     // speed: the gripper homing of a DK1
        if (m.mode == 3 && m.code == 1) m.tau = 2.0f;   // at its stop at once
    } else {                          // MIT
        if (m.mode == 1 && m.code == 1) {
            const uint16_t q = static_cast<uint16_t>((d[0] << 8) | d[1]);
            const uint16_t t = static_cast<uint16_t>(((d[6] & 0xF) << 8) | d[7]);
            const float want = uint_to_float(q, -m.q_max, m.q_max, 16);
            const float next = m.pos + 0.25f * (want - m.pos);
            m.vel = (next - m.pos) * 250.0f;
            m.pos = next;
            m.tau = uint_to_float(t, -m.tau_max, m.tau_max, 12);
        }
    }
    reply_state(id);
}

void on_write(const uint8_t* buf, size_t n) {
    char line[160];
    int at = std::snprintf(line, sizeof(line), "%c %5d %13llu ", vclock::is_main() ? 'M' : 'L',
                           vclock::cycle.load(), static_cast<unsigned long long>(vclock::now.load()));
    for (size_t i = 0; i < n && at < 150; ++i) at += std::snprintf(line + at, sizeof(line) - static_cast<size_t>(at), "%02X", buf[i]);
    log.emplace_back(line);
    if (n != 30) return;
    const uint32_t can_id = static_cast<uint32_t>(buf[13]) | (static_cast<uint32_t>(buf[14]) << 8);
    Sent s{!vclock::is_main(), vclock::cycle.load(), vclock::now.load(), can_id, {}};
    std::memcpy(s.data, buf + 21, 8);
    sent.push_back(s);
    if (slow_switch_on_ns > 0 && can_id < 0x100 && buf[28] == 0xFC && buf[27] == 0xFF) {
        vclock::sleep_for(slow_switch_on_ns);
    }
    handle(can_id, buf + 21);
}

}  // namespace board

// --- SerialPort, in place of serial_port.cpp -----------------------------------

namespace trlc {

SerialPort::~SerialPort() = default;

bool SerialPort::open(const std::string&, int) {
    fd_ = 1000;
    return true;
}

void SerialPort::close() { fd_ = -1; }

bool SerialPort::close_bounded(int) {
    fd_ = -1;
    return true;
}

bool SerialPort::write(const uint8_t* buf, size_t n, int) {
    if (board::refuse_writes.load()) {
        ++board::refused;
        return false;
    }
    if (const int from = board::refuse_from_motor.load(); from > 0 && n == 30) {
        const int to = static_cast<int>(buf[13]) | (static_cast<int>(buf[14]) << 8);
        if (to >= from && to <= 7) {
            ++board::refused;
            return false;
        }
    }
    board::on_write(buf, n);
    return true;
}

size_t SerialPort::read_all(uint8_t* buf, size_t max) {
    size_t n = 0;
    while (!board::rx.empty() && board::rx.front().ready_ns <= vclock::now.load() && n + 16 <= max) {
        std::memcpy(buf + n, board::rx.front().packet.data(), 16);
        board::rx.pop_front();
        n += 16;
    }
    return n;
}

size_t SerialPort::read_with_timeout(uint8_t* buf, size_t max, int timeout_us) {
    size_t n = read_all(buf, max);
    if (n > 0 || timeout_us <= 0) return n;
    // Nothing there yet: the real port waits, until an answer comes or the timeout is over.
    const uint64_t wait_ns = static_cast<uint64_t>(timeout_us) * 1000ULL;
    const uint64_t t = vclock::now.load();
    if (!board::rx.empty() && board::rx.front().ready_ns <= t + wait_ns) {
        vclock::sleep_for(board::rx.front().ready_ns - t);
        return read_all(buf, max);
    }
    vclock::sleep_for(wait_ns);
    return 0;
}

}  // namespace trlc
