// Every byte the loop sends to a DK1, and when, against a golden record.
//
// The loop drives more than one kind of arm now. This test pins what a DK1 gets: it runs
// the real loop (start, gripper homing, a scripted stream of targets, a gripper that closes
// on a part, a motor that goes silent, then the whole bus, stop) against seven scripted DK1
// motors and compares every frame and its send time with dk1_frames.golden, which was
// written by the loop of commit 190b09e, before the loop learned about other arms.
//
// To make that exact, nothing here runs on real time or on a real device (virtual_rig.h),
// and the script runs inside the loop thread's cycle sleep, so a target always arrives at
// the same point of the same cycle. This file and virtual_rig.h use only what the loop had
// at 190b09e, so the same source builds against both.
//
//   test_dk1_frames <golden>            compare (the test)
//   test_dk1_frames --dump <file>       write every frame as text, for a diff of two builds
//   test_dk1_frames --dump <file> refused   the same run with a board that takes no frame for
//                                       30 cycles while the targets move (compare_dk1_frames.sh)
//   test_dk1_frames --write <golden>    write the golden record (only from the old loop)
//
// Linux only: the clock functions of a program cannot be replaced this way elsewhere. The
// gravity torques come from MuJoCo, so the golden record holds for the machine type it was
// written on (x86-64) and is not compared on another.
#if !defined(__linux__)
#include <cstdio>
int main() {
    std::printf("test_dk1_frames: skipped, Linux only\n");
    return 0;
}
#else

#include <fstream>

#include "virtual_rig.h"

// --- the run -------------------------------------------------------------------

// Six links without meshes, so the gravity torques are in the frames too.
static std::string write_model() {
    const std::string path = "/tmp/test_dk1_frames_" + std::to_string(::getpid()) + ".xml";
    std::ofstream f(path);
    f << "<mujoco><option gravity='0 0 -9.81'/><worldbody>";
    for (int i = 0; i < 6; ++i) {
        f << "<body pos='0.1 0 0'><joint type='hinge' axis='0 1 0'/>"
             "<inertial pos='0.1 0 0' mass='1' diaginertia='0.01 0.01 0.01'/>";
    }
    for (int i = 0; i < 6; ++i) f << "</body>";
    f << "</worldbody></mujoco>";
    return path;
}

// A triangle wave from exact steps: the same numbers on every machine.
static double tri(int k, int period) {
    const int p = k % period;
    const int half = period / 2;
    return static_cast<double>(p < half ? p : period - p) / static_cast<double>(half);
}

// refused: the board takes no frame from cycle 100 to 129, in the middle of the stream of
// targets (under the 50 cycles of comm loss). Not part of the golden record.
static std::vector<std::string> run(bool refused = false) {
    vclock::main_thread = pthread_self();
    for (int id = 1; id <= 3; ++id) {
        board::motor[id].dq_max = 8.0f;
        board::motor[id].tau_max = 28.0f;
    }

    RtLoopConfig cfg;   // every field the DK1's, but the ones a test machine needs
    cfg.serial_port = "scripted";
    cfg.label = "left";
    cfg.rt_use_mlockall = false;
    cfg.rt_priority = 0;
    cfg.model_path = write_model();
    const MotorType types[7] = {MotorType::DM4340, MotorType::DM4340, MotorType::DM4340, MotorType::DM4310,
                                MotorType::DM4310, MotorType::DM4310, MotorType::DM4310};
    for (int i = 0; i < 7; ++i) {
        MotorDescriptor m;
        m.name = i < 6 ? "joint_" + std::to_string(i + 1) : "gripper";
        m.type = types[i];
        m.slave_id = static_cast<uint16_t>(i + 1);
        m.master_id = static_cast<uint16_t>(0x11 + i);
        cfg.motors.push_back(m);
    }

    std::mutex mu;
    std::condition_variable cv;
    bool done = false;
    RtControlLoop loop(cfg);

    static constexpr int kStreamFrom = 40, kStreamTo = 240, kSilentAt = 300, kAllSilentAt = 420, kEnd = 520;
    vclock::at_cycle_end = [&](int c) {
        if (c >= kStreamFrom && c < kStreamTo) {   // a stream of targets, one per cycle
            const int k = c - kStreamFrom;
            double q[6];
            const double amp[6] = {0.5, 0.4, 0.6, 0.8, 0.7, 1.0};
            const int period[6] = {200, 160, 120, 100, 80, 50};
            for (int j = 0; j < 6; ++j) q[j] = 0.1 + amp[j] * tri(k, period[j]);
            loop.command_joint_pos(q);
            loop.command_gripper(0.6 * static_cast<double>(k) / static_cast<double>(kStreamTo - kStreamFrom));
        }
        if (refused && c == 100) board::refuse_writes.store(true);
        if (refused && c == 130) board::refuse_writes.store(false);
        if (c == kStreamTo) {   // close fully, on a part
            board::motor[7].blocked = true;
            board::motor[7].block_at = board::motor[7].pos - 0.5f;
            loop.command_gripper(1.0);
        }
        if (c > kStreamTo && c < kEnd && c % 10 == 0) {   // the targets stay, commands keep coming
            const double q[6] = {0.1, 0.1, 0.1, 0.1, 0.1, 0.1};
            loop.command_joint_pos(q);
            loop.command_gripper(1.0);
        }
        if (c == kSilentAt) board::motor[5].silent = true;   // one motor: the loop marks it stale
        if (c == kAllSilentAt) {                              // the bus: the loop gives up and lets go
            for (int id = 1; id <= 7; ++id) board::motor[id].silent = true;
        }
        if (c == kEnd) {
            {
                std::lock_guard<std::mutex> g(mu);
                done = true;
                vclock::script_done.store(true);
            }
            cv.notify_all();
            // Wait for stop(): it sets its flag and then reads the clock.
            while (vclock::main_calls_after_done.load() == 0) vclock::real_pause();
        }
    };

    loop.start();
    {
        std::unique_lock<std::mutex> g(mu);
        cv.wait(g, [&] { return done; });
    }
    const bool stopped = loop.stop(2000);
    assert(stopped);
    (void)stopped;
    vclock::at_cycle_end = nullptr;
    ::unlink(cfg.model_path.c_str());
    return board::log;
}

static uint64_t fnv(uint64_t h, const std::string& s) {
    for (unsigned char ch : s) {
        h ^= ch;
        h *= 1099511628211ULL;
    }
    h ^= '\n';
    h *= 1099511628211ULL;
    return h;
}

// The record: the number of frames, then one hash per 50 frames, so a difference is found
// near where it starts.
static std::vector<std::string> record_of(const std::vector<std::string>& frames) {
    std::vector<std::string> out;
    out.push_back("frames " + std::to_string(frames.size()));
    uint64_t h = 1469598103934665603ULL;
    for (size_t i = 0; i < frames.size(); ++i) {
        h = fnv(h, frames[i]);
        if ((i + 1) % 50 == 0 || i + 1 == frames.size()) {
            char line[64];
            std::snprintf(line, sizeof(line), "%zu %016llx", i + 1, static_cast<unsigned long long>(h));
            out.emplace_back(line);
        }
    }
    return out;
}

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "";
    const bool refused = mode == "--dump" && argc > 3 && std::string(argv[3]) == "refused";
    const std::vector<std::string> frames = run(refused);
    if (mode == "--dump" && argc > 2) {
        std::ofstream f(argv[2]);
        for (const auto& l : frames) f << l << "\n";
        std::printf("test_dk1_frames: %zu frames written\n", frames.size());
        return 0;
    }
    const std::vector<std::string> rec = record_of(frames);
    if (mode == "--write" && argc > 2) {
        std::ofstream f(argv[2]);
        for (const auto& l : rec) f << l << "\n";
        std::printf("test_dk1_frames: golden record of %zu frames written\n", frames.size());
        return 0;
    }
    std::printf("test_dk1_frames\n");
#if !defined(__x86_64__)
    std::printf("  ran %zu frames, not compared: the golden record is from an x86-64 machine\n", frames.size());
    return 0;
#else
    if (argc < 2) {
        std::fprintf(stderr, "usage: test_dk1_frames <golden>\n");
        return 2;
    }
    std::ifstream f(argv[1]);
    std::vector<std::string> want;
    for (std::string l; std::getline(f, l);) want.push_back(l);
    if (want.empty()) {
        std::fprintf(stderr, "  no golden record at %s\n", argv[1]);
        return 1;
    }
    for (size_t i = 0; i < want.size() || i < rec.size(); ++i) {
        const std::string a = i < rec.size() ? rec[i] : "(nothing)";
        const std::string b = i < want.size() ? want[i] : "(nothing)";
        if (a == b) continue;
        std::fprintf(stderr,
                     "  a DK1 gets other frames than from the loop of 190b09e.\n"
                     "  first difference in record line %zu: now '%s', golden '%s'\n"
                     "  frames up to there:\n",
                     i + 1, a.c_str(), b.c_str());
        const size_t end = i == 0 ? 0 : i * 50;
        for (size_t k = end >= 60 ? end - 60 : 0; k < end && k < frames.size(); ++k) {
            std::fprintf(stderr, "    %5zu %s\n", k + 1, frames[k].c_str());
        }
        std::fprintf(stderr, "  compare two builds frame by frame with --dump <file> and diff.\n");
        return 1;
    }
    std::printf("  %zu frames and their send times equal the loop of 190b09e: PASS\n", frames.size());
    return 0;
#endif
}

#endif  // __linux__
