#include "encoder_sensor.hpp"
#include <cmath>
#include <cstdlib>
#include <ctime>

// ─────────────────────────────────────────────────────────────────────────────
//  encoder_sensor.cpp
//  Base implementation of EncoderSensor.
//  Real register reads go in a subclass overriding readHardware().
//  This base provides:
//    - Cumulative tick management
//    - Glitch detection (runaway delta)
//    - dt computation and dropout detection
// ─────────────────────────────────────────────────────────────────────────────

namespace fusion {

// ── getRawEncoderData ─────────────────────────────────────────────────────────
bool EncoderSensor::getRawEncoderData(EncoderRaw& out) {

    int32_t  left_ticks  = 0;
    int32_t  right_ticks = 0;
    uint64_t stamp_ns    = 0;

    // Step 1: read cumulative tick counts from hardware
    if (!readHardware(left_ticks, right_ticks, stamp_ns)) {
        return false;
    }

    read_count_++;

    // Step 2: compute dt
    double dt = 1.0 / cfg_.expected_rate_hz; // safe default
    if (prev_stamp_ns_ > 0) {
        dt = static_cast<double>(stamp_ns - prev_stamp_ns_) * 1e-9;
        if (dt <= 0.0 || dt > 0.5) {
            // backwards clock or large dropout — use expected period
            dropout_count_++;
            dt = 1.0 / cfg_.expected_rate_hz;
        }
    }

    // Step 3: glitch detection.
    // delta_ticks is how many ticks the wheel turned since last reading.
    // At 100 Hz and max robot speed, this should be small.
    // A very large delta usually means the encoder counter rolled over
    // (32-bit signed wraps at ±2^31) or there was a hardware spike.
    int32_t delta_left  = left_ticks  - prev_ticks_left_;
    int32_t delta_right = right_ticks - prev_ticks_right_;

    if (std::abs(delta_left)  > cfg_.max_delta_ticks ||
        std::abs(delta_right) > cfg_.max_delta_ticks) {
        // Clamp the delta to limit damage to the kinematic step.
        // The SlipDetector and Mahalanobis gate will also catch this.
        glitch_count_++;
        delta_left  = (delta_left  > 0) ?  cfg_.max_delta_ticks : -cfg_.max_delta_ticks;
        delta_right = (delta_right > 0) ?  cfg_.max_delta_ticks : -cfg_.max_delta_ticks;
        // Reconstruct clamped cumulative counts
        left_ticks  = prev_ticks_left_  + delta_left;
        right_ticks = prev_ticks_right_ + delta_right;
    }

    // Step 4: update state
    prev_stamp_ns_    = stamp_ns;
    prev_ticks_left_  = left_ticks;
    prev_ticks_right_ = right_ticks;

    // Step 5: fill output struct
    out.ticks_left  = left_ticks;
    out.ticks_right = right_ticks;
    out.stamp_ns    = stamp_ns;
    out.dt          = dt;

    // Step 6: notify callback
    if (callback_) {
        callback_(out);
    }

    return true;
}

// ── ticksToMetres ─────────────────────────────────────────────────────────────
// Convert tick delta to linear distance for one wheel (metres).
//   arc_length = (delta_ticks / ticks_per_rev) * 2π * wheel_radius
double EncoderSensor::ticksToMetres(int delta_ticks) const {
    return (static_cast<double>(delta_ticks) / cfg_.ticks_per_rev)
           * 2.0 * M_PI * cfg_.wheel_radius_m;
}

// ── readHardware (stub) ───────────────────────────────────────────────────────
// Subclass overrides this with real GPIO counter register reads.
bool EncoderSensor::readHardware(int32_t& left_ticks, int32_t& right_ticks,
                                  uint64_t& stamp_ns) {
    // Stub: simulate straight-line motion at 0.1 m/s
    static int32_t sim_left  = 0;
    static int32_t sim_right = 0;
    // 0.1 m/s → ticks/cycle = (0.1 m/s / (2π * r)) * ticks_per_rev / rate_hz
    int32_t ticks_per_cycle = static_cast<int32_t>(
        (0.1 / (2.0 * M_PI * cfg_.wheel_radius_m))
        * cfg_.ticks_per_rev
        / cfg_.expected_rate_hz);
    sim_left  += ticks_per_cycle;
    sim_right += ticks_per_cycle;
    left_ticks  = sim_left;
    right_ticks = sim_right;
    stamp_ns    = nowNs();
    return true;
}

// ── nowNs ─────────────────────────────────────────────────────────────────────
uint64_t EncoderSensor::nowNs() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL
         + static_cast<uint64_t>(ts.tv_nsec);
}

}