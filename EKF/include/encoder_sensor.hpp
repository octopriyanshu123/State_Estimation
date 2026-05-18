#pragma once

#include "types.hpp"
#include <cstdint>
#include <functional>

// ─────────────────────────────────────────────────────────────────────────────
//  encoder_sensor.hpp
//
//  Owns the wheel encoder hardware connection for a differential drive robot.
//  Responsibilities:
//    1. Read cumulative tick counts from left and right encoders
//    2. Attach hardware timestamps
//    3. Expose getRawEncoderData() for the fusion pipeline
//
//  Not implemented here:
//    - Forward kinematics (v_linear, v_angular) → done in EncoderPreprocessor
//    - Slip detection → done in SlipDetector
// ─────────────────────────────────────────────────────────────────────────────

namespace fusion {

class EncoderSensor {
public:

    // ── Configuration ────────────────────────────────────────────────────────

    struct Config {
        // Wheel radius (metres).  Measure from the actual tyre, not the URDF.
        double wheel_radius_m = 0.075;

        // Distance between the two wheel contact points (metres).
        // Also called wheelbase or track width.
        double wheelbase_m = 0.35;

        // Encoder resolution: how many ticks per full wheel revolution.
        // e.g. 2048 ticks/rev means one tick = 360°/2048 ≈ 0.176°
        int ticks_per_rev = 2048;

        // If |delta_ticks| in one cycle exceeds this, the reading is
        // considered a hardware glitch and flagged as invalid.
        int max_delta_ticks = 500;

        // Expected update rate (Hz).  Used to detect encoder dropouts.
        double expected_rate_hz = 100.0;
    };

    // ── Construction ─────────────────────────────────────────────────────────

    explicit EncoderSensor(const Config& cfg)
        : cfg_(cfg), prev_stamp_ns_(0),
          prev_ticks_left_(0), prev_ticks_right_(0) {}

    virtual ~EncoderSensor() = default;

    // ── Core interface ───────────────────────────────────────────────────────

    // getRawEncoderData()
    //
    // Read the current cumulative tick counts from both wheel encoders.
    //
    // What this does:
    //   1. Reads raw tick counters from hardware registers (left and right)
    //   2. Stamps the reading with the monotonic clock (nanoseconds)
    //   3. Computes dt from previous reading
    //   4. Detects glitch: if |ticks - prev_ticks| > max_delta_ticks,
    //      the delta is clamped and a glitch is logged
    //   5. Returns the filled EncoderRaw struct
    //
    // Note: ticks_left / ticks_right are CUMULATIVE (monotonically increasing
    // forward, decreasing in reverse).  The EncoderPreprocessor computes
    // delta_ticks each cycle to get velocity.
    //
    // Returns false if the read failed (hardware error, timeout).
    virtual bool getRawEncoderData(EncoderRaw& out);

    // Optional: async callback fires when a new encoder reading is ready.
    using EncoderCallback = std::function<void(const EncoderRaw&)>;
    void setCallback(EncoderCallback cb) { callback_ = cb; }

    // ── Helpers ───────────────────────────────────────────────────────────────

    // Convert tick delta to distance (metres) for one wheel.
    //   dist = (delta_ticks / ticks_per_rev) * 2π * wheel_radius
    double ticksToMetres(int delta_ticks) const;

    // ── Diagnostics ──────────────────────────────────────────────────────────

    uint64_t readCount()    const { return read_count_; }
    uint32_t glitchCount()  const { return glitch_count_; }
    uint32_t dropoutCount() const { return dropout_count_; }

protected:

    // ── Hardware read — override in platform-specific subclass ───────────────
    //
    // Fill left_ticks and right_ticks from your encoder hardware.
    // These are absolute (cumulative) counts — not deltas.
    // Return false on read failure.
    //
    // Example subclass:
    //   class QuadratureEncoder : public EncoderSensor {
    //       bool readHardware(int32_t& l, int32_t& r, uint64_t& t) override {
    //           /* read GPIO counter registers */
    //       }
    //   };
    virtual bool readHardware(int32_t& left_ticks, int32_t& right_ticks,
                               uint64_t& stamp_ns);

    static uint64_t nowNs();

    // ── State ─────────────────────────────────────────────────────────────────
    Config   cfg_;
    uint64_t prev_stamp_ns_    = 0;
    int32_t  prev_ticks_left_  = 0;
    int32_t  prev_ticks_right_ = 0;
    uint64_t read_count_       = 0;
    uint32_t glitch_count_     = 0;
    uint32_t dropout_count_    = 0;
    EncoderCallback callback_;
};

} // namespace fusion
