#pragma once

#include "types.hpp"
#include <cstdint>
#include <functional>

// ─────────────────────────────────────────────────────────────────────────────
//  imu_sensor.hpp
//
//  Owns the IMU hardware connection.
//  Responsibilities:
//    1. Read raw ax/ay/az, gx/gy/gz from the sensor register or serial port
//    2. Attach hardware timestamps
//    3. Compute dt from previous sample
//    4. Expose getRawImuData() for the fusion pipeline
//
//  Not implemented here:
//    - Bias calibration (done in ImuPreprocessor)
//    - Gravity compensation (done in ImuPreprocessor)
//    - Quaternion propagation (done in EKF predict step)
// ─────────────────────────────────────────────────────────────────────────────

namespace fusion {

class ImuSensor {
public:

    // ── Configuration ────────────────────────────────────────────────────────

    struct Config {
        // Physical mounting: how is imu_link rotated relative to base_link?
        // Stored as a 3x3 rotation matrix (row-major).
        // Identity means IMU x = robot forward, y = robot left, z = robot up.
        // If your IMU is mounted rotated (e.g. 90° around Z), set this.
        double R_imu_to_base[3][3] = {
            {1, 0, 0},
            {0, 1, 0},
            {0, 0, 1}
        };

        // Expected sample rate (Hz).  Used to detect IMU dropouts.
        double expected_rate_hz = 1000.0;

        // If two consecutive timestamps differ by more than this,
        // flag the sample as a dropout (dt clamped to max_dt_s).
        double max_dt_s = 0.05; // 50 ms — anything larger = sensor gap
    };

    // ── Construction ─────────────────────────────────────────────────────────

    explicit ImuSensor(const Config& cfg)
        : cfg_(cfg), prev_stamp_ns_(0) {}

    virtual ~ImuSensor() = default;

    // ── Core interface ───────────────────────────────────────────────────────

    // getRawImuData()
    //
    // Read one IMU sample from hardware and return it as ImuRaw.
    //
    // What this does:
    //   1. Reads ax, ay, az (m/s²) and gx, gy, gz (rad/s) from the sensor
    //   2. Stamps the sample with the current monotonic clock (nanoseconds)
    //   3. Computes dt = (stamp_ns - prev_stamp_ns) * 1e-9
    //   4. Applies R_imu_to_base to rotate axes into the robot body frame
    //   5. Returns the filled ImuRaw struct
    //
    // Does NOT apply bias correction or gravity compensation —
    // that is the job of ImuPreprocessor.
    //
    // Returns false if the sensor read failed (hardware error, timeout).
    virtual bool getRawImuData(ImuRaw& out);

    // Optional: register a callback that fires every time a new sample arrives.
    // Useful when running the IMU in interrupt / async mode.
    using ImuCallback = std::function<void(const ImuRaw&)>;
    void setCallback(ImuCallback cb) { callback_ = cb; }

    // ── Diagnostics ──────────────────────────────────────────────────────────

    // Returns the number of samples read since construction
    uint64_t sampleCount() const { return sample_count_; }

    // Returns the number of detected dropouts (dt > max_dt_s)
    uint32_t dropoutCount() const { return dropout_count_; }

protected:

    // ── Hardware read — override in platform-specific subclass ───────────────
    //
    // Fill raw_ax .. raw_gz from your hardware register / serial / SPI read.
    // Return false on read failure.
    //
    // Example subclass:
    //   class Mpu6050 : public ImuSensor {
    //       bool readHardware(double& ax,..) override { /* i2c read */ }
    //   };
    virtual bool readHardware(double& raw_ax, double& raw_ay, double& raw_az,
                               double& raw_gx, double& raw_gy, double& raw_gz,
                               uint64_t& stamp_ns);

    // ── Helpers ──────────────────────────────────────────────────────────────

    // Apply R_imu_to_base rotation to a 3-vector in-place
    void rotateToBase(double& x, double& y, double& z) const;

    // Monotonic nanosecond clock (platform-specific)
    static uint64_t nowNs();

    // ── State ─────────────────────────────────────────────────────────────────
    Config      cfg_;
    uint64_t    prev_stamp_ns_  = 0;
    uint64_t    sample_count_   = 0;
    uint32_t    dropout_count_  = 0;
    ImuCallback callback_;
};

} // namespace fusion
