#include "imu_sensor.hpp"
#include <cmath>
#include <ctime>

// ─────────────────────────────────────────────────────────────────────────────
//  imu_sensor.cpp
//  Base implementation of ImuSensor.
//  Real hardware reads go in a subclass that overrides readHardware().
//  This base class provides:
//    - Timestamp management (dt computation, dropout detection)
//    - Axis rotation from imu_link → base_link
//    - Callback dispatch
// ─────────────────────────────────────────────────────────────────────────────

namespace fusion {

// ── getRawImuData ─────────────────────────────────────────────────────────────
bool ImuSensor::getRawImuData(ImuRaw& out) {

    double raw_ax, raw_ay, raw_az;
    double raw_gx, raw_gy, raw_gz;
    uint64_t stamp_ns = 0;

    // Step 1: read from hardware (subclass fills these)
    if (!readHardware(raw_ax, raw_ay, raw_az,
                      raw_gx, raw_gy, raw_gz, stamp_ns)) {
        return false; // hardware read failed
    }

    // Step 2: compute dt from previous stamp
    double dt = 0.001; // default 1 ms (safe fallback for first sample)
    if (prev_stamp_ns_ > 0) {
        dt = static_cast<double>(stamp_ns - prev_stamp_ns_) * 1e-9;

        // Clamp dt: if sensor gap detected, cap at max_dt_s.
        // A very large dt would cause the EKF predict step to integrate
        // over a huge interval — better to clamp and count the dropout.
        if (dt > cfg_.max_dt_s) {
            dropout_count_++;
            dt = cfg_.max_dt_s;
        }
        // Guard against backwards timestamps (clock wraparound / driver bug)
        if (dt <= 0.0) {
            dt = 1.0 / cfg_.expected_rate_hz;
        }
    }
    prev_stamp_ns_ = stamp_ns;
    sample_count_++;

    // Step 3: rotate raw readings from imu_link → base_link frame.
    // This is a 3×3 matrix-vector multiply.
    // If your IMU is mounted with x pointing right instead of forward,
    // this rotation corrects it so the EKF always works in REP-103 axes.
    rotateToBase(raw_ax, raw_ay, raw_az);
    rotateToBase(raw_gx, raw_gy, raw_gz);

    // Step 4: fill output struct
    out.ax = raw_ax;
    out.ay = raw_ay;
    out.az = raw_az;
    out.gx = raw_gx;
    out.gy = raw_gy;
    out.gz = raw_gz;
    out.stamp_ns = stamp_ns;
    out.dt       = dt;

    // Step 5: notify callback if registered (async mode)
    if (callback_) {
        callback_(out);
    }

    return true;
}

// ── rotateToBase ──────────────────────────────────────────────────────────────
// Apply R_imu_to_base (3×3) to vector (x, y, z) in-place.
void ImuSensor::rotateToBase(double& x, double& y, double& z) const {
    const auto& R = cfg_.R_imu_to_base;
    double rx = R[0][0]*x + R[0][1]*y + R[0][2]*z;
    double ry = R[1][0]*x + R[1][1]*y + R[1][2]*z;
    double rz = R[2][0]*x + R[2][1]*y + R[2][2]*z;
    x = rx; y = ry; z = rz;
}

// ── readHardware (stub) ───────────────────────────────────────────────────────
// Subclass overrides this.  Base returns simulated zero data for testing.
bool ImuSensor::readHardware(double& ax, double& ay, double& az,
                              double& gx, double& gy, double& gz,
                              uint64_t& stamp_ns) {
    ax = ay = 0.0;
    az = GRAVITY;   // robot stationary: accelerometer reads +g on z-axis
    gx = gy = gz = 0.0;
    stamp_ns = nowNs();
    return true;
}

// ── nowNs ─────────────────────────────────────────────────────────────────────
uint64_t ImuSensor::nowNs() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL
         + static_cast<uint64_t>(ts.tv_nsec);
}

} // namespace fusion

// Default constructor — uses all-default Config
