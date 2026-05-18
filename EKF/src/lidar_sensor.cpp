#include "lidar_sensor.hpp"
#include <cmath>
#include <ctime>

// ─────────────────────────────────────────────────────────────────────────────
//  lidar_sensor.cpp
//  Base implementation of LidarSensor.
//  Real packet parsing goes in a subclass overriding readHardware().
//  This base provides:
//    - Per-point timestamp offset computation
//    - Range validity checking
//    - Scan count and dropout tracking
// ─────────────────────────────────────────────────────────────────────────────

namespace fusion {

// ── getRawLidarData ───────────────────────────────────────────────────────────
bool LidarSensor::getRawLidarData(LidarRaw& out) {

    // Step 1: get raw data from hardware (subclass fills pts[] and stamp)
    if (!readHardware(out)) {
        return false;
    }

    scan_count_++;

    // Step 2: assign per-point time offsets.
    //
    // A 3D LiDAR spins at scan_rate_hz.  One full rotation takes
    //   scan_period = 1.0 / scan_rate_hz  seconds.
    //
    // Column 0 is fired at t=0 (scan_stamp_ns).
    // Column 1023 is fired at t ≈ scan_period seconds later.
    // So for column j:
    //   time_offset = (j / LIDAR_COLS) * scan_period
    //
    // The deskewing step will use this to look up the robot's pose
    // from the IMU buffer at exactly the right moment for each column.
    const double scan_period = 1.0 / cfg_.scan_rate_hz;

    for (int ring = 0; ring < LIDAR_RINGS; ring++) {
        for (int col = 0; col < LIDAR_COLS; col++) {
            LidarPoint& pt = out.pts[ring][col];

            // Assign time offset for this column (same for all rings in a col)
            pt.time_offset = (static_cast<double>(col) / LIDAR_COLS) * scan_period;

            // Step 3: range validity check.
            // Compute Euclidean range from the sensor origin.
            double range = std::sqrt(pt.x*pt.x + pt.y*pt.y + pt.z*pt.z);

            if (range < cfg_.min_range_m || range > cfg_.max_range_m) {
                // Mark as invalid by setting intensity to -1.
                // The DeskewedCloud step will skip these points.
                pt.intensity = -1.0f;
            }
        }
    }

    // Step 4: notify async callback if registered
    if (callback_) {
        callback_(out);
    }

    return true;
}

// ── sphericalToXYZ ────────────────────────────────────────────────────────────
// Convert spherical coordinates to Cartesian (lidar_link frame).
//   x = forward (azimuth 0°)
//   y = left
//   z = up
void LidarSensor::sphericalToXYZ(double range_m, double azimuth_rad,
                                  double elevation_rad,
                                  double& x, double& y, double& z) {
    double r_horiz = range_m * std::cos(elevation_rad);
    x =  r_horiz * std::cos(azimuth_rad);
    y = -r_horiz * std::sin(azimuth_rad); // negative = left-hand convention fix
    z =  range_m * std::sin(elevation_rad);
}

// ── isRangeValid ──────────────────────────────────────────────────────────────
bool LidarSensor::isRangeValid(double x, double y, double z) const {
    double r = std::sqrt(x*x + y*y + z*z);
    return (r >= cfg_.min_range_m && r <= cfg_.max_range_m);
}

// ── readHardware (stub) ───────────────────────────────────────────────────────
// Subclass overrides this with real UDP packet parsing or shared-memory read.
// Base returns an empty scan for unit testing.
bool LidarSensor::readHardware(LidarRaw& out) {
    out.scan_stamp_ns = nowNs();
    out.valid_rings   = LIDAR_RINGS;
    out.valid_cols    = LIDAR_COLS;

    // Stub: generate a flat ring at 2 m range (useful for unit tests)
    for (int ring = 0; ring < LIDAR_RINGS; ring++) {
        double elev_rad = ringAngleDeg(ring) * M_PI / 180.0;
        for (int col = 0; col < LIDAR_COLS; col++) {
            double azimuth_rad = (static_cast<double>(col) / LIDAR_COLS) * 2.0 * M_PI;
            double range = 2.0; // 2 metre stub range
            sphericalToXYZ(range, azimuth_rad, elev_rad,
                           out.pts[ring][col].x,
                           out.pts[ring][col].y,
                           out.pts[ring][col].z);
            out.pts[ring][col].intensity = 100.0f;
        }
    }
    return true;
}

// ── nowNs ─────────────────────────────────────────────────────────────────────
uint64_t LidarSensor::nowNs() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL
         + static_cast<uint64_t>(ts.tv_nsec);
}
} // namespace fusion
