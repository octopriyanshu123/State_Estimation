#pragma once

#include "types.hpp"
#include <cstdint>
#include <functional>

// ─────────────────────────────────────────────────────────────────────────────
//  lidar_sensor.hpp
//
//  Owns the 3D LiDAR hardware connection.
//  Responsibilities:
//    1. Collect one full 360° scan (36 rings × 1024 cols)
//    2. Attach a per-point time offset relative to scan_stamp_ns
//    3. Expose getRawLidarData() for the fusion pipeline
//
//  Your LiDAR specs:
//    Horizontal:  1024 points per ring, 360° → azimuth step ≈ 0.35°
//    Vertical:    36 channels
//    Vert. FoV:   +20° (ring 0) to -23° (ring 35)
//    Vert. step:  ≈ 1.43° between rings
//    Scan rate:   10–20 Hz (configurable)
//
//  Not implemented here:
//    - Deskewing (done in LidarPreprocessor)
//    - Scan matching / ICP (done in LidarOdometry)
// ─────────────────────────────────────────────────────────────────────────────

namespace fusion {

class LidarSensor {
public:

    // ── Configuration ────────────────────────────────────────────────────────

    struct Config {
        // Scan rate in Hz (affects per-point time_offset calculation)
        double scan_rate_hz = 10.0;

        // Mounting offset: how is lidar_link positioned relative to base_link?
        // Translation in metres (x forward, y left, z up)
        double mount_x = 0.0;
        double mount_y = 0.0;
        double mount_z = 0.2; // LiDAR typically mounted above base_link

        // Mounting rotation as 3x3 matrix (row-major, identity = no rotation)
        double R_lidar_to_base[3][3] = {
            {1, 0, 0},
            {0, 1, 0},
            {0, 0, 1}
        };

        // Minimum valid return distance (metres).
        // Points closer than this are near-field noise — mark invalid.
        double min_range_m = 0.5;

        // Maximum valid return distance (metres).
        // Points beyond this are likely sensor noise or sky returns.
        double max_range_m = 100.0;
    };

    // ── Construction ─────────────────────────────────────────────────────────

    explicit LidarSensor(const Config& cfg)
        : cfg_(cfg) {}

    virtual ~LidarSensor() = default;

    // ── Core interface ───────────────────────────────────────────────────────

    // getRawLidarData()
    //
    // Block until one full 360° scan is available, then return it as LidarRaw.
    //
    // What this does:
    //   1. Waits for the LiDAR to complete one full rotation
    //   2. Fills pts[ring][col] with x, y, z (metres, lidar_link frame) and
    //      intensity for each return
    //   3. Computes per-point time_offset:
    //        time_offset = col_index / LIDAR_COLS * (1.0 / scan_rate_hz)
    //        (col 0 = start of scan = time 0, col 1023 = end of scan)
    //   4. Marks pts with range outside [min_range_m, max_range_m] as
    //      intensity = -1 (invalid signal — checked by deskew step)
    //   5. Sets scan_stamp_ns = hardware timestamp of the first column
    //
    // Returns false if no scan arrived within the timeout.
    virtual bool getRawLidarData(LidarRaw& out);

    // Optional: async callback fires when each full scan is ready.
    using LidarCallback = std::function<void(const LidarRaw&)>;
    void setCallback(LidarCallback cb) { callback_ = cb; }

    // ── Diagnostics ──────────────────────────────────────────────────────────

    uint64_t scanCount()    const { return scan_count_; }
    uint32_t dropoutCount() const { return dropout_count_; }

    // Vertical angle (degrees) for a given ring index.
    // Ring 0 = top (+20°), ring 35 = bottom (−23°)
    static double ringAngleDeg(int ring) {
        // Linear interpolation across 36 rings from +20° to -23°
        return 20.0 - ring * (43.0 / (LIDAR_RINGS - 1));
    }

protected:

    // ── Hardware read — override in platform-specific subclass ───────────────
    //
    // Populate the raw packet buffer from UDP/serial/shared-memory.
    // Return false on timeout or hardware error.
    //
    // Example subclass:
    //   class VelodyneVLP32 : public LidarSensor {
    //       bool readHardware(LidarRaw& out) override { /* UDP parse */ }
    //   };
    virtual bool readHardware(LidarRaw& out);

    // ── Helpers ───────────────────────────────────────────────────────────────

    // Convert spherical (range, azimuth, elevation) to Cartesian xyz
    static void sphericalToXYZ(double range_m, double azimuth_rad,
                                double elevation_rad,
                                double& x, double& y, double& z);

    // Check if a point's range is within the valid window
    bool isRangeValid(double x, double y, double z) const;

    static uint64_t nowNs();

    // ── State ─────────────────────────────────────────────────────────────────
    Config   cfg_;
    uint64_t scan_count_    = 0;
    uint32_t dropout_count_ = 0;
    LidarCallback callback_;
};

} // namespace fusion
