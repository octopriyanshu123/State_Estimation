#pragma once

#include <cstdint>
#include <cstring>
#include <array>

// ─────────────────────────────────────────────────────────────────────────────
//  types.hpp
//  All plain data structs used across the fusion pipeline.
//  No logic here — just data layout.
//
//  LiDAR geometry:
//    36 vertical channels (rings)
//    1024 horizontal points per ring  (360° / 1024 ≈ 0.35° azimuth spacing)
//    Each point: x, y, z in metres, intensity, and per-point timestamp
// ─────────────────────────────────────────────────────────────────────────────

namespace fusion {

// ── constants ────────────────────────────────────────────────────────────────

static constexpr int LIDAR_RINGS       = 36;
static constexpr int LIDAR_COLS        = 1024;
static constexpr double GRAVITY        = 9.80665;   // m/s²

// ─────────────────────────────────────────────────────────────────────────────
//  RAW SENSOR STRUCTS
//  These are the first structs populated from hardware.
// ─────────────────────────────────────────────────────────────────────────────

// One point from the LiDAR, in the sensor's own frame (lidar_link).
struct LidarPoint {
    double x = 0.0;          // metres, forward
    double y = 0.0;          // metres, left
    double z = 0.0;          // metres, up
    float  intensity = 0.0f; // return intensity (0–255 typical)
    double time_offset = 0.0; // seconds offset from scan_stamp_ns
                              // used during deskewing
};

// One full 360° scan from the 3D LiDAR.
// Stored as a 2D array: [ring][column].
struct LidarRaw {
    // Raw point grid — row = ring index (vertical), col = azimuth step
    LidarPoint pts[LIDAR_RINGS][LIDAR_COLS];

    // Hardware timestamp of the START of this scan (nanoseconds, monotonic)
    uint64_t scan_stamp_ns = 0;

    // How many rings and columns actually contain valid returns this scan.
    // May be < LIDAR_RINGS / LIDAR_COLS if the sensor reports dropouts.
    int valid_rings = LIDAR_RINGS;
    int valid_cols  = LIDAR_COLS;
};

// One IMU sample (6-axis: accelerometer + gyroscope).
// The IMU runs at up to 1 kHz; each callback fills one of these.
struct ImuRaw {
    // Accelerometer — specific force in body frame (m/s²).
    // Includes gravity! You must subtract gravity after rotation to world frame.
    double ax = 0.0;  // forward  (+x body)
    double ay = 0.0;  // left     (+y body)
    double az = 0.0;  // up       (+z body)

    // Gyroscope — angular velocity in body frame (rad/s).
    // Right-hand rule: positive gz = counter-clockwise viewed from above.
    double gx = 0.0;  // roll  rate
    double gy = 0.0;  // pitch rate
    double gz = 0.0;  // yaw   rate

    // Hardware timestamp (nanoseconds, monotonic clock)
    uint64_t stamp_ns = 0;

    // Time since previous IMU sample (seconds).
    // Computed by the driver as: (stamp_ns - prev_stamp_ns) * 1e-9
    double dt = 0.001; // default 1 ms (1 kHz)
};

// One encoder reading from both wheels of the differential drive.
struct EncoderRaw {
    // Cumulative tick counts (signed — can go negative on reverse).
    // Monotonically increasing forward, decreasing in reverse.
    int32_t ticks_left  = 0;
    int32_t ticks_right = 0;

    // Hardware timestamp (nanoseconds, monotonic clock)
    uint64_t stamp_ns = 0;

    // Time since previous encoder reading (seconds)
    double dt = 0.01; // default 10 ms (100 Hz)
};

// ─────────────────────────────────────────────────────────────────────────────
//  PREPROCESSING STRUCTS
//  Output of each preprocessing step before entering the EKF.
// ─────────────────────────────────────────────────────────────────────────────

// A LiDAR scan after motion distortion correction (deskewing).
// All points have been transformed to where they would have been
// if the robot were stationary at ref_stamp_ns.
struct DeskewedCloud {
    LidarPoint pts[LIDAR_RINGS][LIDAR_COLS];

    // The reference time all points have been projected back to.
    // Typically the start of the scan.
    uint64_t ref_stamp_ns = 0;

    // Per-point validity after deskewing.
    // A point is invalid if its IMU interpolation failed (gap in IMU buffer).
    bool valid[LIDAR_RINGS][LIDAR_COLS];

    DeskewedCloud() {
        memset(valid, 1, sizeof(valid)); // assume all valid until proven otherwise
    }
};

// IMU data after bias removal and gravity compensation,
// ready to drive the EKF prediction step.
struct ImuPropagated {
    // Linear acceleration in world frame, gravity removed (m/s²)
    double a_world[3] = {0, 0, 0};

    // Angular velocity in body frame, gyro bias removed (rad/s)
    double omega[3] = {0, 0, 0};

    // Current orientation quaternion [w, x, y, z] after this IMU step
    double q[4] = {1, 0, 0, 0};

    uint64_t stamp_ns = 0;
    double   dt       = 0.001;
};

// Output of differential drive forward kinematics.
// Computed from encoder tick deltas each cycle.
struct WheelVelocity {
    double v_linear  = 0.0;  // forward  velocity (m/s), positive = forward
    double v_angular = 0.0;  // yaw rate (rad/s),  positive = counter-clockwise

    // Individual wheel speeds, useful for slip detection
    double v_left  = 0.0;  // m/s
    double v_right = 0.0;  // m/s

    uint64_t stamp_ns = 0;
    double   dt       = 0.01;
};

// ─────────────────────────────────────────────────────────────────────────────
//  SCAN MATCHING
// ─────────────────────────────────────────────────────────────────────────────

// Result of ICP / NDT scan matching between current cloud and map.
struct IcpResult {
    // Pose delta: how much the robot moved since the last scan match
    double delta_p[3] = {0, 0, 0};  // translation (m)
    double delta_q[4] = {1, 0, 0, 0}; // rotation quaternion [w,x,y,z]

    // Mean point-to-point distance after convergence.
    // Low = good match.  High = degenerate / featureless environment.
    double fitness_score = 1e9;

    // Number of ICP iterations before convergence
    int iterations = 0;

    // False if fitness_score > threshold or ICP did not converge
    bool valid = false;

    uint64_t stamp_ns = 0;
};

// ─────────────────────────────────────────────────────────────────────────────
//  SLIP DETECTION
// ─────────────────────────────────────────────────────────────────────────────

// Output of the slip detector, produced every encoder cycle.
struct SlipResult {
    double v_enc = 0.0;   // linear velocity from encoders   (m/s)
    double v_imu = 0.0;   // linear velocity from EKF state  (m/s)
    double v_diff = 0.0;  // |v_enc - v_imu| — the slip indicator

    // True when v_diff exceeds the slip threshold
    bool slip_flag = false;

    // Covariance scale factor applied to R_encoder when slip is detected.
    // 1.0 = normal trust.  100.0 = almost ignore encoder.
    double R_scale = 1.0;

    uint64_t stamp_ns = 0;
};

// ─────────────────────────────────────────────────────────────────────────────
//  OUTLIER REJECTION  (Mahalanobis gate)
// ─────────────────────────────────────────────────────────────────────────────

// Result of the Mahalanobis distance gate for one measurement.
// Applied to both the LiDAR correction and encoder correction
// before they enter the EKF update step.
struct MahalGateResult {
    double   d2           = 0.0;   // Mahalanobis distance squared:  vᵀ S⁻¹ v
    double   chi2_thresh  = 7.815; // chi² threshold (3-DOF, 95% confidence)
    bool     accepted     = true;  // false = outlier, skip EKF update

    // Running count of consecutive rejections for this sensor.
    // If this exceeds a limit, raise a sensor fault.
    uint32_t reject_count = 0;
};

// ─────────────────────────────────────────────────────────────────────────────
//  FAULT LOGGING
// ─────────────────────────────────────────────────────────────────────────────

// Bitmask of which sensors are currently in fault state.
// Checked by any downstream consumer of FusedPose.
enum class FaultBit : uint8_t {
    LIDAR   = (1 << 0),
    ENCODER = (1 << 1),
    IMU     = (1 << 2),
};

// One fault log entry (pushed to a ring buffer when a sensor is rejected).
struct FaultLogEntry {
    uint64_t stamp_ns  = 0;
    FaultBit sensor    = FaultBit::LIDAR;
    double   d2        = 0.0;   // the Mahalanobis distance that triggered reject
    uint32_t count     = 0;     // reject_count at time of this entry
};

// ─────────────────────────────────────────────────────────────────────────────
//  ES-EKF STATE
// ─────────────────────────────────────────────────────────────────────────────

// The full state of the Error-State EKF.
// Nominal state runs at IMU rate (1 kHz).
// Error state is corrected whenever a sensor update arrives.
struct EkfState {
    // ── Nominal state (16 values) ──────────────────────────────────────────
    double p[3]   = {0, 0, 0};       // position in odom frame (m)
    double v[3]   = {0, 0, 0};       // velocity in odom frame (m/s)
    double q[4]   = {1, 0, 0, 0};    // orientation quaternion [w, x, y, z]
    double b_a[3] = {0, 0, 0};       // accelerometer bias (m/s²)
    double b_g[3] = {0, 0, 0};       // gyroscope bias (rad/s)

    // ── Error state (15 values: δp δv δθ δb_a δb_g) ───────────────────────
    // Stored flat: [0-2]=δp  [3-5]=δv  [6-8]=δθ  [9-11]=δb_a  [12-14]=δb_g
    double delta_x[15] = {};

    // ── Covariance matrix 15×15 (error state covariance) ──────────────────
    // P[i][j]: stored row-major.  Diagonal = variance, off-diag = correlation.
    double P[15][15] = {};

    // ── Process noise matrix 15×15 ─────────────────────────────────────────
    // Q drives how fast uncertainty grows during IMU prediction.
    // Tuning: increase Q_acc if robot vibrates a lot; increase Q_gyro
    // if the gyro is noisy; increase Q_bias if biases drift fast.
    double Q[15][15] = {};

    // ── Measurement noise matrices ─────────────────────────────────────────
    // R_lidar[6][6]: noise on LiDAR pose correction (3 pos + 3 rot)
    // R_enc[2][2]:   noise on encoder velocity correction (v_lin, v_ang)
    // These are scaled up dynamically during slip or poor scan match.
    double R_lidar[6][6] = {};
    double R_enc[2][2]   = {};

    // ── Timestamps ─────────────────────────────────────────────────────────
    uint64_t last_imu_stamp_ns     = 0;
    uint64_t last_lidar_stamp_ns   = 0;
    uint64_t last_encoder_stamp_ns = 0;

    // ── Sensor fault flags ─────────────────────────────────────────────────
    bool lidar_fault   = false;
    bool encoder_fault = false;
    bool imu_fault     = false;

    // ── Convenience: current roll / pitch / yaw (radians) ─────────────────
    // Derived from q after every update — do not modify directly.
    double roll  = 0.0;
    double pitch = 0.0;
    double yaw   = 0.0;
};

// ─────────────────────────────────────────────────────────────────────────────
//  FUSED OUTPUT
//  Published at IMU rate (1 kHz) as the final localization result.
// ─────────────────────────────────────────────────────────────────────────────

struct FusedPose {
    // Position in odom frame (m)
    double p[3] = {0, 0, 0};

    // Velocity in odom frame (m/s)
    double v[3] = {0, 0, 0};

    // Orientation quaternion [w, x, y, z]
    double q[4] = {1, 0, 0, 0};

    // Euler angles derived from q (radians)
    double roll  = 0.0;
    double pitch = 0.0;
    double yaw   = 0.0;

    // Pose covariance [6][6]: position (0-2) + orientation (3-5)
    // Diagonal gives you the uncertainty in each DOF.
    double cov_pose[6][6] = {};

    // Velocity covariance [3][3]
    double cov_vel[3][3] = {};

    // True when wheel slip was detected this cycle
    bool slip_active = false;

    // Bitmask of active sensor faults (see FaultBit enum)
    uint8_t fault_mask = 0;

    // Timestamp of the IMU sample that produced this output (ns)
    uint64_t stamp_ns = 0;
};

} // namespace fusion
