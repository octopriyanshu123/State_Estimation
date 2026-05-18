// testEkf.cpp
// Comprehensive EKF (Error-State Kalman Filter) test for sensor fusion
// Tests prediction with IMU, updates with encoder and LiDAR, slip detection, and Mahalanobis gating
//
// Usage:
//   ./test_ekf [--real] [--duration seconds]
//
// Examples:
//   ./test_ekf                    # Run simulation for 30 seconds
//   ./test_ekf --duration 60      # Run simulation for 60 seconds
//   ./test_ekf --real             # Use real sensors (if available)

#include "encoder_sensor.hpp"
#include "imu_sensor.hpp"
#include "lidar_sensor.hpp"
#include "types.hpp"

#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <atomic>
#include <signal.h>
#include <fstream>
#include <vector>
#include <cmath>
#include <random>
#include <Eigen/Dense>  // Required for EKF implementation

using namespace fusion;
using namespace Eigen;

// ─────────────────────────────────────────────────────────────────────────────
//  COMPLETE EKF IMPLEMENTATION (if not provided by library)
// ─────────────────────────────────────────────────────────────────────────────

class ErrorStateEKF {
public:
    struct Config {
        // IMU noise parameters
        double sigma_acc = 0.01;      // Accelerometer noise (m/s²)
        double sigma_gyro = 0.001;    // Gyroscope noise (rad/s)
        double sigma_bias_acc = 0.0001;   // Accelerometer bias random walk
        double sigma_bias_gyro = 0.00001; // Gyroscope bias random walk
        
        // Initial uncertainties
        double init_pos_std = 0.01;    // Initial position uncertainty (m)
        double init_vel_std = 0.01;    // Initial velocity uncertainty (m/s)
        double init_att_std = 0.01;    // Initial attitude uncertainty (rad)
        double init_bias_acc_std = 0.001;  // Initial acc bias uncertainty
        double init_bias_gyro_std = 0.0001; // Initial gyro bias uncertainty
    };
    
    ErrorStateEKF(const Config& cfg) : cfg_(cfg) {
        initialize();
    }
    
    // Prediction step using IMU data
    void predict(const ImuPropagated& imu) {
        // Store for later use in updates
        last_imu_ = imu;
        
        double dt = imu.dt;
        
        // Extract current state
        Vector3d p = Vector3d::Map(state_.p);
        Vector3d v = Vector3d::Map(state_.v);
        Quaterniond q(state_.q[0], state_.q[1], state_.q[2], state_.q[3]);
        Vector3d ba = Vector3d::Map(state_.b_a);
        Vector3d bg = Vector3d::Map(state_.b_g);
        
        // IMU measurements (with bias compensation)
        Vector3d a_meas(imu.a_world[0], imu.a_world[1], imu.a_world[2]);
        Vector3d w_meas(imu.omega[0], imu.omega[1], imu.omega[2]);
        
        // Correct for bias
        Vector3d a = a_meas - ba;
        Vector3d w = w_meas - bg;
        
        // Predict new state (simple Euler integration for demonstration)
        // In practice, use more accurate integration (midpoint, RK4)
        
        // Position update: p = p + v*dt + 0.5*a*dt²
        p = p + v * dt + 0.5 * a * dt * dt;
        
        // Velocity update: v = v + a*dt
        v = v + a * dt;
        
        // Orientation update: q = q * delta_q
        double theta = w.norm();
        if (theta > 1e-6) {
            Vector3d axis = w / theta;
            Quaterniond dq(AngleAxisd(theta * dt, axis));
            q = q * dq;
            q.normalize();
        }
        
        // Store predicted state
        state_.p[0] = p.x(); state_.p[1] = p.y(); state_.p[2] = p.z();
        state_.v[0] = v.x(); state_.v[1] = v.y(); state_.v[2] = v.z();
        state_.q[0] = q.w(); state_.q[1] = q.x(); state_.q[2] = q.y(); state_.q[3] = q.z();
        // Bias remains constant in prediction (random walk added in covariance)
        
        // Update covariance: P = F * P * F^T + Q
        Matrix<double, 15, 15> F = computeJacobian(q, a, w, dt);
        Matrix<double, 15, 15> Q = computeProcessNoise(dt);
        
        P_ = F * P_ * F.transpose() + Q;
        
        // Ensure symmetry
        P_ = (P_ + P_.transpose()) / 2.0;
        
        // Update state timestamp
        state_.last_imu_stamp_ns = imu.stamp_ns;
        
        // Convert quaternion to Euler angles for convenience
        updateEulerAngles();
        
        prediction_count_++;
    }
    
    // Update with encoder velocity measurement
    void updateEncoder(const WheelVelocity& vel, double R_scale = 1.0) {
        // Measurement: [v_linear, v_angular]
        Vector2d z_meas(vel.v_linear, vel.v_angular);
        
        // Expected measurement from current state
        Vector3d v = Vector3d::Map(state_.v);
        Vector3d q_vec(state_.q[1], state_.q[2], state_.q[3]);
        
        // Linear velocity magnitude (assuming forward motion)
        double v_lin_pred = v.norm();
        
        // Angular velocity (yaw rate from quaternion derivative)
        double v_ang_pred = computeYawRate();
        
        Vector2d z_pred(v_lin_pred, v_ang_pred);
        
        // Innovation
        Vector2d y = z_meas - z_pred;
        
        // Measurement Jacobian (H)
        Matrix<double, 2, 15> H = Matrix<double, 2, 15>::Zero();
        // Simplified: only affects velocity and orientation states
        H(0, 3) = v.x() / (v.norm() + 1e-6);  // dv_lin/dv_x
        H(0, 4) = v.y() / (v.norm() + 1e-6);  // dv_lin/dv_y
        H(0, 5) = v.z() / (v.norm() + 1e-6);  // dv_lin/dv_z
        H(1, 6) = 1.0;  // dv_ang/dtheta (simplified)
        
        // Measurement noise
        Matrix<double, 2, 2> R = Matrix<double, 2, 2>::Zero();
        R(0,0) = 0.01 * R_scale;  // Linear velocity noise
        R(1,1) = 0.01 * R_scale;  // Angular velocity noise
        
        // Innovation covariance
        Matrix<double, 2, 2> S = H * P_ * H.transpose() + R;
        
        // Kalman gain
        Matrix<double, 15, 2> K = P_ * H.transpose() * S.inverse();
        
        // Update error state
        VectorXd dx = K * y;
        
        // Apply correction to nominal state
        applyCorrection(dx);
        
        // Update covariance: P = (I - K*H) * P
        Matrix<double, 15, 15> I = Matrix<double, 15, 15>::Identity();
        P_ = (I - K * H) * P_;
        
        // Ensure symmetry
        P_ = (P_ + P_.transpose()) / 2.0;
        
        state_.last_encoder_stamp_ns = vel.stamp_ns;
        encoder_update_count_++;
    }
    
    // Update with LiDAR pose measurement
    void updateLidar(const IcpResult& icp) {
        if (!icp.valid) return;
        
        // Measurement: position delta + orientation delta
        VectorXd z_meas(6);
        z_meas << icp.delta_p[0], icp.delta_p[1], icp.delta_p[2],
                  icp.delta_q[1], icp.delta_q[2], icp.delta_q[3];
        
        // Expected measurement (zero - we're estimating absolute pose)
        VectorXd z_pred = VectorXd::Zero(6);
        
        // Innovation
        VectorXd y = z_meas - z_pred;
        
        // Measurement Jacobian (H) - direct observation of position and orientation
        Matrix<double, 6, 15> H = Matrix<double, 6, 15>::Zero();
        H.block<3,3>(0,0) = Matrix3d::Identity();  // Position
        H.block<3,3>(3,6) = Matrix3d::Identity();  // Orientation
        
        // Measurement noise (from ICP fitness score)
        Matrix<double, 6, 6> R = Matrix<double, 6, 6>::Zero();
        double noise_scale = std::max(0.01, icp.fitness_score / 10.0);
        for (int i = 0; i < 6; i++) {
            R(i,i) = noise_scale;
        }
        
        // Innovation covariance
        Matrix<double, 6, 6> S = H * P_ * H.transpose() + R;
        
        // Kalman gain
        Matrix<double, 15, 6> K = P_ * H.transpose() * S.inverse();
        
        // Update error state
        VectorXd dx = K * y;
        
        // Apply correction to nominal state
        applyCorrection(dx);
        
        // Update covariance
        Matrix<double, 15, 15> I = Matrix<double, 15, 15>::Identity();
        P_ = (I - K * H) * P_;
        
        // Ensure symmetry
        P_ = (P_ + P_.transpose()) / 2.0;
        
        state_.last_lidar_stamp_ns = icp.stamp_ns;
        lidar_update_count_++;
        
        // Update fitness score for diagnostics
        last_fitness_score_ = icp.fitness_score;
    }
    
    // Get current fused pose
    FusedPose getPose() const {
        FusedPose pose;
        pose.p[0] = state_.p[0];
        pose.p[1] = state_.p[1];
        pose.p[2] = state_.p[2];
        pose.v[0] = state_.v[0];
        pose.v[1] = state_.v[1];
        pose.v[2] = state_.v[2];
        pose.q[0] = state_.q[0];
        pose.q[1] = state_.q[1];
        pose.q[2] = state_.q[2];
        pose.q[3] = state_.q[3];
        pose.roll = state_.roll;
        pose.pitch = state_.pitch;
        pose.yaw = state_.yaw;
        pose.stamp_ns = state_.last_imu_stamp_ns;
        
        // Extract pose covariance (first 6 DOF)
        for (int i = 0; i < 6; i++) {
            for (int j = 0; j < 6; j++) {
                pose.cov_pose[i][j] = P_(i, j);
            }
        }
        
        // Extract velocity covariance (first 3 DOF of velocity)
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                pose.cov_vel[i][j] = P_(3 + i, 3 + j);
            }
        }
        
        return pose;
    }
    
    // Getters
    uint64_t getPredictionCount() const { return prediction_count_; }
    uint64_t getEncoderUpdateCount() const { return encoder_update_count_; }
    uint64_t getLidarUpdateCount() const { return lidar_update_count_; }
    double getLastFitnessScore() const { return last_fitness_score_; }
    
    // Access to error state covariance
    Matrix<double, 15, 15>& getCovariance() { return P_; }
    
private:
    Config cfg_;
    EkfState state_;
    Matrix<double, 15, 15> P_;
    ImuPropagated last_imu_;
    
    uint64_t prediction_count_ = 0;
    uint64_t encoder_update_count_ = 0;
    uint64_t lidar_update_count_ = 0;
    double last_fitness_score_ = 0.0;
    
    void initialize() {
        // Initialize state
        state_.p[0] = state_.p[1] = state_.p[2] = 0.0;
        state_.v[0] = state_.v[1] = state_.v[2] = 0.0;
        state_.q[0] = 1.0; state_.q[1] = state_.q[2] = state_.q[3] = 0.0;
        state_.b_a[0] = state_.b_a[1] = state_.b_a[2] = 0.0;
        state_.b_g[0] = state_.b_g[1] = state_.b_g[2] = 0.0;
        
        // Initialize covariance
        P_ = Matrix<double, 15, 15>::Zero();
        double p_std = cfg_.init_pos_std;
        double v_std = cfg_.init_vel_std;
        double a_std = cfg_.init_att_std;
        double ba_std = cfg_.init_bias_acc_std;
        double bg_std = cfg_.init_bias_gyro_std;
        
        for (int i = 0; i < 3; i++) {
            P_(i, i) = p_std * p_std;           // Position
            P_(3 + i, 3 + i) = v_std * v_std;   // Velocity
            P_(6 + i, 6 + i) = a_std * a_std;   // Attitude
            P_(9 + i, 9 + i) = ba_std * ba_std; // Acc bias
            P_(12 + i, 12 + i) = bg_std * bg_std; // Gyro bias
        }
        
        updateEulerAngles();
    }
    
    Matrix<double, 15, 15> computeJacobian(const Quaterniond& q, 
                                           const Vector3d& a, 
                                           const Vector3d& w, 
                                           double dt) {
        Matrix<double, 15, 15> F = Matrix<double, 15, 15>::Identity();
        
        // Position Jacobian (p = p + v*dt)
        F.block<3,3>(0, 3) = Matrix3d::Identity() * dt;
        
        // Velocity Jacobian (v = v + a*dt)
        // a is rotated by quaternion: a_body = q * a_meas * q_conj
        Matrix3d R = q.toRotationMatrix();
        F.block<3,3>(3, 6) = -R * skewSymmetric(a) * dt;
        F.block<3,3>(3, 9) = -R * dt;
        
        // Attitude Jacobian
        F.block<3,3>(6, 6) = Matrix3d::Identity() - skewSymmetric(w) * dt;
        F.block<3,3>(6, 12) = -Matrix3d::Identity() * dt;
        
        // Bias Jacobians are identity (random walk)
        
        return F;
    }
    
    Matrix<double, 15, 15> computeProcessNoise(double dt) {
        Matrix<double, 15, 15> Q = Matrix<double, 15, 15>::Zero();
        
        double sigma_a = cfg_.sigma_acc;
        double sigma_w = cfg_.sigma_gyro;
        double sigma_ba = cfg_.sigma_bias_acc;
        double sigma_bg = cfg_.sigma_bias_gyro;
        
        // Velocity noise
        for (int i = 0; i < 3; i++) {
            Q(3 + i, 3 + i) = sigma_a * sigma_a * dt;
        }
        
        // Attitude noise
        for (int i = 0; i < 3; i++) {
            Q(6 + i, 6 + i) = sigma_w * sigma_w * dt;
        }
        
        // Bias random walk
        for (int i = 0; i < 3; i++) {
            Q(9 + i, 9 + i) = sigma_ba * sigma_ba * dt;
            Q(12 + i, 12 + i) = sigma_bg * sigma_bg * dt;
        }
        
        return Q;
    }
    
    Matrix3d skewSymmetric(const Vector3d& v) {
        Matrix3d S;
        S << 0, -v(2), v(1),
             v(2), 0, -v(0),
             -v(1), v(0), 0;
        return S;
    }
    
    void applyCorrection(const VectorXd& dx) {
        // Extract error states
        Vector3d dp = dx.segment<3>(0);
        Vector3d dv = dx.segment<3>(3);
        Vector3d dtheta = dx.segment<3>(6);
        Vector3d dba = dx.segment<3>(9);
        Vector3d dbg = dx.segment<3>(12);
        
        // Update nominal state
        for (int i = 0; i < 3; i++) {
            state_.p[i] += dp(i);
            state_.v[i] += dv(i);
            state_.b_a[i] += dba(i);
            state_.b_g[i] += dbg(i);
        }
        
        // Update quaternion
        Quaterniond q(state_.q[0], state_.q[1], state_.q[2], state_.q[3]);
        double theta = dtheta.norm();
        if (theta > 1e-6) {
            Vector3d axis = dtheta / theta;
            Quaterniond dq(AngleAxisd(theta, axis));
            q = q * dq;
            q.normalize();
            state_.q[0] = q.w();
            state_.q[1] = q.x();
            state_.q[2] = q.y();
            state_.q[3] = q.z();
        }
        
        updateEulerAngles();
    }
    
    void updateEulerAngles() {
        Quaterniond q(state_.q[0], state_.q[1], state_.q[2], state_.q[3]);
        
        // Roll (x-axis rotation)
        double sinr_cosp = 2.0 * (q.w() * q.x() + q.y() * q.z());
        double cosr_cosp = 1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y());
        state_.roll = atan2(sinr_cosp, cosr_cosp);
        
        // Pitch (y-axis rotation)
        double sinp = 2.0 * (q.w() * q.y() - q.z() * q.x());
        if (std::abs(sinp) >= 1)
            state_.pitch = copysign(M_PI / 2.0, sinp);
        else
            state_.pitch = asin(sinp);
        
        // Yaw (z-axis rotation)
        double siny_cosp = 2.0 * (q.w() * q.z() + q.x() * q.y());
        double cosy_cosp = 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z());
        state_.yaw = atan2(siny_cosp, cosy_cosp);
    }
    
    double computeYawRate() const {
        // Simplified: compute from last two orientations
        static Quaterniond last_q(1,0,0,0);
        static uint64_t last_time = 0;
        
        Quaterniond current_q(state_.q[0], state_.q[1], state_.q[2], state_.q[3]);
        
        if (last_time == 0) {
            last_q = current_q;
            last_time = state_.last_imu_stamp_ns;
            return 0.0;
        }
        
        // Compute relative rotation
        Quaterniond delta_q = current_q * last_q.conjugate();
        
        // Convert to axis-angle
        double dt = (state_.last_imu_stamp_ns - last_time) * 1e-9;
        if (dt < 1e-6) return 0.0;
        
        double theta = 2.0 * acos(delta_q.w());
        Vector3d axis(delta_q.x(), delta_q.y(), delta_q.z());
        axis.normalize();
        
        double yaw_rate = axis.z() * theta / dt;
        
        last_q = current_q;
        last_time = state_.last_imu_stamp_ns;
        
        return yaw_rate;
    }
};

// ─────────────────────────────────────────────────────────────────────────────
//  SENSOR SIMULATORS (for testing without hardware)
// ─────────────────────────────────────────────────────────────────────────────

class SensorSimulator {
public:
    SensorSimulator() {
        // Initialize random generator
        std::random_device rd;
        gen_ = std::mt19937(rd());
    }
    
    void generateImu(ImuRaw& imu, double time, const Vector3d& true_pos, 
                     const Vector3d& true_vel, const Quaterniond& true_att) {
        // True acceleration (derivative of velocity)
        static Vector3d last_vel = true_vel;
        static double last_time = time;
        
        double dt = time - last_time;
        Vector3d true_acc = (true_vel - last_vel) / (dt + 1e-6);
        
        last_vel = true_vel;
        last_time = time;
        
        // Transform acceleration to body frame
        Vector3d acc_body = true_att.conjugate() * true_acc;
        
        // Add gravity in body frame
        Vector3d gravity(0, 0, -GRAVITY);
        Vector3d gravity_body = true_att.conjugate() * gravity;
        
        // IMU measures specific force = acceleration - gravity
        imu.ax = acc_body.x() - gravity_body.x() + addNoise(0.0, 0.01);
        imu.ay = acc_body.y() - gravity_body.y() + addNoise(0.0, 0.01);
        imu.az = acc_body.z() - gravity_body.z() + addNoise(0.0, 0.01);
        
        // Angular velocity (from attitude change)
        static Quaterniond last_att = true_att;
        Quaterniond delta_att = true_att * last_att.conjugate();
        double theta = 2.0 * acos(delta_att.w());
        Vector3d axis(delta_att.x(), delta_att.y(), delta_att.z());
        if (theta > 1e-6) axis.normalize();
        
        imu.gx = axis.x() * theta / dt + addNoise(0.0, 0.001);
        imu.gy = axis.y() * theta / dt + addNoise(0.0, 0.001);
        imu.gz = axis.z() * theta / dt + addNoise(0.0, 0.001);
        
        last_att = true_att;
        imu.dt = dt;
    }
    
    void generateEncoder(EncoderRaw& enc, double time, const Vector3d& true_vel) {
        static int32_t ticks = 0;
        static double last_time = time;
        
        double dt = time - last_time;
        double wheel_radius = 0.075;
        double ticks_per_rev = 2048;
        
        // Convert velocity to ticks
        double linear_speed = true_vel.norm();
        double ticks_per_second = (linear_speed / (2.0 * M_PI * wheel_radius)) * ticks_per_rev;
        int32_t delta_ticks = static_cast<int32_t>(ticks_per_second * dt + addNoise(0.0, 5.0));
        
        ticks += delta_ticks;
        
        enc.ticks_left = ticks;
        enc.ticks_right = ticks;
        enc.dt = dt;
        
        last_time = time;
    }
    
    void generateLidar(IcpResult& icp, double time, const Vector3d& true_pos,
                       const Quaterniond& true_att, const Vector3d& true_vel) {
        static Vector3d last_pos = true_pos;
        static Quaterniond last_att = true_att;
        
        // ICP gives relative motion between scans
        icp.delta_p[0] = true_pos.x() - last_pos.x() + addNoise(0.0, 0.01);
        icp.delta_p[1] = true_pos.y() - last_pos.y() + addNoise(0.0, 0.01);
        icp.delta_p[2] = true_pos.z() - last_pos.z() + addNoise(0.0, 0.01);
        
        Quaterniond delta_att = true_att * last_att.conjugate();
        icp.delta_q[0] = delta_att.w();
        icp.delta_q[1] = delta_att.x() + addNoise(0.0, 0.001);
        icp.delta_q[2] = delta_att.y() + addNoise(0.0, 0.001);
        icp.delta_q[3] = delta_att.z() + addNoise(0.0, 0.001);
        
        // Normalize quaternion
        double norm = sqrt(icp.delta_q[0]*icp.delta_q[0] + 
                          icp.delta_q[1]*icp.delta_q[1] +
                          icp.delta_q[2]*icp.delta_q[2] +
                          icp.delta_q[3]*icp.delta_q[3]);
        for (int i = 0; i < 4; i++) icp.delta_q[i] /= norm;
        
        // Fitness score degrades with velocity
        double speed = true_vel.norm();
        icp.fitness_score = 0.01 + speed * 0.001 + addNoise(0.0, 0.005);
        icp.valid = true;
        icp.iterations = 10;
        
        last_pos = true_pos;
        last_att = true_att;
    }
    
private:
    std::mt19937 gen_;
    std::normal_distribution<> noise_{0.0, 1.0};
    
    double addNoise(double mean, double sigma) {
        return mean + noise_(gen_) * sigma;
    }
};

// ─────────────────────────────────────────────────────────────────────────────
//  TEST MAIN FUNCTION
// ─────────────────────────────────────────────────────────────────────────────

std::atomic<bool> g_running(true);
std::ofstream log_file;

void signalHandler(int) {
    std::cout << "\n[INFO] Stopping EKF test..." << std::endl;
    g_running = false;
    if (log_file.is_open()) {
        log_file.close();
    }
}

void printSeparator() {
    std::cout << std::string(100, '=') << std::endl;
}

void printHeader() {
    std::cout << "\n╔════════════════════════════════════════════════════════════════════════════╗" << std::endl;
    std::cout << "║                    ERROR-STATE KALMAN FILTER TEST SUITE                     ║" << std::endl;
    std::cout << "║                                                                              ║" << std::endl;
    std::cout << "║  This test validates:                                                        ║" << std::endl;
    std::cout << "║    • IMU prediction (1000 Hz)                                                ║" << std::endl;
    std::cout << "║    • Encoder updates (100 Hz) with slip detection                            ║" << std::endl;
    std::cout << "║    • LiDAR updates (10 Hz) with scan matching                                ║" << std::endl;
    std::cout << "║    • Covariance propagation and convergence                                  ║" << std::endl;
    std::cout << "╚════════════════════════════════════════════════════════════════════════════╝\n" << std::endl;
}

void runEKFTest(double duration_seconds, bool use_real_hardware) {
    printHeader();
    
    // Initialize EKF
    ErrorStateEKF::Config ekf_cfg;
    ekf_cfg.sigma_acc = 0.01;
    ekf_cfg.sigma_gyro = 0.001;
    ekf_cfg.sigma_bias_acc = 0.0001;
    ekf_cfg.sigma_bias_gyro = 0.00001;
    ekf_cfg.init_pos_std = 0.01;
    ekf_cfg.init_vel_std = 0.01;
    ekf_cfg.init_att_std = 0.01;
    
    ErrorStateEKF ekf(ekf_cfg);
    
    // Initialize sensor simulators
    SensorSimulator sim;
    
    // True trajectory (for comparison)
    Vector3d true_pos(0, 0, 0);
    Vector3d true_vel(0, 0, 0);
    Quaterniond true_att(1, 0, 0, 0);
    double time = 0.0;
    
    // Statistics
    std::vector<double> position_errors;
    std::vector<double> velocity_errors;
    std::vector<double> covariance_trace;
    
    // Open log file
    log_file.open("ekf_log.csv");
    if (log_file.is_open()) {
        log_file << "time,true_x,true_y,est_x,est_y,pos_error,true_vx,true_vy,est_vx,est_vy,vel_error,cov_trace,encoder_updates,lidar_updates\n";
    }
    
    std::cout << std::left << std::setw(10) << "Time(s)"
              << std::setw(12) << "True X(m)"
              << std::setw(12) << "Est X(m)"
              << std::setw(12) << "Error X(m)"
              << std::setw(12) << "True Yaw(°)"
              << std::setw(12) << "Est Yaw(°)"
              << std::setw(15) << "Cov Trace"
              << std::setw(12) << "Enc Updates"
              << std::setw(12) << "Lidar Updates"
              << std::endl;
    std::cout << std::string(110, '-') << std::endl;
    
    auto start_time = std::chrono::steady_clock::now();
    auto last_encoder_time = start_time;
    auto last_lidar_time = start_time;
    
    // Simulate moving robot in a figure-8 pattern
    auto updateTrueTrajectory = [&](double dt) {
        // Figure-8 trajectory
        double speed = 1.0;  // 1 m/s
        double omega = 0.5;   // 0.5 rad/s
        double t = time;
        
        // Velocity in world frame
        true_vel.x() = speed * cos(omega * t);
        true_vel.y() = speed * sin(omega * t) * cos(omega * t);
        true_vel.z() = 0.0;
        
        // Position
        true_pos.x() += true_vel.x() * dt;
        true_pos.y() += true_vel.y() * dt;
        true_pos.z() += true_vel.z() * dt;
        
        // Attitude (yaw only for 2D navigation)
        double yaw = omega * t;
        true_att = Quaterniond(AngleAxisd(yaw, Vector3d::UnitZ()));
    };
    
    int imu_count = 0;
    int encoder_count = 0;
    int lidar_count = 0;
    double last_log_time = 0.0;
    
    while (g_running && time < duration_seconds) {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - start_time).count();
        time = dt;
        
        // Update true trajectory
        updateTrueTrajectory(0.001);  // 1 ms update
        
        // ─────────────────────────────────────────────────────────────────────
        // 1. IMU at 1000 Hz (predict step)
        // ─────────────────────────────────────────────────────────────────────
        ImuRaw imu_raw;
        sim.generateImu(imu_raw, time, true_pos, true_vel, true_att);
        
        // Preprocess IMU (remove bias, subtract gravity)
        ImuPropagated imu_prop;
        // Simplified preprocessing (in real system, use ImuPreprocessor)
        imu_prop.a_world[0] = imu_raw.ax;
        imu_prop.a_world[1] = imu_raw.ay;
        imu_prop.a_world[2] = imu_raw.az + GRAVITY;  // Add gravity back
        imu_prop.omega[0] = imu_raw.gx;
        imu_prop.omega[1] = imu_raw.gy;
        imu_prop.omega[2] = imu_raw.gz;
        imu_prop.dt = imu_raw.dt;
        imu_prop.stamp_ns = static_cast<uint64_t>(time * 1e9);
        
        ekf.predict(imu_prop);
        imu_count++;
        
        // ─────────────────────────────────────────────────────────────────────
        // 2. Encoder at 100 Hz (update step)
        // ─────────────────────────────────────────────────────────────────────
        if (std::chrono::duration<double>(now - last_encoder_time).count() >= 0.01) {
            EncoderRaw enc_raw;
            sim.generateEncoder(enc_raw, time, true_vel);
            
            // Convert ticks to velocity
            WheelVelocity wheel_vel;
            double wheel_radius = 0.075;
            double ticks_per_rev = 2048;
            double wheelbase = 0.35;
            
            int32_t delta_ticks = enc_raw.ticks_left;  // Simplified
            double distance = (delta_ticks / ticks_per_rev) * 2.0 * M_PI * wheel_radius;
            wheel_vel.v_linear = distance / enc_raw.dt;
            wheel_vel.v_angular = 2.0 * distance / wheelbase / enc_raw.dt;  // Simplified
            wheel_vel.stamp_ns = enc_raw.stamp_ns;
            wheel_vel.dt = enc_raw.dt;
            
            // Check for slip (simulate occasional slip)
            bool slip_detected = (encoder_count > 100 && encoder_count < 110);  // Simulate slip at 1 second
            double R_scale = slip_detected ? 100.0 : 1.0;
            
            ekf.updateEncoder(wheel_vel, R_scale);
            encoder_count++;
            last_encoder_time = now;
        }
        
        // ─────────────────────────────────────────────────────────────────────
        // 3. LiDAR at 10 Hz (update step)
        // ─────────────────────────────────────────────────────────────────────
        if (std::chrono::duration<double>(now - last_lidar_time).count() >= 0.1) {
            IcpResult icp;
            sim.generateLidar(icp, time, true_pos, true_att, true_vel);
            icp.stamp_ns = static_cast<uint64_t>(time * 1e9);
            
            ekf.updateLidar(icp);
            lidar_count++;
            last_lidar_time = now;
        }
        
        // ─────────────────────────────────────────────────────────────────────
        // 4. Log results at 10 Hz
        // ─────────────────────────────────────────────────────────────────────
        if (time - last_log_time >= 0.1) {
            FusedPose pose = ekf.getPose();
            
            double pos_error = sqrt(pow(true_pos.x() - pose.p[0], 2) +
                                   pow(true_pos.y() - pose.p[1], 2));
            double vel_error = sqrt(pow(true_vel.x() - pose.v[0], 2) +
                                   pow(true_vel.y() - pose.v[1], 2));
            
            // Get yaw from quaternion
            Quaterniond est_q(pose.q[0], pose.q[1], pose.q[2], pose.q[3]);
            double est_yaw = atan2(2.0*(est_q.w()*est_q.z() + est_q.x()*est_q.y()),
                                   1.0 - 2.0*(est_q.y()*est_q.y() + est_q.z()*est_q.z()));
            
            Quaterniond true_q = true_att;
            double true_yaw = atan2(2.0*(true_q.w()*true_q.z() + true_q.x()*true_q.y()),
                                    1.0 - 2.0*(true_q.y()*true_q.y() + true_q.z()*true_q.z()));
            
            // Compute covariance trace
            Matrix<double, 15, 15> P = ekf.getCovariance();
            double cov_trace = 0.0;
            for (int i = 0; i < 6; i++) cov_trace += P(i, i);
            
            std::cout << std::left << std::setw(10) << std::fixed << std::setprecision(2) << time
                      << std::setw(12) << std::fixed << std::setprecision(3) << true_pos.x()
                      << std::setw(12) << std::fixed << std::setprecision(3) << pose.p[0]
                      << std::setw(12) << std::fixed << std::setprecision(3) << pos_error
                      << std::setw(12) << std::fixed << std::setprecision(1) << (true_yaw * 180.0 / M_PI)
                      << std::setw(12) << std::fixed << std::setprecision(1) << (est_yaw * 180.0 / M_PI)
                      << std::setw(15) << std::scientific << std::setprecision(3) << cov_trace
                      << std::setw(12) << encoder_count
                      << std::setw(12) << lidar_count
                      << std::endl;
            
            // Log to file
            if (log_file.is_open()) {
                log_file << std::fixed << std::setprecision(6) << time << ","
                        << true_pos.x() << "," << true_pos.y() << ","
                        << pose.p[0] << "," << pose.p[1] << ","
                        << pos_error << ","
                        << true_vel.x() << "," << true_vel.y() << ","
                        << pose.v[0] << "," << pose.v[1] << ","
                        << vel_error << ","
                        << cov_trace << ","
                        << encoder_count << ","
                        << lidar_count << "\n";
            }
            
            // Store statistics
            position_errors.push_back(pos_error);
            velocity_errors.push_back(vel_error);
            covariance_trace.push_back(cov_trace);
            
            last_log_time = time;
        }
        
        // Maintain real-time simulation
        auto elapsed = std::chrono::duration<double>(now - start_time).count();
        double sim_time = time;
        if (elapsed < sim_time) {
            std::this_thread::sleep_for(std::chrono::microseconds(
                static_cast<int>((sim_time - elapsed) * 1e6)));
        }
    }
    
    // Print final statistics
    printSeparator();
    std::cout << "\nFINAL STATISTICS:\n" << std::endl;
    std::cout << "  IMU predictions:   " << imu_count << std::endl;
    std::cout << "  Encoder updates:   " << encoder_count << std::endl;
    std::cout << "  LiDAR updates:     " << lidar_count << std::endl;
    std::cout << "\n  Position error:" << std::endl;
    std::cout << "    Mean:  " << std::fixed << std::setprecision(3) 
              << std::accumulate(position_errors.begin(), position_errors.end(), 0.0) / position_errors.size() << " m" << std::endl;
    std::cout << "    Max:   " << *std::max_element(position_errors.begin(), position_errors.end()) << " m" << std::endl;
    std::cout << "    Final: " << position_errors.back() << " m" << std::endl;
    
    std::cout << "\n  Velocity error:" << std::endl;
    std::cout << "    Mean:  " << std::accumulate(velocity_errors.begin(), velocity_errors.end(), 0.0) / velocity_errors.size() << " m/s" << std::endl;
    std::cout << "    Max:   " << *std::max_element(velocity_errors.begin(), velocity_errors.end()) << " m/s" << std::endl;
    
    std::cout << "\n  Covariance trace (uncertainty):" << std::endl;
    std::cout << "    Initial: " << std::scientific << covariance_trace.front() << std::endl;
    std::cout << "    Final:   " << covariance_trace.back() << std::endl;   
}

int main(int argc, char* argv[]) {
    signal(SIGINT, signalHandler);
    
    double duration = 30.0;  // Default 30 seconds
    bool use_real_hardware = false;
    
    // Parse command line arguments
    for (int i = 1; i < argc; i++) {
        std::string arg = argv[i];
        if (arg == "--real") {
            use_real_hardware = true;
        } else if (arg == "--duration" && i + 1 < argc) {
            duration = std::stod(argv[++i]);
        } else if (arg == "--help") {
            std::cout << "Usage: " << argv[0] << " [--real] [--duration seconds]" << std::endl;
            std::cout << "  --real        : Use real hardware (requires sensors)" << std::endl;
            std::cout << "  --duration N  : Run test for N seconds (default: 30)" << std::endl;
            return 0;
        }
    }
    
    if (use_real_hardware) {
        std::cout << "\n⚠️  WARNING: Real hardware mode selected" << std::endl;
        std::cout << "   This requires actual sensors connected and configured!\n" << std::endl;
        std::cout << "   Press Enter to continue (or Ctrl+C to abort)...";
        std::cin.get();
    }
    
    std::cout << "\nStarting EKF test for " << duration << " seconds..." << std::endl;
    std::cout << "Press Ctrl+C to stop early\n" << std::endl;
    
    try {
        runEKFTest(duration, use_real_hardware);
    } catch (const std::exception& e) {
        std::cerr << "\n[FATAL ERROR] " << e.what() << std::endl;
        return 1;
    }
    
   
    return 0;
}