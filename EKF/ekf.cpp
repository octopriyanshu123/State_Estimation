// ekf_localization.cpp
#include <iostream>
#include <fstream>
#include <cmath>
#include <random>
#include <chrono>
#include <eigen3/Eigen/Dense>

using namespace Eigen;
using namespace std;

// Robot state: [x, y, theta, v, omega]
// x, y: position, theta: orientation, v: linear velocity, omega: angular velocity

class Simulator
{
private:
    mt19937 gen;
    normal_distribution<> encoder_noise;
    normal_distribution<> imu_noise;

    double dt;
    double current_time;

    // True robot state
    double true_x, true_y, true_theta;
    double true_v, true_omega;

    // Simulated control inputs (you can modify these)
    double target_v, target_omega;

public:
    Simulator(double dt_val) : dt(dt_val), current_time(0),
                               true_x(0), true_y(0), true_theta(0),
                               true_v(0), true_omega(0),
                               target_v(0.5), target_omega(0.3),
                               gen(chrono::steady_clock::now().time_since_epoch().count()),
                               encoder_noise(0, 0.01), imu_noise(0, 0.02) {}

    void updateTrueState()
    {
        // Simple trajectory: move in a curve
        if (current_time < 5.0)
        {
            target_v = 0.5;
            target_omega = 0.3;
        }
        else if (current_time < 10.0)
        {
            target_v = 0.8;
            target_omega = -0.2;
        }
        else
        {
            target_v = 0.3;
            target_omega = 0.1;
        }

        // Simple dynamics with acceleration (first-order)
        double alpha_v = 0.8; // velocity response
        double alpha_omega = 0.8;

        true_v = alpha_v * target_v + (1 - alpha_v) * true_v;
        true_omega = alpha_omega * target_omega + (1 - alpha_omega) * true_omega;

        // Update pose
        true_x += true_v * cos(true_theta) * dt;
        true_y += true_v * sin(true_theta) * dt;
        true_theta += true_omega * dt;

        // Keep theta in [-pi, pi]
        if (true_theta > M_PI)
            true_theta -= 2 * M_PI;
        if (true_theta < -M_PI)
            true_theta += 2 * M_PI;

        current_time += dt;
    }

    // Simulate wheel encoder (measures linear and angular velocity)
    pair<double, double> getEncoderData()
    {
        double measured_v = true_v + encoder_noise(gen);
        double measured_omega = true_omega + encoder_noise(gen) * 0.5;
        return {max(0.0, measured_v), measured_omega};
    }

    // Simulate IMU (measures acceleration and angular velocity)
    pair<double, double> getImuData()
    {
        // IMU measures linear acceleration and angular velocity
        double measured_acc = true_v / dt + imu_noise(gen); // Simplified
        double measured_omega = true_omega + imu_noise(gen);
        return {measured_acc, measured_omega};
    }

    void getTrueState(double &x, double &y, double &theta, double &v, double &omega)
    {
        x = true_x;
        y = true_y;
        theta = true_theta;
        v = true_v;
        omega = true_omega;
    }

    double getTime() const { return current_time; }
};

class EKFLocalizer
{
private:
    // State vector: [x, y, theta, v, omega]
    VectorXd state;
    MatrixXd cov;

    // Process noise covariance
    MatrixXd Q;
    // Measurement noise covariances
    MatrixXd R_encoder;
    MatrixXd R_imu;

    double dt;

public:
    EKFLocalizer(double dt_val) : dt(dt_val), state(5), cov(5, 5), Q(5, 5), R_encoder(2, 2), R_imu(2, 2)
    {
        // Initial state
        state << 0, 0, 0, 0, 0;

        // Initial covariance (high uncertainty)
        cov = MatrixXd::Identity(5, 5) * 0.1;
        cov(0, 0) = 0.1; // x
        cov(1, 1) = 0.1; // y
        cov(2, 2) = 0.1; // theta
        cov(3, 3) = 0.5; // v
        cov(4, 4) = 0.5; // omega

        // Process noise (model uncertainty)
        Q = MatrixXd::Zero(5, 5);
        Q(0, 0) = 0.01;
        Q(1, 1) = 0.01;
        Q(2, 2) = 0.01;
        Q(3, 3) = 0.1;
        Q(4, 4) = 0.1;

        // Measurement noise for encoder [v, omega]
        R_encoder << 0.01, 0,
            0, 0.01;

        // Measurement noise for IMU [acc, omega]
        R_imu << 0.1, 0,
            0, 0.02;
    }

    // Prediction step using motion model
    void predict()
    {
        double x = state(0);
        double y = state(1);
        double theta = state(2);
        double v = state(3);
        double omega = state(4);

        // State transition (non-linear)
        VectorXd new_state(5);
        new_state(0) = x + v * cos(theta) * dt;
        new_state(1) = y + v * sin(theta) * dt;
        new_state(2) = theta + omega * dt;
        new_state(3) = v; // Assume constant velocity in prediction
        new_state(4) = omega;

        // Jacobian of state transition
        MatrixXd F = MatrixXd::Identity(5, 5);
        F(0, 2) = -v * sin(theta) * dt;
        F(0, 3) = cos(theta) * dt;
        F(1, 2) = v * cos(theta) * dt;
        F(1, 3) = sin(theta) * dt;
        F(2, 4) = dt;

        // Update state and covariance
        state = new_state;
        cov = F * cov * F.transpose() + Q;

        // Normalize theta
        state(2) = atan2(sin(state(2)), cos(state(2)));
    }

    // Update step using encoder measurements
    void updateEncoder(double measured_v, double measured_omega)
    {
        VectorXd z(2);
        z << measured_v, measured_omega;

        // Measurement model (direct measurement)
        VectorXd h(2);
        h << state(3), state(4);

        // Jacobian of measurement model
        MatrixXd H = MatrixXd::Zero(2, 5);
        H(0, 3) = 1;
        H(1, 4) = 1;

        // Kalman gain
        MatrixXd S = H * cov * H.transpose() + R_encoder;
        MatrixXd K = cov * H.transpose() * S.inverse();

        // Update
        VectorXd y_vec = z - h;
        state = state + K * y_vec;
        cov = (MatrixXd::Identity(5, 5) - K * H) * cov;

        // Normalize theta
        state(2) = atan2(sin(state(2)), cos(state(2)));
    }

    // Update step using IMU measurements
    void updateImu(double measured_acc, double measured_omega)
    {
        VectorXd z(2);
        z << measured_acc, measured_omega;

        // Measurement model
        VectorXd h(2);
        // Acceleration is approximated from velocity change
        h(0) = (state(3) - predictPrevious()) / dt;
        h(1) = state(4);

        // Simplified Jacobian for IMU
        MatrixXd H = MatrixXd::Zero(2, 5);
        H(0, 3) = 1.0 / dt;
        H(1, 4) = 1;

        // Kalman gain
        MatrixXd S = H * cov * H.transpose() + R_imu;
        MatrixXd K = cov * H.transpose() * S.inverse();

        // Update
        VectorXd y_vec = z - h;
        state = state + K * y_vec;
        cov = (MatrixXd::Identity(5, 5) - K * H) * cov;

        // Normalize theta
        state(2) = atan2(sin(state(2)), cos(state(2)));
    }

    double predictPrevious()
    {
        static double prev_v = 0;
        double current_v = state(3);
        double result = prev_v;
        prev_v = current_v;
        return result;
    }

    void getState(double &x, double &y, double &theta, double &v, double &omega)
    {
        x = state(0);
        y = state(1);
        theta = state(2);
        v = state(3);
        omega = state(4);
    }

    MatrixXd getCovariance() const { return cov; }
};

// Function to save data to CSV
void saveToCSV(const string &filename, const vector<double> &times,
               const vector<double> &true_x, const vector<double> &true_y,
               const vector<double> &est_x, const vector<double> &est_y)
{
    ofstream file(filename);
    file << "time,true_x,true_y,est_x,est_y\n";
    for (size_t i = 0; i < times.size(); i++)
    {
        file << times[i] << "," << true_x[i] << "," << true_y[i] << ","
             << est_x[i] << "," << est_y[i] << "\n";
    }
    file.close();
}

int main()
{
    cout << "Wheel Encoder and IMU Simulator with EKF Localization\n";
    cout << "======================================================\n\n";

    // Simulation parameters
    double dt = 0.02;       // 50 Hz
    double sim_time = 15.0; // seconds
    int steps = sim_time / dt;

    // Initialize simulator and EKF
    Simulator sim(dt);
    EKFLocalizer ekf(dt);

    // Storage for results
    vector<double> times, true_x, true_y, true_theta, true_v, true_omega;
    vector<double> est_x, est_y, est_theta, est_v, est_omega;
    vector<double> encoder_v, encoder_omega;
    vector<double> imu_acc, imu_omega;
    vector<double> imu_acc_values, imu_omega_values; // Renamed these

    cout << "Starting simulation for " << sim_time << " seconds...\n\n";

    // Main simulation loop
    for (int i = 0; i <= steps; i++)
    {
        // Update true robot state
        sim.updateTrueState();

        // Get sensor measurements
        auto [enc_v, enc_omega] = sim.getEncoderData();
        auto [imu_acc, imu_omega] = sim.getImuData();

        // EKF Prediction
        ekf.predict();

        // EKF Update with encoder data
        ekf.updateEncoder(enc_v, enc_omega);

        // EKF Update with IMU data
        ekf.updateImu(imu_acc, imu_omega);

        // Get true state
        double tx, ty, ttheta, tv, tomega;
        sim.getTrueState(tx, ty, ttheta, tv, tomega);

        // Get estimated state
        double ex, ey, etheta, ev, eomega;
        ekf.getState(ex, ey, etheta, ev, eomega);

        // Store data
        double t = sim.getTime();
        times.push_back(t);
        true_x.push_back(tx);
        true_y.push_back(ty);
        true_theta.push_back(ttheta);
        true_v.push_back(tv);
        true_omega.push_back(tomega);
        est_x.push_back(ex);
        est_y.push_back(ey);
        est_theta.push_back(etheta);
        est_v.push_back(ev);
        est_omega.push_back(eomega);
        encoder_v.push_back(enc_v);
        encoder_omega.push_back(enc_omega);
        imu_acc_values.push_back(imu_acc);     // Fixed
        imu_omega_values.push_back(imu_omega); // Fixed

        // Print progress
        if (i % 100 == 0)
        {
            printf("Time: %.2f s | True: (%.2f, %.2f) | Est: (%.2f, %.2f) | Error: (%.3f, %.3f)\n",
                   t, tx, ty, ex, ey, tx - ex, ty - ey);
        }
    }

    cout << "\nSimulation completed!\n";

    // Calculate final error statistics
    double sum_x_error = 0, sum_y_error = 0;
    for (size_t i = 0; i < true_x.size(); i++)
    {
        sum_x_error += abs(true_x[i] - est_x[i]);
        sum_y_error += abs(true_y[i] - est_y[i]);
    }
    double avg_x_error = sum_x_error / true_x.size();
    double avg_y_error = sum_y_error / true_y.size();

    cout << "\nFinal Statistics:\n";
    cout << "Average Position Error: X = " << avg_x_error << " m, Y = " << avg_y_error << " m\n";
    cout << "Final Covariance Matrix (diagonal):\n";
    MatrixXd final_cov = ekf.getCovariance();
    cout << "  x: " << final_cov(0, 0) << "\n";
    cout << "  y: " << final_cov(1, 1) << "\n";
    cout << "  theta: " << final_cov(2, 2) << "\n";
    cout << "  v: " << final_cov(3, 3) << "\n";
    cout << "  omega: " << final_cov(4, 4) << "\n";

    // Save results to CSV files
    saveToCSV("trajectory.csv", times, true_x, true_y, est_x, est_y);

    // Save sensor data
    ofstream sensor_file("sensor_data.csv");
    sensor_file << "time,encoder_v,encoder_omega,imu_acc,imu_omega\n";
    for (size_t i = 0; i < times.size(); i++)
    {
        sensor_file << times[i] << "," << encoder_v[i] << "," << encoder_omega[i]
                    << "," << imu_acc[i] << "," << imu_omega[i] << "\n";
    }
    sensor_file.close();

    // Save detailed states
    ofstream state_file("states.csv");
    state_file << "time,true_x,true_y,true_theta,true_v,true_omega,est_x,est_y,est_theta,est_v,est_omega\n";
    for (size_t i = 0; i < times.size(); i++)
    {
        state_file << times[i] << "," << true_x[i] << "," << true_y[i] << ","
                   << true_theta[i] << "," << true_v[i] << "," << true_omega[i] << ","
                   << est_x[i] << "," << est_y[i] << "," << est_theta[i] << ","
                   << est_v[i] << "," << est_omega[i] << "\n";
    }
    state_file.close();

    cout << "\nData saved to:\n";
    cout << "  - trajectory.csv (position comparison)\n";
    cout << "  - sensor_data.csv (raw sensor measurements)\n";
    cout << "  - states.csv (full state comparison)\n";

    return 0;
}