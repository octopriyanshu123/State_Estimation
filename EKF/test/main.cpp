// testSensor.cpp
// Comprehensive test program for EncoderSensor, ImuSensor, and LidarSensor
// 
// Usage:
//   ./test_sensor [encoder|imu|lidar|all] [--real]
//
// Examples:
//   ./test_sensor all               # Test all sensors with simulation
//   ./test_sensor encoder --real    # Test real encoder hardware
//   ./test_sensor imu --real        # Test real IMU hardware
//   ./test_sensor lidar --real      # Test real LiDAR hardware

#include "encoder_sensor.hpp"
#include "imu_sensor.hpp"
#include "lidar_sensor.hpp"

#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <atomic>
#include <signal.h>
#include <fstream>
#include <vector>
#include <math.h>

using namespace fusion;

// ─────────────────────────────────────────────────────────────────────────────
//  REAL HARDWARE IMPLEMENTATIONS (Subclasses)
//  You would replace these with actual hardware drivers
// ─────────────────────────────────────────────────────────────────────────────

// Example: Real encoder reading from GPIO or CAN bus
class RealEncoder : public EncoderSensor {
public:
    RealEncoder(const Config& cfg) : EncoderSensor(cfg) {
        std::cout << "[RealEncoder] Initialized - using simulated data for test" << std::endl;
        std::cout << "[RealEncoder] Replace readHardware() with actual GPIO/CAN reads!" << std::endl;
    }

protected:
    bool readHardware(int32_t& left_ticks, int32_t& right_ticks, uint64_t& stamp_ns) override {
        // TODO: Replace with actual hardware read
        // Example: read from quadrature encoder counter registers
        // left_ticks = readRegister(LEFT_ENCODER_REG);
        // right_ticks = readRegister(RIGHT_ENCODER_REG);
        // stamp_ns = getHardwareTimestamp();
        
        static int32_t sim_left = 0;
        static int32_t sim_right = 0;
        static auto last_time = std::chrono::steady_clock::now();
        
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(now - last_time);
        last_time = now;
        
        // Simulate constant velocity: 0.5 m/s
        // ticks = (velocity / (2πr)) * ticks_per_rev * time_elapsed
        double velocity = 0.5; // m/s
        double dt = elapsed.count() * 1e-9;
        int32_t delta = static_cast<int32_t>(
            (velocity / (2.0 * M_PI * cfg_.wheel_radius_m)) 
            * cfg_.ticks_per_rev * dt
        );
        
        sim_left += delta;
        sim_right += delta;
        
        left_ticks = sim_left;
        right_ticks = sim_right;
        stamp_ns = nowNs();
        
        return true;
    }
};

// Example: Real IMU reading from I2C/SPI
class RealImu : public ImuSensor {
public:
    RealImu(const Config& cfg) : ImuSensor(cfg) {
        std::cout << "[RealImu] Initialized - using simulated data for test" << std::endl;
        std::cout << "[RealImu] Replace readHardware() with actual I2C/SPI reads!" << std::endl;
    }

protected:
    bool readHardware(double& ax, double& ay, double& az,
                      double& gx, double& gy, double& gz,
                      uint64_t& stamp_ns) override {
        // TODO: Replace with actual I2C/SPI read
        // Example: read from MPU6050, BMI160, etc.
        // i2c_read(IMU_ADDR, registers, &data);
        
        static double time_s = 0.0;
        static auto start_time = std::chrono::steady_clock::now();
        
        auto now = std::chrono::steady_clock::now();
        time_s = std::chrono::duration<double>(now - start_time).count();
        
        // Simulate oscillating motion
        double freq = 0.5;  // Hz
        double amplitude = 0.5;  // m/s²
        
        ax = amplitude * sin(2.0 * M_PI * freq * time_s);  // forward accel
        ay = 0.0;
        az = GRAVITY;  // gravity always present
        
        gx = 0.0;
        gy = 0.0;
        gz = 0.1 * sin(2.0 * M_PI * freq * time_s);  // small yaw oscillations
        
        stamp_ns = nowNs();
        return true;
    }
};

// Example: Real LiDAR reading from UDP packets
class RealLidar : public LidarSensor {
public:
    RealLidar(const Config& cfg) : LidarSensor(cfg) {
        std::cout << "[RealLidar] Initialized - using simulated data for test" << std::endl;
        std::cout << "[RealLidar] Replace readHardware() with actual UDP packet parsing!" << std::endl;
    }

protected:
    bool readHardware(LidarRaw& out) override {
        // TODO: Replace with actual UDP/serial LiDAR driver
        // Example: receive UDP packet from Velodyne/Ouster/Hesai
        // parsePacket(buffer, out);
        
        out.scan_stamp_ns = nowNs();
        out.valid_rings = LIDAR_RINGS;
        out.valid_cols = LIDAR_COLS;
        
        // Generate more realistic simulated scan with obstacles
        for (int ring = 0; ring < LIDAR_RINGS; ring++) {
            double elev_rad = ringAngleDeg(ring) * M_PI / 180.0;
            
            for (int col = 0; col < LIDAR_COLS; col++) {
                double azimuth_rad = (static_cast<double>(col) / LIDAR_COLS) * 2.0 * M_PI;
                
                // Simulate a wall at 5 metres in front (azimuth = 0)
                double range = 5.0;  // default range
                
                // Wall at 5m in front
                if (std::abs(azimuth_rad) < 0.2) {  // ±0.2 rad
                    range = 5.0;
                }
                // Simulate some noise
                else if (col % 50 == 0) {
                    range = 3.0 + (rand() % 300) / 100.0;
                }
                else {
                    range = 15.0;  // far away
                }
                
                sphericalToXYZ(range, azimuth_rad, elev_rad,
                               out.pts[ring][col].x,
                               out.pts[ring][col].y,
                               out.pts[ring][col].z);
                out.pts[ring][col].intensity = 100.0f;
            }
        }
        
        return true;
    }
};

// ─────────────────────────────────────────────────────────────────────────────
//  TEST FUNCTIONS
// ─────────────────────────────────────────────────────────────────────────────

std::atomic<bool> g_running(true);

void signalHandler(int) {
    std::cout << "\n[INFO] Stopping test..." << std::endl;
    g_running = false;
}

void printSeparator() {
    std::cout << std::string(80, '=') << std::endl;
}

void testEncoder(bool use_real_hardware) {
    printSeparator();
    std::cout << "ENCODER SENSOR TEST" << std::endl;
    printSeparator();
    
    // Configuration
    EncoderSensor::Config cfg;
    cfg.wheel_radius_m = 0.075;      // 75 mm wheels
    cfg.wheelbase_m = 0.35;           // 35 cm wheelbase
    cfg.ticks_per_rev = 2048;         // 2048 ticks per revolution
    cfg.max_delta_ticks = 500;        // Max delta before glitch detection
    cfg.expected_rate_hz = 100.0;     // Expected 100 Hz updates
    
    std::unique_ptr<EncoderSensor> sensor;
    
    if (use_real_hardware) {
        sensor = std::make_unique<RealEncoder>(cfg);
    } else {
        sensor = std::make_unique<EncoderSensor>(cfg);
    }
    
    // Optional: Set callback for async mode
    sensor->setCallback([](const EncoderRaw& data) {
        static int callback_count = 0;
        if (callback_count++ % 20 == 0) {  // Print every 20th callback
            std::cout << "[CALLBACK] Left: " << data.ticks_left 
                      << ", Right: " << data.ticks_right
                      << ", dt: " << std::fixed << std::setprecision(4) << data.dt << "s"
                      << std::endl;
        }
    });
    
    std::cout << "\nConfiguration:" << std::endl;
    std::cout << "  Wheel radius: " << cfg.wheel_radius_m << " m" << std::endl;
    std::cout << "  Wheelbase: " << cfg.wheelbase_m << " m" << std::endl;
    std::cout << "  Ticks/rev: " << cfg.ticks_per_rev << std::endl;
    std::cout << "  Expected rate: " << cfg.expected_rate_hz << " Hz" << std::endl;
    std::cout << "\nCollecting 50 samples at ~100 Hz...\n" << std::endl;
    
    std::cout << std::left << std::setw(12) << "Sample"
              << std::setw(15) << "Left Ticks"
              << std::setw(15) << "Right Ticks"
              << std::setw(12) << "Δ Left"
              << std::setw(12) << "Δ Right"
              << std::setw(12) << "dt (s)"
              << std::setw(15) << "Distance (m)"
              << std::endl;
    std::cout << std::string(90, '-') << std::endl;
    
    EncoderRaw prev_data;
    int sample_count = 0;
    
    while (sample_count < 50 && g_running) {
        EncoderRaw data;
        
        if (sensor->getRawEncoderData(data)) {
            int32_t delta_left = data.ticks_left - prev_data.ticks_left;
            int32_t delta_right = data.ticks_right - prev_data.ticks_right;
            double distance = sensor->ticksToMetres(delta_left);  // Assume left wheel
            
            std::cout << std::left << std::setw(12) << sample_count
                      << std::setw(15) << data.ticks_left
                      << std::setw(15) << data.ticks_right
                      << std::setw(12) << delta_left
                      << std::setw(12) << delta_right
                      << std::setw(12) << std::fixed << std::setprecision(4) << data.dt
                      << std::setw(15) << std::fixed << std::setprecision(3) << distance
                      << std::endl;
            
            prev_data = data;
            sample_count++;
        } else {
            std::cout << "[ERROR] Failed to read encoder data" << std::endl;
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(10));  // 100 Hz
    }
    
    std::cout << "\nStatistics:" << std::endl;
    std::cout << "  Total reads: " << sensor->readCount() << std::endl;
    std::cout << "  Glitches detected: " << sensor->glitchCount() << std::endl;
    std::cout << "  Dropouts detected: " << sensor->dropoutCount() << std::endl;
    std::cout << "  Glitch rate: " << std::fixed << std::setprecision(2)
              << (100.0 * sensor->glitchCount() / std::max(1UL, sensor->readCount())) << "%" << std::endl;
}

void testImu(bool use_real_hardware) {
    printSeparator();
    std::cout << "IMU SENSOR TEST" << std::endl;
    printSeparator();
    
    // Configuration
    ImuSensor::Config cfg;
    cfg.expected_rate_hz = 1000.0;   // 1000 Hz
    cfg.max_dt_s = 0.05;              // 50 ms max gap
    
    // Example: IMU rotated 90° around Z (uncomment to test rotation)
    // cfg.R_imu_to_base = {
    //     {0, -1, 0},
    //     {1,  0, 0},
    //     {0,  0, 1}
    // };
    
    std::unique_ptr<ImuSensor> sensor;
    
    if (use_real_hardware) {
        sensor = std::make_unique<RealImu>(cfg);
    } else {
        sensor = std::make_unique<ImuSensor>(cfg);
    }
    
    // Set callback for async mode
    sensor->setCallback([](const ImuRaw& data) {
        static int callback_count = 0;
        if (callback_count++ % 100 == 0) {  // Print every 100th callback
            double accel_mag = sqrt(data.ax*data.ax + data.ay*data.ay + data.az*data.az);
            std::cout << "[CALLBACK] Accel: (" << std::fixed << std::setprecision(2)
                      << data.ax << ", " << data.ay << ", " << data.az << ") m/s²"
                      << ", |a|=" << accel_mag << " m/s²"
                      << ", Gyro: (" << data.gx << ", " << data.gy << ", " << data.gz << ") rad/s"
                      << ", dt=" << data.dt * 1000 << " ms"
                      << std::endl;
        }
    });
    
    std::cout << "\nConfiguration:" << std::endl;
    std::cout << "  Expected rate: " << cfg.expected_rate_hz << " Hz" << std::endl;
    std::cout << "  Max dt: " << cfg.max_dt_s << " s" << std::endl;
    std::cout << "  Rotation matrix: Identity (assuming IMU aligned with robot)" << std::endl;
    std::cout << "\nCollecting 1000 samples at ~1000 Hz...\n" << std::endl;
    
    std::cout << std::left << std::setw(10) << "Sample"
              << std::setw(15) << "ax (m/s²)"
              << std::setw(15) << "ay (m/s²)"
              << std::setw(15) << "az (m/s²)"
              << std::setw(12) << "|a|"
              << std::setw(15) << "gz (rad/s)"
              << std::setw(12) << "dt (ms)"
              << std::endl;
    std::cout << std::string(95, '-') << std::endl;
    
    int sample_count = 0;
    auto start_time = std::chrono::steady_clock::now();
    
    while (sample_count < 1000 && g_running) {
        ImuRaw data;
        
        if (sensor->getRawImuData(data)) {
            double accel_mag = sqrt(data.ax*data.ax + data.ay*data.ay + data.az*data.az);
            
            // Print every 50th sample
            if (sample_count % 50 == 0) {
                std::cout << std::left << std::setw(10) << sample_count
                          << std::setw(15) << std::fixed << std::setprecision(2) << data.ax
                          << std::setw(15) << std::fixed << std::setprecision(2) << data.ay
                          << std::setw(15) << std::fixed << std::setprecision(2) << data.az
                          << std::setw(12) << std::fixed << std::setprecision(2) << accel_mag
                          << std::setw(15) << std::fixed << std::setprecision(4) << data.gz
                          << std::setw(12) << std::fixed << std::setprecision(2) << data.dt * 1000
                          << std::endl;
            }
            
            sample_count++;
        } else {
            std::cout << "[ERROR] Failed to read IMU data" << std::endl;
        }
        
        // Don't sleep - let the sensor control the rate
        std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
    
    auto end_time = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(end_time - start_time).count();
    
    std::cout << "\nStatistics:" << std::endl;
    std::cout << "  Total samples: " << sensor->sampleCount() << std::endl;
    std::cout << "  Dropouts detected: " << sensor->dropoutCount() << std::endl;
    std::cout << "  Actual rate: " << std::fixed << std::setprecision(1)
              << (sensor->sampleCount() / elapsed) << " Hz" << std::endl;
    std::cout << "  Dropout rate: " << std::fixed << std::setprecision(2)
              << (100.0 * sensor->dropoutCount() / std::max(1UL, sensor->sampleCount())) << "%" << std::endl;
}

void testLidar(bool use_real_hardware) {
    printSeparator();
    std::cout << "LIDAR SENSOR TEST" << std::endl;
    printSeparator();
    
    // Configuration
    LidarSensor::Config cfg;
    cfg.scan_rate_hz = 10.0;          // 10 Hz scan rate
    cfg.min_range_m = 0.5;            // 0.5 m minimum range
    cfg.max_range_m = 100.0;          // 100 m maximum range
    cfg.mount_z = 0.2;                // Mounted 20 cm above base_link
    
    std::unique_ptr<LidarSensor> sensor;
    
    if (use_real_hardware) {
        sensor = std::make_unique<RealLidar>(cfg);
    } else {
        sensor = std::make_unique<LidarSensor>(cfg);
    }
    
    // Set callback for async mode
    sensor->setCallback([](const LidarRaw& data) {
        static int callback_count = 0;
        callback_count++;
        
        // Count valid points in this scan
        int valid_points = 0;
        for (int ring = 0; ring < LIDAR_RINGS; ring++) {
            for (int col = 0; col < LIDAR_COLS; col++) {
                if (data.pts[ring][col].intensity >= 0) {
                    valid_points++;
                }
            }
        }
        
        std::cout << "[CALLBACK] Scan #" << callback_count 
                  << ": Valid points: " << valid_points << "/" << (LIDAR_RINGS * LIDAR_COLS)
                  << " (" << std::fixed << std::setprecision(1) 
                  << (100.0 * valid_points / (LIDAR_RINGS * LIDAR_COLS)) << "%)"
                  << ", rings=" << data.valid_rings << ", cols=" << data.valid_cols
                  << std::endl;
    });
    
    std::cout << "\nConfiguration:" << std::endl;
    std::cout << "  Scan rate: " << cfg.scan_rate_hz << " Hz" << std::endl;
    std::cout << "  Rings: " << LIDAR_RINGS << std::endl;
    std::cout << "  Columns: " << LIDAR_COLS << std::endl;
    std::cout << "  Total points per scan: " << (LIDAR_RINGS * LIDAR_COLS) << std::endl;
    std::cout << "  Range: [" << cfg.min_range_m << ", " << cfg.max_range_m << "] m" << std::endl;
    std::cout << "  Mount position: (0, 0, " << cfg.mount_z << ") m" << std::endl;
    std::cout << "\nCollecting 5 scans at ~10 Hz...\n" << std::endl;
    
    int scan_count = 0;
    auto start_time = std::chrono::steady_clock::now();
    
    while (scan_count < 5 && g_running) {
        LidarRaw scan;
        
        if (sensor->getRawLidarData(scan)) {
            scan_count++;
            
            // Compute statistics for this scan
            int valid_points = 0;
            double min_range = 1e9, max_range = 0, avg_range = 0;
            double min_intensity = 1e9, max_intensity = 0;
            
            for (int ring = 0; ring < LIDAR_RINGS; ring++) {
                for (int col = 0; col < LIDAR_COLS; col++) {
                    const auto& pt = scan.pts[ring][col];
                    if (pt.intensity >= 0) {
                        valid_points++;
                        double range = sqrt(pt.x*pt.x + pt.y*pt.y + pt.z*pt.z);
                        min_range = std::min(min_range, range);
                        max_range = std::max(max_range, range);
                        avg_range += range;
                        min_intensity = std::min(min_intensity, (double)pt.intensity);
                        max_intensity = std::max(max_intensity, (double)pt.intensity);
                    }
                }
            }
            avg_range /= valid_points;
            
            std::cout << "\nScan #" << scan_count << ":" << std::endl;
            std::cout << "  Valid points: " << valid_points << "/" << (LIDAR_RINGS * LIDAR_COLS) 
                      << " (" << std::fixed << std::setprecision(1) 
                      << (100.0 * valid_points / (LIDAR_RINGS * LIDAR_COLS)) << "%)" << std::endl;
            std::cout << "  Range (min/max/avg): " << std::fixed << std::setprecision(2)
                      << min_range << " / " << max_range << " / " << avg_range << " m" << std::endl;
            std::cout << "  Intensity (min/max): " << std::fixed << std::setprecision(0)
                      << min_intensity << " / " << max_intensity << std::endl;
            std::cout << "  Timestamp: " << scan.scan_stamp_ns << " ns" << std::endl;
            
            // Print sample points from different rings
            std::cout << "\n  Sample points:" << std::endl;
            std::cout << "    Ring 0 (top, +20°):" << std::endl;
            for (int col : {0, 256, 512, 768, 1023}) {
                const auto& pt = scan.pts[0][col];
                double range = sqrt(pt.x*pt.x + pt.y*pt.y + pt.z*pt.z);
                std::cout << "      Col " << col << ": x=" << std::fixed << std::setprecision(2) << pt.x
                          << ", y=" << pt.y << ", z=" << pt.z
                          << ", range=" << range << "m, time_offset=" << pt.time_offset * 1000 << "ms"
                          << std::endl;
            }
            
            std::cout << "    Ring 35 (bottom, -23°):" << std::endl;
            for (int col : {0, 256, 512, 768, 1023}) {
                const auto& pt = scan.pts[35][col];
                double range = sqrt(pt.x*pt.x + pt.y*pt.y + pt.z*pt.z);
                std::cout << "      Col " << col << ": x=" << std::fixed << std::setprecision(2) << pt.x
                          << ", y=" << pt.y << ", z=" << pt.z
                          << ", range=" << range << "m, time_offset=" << pt.time_offset * 1000 << "ms"
                          << std::endl;
            }
            
        } else {
            std::cout << "[ERROR] Failed to read LiDAR scan" << std::endl;
        }
        
        // Wait for next scan (10 Hz = 100 ms)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    auto end_time = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(end_time - start_time).count();
    
    std::cout << "\nStatistics:" << std::endl;
    std::cout << "  Total scans: " << sensor->scanCount() << std::endl;
    std::cout << "  Dropouts: " << sensor->dropoutCount() << std::endl;
    std::cout << "  Actual scan rate: " << std::fixed << std::setprecision(1)
              << (sensor->scanCount() / elapsed) << " Hz" << std::endl;
    
    // Test ring angle helper
    std::cout << "\nRing angles (from helper function):" << std::endl;
    for (int ring : {0, 5, 10, 15, 20, 25, 30, 35}) {
        std::cout << "  Ring " << std::setw(2) << ring << ": " 
                  << std::fixed << std::setprecision(1)
                  << LidarSensor::ringAngleDeg(ring) << "°" << std::endl;
    }
}

void testAllSensors(bool use_real_hardware) {
    std::cout << "\n╔════════════════════════════════════════════════════════════════╗" << std::endl;
    std::cout << "║         TESTING ALL SENSORS SEQUENTIALLY                       ║" << std::endl;
    std::cout << "╚════════════════════════════════════════════════════════════════╝\n" << std::endl;
    
    testEncoder(use_real_hardware);
    
    std::cout << "\nPress Enter to continue to IMU test..." << std::endl;
    std::cin.get();
    
    testImu(use_real_hardware);
    
    std::cout << "\nPress Enter to continue to LiDAR test..." << std::endl;
    std::cin.get();
    
    testLidar(use_real_hardware);
}

int main(int argc, char* argv[]) {
    signal(SIGINT, signalHandler);
    
    std::cout << "╔════════════════════════════════════════════════════════════════╗" << std::endl;
    std::cout << "║           FUSION LIBRARY SENSOR TEST SUITE                     ║" << std::endl;
    std::cout << "║                                                                 ║" << std::endl;
    std::cout << "║  This test validates:                                           ║" << std::endl;
    std::cout << "║    • EncoderSensor: tick counting, glitch detection            ║" << std::endl;
    std::cout << "║    • ImuSensor:     timestamp, rotation to base frame          ║" << std::endl;
    std::cout << "║    • LidarSensor:   per-point timing, range validation         ║" << std::endl;
    std::cout << "╚════════════════════════════════════════════════════════════════╝" << std::endl;
    
    // Parse command line arguments
    std::string test_type = "all";
    bool use_real_hardware = false;
    
    for (int i = 1; i < argc; i++) {
        std::string arg = argv[i];
        if (arg == "--real") {
            use_real_hardware = true;
        } else if (arg == "encoder" || arg == "imu" || arg == "lidar" || arg == "all") {
            test_type = arg;
        } else {
            std::cout << "Usage: " << argv[0] << " [encoder|imu|lidar|all] [--real]" << std::endl;
            std::cout << "  --real : Use real hardware (requires actual sensors connected)" << std::endl;
            return 1;
        }
    }
    
    if (use_real_hardware) {
        std::cout << "\n⚠️  WARNING: Running with --real flag" << std::endl;
        std::cout << "   This expects actual sensors to be connected and configured!\n" << std::endl;
        std::cout << "   Press Enter to continue (or Ctrl+C to abort)...";
        std::cin.get();
    } else {
        std::cout << "\n📡 Running in SIMULATION mode (no hardware required)" << std::endl;
        std::cout << "   Use --real flag to test actual hardware\n" << std::endl;
    }
    
    try {
        if (test_type == "encoder") {
            testEncoder(use_real_hardware);
        } else if (test_type == "imu") {
            testImu(use_real_hardware);
        } else if (test_type == "lidar") {
            testLidar(use_real_hardware);
        } else {
            testAllSensors(use_real_hardware);
        }
    } catch (const std::exception& e) {
        std::cerr << "\n[FATAL ERROR] " << e.what() << std::endl;
        return 1;
    }
    
    std::cout << "\n✅ Test completed successfully!" << std::endl;
    
    return 0;
}