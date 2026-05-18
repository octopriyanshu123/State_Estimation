## Extended Kalman Filter (EKF) for Robot Localization

The EKF is used to estimate the robot's state (position, orientation, velocity) by fusing noisy sensor data from wheel encoders and IMU.

## State Vector Definition

```cpp
// State: [x, y, theta, v, omega]
// x, y       - position in world coordinates (meters)
// theta      - orientation angle (radians)
// v          - linear velocity (m/s)
// omega      - angular velocity (rad/s)
VectorXd state;  // size 5
```

## EKF Algorithm Steps

### 1. **Prediction Step** (Motion Model)

Predicts the next state based on current state and motion model.

```cpp
void predict() {
    // State: [x, y, θ, v, ω]
    // Motion model (discrete time):
    // x_pred = x + v * cos(θ) * dt
    // y_pred = y + v * sin(θ) * dt
    // θ_pred = θ + ω * dt
    // v_pred = v  (constant velocity assumption)
    // ω_pred = ω  (constant angular velocity assumption)
    
    // Compute Jacobian F (linearized motion model)
    // F = ∂f/∂x = 
    // [1, 0, -v*sin(θ)*dt, cos(θ)*dt, 0]
    // [0, 1,  v*cos(θ)*dt, sin(θ)*dt, 0]
    // [0, 0,             1,         0, dt]
    // [0, 0,             0,         1, 0]
    // [0, 0,             0,         0, 1]
    
    // Update:
    // state = f(state)           // predict state
    // cov = F * cov * F^T + Q    // predict covariance
}
```

**Pseudocode:**
```
function predict():
    // Extract current state
    x = state[0]
    y = state[1]
    theta = state[2]
    v = state[3]
    omega = state[4]
    
    // Predict new state using motion model
    state_pred[0] = x + v * cos(theta) * dt
    state_pred[1] = y + v * sin(theta) * dt
    state_pred[2] = theta + omega * dt
    state_pred[3] = v
    state_pred[4] = omega
    
    // Build Jacobian matrix F
    F = 5x5 identity matrix
    F[0][2] = -v * sin(theta) * dt
    F[0][3] = cos(theta) * dt
    F[1][2] = v * cos(theta) * dt
    F[1][3] = sin(theta) * dt
    F[2][4] = dt
    
    // Update covariance
    cov = F * cov * F^T + Q
    
    // Normalize theta to [-pi, pi]
    state_pred[2] = atan2(sin(state_pred[2]), cos(state_pred[2]))
    
    return state_pred
```

### 2. **Update Step** (Measurement Update)

Corrects the prediction using sensor measurements.

```cpp
void updateEncoder(double measured_v, double measured_omega) {
    // Measurement z = [v_measured, ω_measured]
    
    // Measurement model h(x):
    // h_v = v (direct measurement of velocity)
    // h_ω = ω (direct measurement of angular velocity)
    
    // Compute innovation: y = z - h(x)
    // Compute Kalman gain: K = P * H^T * (H * P * H^T + R)^-1
    // Update state: x = x + K * y
    // Update covariance: P = (I - K * H) * P
}
```

**Pseudocode:**
```
function updateEncoder(meas_v, meas_omega):
    // Measurement vector
    z = [meas_v, meas_omega]
    
    // Predicted measurement from current state
    h = [state[3], state[4]]  // v and omega from state
    
    // Measurement Jacobian (H = ∂h/∂x)
    H = 2x5 matrix:
        H[0][3] = 1    // v measurement affects state[3]
        H[1][4] = 1    // ω measurement affects state[4]
        // All other entries are 0
    
    // Innovation covariance
    S = H * cov * H^T + R_encoder
    
    // Kalman gain
    K = cov * H^T * inv(S)
    
    // Innovation (measurement residual)
    y = z - h
    
    // Update state
    state = state + K * y
    
    // Update covariance (Joseph form)
    I = identity matrix
    cov = (I - K * H) * cov
    
    // Normalize angle
    state[2] = normalize_angle(state[2])
```

### 3. **IMU Update** (Similar but different measurement model)

```cpp
void updateImu(double measured_acc, double measured_omega) {
    // IMU measures: [acceleration, angular velocity]
    
    // Measurement model:
    // h_acc = (v_current - v_previous) / dt  (approximated acceleration)
    // h_omega = ω
    
    // Similar update equations but with different H matrix
}
```

## Complete EKF Cycle

```cpp
// Main loop pseudocode
for each timestep:
    // 1. Get sensor readings
    (enc_v, enc_omega) = getEncoderData()
    (imu_acc, imu_omega) = getImuData()
    
    // 2. EKF Prediction (motion model)
    ekf.predict()
    
    // 3. EKF Update with Encoder
    ekf.updateEncoder(enc_v, enc_omega)
    
    // 4. EKF Update with IMU
    ekf.updateImu(imu_acc, imu_omega)
    
    // 5. Use estimated state for navigation
    (x, y, theta, v, omega) = ekf.getState()
```

## Mathematical Foundation

### Prediction Equations:
```
x̂ₖ₊₁ = f(x̂ₖ, uₖ)                    // Nonlinear state prediction
Pₖ₊₁ = Fₖ Pₖ Fₖᵀ + Qₖ                // Covariance prediction
```

### Update Equations:
```
Kₖ = Pₖ Hₖᵀ (Hₖ Pₖ Hₖᵀ + Rₖ)⁻¹        // Kalman gain
x̂ₖ = x̂ₖ + Kₖ (zₖ - h(x̂ₖ))           // State correction
Pₖ = (I - Kₖ Hₖ) Pₖ                 // Covariance correction
```

## Key Components Explained

### **Covariance Matrix (P)**
- 5x5 matrix representing uncertainty in each state
- Large values = high uncertainty
- Diagonal elements: variance of each state
- Off-diagonal: correlations between states

### **Process Noise (Q)**
- Represents uncertainty in motion model
- Accounts for unmodeled dynamics
- Larger Q = more trust in measurements vs predictions

### **Measurement Noise (R)**
- Represents sensor noise characteristics
- Smaller R = more trust in that sensor
- Different R for encoder vs IMU

### **Jacobian Matrices**
- Linearize nonlinear functions around current estimate
- F = ∂f/∂x (derivative of motion model)
- H = ∂h/∂x (derivative of measurement model)

## Simple Visual Example

```
Initial State:        Prediction:           Update:
    x₀ = 0               x̄₁ = 1.0              x̂₁ = 0.95
    P₀ = 1.0             P̄₁ = 1.1              P₁ = 0.8
    
Measurement: z = 0.9, R = 0.5

Kalman Gain K = P̄₁/(P̄₁+R) = 1.1/(1.1+0.5) = 0.6875

x̂₁ = x̄₁ + K(z - x̄₁) = 1.0 + 0.6875(0.9-1.0) = 0.93125
P₁ = (1-K)P̄₁ = (1-0.6875)*1.1 = 0.34375
```

## Noise Parameters Tuning Guide

```cpp
// Process noise - increase if robot moves unexpectedly
Q(0,0) = 0.01;  // position x uncertainty
Q(1,1) = 0.01;  // position y uncertainty  
Q(2,2) = 0.01;  // orientation uncertainty
Q(3,3) = 0.10;  // velocity uncertainty
Q(4,4) = 0.10;  // angular velocity uncertainty

// Encoder noise - increase for noisy wheel sensors
R_encoder << 0.01, 0,    // v noise
             0,    0.01; // ω noise

// IMU noise - typically higher than encoder
R_imu << 0.10, 0,        // acceleration noise
          0,   0.02;     // angular velocity noise
```

This EKF implementation fuses complementary measurements: encoders provide good velocity estimates but drift over time, while IMU provides acceleration data that helps correct velocity estimates, resulting in more accurate and stable localization.