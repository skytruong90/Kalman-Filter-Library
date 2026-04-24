# Kalman-Filter-Library

[![Language](https://img.shields.io/badge/C++17-%2300599C?style=flat-square&logo=c%2B%2B&logoColor=white)](https://github.com/skytruong90/Kalman-Filter-Library)
[![Domain](https://img.shields.io/badge/Domain-GNC_Navigation-red?style=flat-square)](https://github.com/skytruong90/Kalman-Filter-Library)
[![Type](https://img.shields.io/badge/Type-State_Estimation-00C8FF?style=flat-square)](https://github.com/skytruong90/Kalman-Filter-Library)
[![Status](https://img.shields.io/badge/Status-Active-00FF88?style=flat-square)](https://github.com/skytruong90/Kalman-Filter-Library)

## Project Overview

A C++17 library implementing Linear Kalman Filter (KF), Extended Kalman Filter (EKF), and Unscented Kalman Filter (UKF) for state estimation in missile GNC and navigation systems. Designed for integration into 6DOF simulation environments and real-time embedded defense applications.

---

## Project Structure

```bash
Kalman-Filter-Library/
├── include/
│   ├── KalmanFilter.hpp
│   ├── ExtendedKalmanFilter.hpp
│   ├── UnscentedKalmanFilter.hpp
│   └── FilterUtils.hpp
├── src/
│   ├── KalmanFilter.cpp
│   ├── ExtendedKalmanFilter.cpp
│   └── UnscentedKalmanFilter.cpp
├── tests/
│   ├── test_kf.cpp
│   ├── test_ekf.cpp
│   └── test_ukf.cpp
├── examples/
│   ├── missile_nav_example.cpp
│   └── attitude_estimation_example.cpp
├── CMakeLists.txt
├── .gitignore
└── README.md
```

---

## Features

- **Linear Kalman Filter** — Optimal state estimation for linear systems with Gaussian noise.
- **Extended Kalman Filter (EKF)** — Nonlinear state estimation via first-order Taylor series linearization — ideal for missile navigation.
- **Unscented Kalman Filter (UKF)** — Sigma-point based nonlinear estimation for highly nonlinear dynamics.
- **Modular Design** — Template-based implementation supports arbitrary state and measurement dimensions.
- **Unit Tested** — Full test suite validating filter convergence and numerical stability.

---

## Filter Implementations

### Extended Kalman Filter

```cpp
// ExtendedKalmanFilter.hpp
template<int StateDim, int MeasDim>
class ExtendedKalmanFilter {
public:
    using StateVec = Eigen::Matrix<double, StateDim, 1>;
    using StateMat = Eigen::Matrix<double, StateDim, StateDim>;
    using MeasVec  = Eigen::Matrix<double, MeasDim, 1>;
    using MeasMat  = Eigen::Matrix<double, MeasDim, StateDim>;

    ExtendedKalmanFilter(const StateVec& x0, const StateMat& P0,
                          const StateMat& Q, const Eigen::Matrix<double, MeasDim, MeasDim>& R);

    // Predict step — propagate state and covariance
    void predict(std::function<StateVec(const StateVec&, double)> f,
                 std::function<StateMat(const StateVec&)> jacobianF,
                 double dt);

    // Update step — incorporate measurement
    void update(const MeasVec& z,
                std::function<MeasVec(const StateVec&)> h,
                std::function<MeasMat(const StateVec&)> jacobianH);

    StateVec getState()      const { return x_; }
    StateMat getCovariance() const { return P_; }

private:
    StateVec x_;   // State estimate
    StateMat P_;   // Covariance matrix
    StateMat Q_;   // Process noise
    Eigen::Matrix<double, MeasDim, MeasDim> R_;  // Measurement noise
};
```

### Missile Navigation Example

```cpp
// examples/missile_nav_example.cpp
// State: [x, y, z, vx, vy, vz, roll, pitch, yaw] — 9 states
// Measurement: [ax, ay, az, gx, gy, gz] — 6 IMU measurements

ExtendedKalmanFilter<9, 6> navFilter(x0, P0, Q, R);

for (double t = 0; t < simTime; t += dt) {
    // IMU measurement
    MeasVec imuMeas = imu.getMeasurement();

    // Predict
    navFilter.predict(missiledynamics, jacobianDynamics, dt);

    // Update with IMU
    navFilter.update(imuMeas, imuModel, jacobianImu);

    // Get state estimate
    StateVec navState = navFilter.getState();
}
```

---

## Getting Started

```bash
git clone https://github.com/skytruong90/Kalman-Filter-Library.git
cd Kalman-Filter-Library
mkdir build && cd build
cmake ..
make -j4

# Run tests
./tests/test_ekf
./tests/test_ukf

# Run example
./examples/missile_nav_example
```

---

## Technical Background

| Filter | Use Case | Complexity |
|--------|---------|------------|
| Linear KF | Linear systems, constant velocity | Low |
| EKF | Missile GNC, attitude estimation | Medium |
| UKF | Highly nonlinear reentry dynamics | High |

---

## Future Enhancements

- **Particle Filter** — Non-Gaussian state estimation for highly nonlinear/non-Gaussian problems.
- **Adaptive Noise Estimation** — Online Q/R tuning for varying flight conditions.
- **Real-Time Optimization** — SIMD vectorization for embedded deployment.

---

<div align="center">

[![View Repository](https://img.shields.io/badge/View_Repository-%E2%86%97-00C8FF?style=for-the-badge&labelColor=050A0F)](https://github.com/skytruong90/Kalman-Filter-Library)

</div>
