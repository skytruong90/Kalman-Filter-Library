# Kalman Filter Library

![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white) ![CMake](https://img.shields.io/badge/Build-CMake-064F8C?logo=cmake&logoColor=white) ![CI](https://img.shields.io/badge/CI-GitHub%20Actions-2088FF?logo=githubactions&logoColor=white)

A dependency-free C++17 state-estimation library focused on a reusable **constant-velocity Kalman filter** and a compact **extended Kalman filter** example. It includes innovation statistics, measurement gating, covariance tracking, deterministic synthetic data, CSV output, tests, and plotting support.

> Public educational navigation/state-estimation project. All examples use generic synthetic motion and noise; this is not certified navigation software.

<p align="center"><img src="assets/kalman-preview.svg" width="900" alt="Kalman filter state-estimation preview"></p>

## Implemented filters

### Linear constant-velocity KF

State:

```text
x = [position, velocity]
```

Measurement:

```text
z = position + noise
```

The library performs predict/update steps, propagates a 2×2 covariance matrix, exposes the innovation and normalized innovation squared (NIS), and can reject measurements above a configurable NIS gate.

### Extended range EKF

The EKF example uses the same 1-D position/velocity state but a nonlinear range measurement:

```text
z = sqrt(position² + sensor_offset²)
```

The update linearizes the measurement function around the current state and applies the same covariance/innovation machinery.

## Architecture

```mermaid
flowchart LR
    T[Synthetic truth] --> M[Noisy measurement]
    P[Motion model] --> K[Predict]
    K --> U[Innovation + NIS gate]
    M --> U
    U --> E[State estimate]
    E --> P
    E --> C[CSV / RMSE report]
```

## Build and test

```bash
git clone https://github.com/skytruong90/Kalman-Filter-Library.git
cd Kalman-Filter-Library
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

Run the tracking example:

```bash
./build/kalman_example --steps 300 --output artifacts/kalman.csv
```

Windows Visual Studio generator:

```powershell
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
.\build\Release\kalman_example.exe --steps 300 --output artifacts\kalman.csv
```

## Plot the result

```bash
python -m pip install matplotlib
python examples/plot_estimate.py artifacts/kalman.csv --output artifacts/kalman.png
```

## Library usage

```cpp
#include "kalman/constant_velocity.hpp"

kalman::ConstantVelocityKF filter;
filter.initialize(0.0, 10.0, 25.0, 4.0);

filter.predict(0.1, 0.8);      // dt, acceleration-process sigma
const auto update = filter.update(1.2, 9.0, 9.21); // z, measurement variance, NIS gate

auto state = filter.state();
```

## Tests

The CTest suite checks:

- covariance symmetry and positivity
- state prediction under constant velocity
- convergence with noisy measurements
- NIS outlier rejection
- deterministic synthetic example behavior
- finite EKF updates for nonlinear range measurements

## What I learned / demonstrated

- how covariance quantifies confidence instead of only producing a best estimate
- how process noise and measurement noise trade responsiveness against smoothness
- how innovation statistics can detect inconsistent measurements
- why nonlinear measurement models require Jacobian linearization in an EKF
- how deterministic simulation data makes estimator regressions easy to reproduce

## Limitations

This compact library intentionally uses a fixed two-state kinematic model and scalar measurements. Production navigation filters generally use larger state vectors, matrix libraries, bias states, asynchronous sensors, numerical conditioning checks, and validated process/measurement models.

## License

MIT.