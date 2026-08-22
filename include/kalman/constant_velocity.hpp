#pragma once

namespace kalman {
struct State { double position{0.0}; double velocity{0.0}; };
struct Covariance { double p00{1.0}, p01{0.0}, p10{0.0}, p11{1.0}; };
struct UpdateInfo { bool accepted{false}; double innovation{0.0}; double innovation_variance{0.0}; double nis{0.0}; };

class ConstantVelocityKF {
public:
    void initialize(double position, double velocity, double position_variance, double velocity_variance);
    void predict(double dt, double acceleration_sigma);
    UpdateInfo update(double measured_position, double measurement_variance, double nis_gate = 1e30);
    State state() const { return x_; }
    Covariance covariance() const { return p_; }
private:
    State x_{};
    Covariance p_{};
};
}
