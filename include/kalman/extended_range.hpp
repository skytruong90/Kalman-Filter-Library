#pragma once
#include "kalman/constant_velocity.hpp"

namespace kalman {
class ExtendedRangeEKF {
public:
    explicit ExtendedRangeEKF(double sensor_offset_m=100.0):offset_(sensor_offset_m){}
    void initialize(double position,double velocity,double position_variance,double velocity_variance);
    void predict(double dt,double acceleration_sigma);
    UpdateInfo update_range(double measured_range,double measurement_variance,double nis_gate=1e30);
    State state() const{return x_;}
    Covariance covariance() const{return p_;}
private:
    double offset_;
    State x_{}; Covariance p_{};
};
}
