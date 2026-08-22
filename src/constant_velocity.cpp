#include "kalman/constant_velocity.hpp"
#include <stdexcept>

namespace kalman {
void ConstantVelocityKF::initialize(double position,double velocity,double pv,double vv){
    if(pv<0||vv<0) throw std::invalid_argument("variance cannot be negative");
    x_={position,velocity}; p_={pv,0,0,vv};
}
void ConstantVelocityKF::predict(double dt,double sigma){
    if(dt<=0||sigma<0) throw std::invalid_argument("invalid predict inputs");
    x_.position += x_.velocity*dt;
    const double q=sigma*sigma, dt2=dt*dt, dt3=dt2*dt, dt4=dt2*dt2;
    const double a00=p_.p00+dt*(p_.p10+p_.p01)+dt2*p_.p11+0.25*dt4*q;
    const double a01=p_.p01+dt*p_.p11+0.5*dt3*q;
    const double a10=p_.p10+dt*p_.p11+0.5*dt3*q;
    const double a11=p_.p11+dt2*q;
    p_={a00,a01,a10,a11};
}
UpdateInfo ConstantVelocityKF::update(double z,double r,double gate){
    if(r<=0||gate<=0) throw std::invalid_argument("invalid update inputs");
    const double innovation=z-x_.position;
    const double s=p_.p00+r;
    const double nis=innovation*innovation/s;
    if(nis>gate) return {false,innovation,s,nis};
    const double k0=p_.p00/s,k1=p_.p10/s;
    x_.position += k0*innovation; x_.velocity += k1*innovation;
    const double old00=p_.p00,old01=p_.p01,old10=p_.p10,old11=p_.p11;
    p_.p00=(1-k0)*old00;
    p_.p01=(1-k0)*old01;
    p_.p10=old10-k1*old00;
    p_.p11=old11-k1*old01;
    const double sym=0.5*(p_.p01+p_.p10);p_.p01=sym;p_.p10=sym;
    return {true,innovation,s,nis};
}
}
