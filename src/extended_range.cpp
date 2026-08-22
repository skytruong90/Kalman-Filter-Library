#include "kalman/extended_range.hpp"
#include <cmath>
#include <stdexcept>

namespace kalman {
void ExtendedRangeEKF::initialize(double position,double velocity,double pv,double vv){if(pv<0||vv<0)throw std::invalid_argument("variance");x_={position,velocity};p_={pv,0,0,vv};}
void ExtendedRangeEKF::predict(double dt,double sigma){
    if(dt<=0||sigma<0)throw std::invalid_argument("predict");x_.position+=x_.velocity*dt;const double q=sigma*sigma,d2=dt*dt,d3=d2*dt,d4=d2*d2;
    p_={p_.p00+dt*(p_.p01+p_.p10)+d2*p_.p11+.25*d4*q,p_.p01+dt*p_.p11+.5*d3*q,p_.p10+dt*p_.p11+.5*d3*q,p_.p11+d2*q};
}
UpdateInfo ExtendedRangeEKF::update_range(double z,double r,double gate){
    if(r<=0||gate<=0)throw std::invalid_argument("update");const double h=std::sqrt(x_.position*x_.position+offset_*offset_);const double H=h>1e-12?x_.position/h:0.0;
    const double innovation=z-h;const double s=H*H*p_.p00+r;const double nis=innovation*innovation/s;if(nis>gate)return{false,innovation,s,nis};
    const double k0=p_.p00*H/s,k1=p_.p10*H/s;x_.position+=k0*innovation;x_.velocity+=k1*innovation;
    const double a00=p_.p00,a01=p_.p01,a10=p_.p10,a11=p_.p11;p_.p00=a00-k0*H*a00;p_.p01=a01-k0*H*a01;p_.p10=a10-k1*H*a00;p_.p11=a11-k1*H*a01;const double sym=.5*(p_.p01+p_.p10);p_.p01=p_.p10=sym;
    return{true,innovation,s,nis};
}
}
