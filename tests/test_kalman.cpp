#include "kalman/constant_velocity.hpp"
#include "kalman/extended_range.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
int main(){
    kalman::ConstantVelocityKF k;k.initialize(0,10,4,1);k.predict(1.0,0.0);assert(std::abs(k.state().position-10.0)<1e-12);auto c=k.covariance();assert(c.p00>0&&c.p11>0&&std::abs(c.p01-c.p10)<1e-12);
    for(int i=0;i<50;++i){k.predict(.1,.2);k.update(10.0+i*.1,1.0);}assert(std::isfinite(k.state().position));
    auto before=k.state();auto outlier=k.update(10000.0,1.0,9.21);assert(!outlier.accepted);assert(k.state().position==before.position);
    kalman::ExtendedRangeEKF e(100.0);e.initialize(50,2,25,4);e.predict(.1,.5);auto u=e.update_range(std::sqrt(60.0*60.0+100.0*100.0),4.0);assert(std::isfinite(e.state().position));assert(u.innovation_variance>0);
    std::cout<<"Kalman tests passed\n";
}
