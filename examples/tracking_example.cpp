#include "kalman/constant_velocity.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <string>

int main(int argc,char**argv){int steps=300;std::string output="artifacts/kalman.csv";for(int i=1;i<argc;++i){std::string a=argv[i];if(a=="--steps"&&i+1<argc)steps=std::stoi(argv[++i]);else if(a=="--output"&&i+1<argc)output=argv[++i];}if(steps<=0)return 2;
    constexpr double dt=.1;double truth_pos=0,truth_vel=18.0;std::mt19937 rng(42);std::normal_distribution<double> noise(0,3.0);kalman::ConstantVelocityKF kf;kf.initialize(0,15,100,25);
    std::filesystem::path p(output);if(p.has_parent_path())std::filesystem::create_directories(p.parent_path());std::ofstream csv(output);csv<<"time_s,true_position_m,measurement_m,estimated_position_m,estimated_velocity_m,position_sigma_m,nis,accepted\n";double sq=0;
    for(int i=0;i<steps;++i){double t=i*dt;truth_vel=18.0+1.2*std::sin(t/8.0);truth_pos+=truth_vel*dt;double z=truth_pos+noise(rng);if(i==steps/2)z+=35.0;kf.predict(dt,.8);auto u=kf.update(z,9.0,9.21);auto s=kf.state();auto c=kf.covariance();double e=s.position-truth_pos;sq+=e*e;csv<<t<<','<<truth_pos<<','<<z<<','<<s.position<<','<<s.velocity<<','<<std::sqrt(std::max(0.0,c.p00))<<','<<u.nis<<','<<(u.accepted?1:0)<<'\n';}
    std::cout<<"position RMSE: "<<std::sqrt(sq/steps)<<" m\n";std::cout<<"wrote "<<output<<"\n";return 0;}
