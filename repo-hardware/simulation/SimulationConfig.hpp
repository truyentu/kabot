#pragma once
#include "simulator/SimulatedDrive.hpp"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
namespace simulator {
struct Settings {
 Limits limits;
 std::array<double,RT_MAX_JOINTS> max_acceleration{};
};
// Non-RT startup only. This fixture cannot enable a real driver.
inline Settings LoadSettings(const std::string& path) {
 const auto n=YAML::LoadFile(path);
 if(!n["simulation_only"].as<bool>()) throw std::runtime_error("simulation_only must be true");
 Settings s; s.limits.joints=n["joints"].as<int>();
 if(s.limits.joints<1||s.limits.joints>RT_MAX_JOINTS) throw std::runtime_error("invalid joint count");
 s.limits.cycle_ns=n["cycle_ns"].as<uint64_t>();
 s.limits.timeout_ns=n["timeout_ns"].as<uint64_t>();
 if(s.limits.cycle_ns!=1000000||s.limits.timeout_ns!=2000000) throw std::runtime_error("M1 uses 1 ms cycle / 2 ms watchdog");
 const char* keys[]={"minimum","maximum","velocity","acceleration"};
 std::array<double,RT_MAX_JOINTS>* arrays[]={&s.limits.minimum,&s.limits.maximum,&s.limits.max_velocity,&s.max_acceleration};
 for(int k=0;k<4;++k) {
  const auto values=n[keys[k]];
  if(!values.IsSequence()||values.size()!=static_cast<std::size_t>(s.limits.joints)) throw std::runtime_error("limit array length mismatch");
  for(int i=0;i<s.limits.joints;++i) {
   const double v=values[i].as<double>(); if(!std::isfinite(v)) throw std::runtime_error("nonfinite limit");
   (*arrays[k])[i]=v;
  }
 }
 for(int i=0;i<s.limits.joints;++i) if(s.limits.minimum[i]>=s.limits.maximum[i]||s.limits.minimum[i]>0||
    s.limits.maximum[i]<0||s.limits.max_velocity[i]<=0||s.max_acceleration[i]<=0) throw std::runtime_error("invalid simulation limits");
 return s;
}
}
