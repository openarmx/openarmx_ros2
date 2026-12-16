#pragma once
#include "openarmx_forward_controller/command.hpp"
#include <memory>
#include <string>
#include <vector>
namespace openarmx_forward_controller {
// ABI-compatible facade: keep the public symbols used by existing consumers.
class Dynamics {
public:
 Dynamics();~Dynamics();
 void configure(const std::string&,const std::vector<std::string>&,const std::array<double,3>&);
 void gravity(const std::array<double,3>&);
 Values compute(const Values&,const Values&,const Values&);
 const Values&lower()const;const Values&upper()const;
private:
 struct Impl;std::unique_ptr<Impl>impl_;
};
}
