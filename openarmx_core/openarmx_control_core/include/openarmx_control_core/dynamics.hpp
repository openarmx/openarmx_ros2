#pragma once
#include <array>
#include <memory>
#include <string>
#include <vector>
namespace openarmx_control_core {
using Values = std::array<double, 7>;
class Dynamics {
public:
  Dynamics();
  ~Dynamics();
  void configure(const std::string &xml, const std::vector<std::string> &joints,
                 const std::array<double, 3> &gravity);
  void gravity(const std::array<double, 3> &g);
  Values compute(const Values &q, const Values &dq, const Values &ddq);
  const Values &lower() const;
  const Values &upper() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace openarmx_control_core
