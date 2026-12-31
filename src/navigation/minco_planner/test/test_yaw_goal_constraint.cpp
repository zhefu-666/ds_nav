#include <cmath>
#include "traj_opt/yaw_traj_opt.h"

int main() {
  Eigen::MatrixXd coefficients = Eigen::MatrixXd::Zero(3, 6);
  coefficients(1, 4) = -.25;  // Move down for four seconds, while desired yaw is zero.
  traj_opt::YawTrajOpt::Trajectory position;
  position.emplace_back(4., coefficients);
  traj_opt::YawTrajOpt optimizer(3.14);
  const Eigen::Vector4d zero = Eigen::Vector4d::Zero();
  for (bool free_goal : {false, true}) {
    traj_opt::YawTrajOpt::Trajectory yaw;
    if (!optimizer.optimize(zero, zero, position, yaw, 5, false, free_goal)) {return 1;}
    const double expected = free_goal ? -std::acos(-1.)/2 : 0.;
    if (std::abs(yaw.getPos(yaw.getTotalDuration())(0)-expected) > 1e-6) {return 1;}
  }
  return 0;
}
