#include <algorithm>
#include <cmath>
#include <vector>

#include <minco_controller/mpc_solver.hpp>
#include <traj_opt/minco.h>

namespace
{
constexpr int kHorizon = 10;
}

extern "C" int ds_minco_segment(
  const double * start, const double * end, double duration, double * coefficients) noexcept
{
  try {
    Eigen::Matrix3d head = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d tail = Eigen::Matrix3d::Zero();
    head.col(0) = Eigen::Map<const Eigen::Vector3d>(start);
    tail.col(0) = Eigen::Map<const Eigen::Vector3d>(end);
    traj_opt::MINCO_S3NU solver;
    solver.setConditions(head, tail, 1);
    solver.setParameters(Eigen::Matrix3Xd(3, 0), Eigen::VectorXd::Constant(1, duration));
    const auto & result = solver.getCoeffs();
    if (!result.allFinite()) {
      return 0;
    }
    Eigen::Map<Eigen::Matrix<double, 6, 3, Eigen::RowMajor>> output(coefficients);
    output = result;
    return 1;
  } catch (...) {
    return 0;
  }
}

extern "C" int ds_mpc_command(
  const double * state, const double * reference, double speed_limit, double yaw_limit,
  double * output) noexcept
{
  try {
    minco_controller::MPCConfig config;
    config.horizon = kHorizon;
    config.vx_min = config.vy_min = -speed_limit;
    config.vx_max = config.vy_max = speed_limit;
    config.omega_min = -yaw_limit;
    config.omega_max = yaw_limit;
    minco_controller::MpcSolver solver(config);
    std::vector<minco_controller::ReferencePoint> points(kHorizon);
    for (int index = 0; index < kHorizon; ++index) {
      const double * row = reference + 6 * index;
      auto & point = points[index];
      point.pos = Eigen::Vector2d(row[0], row[1]);
      point.yaw = row[2];
      point.vel = Eigen::Vector2d(row[3], row[4]);
      point.yaw_rate = row[5];
    }
    const minco_controller::State current{
      state[0], state[1], state[2], state[3], state[4], state[5]};
    minco_controller::Control command;
    if (!solver.solve(current, points, command) ||
      !std::isfinite(command.vx) || !std::isfinite(command.vy) ||
      !std::isfinite(command.omega))
    {
      return 0;
    }
    output[0] = command.vx;
    output[1] = command.vy;
    output[2] = command.omega;
    return 1;
  } catch (...) {
    return 0;
  }
}
