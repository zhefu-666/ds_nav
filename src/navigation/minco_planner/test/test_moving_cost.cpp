#include "traj_opt/minco_optimizer.hpp"

namespace minco_planner {
struct MovingCostTest
{
  static int run()
  {
    VecDf times(2), dt;
    times << 0.22, 0.65;
    MatD3f coeffs = MatD3f::Zero(12, 3), dc;
    coeffs(1, 0) = 0.4;
    coeffs(6, 0) = 0.088;
    coeffs(7, 1) = 0.15;
    std::vector<MincoOptimizer::MovingObstacle> tracks{
      {{0.5, 0.2}, {-0.3, 0.1}, 0.9, 12.}};
    auto evaluate = [&]() {
      double cost = 0;
      uint64_t failures = 0;
      dt = VecDf::Zero(2);
      dc = MatD3f::Zero(12, 3);
      VecDf log = VecDf::Zero(5);
      MincoOptimizer::constraintsFunctional(times, coeffs, Mat3Df::Zero(3, 2), nullptr,
        0.01, 16, VecDf::Ones(3), VecDf::Ones(2), VecDf::Zero(4), tracks,
        cost, dt, dc, log, failures);
      return cost;
    };
    if (!(evaluate() > 0)) return 1;
    const VecDf expected_t = dt;
    const MatD3f expected_c = dc;
    auto check = [&](double & x, double expected) {
      const double saved = x, eps = 1e-6;
      x = saved + eps;
      const double plus = evaluate();
      x = saved - eps;
      const double minus = evaluate();
      x = saved;
      return std::abs((plus - minus) / (2 * eps) - expected) < 1e-5;
    };
    for (int i = 0; i < 2; ++i)
      if (!check(times(i), expected_t(i))) return 2;
    for (int i = 0; i < 12; ++i)
      for (int j = 0; j < 3; ++j)
        if (!check(coeffs(i, j), expected_c(i, j))) return 3;
    tracks.clear();
    if (evaluate() != 0 || !dt.isZero() || !dc.isZero()) return 4;

    MincoOptimizer::Config config;
    config.print_optimizer_log = false;
    config.rho = 100.0;
    config.magnitudeBounds = VecDf::Ones(3);
    config.penaltyWeights = VecDf::Constant(4, 100.0);
    Eigen::Matrix3d start = Eigen::Matrix3d::Zero(), goal = start;
    goal(0, 0) = 2.0;
    start(0, 1) = 1.0;
    for (bool enabled : {false, true}) {
      MincoOptimizer optimizer(config);
      if (enabled) optimizer.setObstacles({{{0.45, 0.45}, {0.0, -0.3}, 0.7, 5000.0}});
      geometry_utils::Trajectory trajectory;
      const double cost = optimizer.optimize({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}},
        start, goal, VecDf::Constant(2, 2.0), trajectory);
      if (!std::isfinite(cost)) return 5;
      const double y = trajectory.getPos(0.5).y();
      std::cout << "dynamic=" << enabled << " y(0.5s)=" << y << std::endl;
      if (!std::isfinite(y) || (enabled ? y >= -1e-5 : std::abs(y) > 1e-9)) return 6;
    }
    return 0;
  }
};
}  // namespace minco_planner

int main() { return minco_planner::MovingCostTest::run(); }
