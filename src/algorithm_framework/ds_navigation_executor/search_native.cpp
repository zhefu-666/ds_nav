#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "kinodynamicAstar.hpp"
#include "smac_search/smac_planner_2d_simple.hpp"

namespace
{

class BinaryMap final : public rog_map::MapQueryInterface
{
public:
  BinaryMap(const uint8_t * free, unsigned width, unsigned height,
    double origin_x, double origin_y, double cell)
  : width_(width), height_(height), origin_x_(origin_x), origin_y_(origin_y), cell_(cell),
    costs_(static_cast<size_t>(width) * height)
  {
    std::transform(free, free + costs_.size(), costs_.begin(),
      [](uint8_t item) {return item ? 0 : 254;});
  }

  bool worldToMap(double x, double y, unsigned & mx, unsigned & my) const override
  {
    const double i = std::floor((x - origin_x_) / cell_);
    const double j = std::floor((y - origin_y_) / cell_);
    if (!(i >= 0 && j >= 0 && i < width_ && j < height_)) {
      return false;
    }
    mx = static_cast<unsigned>(i);
    my = static_cast<unsigned>(j);
    return true;
  }

  void mapToWorld(unsigned x, unsigned y, double & wx, double & wy) const override
  {
    wx = origin_x_ + (x + .5) * cell_;
    wy = origin_y_ + (y + .5) * cell_;
  }

  unsigned sizeX() const override {return width_;}
  unsigned sizeY() const override {return height_;}
  double originX() const override {return origin_x_;}
  double originY() const override {return origin_y_;}
  double resolution() const override {return cell_;}

  uint8_t value(unsigned x, unsigned y) const override
  {
    return isValid(x, y) ? costs_[static_cast<size_t>(y) * width_ + x] : 255;
  }

  const uint8_t * values() const override {return costs_.data();}
  bool isValid(unsigned x, unsigned y) const override {return x < width_ && y < height_;}
  bool isFree(unsigned x, unsigned y) const override {return value(x, y) == 0;}
  bool evaluate(const Eigen::Vector3d &, double &, Eigen::Vector3d &) const override {return false;}

private:
  unsigned width_, height_;
  double origin_x_, origin_y_, cell_;
  std::vector<uint8_t> costs_;
};

}  // namespace

extern "C" int ds_search_smac(
  const uint8_t * free, unsigned width, unsigned height, const double * geometry,
  const double * endpoints, double time_left, int capacity, double * output) noexcept
{
  try {
    using Search = minco_planner::smac::SmacPlanner2DSimple;
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::duration<double>(time_left);
    auto map = std::make_shared<BinaryMap>(
      free, width, height, geometry[0], geometry[1], geometry[2]);
    unsigned sx, sy, gx, gy;
    if (!map->worldToMap(endpoints[0], endpoints[1], sx, sy) ||
      !map->worldToMap(endpoints[2], endpoints[3], gx, gy) ||
      !map->isFree(sx, sy) || !map->isFree(gx, gy))
    {
      return 0;
    }
    Search search;
    Search::CoordinateVector path;
    search.setParameters(false, static_cast<int>(width * height), 0.f);
    search.setMap(map);
    if (!search.createPath(sx, sy, gx, gy, path, [&deadline]() {
        return Clock::now() >= deadline;
      }))
    {
      return Clock::now() >= deadline ? -2 : 0;
    }
    if (path.size() > static_cast<size_t>(capacity)) {
      return -1;
    }
    int index = 0;
    for (auto it = path.rbegin(); it != path.rend(); ++it, ++index) {
      map->mapToWorld(static_cast<unsigned>(it->x), static_cast<unsigned>(it->y),
        output[2 * index], output[2 * index + 1]);
    }
    return index;
  } catch (...) {
    return -1;
  }
}

extern "C" int ds_search_kastar(
  const uint8_t * free, unsigned width, unsigned height, const double * geometry,
  const double * endpoints, const double * limits, int capacity, double * output) noexcept
{
  try {
    if (width == 0 || height == 0 || capacity < 1) {
      return -1;
    }
    // The occupancy overload uses ROS bottom-left row order and free=0.
    std::vector<int8_t> occupancy(static_cast<size_t>(width) * height);
    std::transform(free, free + occupancy.size(), occupancy.begin(),
      [](uint8_t value) {return value ? 0 : 100;});
    KinodynamicAstar search;
    search.setMap(static_cast<int>(width), static_cast<int>(height),
      static_cast<float>(geometry[2]), static_cast<float>(geometry[0]),
      static_cast<float>(geometry[1]), occupancy);
    // Upstream checks each axis. An inscribed square enforces the shared planar norm.
    search.config.maxVel = limits[0] / std::sqrt(2.);
    search.config.maxAcc = limits[1] / std::sqrt(2.);
    search.config.velResolution = search.config.maxVel / 3.;
    search.config.sampleTime = .05;
    search.config.maxNodes = 10000;
    const auto result = search.search(
      Eigen::Vector2d(endpoints[0], endpoints[1]), Eigen::Vector2d(endpoints[4], endpoints[5]),
      Eigen::Vector2d::Zero(), Eigen::Vector2d(endpoints[2], endpoints[3]));
    if (!result.success) {
      return 0;
    }
    if (result.trajectory.size() > static_cast<size_t>(capacity)) {
      return -1;
    }
    int index = 0;
    for (const auto & sample : result.trajectory) {
      double * row = output + 7 * index++;
      row[0] = sample.time;
      Eigen::Map<Eigen::Vector4d> state(row + 1);
      Eigen::Map<Eigen::Vector2d> acceleration(row + 5);
      state = sample.state;
      acceleration = sample.acceleration;
    }
    return index;
  } catch (...) {
    return -1;
  }
}
