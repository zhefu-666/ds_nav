#include <cmath>
#include <iostream>
#include "smac_search/smac_planner_2d_simple.hpp"

class FreeMap : public rog_map::MapQueryInterface {
public:
  bool worldToMap(double x, double y, unsigned int & mx, unsigned int & my) const override {
    if (x < 0 || y < 0 || x >= 2.4 || y >= 2.4) {return false;}
    mx = static_cast<unsigned int>(x / .1); my = static_cast<unsigned int>(y / .1); return true;
  }
  void mapToWorld(unsigned int x, unsigned int y, double & wx, double & wy) const override {
    wx = (x + .5) * .1; wy = (y + .5) * .1;
  }
  unsigned int sizeX() const override {return 24;}
  unsigned int sizeY() const override {return 24;}
  double resolution() const override {return .1;}
  double originX() const override {return 0;}
  double originY() const override {return 0;}
  uint8_t value(unsigned int, unsigned int) const override {return 0;}
  const unsigned char * values() const override {return data_;}
  bool isValid(unsigned int x, unsigned int y) const override {return x < 24 && y < 24;}
  bool isFree(unsigned int x, unsigned int y) const override {return isValid(x, y);}
  bool evaluate(const Eigen::Vector3d &, double & distance, Eigen::Vector3d & gradient) const override {
    distance = 10; gradient.setZero(); return true;
  }
private:
  unsigned char data_[24*24]{};
};

int main() {
  auto map = std::make_shared<FreeMap>();
  for (int setter = 0; setter < 3; ++setter) {
    minco_planner::smac::SmacPlanner2DSimple planner;
    planner.setMap(map);
    minco_planner::smac::SmacPlanner2DSimple::CoordinateVector path;
    if (!planner.createPath(2, 2, 18, 2, path)) {return 1;}
    if (setter == 0) {planner.setMap(map);}
    if (setter == 1) {planner.setESDFQuery(map);}
    if (setter == 2) {planner.setCollisionDistance(.1);}
    if (!planner.createPath(2, 2, 2, 18, path)) {
      std::cerr << "Repeated search failed after setter " << setter << std::endl; return 1;
    }
  }
  return 0;
}
