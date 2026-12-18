#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <string_view>
#include <utility>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rog_map_ros/rog_map_ros2.hpp>
#include <tf2_ros/transform_listener.h>

namespace
{
bool simulation_domain()
{
  const char * domain = std::getenv("ROS_DOMAIN_ID");
  const char * loopback = std::getenv("ROS_LOCALHOST_ONLY");
  return domain && loopback && std::string_view(loopback) == "1" &&
         (std::string_view(domain) == "218" || std::string_view(domain) == "219");
}

struct MapHost
{
  explicit MapHost(const rclcpp::Node::SharedPtr & node)
  {
    rog_map::Config config;
    config.loadFromRosNode(node, "rog_map");
    frame = config.frame_id;
    auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    listener = std::make_unique<tf2_ros::TransformListener>(*tf, node, false);
    map = std::make_unique<rog_map::ROGMapROS>(node, config, tf);
    query = std::dynamic_pointer_cast<rog_map::QueryAdapter>(map->queryInterface());
    if (!query) {
      throw std::runtime_error("ROGMap snapshot interface unavailable");
    }
    publisher = node->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/algorithm_sim/rog_projection", rclcpp::SensorDataQoS().keep_last(1));
    timer = node->create_wall_timer(std::chrono::milliseconds(100), [this]() {publish();});
  }

  void publish()
  {
    const auto snapshot = query->snapshot();
    if (!snapshot || snapshot->sequence == last_sequence || snapshot->projection_sequence == 0 ||
      !std::isfinite(snapshot->stamp) || snapshot->stamp <= 0 ||
      snapshot->width <= 0 || snapshot->height <= 0 ||
      snapshot->types.size() != static_cast<size_t>(snapshot->width) * snapshot->height)
    {
      return;
    }
    last_sequence = snapshot->sequence;
    nav_msgs::msg::OccupancyGrid message;
    message.header.frame_id = frame;
    message.header.stamp = rclcpp::Time(std::llround(snapshot->stamp * 1e9), RCL_ROS_TIME);
    message.info.width = snapshot->width;
    message.info.height = snapshot->height;
    message.info.resolution = snapshot->resolution;
    message.info.origin.position.x = snapshot->origin_x;
    message.info.origin.position.y = snapshot->origin_y;
    message.info.origin.orientation.w = 1.;
    message.data.reserve(snapshot->types.size());
    for (auto value : snapshot->types) {
      switch (static_cast<rog_map::CellType>(value)) {
        case rog_map::CellType::UNKNOWN: message.data.push_back(-1); break;
        case rog_map::CellType::FREE: message.data.push_back(0); break;
        case rog_map::CellType::PASSABLE: message.data.push_back(50); break;
        case rog_map::CellType::OCCUPIED: message.data.push_back(100); break;
      }
    }
    publisher->publish(std::move(message));
  }

  std::string frame;
  uint64_t last_sequence{0};
  std::unique_ptr<tf2_ros::TransformListener> listener;
  std::unique_ptr<rog_map::ROGMapROS> map;
  std::shared_ptr<rog_map::QueryAdapter> query;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr publisher;
  rclcpp::TimerBase::SharedPtr timer;
};
}  // namespace

int main(int argc, char ** argv)
{
  if (!simulation_domain()) {
    return 2;
  }
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "ds_sim_rog_map");
  MapHost host(node);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
