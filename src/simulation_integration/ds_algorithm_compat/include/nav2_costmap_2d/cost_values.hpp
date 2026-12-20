#pragma once

// Only the two byte costs read by the standalone SMAC adapter.
namespace nav2_costmap_2d
{
inline constexpr unsigned char NO_INFORMATION = 255;
inline constexpr unsigned char INSCRIBED_INFLATED_OBSTACLE = 253;
}
