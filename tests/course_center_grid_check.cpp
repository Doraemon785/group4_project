// Exercise the installed costmap filter and global planner together on known grids.
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <vector>
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "pluginlib/class_loader.hpp"

namespace
{
void require(bool ok, const char * message)
{
  if (!ok) {throw std::runtime_error(message);}
}

void check_scoped_laser()
{
  using namespace nav2_costmap_2d;
  auto cm = std::make_shared<Costmap2DROS>("scoped_laser_test");
  cm->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
  cm->on_configure(rclcpp_lifecycle::State());
  auto layered = cm->getLayeredCostmap();
  constexpr int width = 48;
  layered->resizeMap(width, width, .125, 0, 0, false);
  layered->setFootprint(makeFootprintFromRadius(.25));
  auto map = layered->getCostmap();
  pluginlib::ClassLoader<Layer> layers("nav2_costmap_2d", "nav2_costmap_2d::Layer");
  auto layer = layers.createSharedInstance("tony_slam::ScopedObstacleLayer");
  cm->declare_parameter("scoped.active_radius", 1.5);
  cm->declare_parameter("scoped.upstream_inflation_radius", .125);
  cm->declare_parameter("scoped.footprint_clearing_enabled", false);
  layer->initialize(layered, "scoped", cm->getTfBuffer().get(), cm,
      cm->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
  auto input = std::dynamic_pointer_cast<ObstacleLayer>(layer);
  require(bool(input), "must reuse Nav2 observation and clearing layer");
  auto cycle = [&](int robot_x, int robot_y) {
    double x, y, min_x = 1e6, min_y = 1e6, max_x = -1e6, max_y = -1e6;
    map->mapToWorld(robot_x, robot_y, x, y);
    layer->updateBounds(x, y, 0., &min_x, &min_y, &max_x, &max_y);
    std::fill_n(map->getCharMap(), width * width, FREE_SPACE);
    map->setCost(34, 12, LETHAL_OBSTACLE);  // upstream static obstacle
    layer->updateCosts(*map, 0, 0, width, width);
  };
  input->setCost(19, 12, LETHAL_OBSTACLE);
  input->setCost(23, 12, LETHAL_OBSTACLE);  // just inside 1.5 m
  input->setCost(27, 12, LETHAL_OBSTACLE);
  cycle(12, 12);
  require(map->getCost(16, 12) == LETHAL_OBSTACLE, "lost inflation plus envelope");
  require(map->getCost(24, 12) == LETHAL_OBSTACLE, "lost inclusive radius boundary");
  require(map->getCost(25, 12) == FREE_SPACE, "inflation leaks outside scope");
  require(map->getCost(23, 15) == LETHAL_OBSTACLE && map->getCost(24, 15) == FREE_SPACE,
    "scope is not radial");
  require(map->getCost(27, 12) == FREE_SPACE, "marked a distant laser return");
  require(map->getCost(34, 12) == LETHAL_OBSTACLE, "erased an upstream static obstacle");
  cycle(38, 12);
  require(map->getCost(23, 12) == FREE_SPACE, "old overlay persisted outside disk");
  require(map->getCost(27, 12) == FREE_SPACE, "old remote return resurfaced after driving closer");
  cycle(12, 12);
  require(map->getCost(23, 12) == FREE_SPACE, "old local return resurfaced after returning");
  input->setCost(23, 12, LETHAL_OBSTACLE);
  cycle(12, 12);
  input->setCost(23, 12, FREE_SPACE);  // ray-cleared private layer
  cycle(12, 12);
  require(map->getCost(23, 12) == FREE_SPACE, "cleared observation persisted in master");
  input.reset();
  layer.reset();
  cm->on_cleanup(rclcpp_lifecycle::State());
}

void check(bool allow_unknown)
{
  using namespace nav2_costmap_2d;
  auto cm = std::make_shared<Costmap2DROS>("center_grid_test");
  cm->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
  cm->on_configure(rclcpp_lifecycle::State());
  auto layered = cm->getLayeredCostmap();
  constexpr int width = 25;
  layered->resizeMap(width, width, 0.125, 0, 0, false);
  auto map = layered->getCostmap();
  pluginlib::ClassLoader<Layer> layers("nav2_costmap_2d", "nav2_costmap_2d::Layer");
  auto filter = layers.createSharedInstance("tony_slam::EnvelopeClearanceLayer");
  cm->declare_parameter("clearance.expand_into_unknown", allow_unknown);
  filter->initialize(layered, "clearance", cm->getTfBuffer().get(), cm,
      cm->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
  auto node = std::make_shared<nav2_util::LifecycleNode>("center_planner_test");
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> planners("nav2_core", "nav2_core::GlobalPlanner");
  auto planner = planners.createSharedInstance("tony_slam/StrictSmac2D");
  node->declare_parameter("GridBased.tolerance", 0.);
  node->declare_parameter("GridBased.allow_unknown", allow_unknown);
  planner->configure(node, "GridBased", cm->getTfBuffer(), cm);
  planner->activate();

  auto pose = [map](int x, int y) {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "map";
    map->mapToWorld(x, y, p.pose.position.x, p.pose.position.y);
    p.pose.orientation.w = 1;
    return p;
  };
  std::vector<unsigned char> upstream(width * width, FREE_SPACE);
  for (int y = 0; y < width; ++y) {
    if (y < 11 || y > 13) {upstream[y * width + 12] = LETHAL_OBSTACLE;}
  }
  upstream[3 * width + 5] = 35;  // Edge of native inflation, away from the wall.
  upstream[5 * width + 20] = NO_INFORMATION;
  upstream[20 * width + 20] = NO_INFORMATION;
  upstream[21 * width + 20] = LETHAL_OBSTACLE;  // Isolated upstream obstacle.
  auto rebuild = [&](double radius) {
    std::copy(upstream.begin(), upstream.end(), map->getCharMap());
    layered->setFootprint(makeFootprintFromRadius(radius));
    filter->updateCosts(*map, 0, 0, width, width);
  };
  auto path = [&](int x1, int y1, int x2, int y2) {
    return planner->createPlan(pose(x1, y1), pose(x2, y2)).poses;
  };

  rebuild(.25);  // full radius spans two cells
  require(map->getCost(7, 3) == 254 && map->getCost(8, 3) == 0, "inflation edge radius");
  require(map->getCost(7, 4) == 0, "clearance must be Euclidean");
  require(map->getCost(20, 5) == 255 && map->getCost(19, 5) == 0, "unknown handling");
  require(map->getCost(20, 20) == (allow_unknown ? 254 : 255), "unknown inside obstacle envelope");
  require(!path(18, 5, 20, 5).empty() == allow_unknown, "unexpected unknown endpoint policy");
  require(map->getCost(20, 19) == 254, "isolated obstacle not expanded");
  require(path(4, 12, 18, 12).empty(), "crossed a sealed passage");
  require(path(4, 12, 12, 12).empty(), "substituted a blocked goal");
  rebuild(.125);  // one cell: the same passage now opens, no stale band
  require(!path(4, 12, 18, 12).empty(), "missed an open passage after footprint shrank");
  require(map->getCost(7, 3) == 0, "old footprint clearance persisted");

  // Two free nodes with corner-touching forbidden cells between them.
  std::fill_n(map->getCharMap(), width * width, LETHAL_OBSTACLE);
  map->setCost(10, 10, FREE_SPACE);
  map->setCost(11, 11, FREE_SPACE);
  require(path(10, 10, 11, 11).empty(), "cut a sealed corner");
  for (int dx : {-1, 1}) {
    for (int dy : {-1, 1}) {
      for (bool block_horizontal : {false, true}) {
        std::fill_n(map->getCharMap(), width * width, LETHAL_OBSTACLE);
        map->setCost(10, 10, FREE_SPACE);
        map->setCost(10 + dx, 10 + dy, FREE_SPACE);
        map->setCost(block_horizontal ? 10 : 10 + dx, block_horizontal ? 10 + dy : 10,
          FREE_SPACE);
        const int side_x = block_horizontal ? 10 + dx : 10;
        const int side_y = block_horizontal ? 10 : 10 + dy;
        for (auto blocked : {LETHAL_OBSTACLE, INSCRIBED_INFLATED_OBSTACLE, NO_INFORMATION}) {
          map->setCost(side_x, side_y, blocked);
          auto detour = path(10, 10, 10 + dx, 10 + dy);
          const bool valid_side = allow_unknown && blocked == NO_INFORMATION;
          require(detour.size() == (valid_side ? 2u : 3u), "diagonal violated side cell policy");
        }
        map->setCost(side_x, side_y, FREE_SPACE);
        require(path(10, 10, 10 + dx, 10 + dy).size() == 2, "lost a legal diagonal");
      }
    }
  }
  // This long detour exercises smoothing. Every pair of consecutive vertices
  // must still occupy adjacent cells with both orthogonal sides traversable.
  std::fill_n(map->getCharMap(), width * width, FREE_SPACE);
  for (int y = 0; y < 16; ++y) {map->setCost(12, y, LETHAL_OBSTACLE);}
  const auto around_wall = path(2, 6, 21, 6);
  require(around_wall.size() > 11, "no long detour around the wall");
  unsigned int last_x = 2, last_y = 6;
  for (const auto & waypoint : around_wall) {
    unsigned int x, y;
    require(map->worldToMap(waypoint.pose.position.x, waypoint.pose.position.y, x, y),
      "waypoint outside costmap");
    require(std::abs(int(x) - int(last_x)) <= 1 && std::abs(int(y) - int(last_y)) <= 1,
      "smoothing skipped a searched cell");
    require(map->getCost(x, y) < INSCRIBED_INFLATED_OBSTACLE &&
      map->getCost(x, last_y) < INSCRIBED_INFLATED_OBSTACLE &&
      map->getCost(last_x, y) < INSCRIBED_INFLATED_OBSTACLE, "smoothed path cut a corner");
    last_x = x;
    last_y = y;
  }
  // 13 clear 5 cm columns between the walls. Model the 15 cm upstream
  // inflation bands and exercise the full measured radius on the upstream costs.
  layered->resizeMap(width, width, .05, 0, 0, false);
  for (int y = 0; y < width; ++y) {
    for (int x = 0; x < width; ++x) {
      auto & cell = upstream[y * width + x];
      cell = FREE_SPACE;
      if (x <= 5 || x >= 19) {cell = LETHAL_OBSTACLE;}
      else if (x <= 8 || x >= 16) {cell = 35;}
    }
  }
  rebuild(.3068);
  require(map->getCost(12, 12) == LETHAL_OBSTACLE && path(12, 2, 12, 22).empty(),
    "full carrying envelope and inflation cannot fit this corridor");
  rebuild(.16);  // Three cells on each side now leave one free column.
  require(map->getCost(11, 12) == LETHAL_OBSTACLE && map->getCost(12, 12) == FREE_SPACE &&
    map->getCost(13, 12) == LETHAL_OBSTACLE, "fixture must leave one center column");
  require(!path(12, 2, 12, 22).empty(), "blocked the clear centerline of a 65 cm corridor");
  planner->deactivate();
  planner->cleanup();
  planner.reset();
  node.reset();  // Release lifecycle publishers while the planner library is still loaded.
  filter.reset();
  cm->on_cleanup(rclcpp_lifecycle::State());
}
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    check_scoped_laser();
    check(false);
    check(true);
  } catch (const std::exception & e) {
    std::cerr << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
