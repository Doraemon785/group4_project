// Use Nav2's native observation, TF and raytracing, but scope its effect on
// the global costmap to a disk around the current robot centre.
#include <cmath>
#include <mutex>
#include <stdexcept>

#include <opencv2/imgproc.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <nav2_costmap_2d/obstacle_layer.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace tony_slam
{
namespace
{
cv::Mat1b disk(double radius_cells)
{
  const auto n = static_cast<int>(std::floor(radius_cells));
  cv::Mat1b kernel(2 * n + 1, 2 * n + 1);
  for (int y = -n; y <= n; ++y) {
    for (int x = -n; x <= n; ++x) {
      kernel(y + n, x + n) = std::hypot(x, y) <= radius_cells;
    }
  }
  return kernel;
}
}  // namespace

class ScopedObstacleLayer : public nav2_costmap_2d::ObstacleLayer
{
public:
  void onInitialize() override
  {
    ObstacleLayer::onInitialize();
    declareParameter("active_radius", rclcpp::ParameterValue(1.5));
    declareParameter("upstream_inflation_radius", rclcpp::ParameterValue(0.04));
    auto node = node_.lock();
    node->get_parameter(name_ + ".active_radius", active_radius_);
    node->get_parameter(name_ + ".upstream_inflation_radius", inflation_radius_);
    if (!std::isfinite(active_radius_) || active_radius_ <= 0. ||
      !std::isfinite(inflation_radius_) || inflation_radius_ < 0.)
    {
      throw std::invalid_argument("invalid local laser scope or inflation radius");
    }
  }

  void updateBounds(
    double x, double y, double yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    x_ = x;
    y_ = y;
    ObstacleLayer::updateBounds(x, y, yaw, min_x, min_y, max_x, max_y);
    // Rebuild both the new disk and the part of the previous disk which the
    // robot has left, so the master falls back to the upstream static costs.
    touch(x - active_radius_, y - active_radius_, min_x, min_y, max_x, max_y);
    touch(x + active_radius_, y + active_radius_, min_x, min_y, max_x, max_y);
    if (have_previous_) {
      touch(last_x_ - active_radius_, last_y_ - active_radius_, min_x, min_y, max_x, max_y);
      touch(last_x_ + active_radius_, last_y_ + active_radius_, min_x, min_y, max_x, max_y);
    }
    last_x_ = x;
    last_y_ = y;
    have_previous_ = true;
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & master, int x0, int y0, int xn, int yn) override
  {
    using namespace nav2_costmap_2d;
    std::unique_lock<Costmap2D::mutex_t> lock(*getMutex());
    if (!enabled_ || !have_previous_ || xn <= x0 || yn <= y0) {return;}
    if (footprint_clearing_enabled_) {
      setConvexPolygonCost(transformed_footprint_, FREE_SPACE);
    }
    const auto w = getSizeInCellsX();
    const auto h = getSizeInCellsY();
    cv::Mat1b scope(h, w, static_cast<unsigned char>(0));
    cv::Mat1b marks(h, w, static_cast<unsigned char>(0));
    const double limit = active_radius_ * active_radius_;
    for (unsigned int y = 0; y < h; ++y) {
      const double dy = getOriginY() + (y + .5) * getResolution() - y_;
      for (unsigned int x = 0; x < w; ++x) {
        const double dx = getOriginX() + (x + .5) * getResolution() - x_;
        if (dx * dx + dy * dy <= limit) {
          scope(y, x) = 1;
          marks(y, x) = getCost(x, y) == LETHAL_OBSTACLE;
        } else if (getCost(x, y) == LETHAL_OBSTACLE) {
          // Do not bring an old mark back when the robot re-enters an area.
          setCost(x, y, default_value_);
        }
      }
    }
    if (cv::countNonZero(marks) == 0) {return;}
    cv::Mat1b forbidden;
    cv::dilate(marks, forbidden, disk(cellDistance(inflation_radius_)));
    cv::dilate(forbidden, forbidden,
      disk(layered_costmap_->getCircumscribedRadius() / master.getResolution()));
    for (int y = y0; y < yn; ++y) {
      for (int x = x0; x < xn; ++x) {
        if (scope(y, x) && forbidden(y, x) &&
          (master.getCost(x, y) != NO_INFORMATION || marks(y, x)))
        {
          master.setCost(x, y, LETHAL_OBSTACLE);
        }
      }
    }
  }

private:
  double active_radius_{1.5}, inflation_radius_{0.04};
  double x_{0.}, y_{0.}, last_x_{0.}, last_y_{0.};
  bool have_previous_{false};
};
}  // namespace tony_slam

PLUGINLIB_EXPORT_CLASS(tony_slam::ScopedObstacleLayer, nav2_costmap_2d::Layer)
