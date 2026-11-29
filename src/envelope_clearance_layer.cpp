// Hard center clearance on the final upstream global costmap.
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <nav2_costmap_2d/layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace tony_slam
{
class EnvelopeClearanceLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    declareParameter("expand_into_unknown", rclcpp::ParameterValue(false));
    node_.lock()->get_parameter(name_ + ".expand_into_unknown", expand_into_unknown_);
    enabled_ = current_ = true;
  }

  void reset() override {}
  bool isClearable() override {return false;}

  void updateBounds(double, double, double, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    // The course grid is small. Rebuild from the primary map each cycle so that
    // moved bowls, cleared scans and a shrinking footprint leave no stale scores.
    *min_x = *min_y = std::numeric_limits<double>::lowest();
    *max_x = *max_y = std::numeric_limits<double>::max();
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & map, int x0, int y0, int xn, int yn) override
  {
    using namespace nav2_costmap_2d;
    if (xn <= x0 || yn <= y0) {return;}
    const double extra_cells =
      layered_costmap_->getCircumscribedRadius() / map.getResolution();
    cv::Mat grid(map.getSizeInCellsY(), map.getSizeInCellsX(), CV_8UC1, map.getCharMap());
    // Measure from every known non-free upstream cell, including inflation.
    // The bowl keepout is applied downstream with its own center clearance.
    cv::Mat seeds;
    cv::inRange(grid, cv::Scalar(1), cv::Scalar(LETHAL_OBSTACLE), seeds);
    if (cv::countNonZero(seeds) == 0) {return;}
    // Binary dilation with an exact cell-center disk, including its boundary.
    // floor is intentional: a cell more than extra_cells away stays free.
    const int n = static_cast<int>(std::floor(extra_cells));
    cv::Mat1b disk(2 * n + 1, 2 * n + 1);
    for (int dy = -n; dy <= n; ++dy) {
      for (int dx = -n; dx <= n; ++dx) {
        disk(dy + n, dx + n) = std::hypot(dx, dy) <= extra_cells;
      }
    }
    cv::Mat forbidden;
    cv::dilate(seeds, forbidden, disk, cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::Rect bounds(x0, y0, xn - x0, yn - y0);
    auto region = grid(bounds);
    auto mask = forbidden(bounds);
    if (!expand_into_unknown_) {mask = mask & (region != NO_INFORMATION);}
    region.setTo(LETHAL_OBSTACLE, mask);
  }
private:
  bool expand_into_unknown_{false};
};
}  // namespace tony_slam

PLUGINLIB_EXPORT_CLASS(tony_slam::EnvelopeClearanceLayer, nav2_costmap_2d::Layer)
