#include <QComboBox>
#include <QPushButton>
#include <moveit/motion_planning_rviz_plugin/motion_planning_display.h>
#include <pluginlib/class_list_macros.hpp>

namespace tony_slam
{
class CourseMotionPlanningDisplay : public moveit_rviz_plugin::MotionPlanningDisplay
{
protected:
  void onInitialize() override
  {
    MotionPlanningDisplay::onInitialize();
    auto* start = frame_->findChild<QComboBox*>("start_state_combo_box");
    for (const auto* name : {"plan_button", "plan_and_execute_button"})
    {
      auto* button = frame_->findChild<QPushButton*>(name);
      if (!start || !button)
        throw std::runtime_error("MoveIt planning controls unavailable");

      // Humble's Plan handler copies the cached query pose on clicked().
      // Snapshot the monitored scene on pressed(), before that job is queued.
      connect(button, &QPushButton::pressed, this, [this, start] {
        if (start->currentText() != "<current>" || !getPlanningSceneMonitor() ||
            !getQueryStartStateHandler())
          return;
        moveit::core::RobotState current(getPlanningSceneRO()->getCurrentState());
        setQueryStartState(current);
      });
    }
  }
};
}  // namespace tony_slam

PLUGINLIB_EXPORT_CLASS(tony_slam::CourseMotionPlanningDisplay, rviz_common::Display)
