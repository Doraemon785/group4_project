// Confirm experimental traffic marker visuals on Gazebo's rendering thread.
#include <algorithm>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <queue>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/gui/GuiPlugin.hh>
#include <gazebo/gui/ModelManipulator.hh>
#include <gazebo/rendering/rendering.hh>
#include <gazebo/rendering/Scene.hh>
#include <gazebo/rendering/Visual.hh>
#include <gazebo_msgs/srv/delete_entity.hpp>
#include <gazebo_msgs/srv/get_model_list.hpp>
#include <rclcpp/rclcpp.hpp>

namespace tony_slam
{
class TrafficGuiSync : public gazebo::GUIPlugin
{
  struct Result
  {
    bool success{false};
    std::vector<std::string> names;
    std::string message;
  };
  struct Job
  {
    std::string erase;
    std::promise<Result> promise;
  };

public:
  void Load(sdf::ElementPtr sdf) override
  {
    setFixedSize(1, 1);
    hide();
    if (sdf && sdf->HasElement("model_prefix")) {
      prefix_ = sdf->Get<std::string>("model_prefix");
    }
    if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
    node_ = std::make_shared<rclcpp::Node>("traffic_test_gui_sync");
    query_ = node_->create_service<gazebo_msgs::srv::GetModelList>(
      "/traffic/test/gui/get_visuals",
      [this](const gazebo_msgs::srv::GetModelList::Request::SharedPtr,
      gazebo_msgs::srv::GetModelList::Response::SharedPtr response) {
        auto result = run("");
        response->success = result.success;
        response->model_names = result.names;
        response->header.stamp = node_->now();
      });
    erase_ = node_->create_service<gazebo_msgs::srv::DeleteEntity>(
      "/traffic/test/gui/delete_visual",
      [this](const gazebo_msgs::srv::DeleteEntity::Request::SharedPtr request,
      gazebo_msgs::srv::DeleteEntity::Response::SharedPtr response) {
        if (!isProp(request->name) || request->name.find("::") != std::string::npos) {
          response->success = false;
          response->status_message = "Refusing to delete a non-experiment visual";
          return;
        }
        auto result = run(request->name);
        response->success = result.success;
        response->status_message = result.message;
      });
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    thread_ = std::thread([this]() {executor_->spin();});
    render_ = gazebo::event::Events::ConnectPreRender([this]() {onRender();});
    RCLCPP_INFO(node_->get_logger(), "Gazebo traffic marker display confirmation ready");
  }

  ~TrafficGuiSync() override
  {
    render_.reset();
    if (executor_) {executor_->cancel();}
    if (thread_.joinable()) {thread_.join();}
  }

private:
  bool isProp(const std::string & name) const
  {
    return name.rfind(prefix_, 0) == 0;
  }

  Result run(const std::string & erase)
  {
    auto job = std::make_shared<Job>();
    job->erase = erase;
    auto future = job->promise.get_future();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      jobs_.push(job);
    }
    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      return {false, {}, "Gazebo display did not render a confirmation frame"};
    }
    return future.get();
  }

  void collect(const gazebo::rendering::ScenePtr & scene,
    const gazebo::rendering::VisualPtr & parent,
    std::vector<gazebo::rendering::VisualPtr> & visuals)
  {
    if (!parent) {return;}
    auto name = scene->StripSceneName(parent->Name());
    if (isProp(name.substr(0, name.find("::")))) {visuals.push_back(parent);}
    for (unsigned int i = 0; i < parent->GetChildCount(); ++i) {
      collect(scene, parent->GetChild(i), visuals);
    }
  }

  Result process(const gazebo::rendering::ScenePtr & scene, const std::string & erase)
  {
    std::vector<gazebo::rendering::VisualPtr> visuals;
    collect(scene, scene->WorldVisual(), visuals);
    if (!erase.empty()) {
      // Detach the editor/selection objects before destroying their visual.
      gazebo::event::Events::setSelectedEntity("", "normal");
      gazebo::gui::ModelManipulator::Instance()->Detach();
      // Children first; a parent Fini() may also remove descendants.
      for (auto it = visuals.rbegin(); it != visuals.rend(); ++it) {
        auto name = scene->StripSceneName((*it)->Name());
        if (name == erase || name.rfind(erase + "::", 0) == 0) {
          if (scene->GetVisual((*it)->GetId())) {scene->RemoveVisual(*it);}
        }
      }
      visuals.clear();
      collect(scene, scene->WorldVisual(), visuals);
    }
    std::set<std::string> names;
    for (const auto & visual : visuals) {
      auto name = scene->StripSceneName(visual->Name());
      names.insert(name.substr(0, name.find("::")));
    }
    Result result;
    result.names.assign(names.begin(), names.end());
    result.success = erase.empty() || names.count(erase) == 0;
    result.message = result.success ? "Gazebo traffic marker visual removal confirmed" :
      "Gazebo traffic marker visual is still present";
    return result;
  }

  void onRender()
  {
    std::queue<std::shared_ptr<Job>> jobs;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      jobs.swap(jobs_);
    }
    if (jobs.empty()) {return;}
    auto scene = gazebo::rendering::get_scene();
    while (!jobs.empty()) {
      auto job = jobs.front();
      jobs.pop();
      if (!scene) {job->promise.set_value({false, {}, "Gazebo scene unavailable"});}
      else {job->promise.set_value(process(scene, job->erase));}
    }
  }

  std::string prefix_{"traffic_test_"};
  std::mutex mutex_;
  std::queue<std::shared_ptr<Job>> jobs_;
  gazebo::event::ConnectionPtr render_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
  rclcpp::Service<gazebo_msgs::srv::GetModelList>::SharedPtr query_;
  rclcpp::Service<gazebo_msgs::srv::DeleteEntity>::SharedPtr erase_;
};
GZ_REGISTER_GUI_PLUGIN(TrafficGuiSync)
}  // namespace tony_slam
