#include <QCheckBox>
#include <QComboBox>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QDockWidget>
#include <QMainWindow>
#include <QMetaObject>
#include <QPointer>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTimer>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_default_plugins/tools/point/point_tool.hpp>
#include <rviz_rendering/viewport_projection_finder.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace tony_slam
{
class TrafficPlaceTool : public rviz_default_plugins::tools::PointTool
{
public:
  TrafficPlaceTool(const char * name, const char * topic) : label_(name), topic_(topic) {}
  void onInitialize() override
  {
    rviz_default_plugins::tools::PointTool::onInitialize();
    setName(label_); topic_property_->setStdString(topic_);
    auto_deactivate_property_->setBool(true);
  }
  int processMouseEvent(rviz_common::ViewportMouseEvent & event) override
  {
    auto result = projection_.getViewportPointProjectionOnXYPlane(
      event.panel->getRenderWindow(), event.x, event.y);
    setCursor(result.first ? hit_cursor_ : std_cursor_);
    if (!result.first) {return 0;}
    setStatusForPosition(result.second);
    if (event.leftUp()) {publishPosition(result.second); return Render | Finished;}
    return 0;
  }
private:
  QString label_; std::string topic_;
  rviz_rendering::ViewportProjectionFinder projection_;
};
class PlaceStopTool : public TrafficPlaceTool
{public: PlaceStopTool() : TrafficPlaceTool("Place STOP", "/traffic/test/place_stop") {}};
class PlaceLightTool : public TrafficPlaceTool
{public: PlaceLightTool() : TrafficPlaceTool("Place Light", "/traffic/test/place_light") {}};

class TrafficTestPanel : public rviz_common::Panel
{
public:
  explicit TrafficTestPanel(QWidget * parent = nullptr) : rviz_common::Panel(parent)
  {
    auto * layout = new QVBoxLayout;
    reset_ = new QPushButton(QString::fromUtf8("复位整个测试"));
    reset_->setToolTip(QString::fromUtf8("重启 Gazebo、SLAM、Nav2 和两个 RViz；恢复起点，清除地图、目标、停车锁和测试物体。"));
    reset_->setEnabled(false);layout->addWidget(reset_);
    stop_ = new QCheckBox(QString::fromUtf8("STOP 标志存在"));
    light_ = new QCheckBox(QString::fromUtf8("红绿球存在"));
    color_ = new QComboBox; color_->addItems({QString::fromUtf8("红球"), QString::fromUtf8("绿球")});
    state_ = new QLabel("Waiting for camera..."); status_ = new QLabel("Waiting for test scene...");
    state_->setWordWrap(true); status_->setWordWrap(true);
    layout->addWidget(stop_);layout->addWidget(light_);layout->addWidget(color_);
    layout->addWidget(state_);layout->addWidget(status_);
    auto * help = new QLabel(QString::fromUtf8(
      "Place STOP / Place Light：选择位置\nPublish Point / Nav2 Goal：导航目标\n高度固定为 0.496 m；STOP 朝向放置时的机器人。\nSTOP 移除后恢复；红球移除仍停车，绿球才放行。"));
    setToolTip(help->text());delete help;
    auto * hint = new QLabel(QString::fromUtf8("先用 Place 工具选位置，再勾选存在。"));
    hint->setWordWrap(true);layout->addWidget(hint);setLayout(layout);
    connect(stop_, &QCheckBox::clicked, this, [this](bool value) {request(stop_client_,value);});
    connect(light_, &QCheckBox::clicked, this, [this](bool value) {request(light_client_,value);});
    connect(color_, qOverload<int>(&QComboBox::currentIndexChanged), this,
      [this](int index) {request(color_client_,index==1);});
    connect(reset_, &QPushButton::clicked, this, [this]() {
      if (!reset_client_ || !reset_client_->service_is_ready()) {return;}
      resetting_=true;reset_->setEnabled(false);
      status_->setText(QString::fromUtf8("正在复位，两个窗口将重新打开…"));
      QPointer<TrafficTestPanel> self(this);
      reset_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
        [self](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
          bool success=false;QString message;
          try {auto result=future.get();success=result->success;message=QString::fromStdString(result->message);}
          catch(const std::exception & error) {message=error.what();}
          if (!self) {return;}
          QMetaObject::invokeMethod(self.data(),[self,success,message]() {
            if (!self) {return;}
            self->status_->setText(message);
            if (!success) {self->resetting_=false;}
          },Qt::QueuedConnection);
        });
    });
    auto * timer = new QTimer(this);
    connect(timer,&QTimer::timeout,this,[this]() {
      bool ready = !resetting_ && !pending_ && stop_client_ && stop_client_->service_is_ready();
      stop_->setEnabled(ready);light_->setEnabled(ready);color_->setEnabled(ready);
      reset_->setEnabled(!resetting_ && reset_available_ && reset_client_ && reset_client_->service_is_ready());
    });timer->start(200);
  }
  void onInitialize() override
  {
    node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
    stop_client_=node_->create_client<std_srvs::srv::SetBool>("/traffic/test/set_stop");
    light_client_=node_->create_client<std_srvs::srv::SetBool>("/traffic/test/set_light");
    color_client_=node_->create_client<std_srvs::srv::SetBool>("/traffic/test/set_green");
    reset_client_=node_->create_client<std_srvs::srv::Trigger>("/traffic/test/reset");
    QPointer<TrafficTestPanel> self(this);auto qos=rclcpp::QoS(1).transient_local();
    session_sub_=node_->create_subscription<std_msgs::msg::String>("/traffic/test/session",qos,
      [self](std_msgs::msg::String::ConstSharedPtr msg) {
        auto data=QJsonDocument::fromJson(QByteArray::fromStdString(msg->data)).object();
        if (!self) {return;}
        QMetaObject::invokeMethod(self.data(),[self,data]() {
          if (!self) {return;}
          auto phase=data["phase"].toString();
          self->reset_available_=phase=="ready" || phase=="error";
          if(phase=="error") {
            self->resetting_=false;self->status_->setText(data["error"].toString());
          }
          self->reset_->setText(QString::fromUtf8(phase=="starting" ? "启动中…" :
            phase=="stopping" ? "正在复位…" : "复位整个测试"));
        },Qt::QueuedConnection);
      });
    scene_sub_=node_->create_subscription<std_msgs::msg::String>("/traffic/test/state",qos,
      [self](std_msgs::msg::String::ConstSharedPtr msg) {
        const auto data=QJsonDocument::fromJson(QByteArray::fromStdString(msg->data)).object();
        if (!self) {return;}
        QMetaObject::invokeMethod(self.data(),[self,data]() {
          if (!self) {return;}
          if (!self->pending_) {
            QSignalBlocker a(self->stop_),b(self->light_),c(self->color_);
            self->stop_->setChecked(data["stop_present"].toBool());
            self->light_->setChecked(data["light_present"].toBool());
            self->color_->setCurrentIndex(data["color"].toString()=="green" ? 1:0);
          }
          self->status_->setText(data["status"].toString());
        },Qt::QueuedConnection);
      });
    state_sub_=node_->create_subscription<std_msgs::msg::String>("/traffic/state",qos,
      [self](std_msgs::msg::String::ConstSharedPtr msg) {
        auto data=QJsonDocument::fromJson(QByteArray::fromStdString(msg->data)).object();
        if (!self) {return;}
        QMetaObject::invokeMethod(self.data(),[self,data]() {
          if (!self) {return;}
          QString value=data["stop_required"].toBool()?"HOLD":"RUN";
          if(data["stop_sign"].toBool()) {value+=" | STOP";}
          if(data["waiting_green"].toBool()) {value+=" | WAIT GREEN";}
          if(data["vision_fault"].toBool()) {value+=" | CAMERA NOT READY";}
          if(data["scan_fault"].toBool()) {value+=" | FILTER NOT READY";}
          self->state_->setText(value);
        },Qt::QueuedConnection);
      });
    QTimer::singleShot(1800,this,[this]() {
      auto * frame=qobject_cast<QMainWindow *>(window());
      if (!frame) {return;}
      for(auto * dock:frame->findChildren<QDockWidget *>()) {
        if(dock->windowTitle()=="Front Camera") {
          dock->setMinimumHeight(150);frame->resizeDocks({dock},{150},Qt::Vertical);
        }
      }
    });
  }
private:
  using Client = rclcpp::Client<std_srvs::srv::SetBool>;
  void request(Client::SharedPtr client,bool value)
  {
    if (!client || !client->service_is_ready() || pending_) {return;}
    pending_=true;status_->setText("Updating physical scene...");
    auto message=std::make_shared<std_srvs::srv::SetBool::Request>();message->data=value;
    QPointer<TrafficTestPanel> self(this);
    client->async_send_request(message,[self](Client::SharedFuture future) {
      QString message;
      try {message=QString::fromStdString(future.get()->message);}
      catch(const std::exception & error) {message=error.what();}
      if (!self) {return;}
      QMetaObject::invokeMethod(self.data(),[self,message]() {
        if (self) {self->pending_=false;self->status_->setText(message);}
      },Qt::QueuedConnection);
    });
  }
  bool pending_{false};
  bool resetting_{false},reset_available_{false};
  QPushButton * reset_;
  QCheckBox * stop_;QCheckBox * light_;QComboBox * color_;QLabel * state_;QLabel * status_;
  rclcpp::Node::SharedPtr node_;
  Client::SharedPtr stop_client_,light_client_,color_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr scene_sub_,state_sub_,session_sub_;
};
}
PLUGINLIB_EXPORT_CLASS(tony_slam::TrafficTestPanel,rviz_common::Panel)
PLUGINLIB_EXPORT_CLASS(tony_slam::PlaceStopTool,rviz_common::Tool)
PLUGINLIB_EXPORT_CLASS(tony_slam::PlaceLightTool,rviz_common::Tool)
