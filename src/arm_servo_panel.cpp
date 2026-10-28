#include <QCheckBox>
#include <QComboBox>
#include <QLabel>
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
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace tony_slam
{
class ArmServoPanel : public rviz_common::Panel
{
public:
  explicit ArmServoPanel(QWidget* parent=nullptr) : Panel(parent)
  {
    auto* layout=new QVBoxLayout(this);
    enabled_=new QCheckBox(QString::fromUtf8("启用 Servo（Mock 实时跟随）"));
    names_=new QComboBox; names_->setEditable(true); names_->setPlaceholderText(QString::fromUtf8("输入位姿名称"));
    save_=new QPushButton(QString::fromUtf8("保存当前位姿"));
    status_=new QLabel(QString::fromUtf8("等待 Servo 服务")); status_->setWordWrap(true);
    layout->addWidget(enabled_);
    auto* hint=new QLabel(QString::fromUtf8("先用 Plan/Execute 到 ready，再启用。\n选择 arm + Interact，拖动末端球。\n松开鼠标停止；关闭后恢复规划控制。\n保存的是实际反馈，不是目标影子。"));
    hint->setWordWrap(true); layout->addWidget(hint);
    layout->addWidget(names_); layout->addWidget(save_); layout->addWidget(status_);
    connect(enabled_,&QCheckBox::clicked,this,[this](bool value) {
      if (!client_ || !client_->service_is_ready()) { enabled_->setChecked(false); return; }
      pending_=true; enabled_->setEnabled(false);
      auto req=std::make_shared<std_srvs::srv::SetBool::Request>(); req->data=value;
      QPointer<ArmServoPanel> self(this);
      client_->async_send_request(req,[self](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
        bool ok=false;QString message;
        try { auto r=future.get();ok=r->success;message=QString::fromStdString(r->message); }
        catch(const std::exception& e) { message=e.what(); }
        if (!self) return;
        QMetaObject::invokeMethod(self.data(),[self,ok,message] {
          if (!self) return;
          self->pending_=false;self->status_->setText(message);
          if (!ok) {QSignalBlocker block(self->enabled_);self->enabled_->setChecked(self->active_);}
        },Qt::QueuedConnection);
      });
    });
    connect(save_,&QPushButton::clicked,this,[this] {
      if (save_pub_) {std_msgs::msg::String m;m.data=names_->currentText().trimmed().toStdString();save_pub_->publish(m);}
    });
    auto* timer=new QTimer(this);
    connect(timer,&QTimer::timeout,this,[this] {
      bool ready=client_ && client_->service_is_ready();
      enabled_->setEnabled(ready && !pending_);save_->setEnabled(ready);
      if (heartbeat_) heartbeat_->publish(std_msgs::msg::Empty());
    });timer->start(100);
  }

  void onInitialize() override
  {
    node_=getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
    client_=node_->create_client<std_srvs::srv::SetBool>("/arm_servo/set_enabled");
    heartbeat_=node_->create_publisher<std_msgs::msg::Empty>("/arm_servo/heartbeat",1);
    save_pub_=node_->create_publisher<std_msgs::msg::String>("/arm_servo/save_pose",1);
    QPointer<ArmServoPanel> self(this);auto qos=rclcpp::QoS(1).transient_local();
    enabled_sub_=node_->create_subscription<std_msgs::msg::Bool>("/arm_servo/enabled",qos,
      [self](std_msgs::msg::Bool::ConstSharedPtr msg) {
        if (!self) return;
        QMetaObject::invokeMethod(self.data(),[self,value=msg->data] {
          if (!self) return;
          self->active_=value;QSignalBlocker block(self->enabled_);self->enabled_->setChecked(value);
        },Qt::QueuedConnection);
      });
    message_sub_=node_->create_subscription<std_msgs::msg::String>("/arm_servo/message",qos,
      [self](std_msgs::msg::String::ConstSharedPtr msg) {
        if (self) QMetaObject::invokeMethod(self.data(),[self,text=QString::fromStdString(msg->data)] {
          if (self) self->status_->setText(text);
        },Qt::QueuedConnection);
      });
    names_sub_=node_->create_subscription<std_msgs::msg::String>("/arm_servo/saved_poses",qos,
      [self](std_msgs::msg::String::ConstSharedPtr msg) {
        if (self) QMetaObject::invokeMethod(self.data(),[self,text=QString::fromStdString(msg->data)] {
          if (!self) return;
          const auto current=self->names_->currentText();self->names_->clear();
          self->names_->addItems(text.split('\n',Qt::SkipEmptyParts));self->names_->setEditText(current);
        },Qt::QueuedConnection);
      });
  }
private:
  QCheckBox* enabled_;QComboBox* names_;QPushButton* save_;QLabel* status_;
  bool pending_=false,active_=false;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr client_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr heartbeat_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr save_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enabled_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr message_sub_,names_sub_;
};
}
PLUGINLIB_EXPORT_CLASS(tony_slam::ArmServoPanel,rviz_common::Panel)
