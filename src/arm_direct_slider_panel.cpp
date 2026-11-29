#include "arm_shared_pid_editor.hpp"
#include <array>
#include <cmath>
#include <QHBoxLayout>
#include <QTimer>
#include <QJsonDocument>
#include <QJsonObject>
#include <chrono>
#include <QComboBox>
#include <QPushButton>
#include <QShortcut>
#include <QMainWindow>
#include <QToolBar>
#include <rviz_common/window_manager_interface.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <QLabel>
#include <QPointer>
#include <QSignalBlocker>
#include <QSlider>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <interbotix_xs_msgs/msg/joint_single_command.hpp>

namespace tony_slam {
class ArmDirectSliderPanel : public rviz_common::Panel {
public:
 explicit ArmDirectSliderPanel(QWidget *parent=nullptr) : Panel(parent) {
  auto *layout=new QVBoxLayout(this);
  auto *mode_row=new QHBoxLayout;mode_row->addWidget(new QLabel(QString::fromUtf8("控制方式")));mode_box_=new QComboBox;mode_box_->addItem(QString::fromUtf8("MoveIt 规划执行"));mode_box_->addItem(QString::fromUtf8("直接拖动舵机"));mode_row->addWidget(mode_box_);refresh_=new QPushButton(QString::fromUtf8("刷新机械臂 (Ctrl+R)"));mode_row->addWidget(refresh_);layout->addLayout(mode_row);
  status_=new QLabel(QString::fromUtf8("等待控制服务"));status_->setWordWrap(true);layout->addWidget(status_);
  voltage_=new QLabel(QString::fromUtf8("舵机电压：等待数据"));voltage_->setWordWrap(true);layout->addWidget(voltage_);
  pid_=new ArmSharedPidEditor(this);layout->addWidget(pid_);
  auto *voltage_timer=new QTimer(this);connect(voltage_timer,&QTimer::timeout,this,[this]{if(std::chrono::steady_clock::now()-voltage_at_>std::chrono::seconds(4))voltage_->setText(QString::fromUtf8("舵机电压：数据超时"));});voltage_timer->start(1000);
  connect(mode_box_,QOverload<int>::of(&QComboBox::activated),this,[this](int value){setMode(value==1);});
  connect(refresh_,&QPushButton::clicked,this,[this]{refresh();});auto *shortcut=new QShortcut(QKeySequence("Ctrl+R"),this);connect(shortcut,&QShortcut::activated,this,[this]{refresh();});
  auto *hint=new QLabel(QString::fromUtf8("拖动滑条直接发送单关节位置（度）。\n滑条初始值取实测位置；右侧显示实时反馈。"));
  hint->setWordWrap(true);layout->addWidget(hint);
  const std::array<int,4> lo={-1799,-1109,-1209,-999},hi={1799,1069,919,1229};
  for(int i=0;i<4;i++) {
   auto *row=new QHBoxLayout;auto *name=new QLabel(names_[i]);sliders_[i]=new QSlider(Qt::Horizontal);
   sliders_[i]->setRange(lo[i],hi[i]);sliders_[i]->setEnabled(false);target_[i]=new QLabel(QString::fromUtf8("滑条 —"));actual_[i]=new QLabel(QString::fromUtf8("实测 —"));
   row->addWidget(name);row->addWidget(sliders_[i],1);row->addWidget(target_[i]);row->addWidget(actual_[i]);layout->addLayout(row);
   connect(sliders_[i],&QSlider::sliderMoved,this,[this,i](int v){
    target_[i]->setText(QString::fromUtf8("滑条 ")+QString::number(v/10.0,'f',1)+QString::fromUtf8("°"));
    if(pub_){interbotix_xs_msgs::msg::JointSingleCommand msg;msg.name=names_[i].toStdString();msg.cmd=v*3.141592653589793/1800.0;pub_->publish(msg);}
   });
  }
  layout->addStretch();
 }
 void onInitialize() override {
  node_=getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  auto *frame = qobject_cast<QMainWindow *>(getDisplayContext()->getWindowManager()->getParentWindow());
  if (frame) {
    auto *toolbar = new QToolBar(QString::fromUtf8("机械臂"), frame);
    toolbar->setObjectName("ArmDebugToolbar");
    frame->addToolBar(Qt::TopToolBarArea, toolbar);
    auto *action = toolbar->addAction(QString::fromUtf8("复位机械臂"));
    action->setToolTip(QString::fromUtf8("托稳机械臂后点击，刷新轨迹控制后端并核对舵机持位"));
    connect(action, &QAction::triggered, refresh_, &QPushButton::click);
    connect(this, &QObject::destroyed, toolbar, &QObject::deleteLater);
  }
  pid_->initialize(node_);
  mode_client_=node_->create_client<std_srvs::srv::SetBool>("/arm_debug/set_direct");
  refresh_client_=node_->create_client<std_srvs::srv::Trigger>("/arm_debug/refresh");
  QPointer<ArmDirectSliderPanel> mode_self(this);
  voltage_sub_=node_->create_subscription<std_msgs::msg::String>("/arm_debug/voltage",rclcpp::QoS(1).transient_local(),[mode_self](std_msgs::msg::String::ConstSharedPtr m){
   auto doc=QJsonDocument::fromJson(QByteArray::fromStdString(m->data));auto object=doc.object();if(!mode_self || object.isEmpty())return;
   QMetaObject::invokeMethod(mode_self.data(),[mode_self,object]{if(!mode_self)return;mode_self->voltage_at_=std::chrono::steady_clock::now();const auto status=object["status"].toString();const auto volts=object["voltages"].toObject();QString text=QString::fromUtf8("舵机电压：");if(status=="ok" || status=="partial"){const QStringList names={"waist","shoulder","elbow","wrist_angle"};for(const auto &name:names){text+=name+" "+(volts[name].isDouble()?QString::number(volts[name].toDouble(),'f',1):QString("--"))+" V   ";}if(status=="partial")text+=QString::fromUtf8("（部分不可用）");}else{text+=QString::fromUtf8("不可用（")+status+QString::fromUtf8("） ")+object["detail"].toString();}mode_self->voltage_->setText(text);},Qt::QueuedConnection);
  });
  mode_sub_=node_->create_subscription<std_msgs::msg::String>("/arm_debug/mode",rclcpp::QoS(1).transient_local(),[mode_self](std_msgs::msg::String::ConstSharedPtr m){
   if(mode_self)QMetaObject::invokeMethod(mode_self.data(),[mode_self,mode=QString::fromStdString(m->data)]{auto *panel=mode_self.data();if(!panel)return;QSignalBlocker blocker(panel->mode_box_);if(mode=="direct")panel->mode_box_->setCurrentIndex(1);else if(mode=="moveit")panel->mode_box_->setCurrentIndex(0);if(mode!=panel->last_mode_){if(mode=="direct")panel->initialized_.fill(false);panel->last_mode_=mode;panel->status_->setText(QString::fromUtf8("当前：")+mode);}for(auto *slider:panel->sliders_)slider->setEnabled(mode=="direct");},Qt::QueuedConnection);
  });
  pub_=node_->create_publisher<interbotix_xs_msgs::msg::JointSingleCommand>("/px100/commands/joint_single",10);
  QPointer<ArmDirectSliderPanel> self(this);
  sub_=node_->create_subscription<sensor_msgs::msg::JointState>("/px100/joint_states",10,[self](sensor_msgs::msg::JointState::ConstSharedPtr m){
   if(!self)return;
   for(size_t k=0;k<m->name.size() && k<m->position.size();++k) {
    if(!std::isfinite(m->position[k]))continue;
    for(int i=0;i<4;++i) if(m->name[k]==self->names_[i].toStdString()) {
     const double value=m->position[k]*180.0/3.141592653589793;
     QMetaObject::invokeMethod(self.data(),[self,i,value]{if(!self)return;
      self->actual_[i]->setText(QString::fromUtf8("实测 ")+QString::number(value,'f',1)+QString::fromUtf8("°"));
      if(!self->initialized_[i]) {QSignalBlocker b(self->sliders_[i]);self->sliders_[i]->setValue(std::lround(value*10));self->target_[i]->setText(QString::fromUtf8("滑条 ")+QString::number(value,'f',1)+QString::fromUtf8("°"));self->initialized_[i]=true;}
     },Qt::QueuedConnection);
    }
   }
  });
 }
private:
 void setMode(bool direct){
  if(!mode_client_ || !mode_client_->service_is_ready()){status_->setText(QString::fromUtf8("控制服务未连接"));return;}
  mode_box_->setEnabled(false);auto req=std::make_shared<std_srvs::srv::SetBool::Request>();req->data=direct;QPointer<ArmDirectSliderPanel> self(this);
  mode_client_->async_send_request(req,[self](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture f){try{auto r=f.get();if(self)QMetaObject::invokeMethod(self.data(),[self,msg=QString::fromStdString(r->message)]{if(self){self->mode_box_->setEnabled(true);self->status_->setText(msg);}},Qt::QueuedConnection);}catch(...){if(self)QMetaObject::invokeMethod(self.data(),[self]{if(self){self->mode_box_->setEnabled(true);self->status_->setText(QString::fromUtf8("模式切换失败"));}},Qt::QueuedConnection);}});
 }
 void refresh(){
  if(!refresh_client_ || !refresh_client_->service_is_ready()){status_->setText(QString::fromUtf8("刷新服务未连接"));return;}
  refresh_->setEnabled(false);mode_box_->setEnabled(false);auto req=std::make_shared<std_srvs::srv::Trigger::Request>();QPointer<ArmDirectSliderPanel> self(this);
  refresh_client_->async_send_request(req,[self](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f){try{auto r=f.get();if(self)QMetaObject::invokeMethod(self.data(),[self,msg=QString::fromStdString(r->message)]{if(self){self->refresh_->setEnabled(true);self->mode_box_->setEnabled(true);self->status_->setText(msg);}},Qt::QueuedConnection);}catch(...){if(self)QMetaObject::invokeMethod(self.data(),[self]{if(self){self->refresh_->setEnabled(true);self->mode_box_->setEnabled(true);self->status_->setText(QString::fromUtf8("刷新失败"));}},Qt::QueuedConnection);}});
 }
 ArmSharedPidEditor *pid_;
 QComboBox *mode_box_;QPushButton *refresh_;QLabel *status_;QLabel *voltage_;QString last_mode_;std::chrono::steady_clock::time_point voltage_at_{};
 rclcpp::Subscription<std_msgs::msg::String>::SharedPtr voltage_sub_;
 rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr mode_client_;rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr refresh_client_;rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
 const std::array<QString,4> names_={"waist","shoulder","elbow","wrist_angle"};
 std::array<QSlider*,4> sliders_{};std::array<QLabel*,4> target_{},actual_{};std::array<bool,4> initialized_{};
 rclcpp::Node::SharedPtr node_;
 rclcpp::Publisher<interbotix_xs_msgs::msg::JointSingleCommand>::SharedPtr pub_;
 rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
};
}
PLUGINLIB_EXPORT_CLASS(tony_slam::ArmDirectSliderPanel,rviz_common::Panel)
