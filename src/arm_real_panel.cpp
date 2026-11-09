#include <QCheckBox>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <QTimer>
#include <QPointer>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QHeaderView>
#include <QJsonArray>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <QJsonDocument>
#include <QJsonObject>
#include <std_srvs/srv/set_bool.hpp>
namespace tony_slam {
class RealArmPanel:public rviz_common::Panel {
public:
 RealArmPanel(QWidget* parent=nullptr):Panel(parent){
  auto* layout=new QVBoxLayout(this);enabled_=new QCheckBox(QString::fromUtf8("允许真实机械臂执行"));
  wrist_=new QCheckBox(QString::fromUtf8("腕单关节模式（规划组选择 wrist_test）"));
  auto* hint=new QLabel(QString::fromUtf8("整臂模式：规划组 arm；腕模式：wrist_test。\n先取消执行许可，再切模式；切换后重新规划。\nJoints 修改目标，Plan / Execute 执行。\n取消不等于已停稳；夹爪只读，底盘不接入。"));hint->setWordWrap(true);
  stop_=new QPushButton(QString::fromUtf8("取消运动并检查持位"));status_=new QLabel(QString::fromUtf8("等待真机连接"));status_->setWordWrap(true);
  table_=new QTableWidget(4,7);table_->setHorizontalHeaderLabels({QString::fromUtf8("关节"),QString::fromUtf8("已接收目标°"),QString::fromUtf8("参考°"),QString::fromUtf8("ROS命令°"),QString::fromUtf8("实测°"),QString::fromUtf8("误差°"),QString::fromUtf8("设备目标ticks")});
  table_->setEditTriggers(QAbstractItemView::NoEditTriggers);table_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  layout->addWidget(enabled_);layout->addWidget(wrist_);layout->addWidget(hint);layout->addWidget(stop_);layout->addWidget(status_);layout->addWidget(table_);
  connect(enabled_,&QCheckBox::clicked,this,[this](bool value){set(value);});
  connect(wrist_,&QCheckBox::clicked,this,[this](bool value){set(value,true);});
  connect(stop_,&QPushButton::clicked,this,[this]{set(false);});
  auto* timer=new QTimer(this);connect(timer,&QTimer::timeout,this,[this]{
   if(heartbeat_)heartbeat_->publish(std_msgs::msg::Empty());
   const bool ready=client_&&client_->service_is_ready();enabled_->setEnabled(ready&&!pending_);stop_->setEnabled(ready);
   wrist_->setEnabled(ready&&!pending_&&!enabled_->isChecked());
  });timer->start(100);
 }
 void onInitialize() override{
  node_=getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  client_=node_->create_client<std_srvs::srv::SetBool>("/arm_real/set_enabled");
  mode_client_=node_->create_client<std_srvs::srv::SetBool>("/arm_real/set_wrist_mode");
  heartbeat_=node_->create_publisher<std_msgs::msg::Empty>("/arm_real/heartbeat",1);
  QPointer<RealArmPanel> self(this);
  state_=node_->create_subscription<std_msgs::msg::Bool>("/arm_real/enabled",rclcpp::QoS(1).transient_local(),[self](std_msgs::msg::Bool::ConstSharedPtr m){
   if(self)QMetaObject::invokeMethod(self.data(),[self,value=m->data]{if(self){QSignalBlocker b(self->enabled_);self->enabled_->setChecked(value);}},Qt::QueuedConnection);
  });
  status_sub_=node_->create_subscription<std_msgs::msg::String>("/arm_real/status",rclcpp::QoS(1).transient_local(),[self](std_msgs::msg::String::ConstSharedPtr m){
   const auto object=QJsonDocument::fromJson(QByteArray::fromStdString(m->data)).object();
   const auto text=object["state"].toString()+"\n"+object["reason"].toString()+QString::fromUtf8(object["stationary_observed"].toBool()?"\n反馈：已观测到静止":"\n反馈：尚未确认静止")+"\n"+object["hold_error"].toString()+QString::fromUtf8("\nROS命令是发布值，设备ticks是独立读回。\n反馈年龄：")+QString::number(object["feedback_age"].toDouble(-1),'f',2)+QString::fromUtf8(" s；寄存器年龄：")+QString::number(object["register_age"].toDouble(-1),'f',2)+" s\n"+object["last_change"].toObject()["reason"].toString();
   if(self)QMetaObject::invokeMethod(self.data(),[self,text,object]{if(self){
    self->status_->setText(text);QSignalBlocker block(self->wrist_);self->wrist_->setChecked(object["mode"].toString()=="wrist");
    const auto actual=object["feedback"].toObject(),cmd=object["last_published_command"].toObject(),ref=object["reference"].toObject(),ticks=object["device_goal_ticks"].toObject();
    const auto plan=object["last_plan"].toObject();const auto names=plan["joints"].toArray(),targets=plan["target"].toArray();
    const QStringList joints={"waist","shoulder","elbow","wrist_angle"};
    for(int row=0;row<4;++row){const auto n=joints[row];QString target="—";
     for(int j=0;j<names.size()&&j<targets.size();++j)if(names[j].toString()==n)target=QString::number(targets[j].toDouble()*180.0/3.141592653589793,'f',2);
     auto angle=[&n](const QJsonObject& o){return o[n].isDouble()?QString::number(o[n].toDouble()*180.0/3.141592653589793,'f',2):QString("—");};
     const auto error=cmd[n].isDouble()&&actual[n].isDouble()?QString::number((cmd[n].toDouble()-actual[n].toDouble())*180.0/3.141592653589793,'f',2):QString("—");
     const QStringList values={n,target,angle(ref),angle(cmd),angle(actual),error,ticks[n].isDouble()?QString::number(ticks[n].toInt()):QString("—")};
     for(int col=0;col<values.size();++col)self->table_->setItem(row,col,new QTableWidgetItem(values[col]));
    }
   }},Qt::QueuedConnection);
  });
 }
private:
 void set(bool value,bool mode=false){
  auto client=mode?mode_client_:client_;
  if(!client||!client->service_is_ready())return;
  pending_=true;auto req=std::make_shared<std_srvs::srv::SetBool::Request>();req->data=value;QPointer<RealArmPanel> self(this);
  client->async_send_request(req,[self](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future){
   QString text;bool success=false;
   try{auto r=future.get();text=QString::fromStdString(r->message);success=r->success;}catch(const std::exception& e){text=e.what();}
   if(self)QMetaObject::invokeMethod(self.data(),[self,text,success]{if(self){self->pending_=false;self->status_->setText(text);if(!success){QSignalBlocker b(self->enabled_);self->enabled_->setChecked(false);}}},Qt::QueuedConnection);
  });
 }
 QCheckBox* enabled_;QCheckBox* wrist_;QTableWidget* table_;QLabel* status_;QPushButton* stop_;bool pending_=false;
 rclcpp::Node::SharedPtr node_;rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr client_;
 rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr mode_client_;
 rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr heartbeat_;
 rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr state_;
 rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
};
}
PLUGINLIB_EXPORT_CLASS(tony_slam::RealArmPanel,rviz_common::Panel)
