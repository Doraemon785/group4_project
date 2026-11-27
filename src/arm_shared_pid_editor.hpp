#pragma once

#include <array>
#include <chrono>
#include <future>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPointer>
#include <QPushButton>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace tony_slam {
class ArmSharedPidEditor : public QWidget {
  using Apply = rcl_interfaces::srv::SetParametersAtomically;
public:
  explicit ArmSharedPidEditor(QWidget *parent) : QWidget(parent) {
    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    auto *row = new QHBoxLayout;
    layout->addLayout(row);
    row->addWidget(new QLabel("四轴位置 PID"));
    for (size_t i=0; i<keys_.size(); ++i) {
      row->addWidget(new QLabel(keys_[i].toUpper()));
      edits_[i].setRange(0, 16383);
      row->addWidget(&edits_[i]);
    }
    row->addWidget(&apply_);
    layout->addWidget(&status_);
    enable(false);
    connect(&apply_, &QPushButton::clicked, this, [this]{ save(); });
    connect(&poll_, &QTimer::timeout, this, [this]{ checkReply(); });
  }

  void initialize(const rclcpp::Node::SharedPtr &node) {
    client_ = node->create_client<Apply>("/arm_position_pid/set_parameters_atomically");
    QPointer<ArmSharedPidEditor> self(this);
    sub_ = node->create_subscription<std_msgs::msg::String>("/arm_debug/position_pid",
      rclcpp::QoS(1).transient_local(), [self](std_msgs::msg::String::ConstSharedPtr msg){
        const auto record = QJsonDocument::fromJson(QByteArray::fromStdString(msg->data)).object();
        if (self) QMetaObject::invokeMethod(self.data(), [self,record]{
          if (self) self->display(record);
        }, Qt::QueuedConnection);
      });
  }

private:
  void enable(bool enabled) {
    apply_.setEnabled(enabled);
    for (auto &edit : edits_) edit.setEnabled(enabled);
  }
  void display(const QJsonObject &record) {
    const auto arm = record.value("arm").toObject();
    std::array<int,3> saved;
    for (size_t i=0; i<keys_.size(); ++i) {
      saved[i]=arm.value(keys_[i]).toInt(-1);
      if (saved[i]<0) return;
    }
    // Keep unsaved edits visible while the robot publishes readbacks.
    if (!initialized_) {
      for (size_t i=0; i<keys_.size(); ++i) edits_[i].setValue(saved[i]);
      initialized_=true;
      enable(true);
    }
    status_.setText(QString("机器人已保存 %1 / %2 / %3　%4")
      .arg(saved[0]).arg(saved[1]).arg(saved[2]).arg(record.value("status").toString()));
  }
  void save() {
    if (!client_->service_is_ready()) { status_.setText("机器人设置服务未连接"); return; }
    auto request = std::make_shared<Apply::Request>();
    for (size_t i=0; i<keys_.size(); ++i)
      request->parameters.push_back(rclcpp::Parameter(keys_[i].toStdString(),
        static_cast<int64_t>(edits_[i].value())).to_parameter_msg());
    try {
      auto call=client_->async_send_request(request);
      request_id_=call.request_id;
      future_=call.share();
      deadline_=std::chrono::steady_clock::now()+std::chrono::seconds(10);
      enable(false);
      poll_.start(100);
    } catch (const std::exception &ex) { status_.setText(QString::fromUtf8(ex.what())); }
  }
  void checkReply() {
    if (future_.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
      if (std::chrono::steady_clock::now()<deadline_) return;
      client_->remove_pending_request(request_id_);
      status_.setText("保存请求未应答，请核对机器人已保存的值");
    } else {
      try {
        auto result=future_.get()->result;
        status_.setText(result.successful ? "已保存，等待读回" : QString::fromStdString(result.reason));
      } catch (const std::exception &ex) { status_.setText(QString::fromUtf8(ex.what())); }
    }
    poll_.stop();
    enable(true);
  }
  const std::array<QString,3> keys_{"p","i","d"};
  std::array<QSpinBox,3> edits_;
  QPushButton apply_{"保存并应用"};
  QLabel status_{"等待机器人 PID 设置"};
  QTimer poll_;
  bool initialized_{false};
  int64_t request_id_{};
  std::chrono::steady_clock::time_point deadline_;
  rclcpp::Client<Apply>::SharedPtr client_;
  rclcpp::Client<Apply>::SharedFuture future_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};
}  // namespace tony_slam
