#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "truckbot_msgs/msg/heartbeat.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <sensor_msgs/msg/joy.hpp>
#include "std_msgs/msg/float32.hpp"
#include <tf2_ros/transform_broadcaster.h>
#include "EKF.h"

class EKFMiddleware : public rclcpp::Node {
  public:
      EKFMiddleware() : Node("ekf")
      {
            state = std::make_shared<EKF>(Vector3d::Zero(), MatrixXd::Identity(3, 3) * 1e-3,
                this->declare_parameter<double>("alpha_1", 0.01),
                this->declare_parameter<double>("alpha_2", 0.01),
                this->declare_parameter<double>("alpha_3", 0.01),
                this->declare_parameter<double>("alpha_4", 0.01));
            heartbeat_pub_ = this->create_publisher<truckbot_msgs::msg::Heartbeat>("/health/heartbeat", 10);
            heartbeat_timer_ = this->create_wall_timer(
                std::chrono::seconds(1), std::bind(&EKFMiddleware::heartbeat_callback, this));
            odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
              "/odom", 10, std::bind(&EKFMiddleware::odomCallback, this, std::placeholders::_1));
            imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
              "/imu", 10, std::bind(&EKFMiddleware::imuCallback, this, std::placeholders::_1));
            ekf_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/ekf/odometry", 10);
            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
            prevTime = std::chrono::duration<double>(
                std::chrono::system_clock::now().time_since_epoch()
            ).count();
          }

    private:
        void heartbeat_callback()
        {
          auto heartbeat = truckbot_msgs::msg::Heartbeat();
          heartbeat.stamp = this->now();
          heartbeat.node_name = this->get_name();
          heartbeat.state = health_state_;
          heartbeat.detail = health_detail_;
          heartbeat_pub_->publish(heartbeat);
        }

        void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
        {
          latest_w_imu_ = msg->angular_velocity.z;
        }

        void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
        {
          double v_t = msg->twist.twist.linear.x;
          double w_t = latest_w_imu_;
          double curTime = std::chrono::duration<double>(
                std::chrono::system_clock::now().time_since_epoch()
            ).count();
          double dt = curTime - prevTime;
          prevTime = curTime;
          state->ekf_loop(state->x, v_t, w_t, dt);
          if (!state->x.allFinite()) {
            health_state_ = truckbot_msgs::msg::Heartbeat::FAILED;
            health_detail_ = "ekf state is not finite";
          } else {
            health_state_ = truckbot_msgs::msg::Heartbeat::GOOD;
            health_detail_ = "";
          }

          double yaw = state->x[2];

          // Broadcast odom -> base_link transform
          geometry_msgs::msg::TransformStamped tf_msg;
          tf_msg.header.stamp = this->now();
          tf_msg.header.frame_id = "odom";
          tf_msg.child_frame_id = "base_link";
          tf_msg.transform.translation.x = state->x[0];
          tf_msg.transform.translation.y = state->x[1];
          tf_msg.transform.translation.z = 0.0;
          tf_msg.transform.rotation.x = 0.0;
          tf_msg.transform.rotation.y = 0.0;
          tf_msg.transform.rotation.z = sin(yaw * 0.5);
          tf_msg.transform.rotation.w = cos(yaw * 0.5);
          tf_broadcaster_->sendTransform(tf_msg);

          // Publish the full state with covariance so downstream nodes can
          // consume P. 
          //TODO: particle filter should weight its map->odom
          // corrections by this covariance (on hold).
          auto odom_msg = nav_msgs::msg::Odometry();
          odom_msg.header.stamp = this->now();
          odom_msg.header.frame_id = "odom";
          odom_msg.child_frame_id = "base_link";
          odom_msg.pose.pose.position.x = state->x[0];
          odom_msg.pose.pose.position.y = state->x[1];
          odom_msg.pose.pose.orientation.z = sin(yaw * 0.5);
          odom_msg.pose.pose.orientation.w = cos(yaw * 0.5);
          // P is 3x3 over [x, y, yaw]; map onto the 6x6 row-major pose
          // covariance with x->0, y->1, yaw->5.
          const int pose_index[3] = {0, 1, 5};
          for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
              odom_msg.pose.covariance[6 * pose_index[i] + pose_index[j]] = state->P(i, j);
            }
          }
          odom_msg.twist.twist.linear.x = v_t;
          odom_msg.twist.twist.angular.z = w_t;
          ekf_odom_pub_->publish(odom_msg);

          RCLCPP_DEBUG(this->get_logger(), "X: %f, Y: %f, yaw: %f", state->x[0], state->x[1], yaw * 180.0 / M_PI);
        }

        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
        std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
        std::shared_ptr<EKF> state;
        double prevTime;
        rclcpp::TimerBase::SharedPtr heartbeat_timer_;
        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr ekf_odom_pub_;
        rclcpp::Publisher<truckbot_msgs::msg::Heartbeat>::SharedPtr heartbeat_pub_;
        uint8_t health_state_ = truckbot_msgs::msg::Heartbeat::INIT;
        std::string health_detail_;
        double latest_w_imu_ = 0.0;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    spdlog::set_level(spdlog::level::info);
    rclcpp::spin(std::make_shared<EKFMiddleware>());
    rclcpp::shutdown();
    return 0;
  }
