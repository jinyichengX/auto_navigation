#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

// TARE 输出 geometry_msgs/PointStamped，offboard_control 订阅 PoseStamped。
// 只做消息类型转换，不改变位置数值。
class WaypointToTargetBridge : public rclcpp::Node
{
public:
  WaypointToTargetBridge()
  : Node("waypoint_to_target_bridge")
  {
    pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("target_pose", 10);
    sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
        "way_point", 10,
        [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
          geometry_msgs::msg::PoseStamped target;
          target.header = msg->header;
          target.pose.position = msg->point;
          target.pose.orientation.w = 1.0;
          pub_->publish(target);
        });
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WaypointToTargetBridge>());
  rclcpp::shutdown();
  return 0;
}
