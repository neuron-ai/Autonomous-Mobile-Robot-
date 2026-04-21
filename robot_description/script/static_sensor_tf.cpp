#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <vector>

class StaticTFNode : public rclcpp::Node
{
public:
  StaticTFNode() : Node("robot_static_tf")
  {
    broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    publishTFs();

    RCLCPP_INFO(this->get_logger(), "✅ Robot TF tree published");
  }

private:
  void publishTFs()
  {
    std::vector<geometry_msgs::msg::TransformStamped> tfs;

    // ===== HELPER FUNCTION =====
    auto make_tf = [&](std::string parent, std::string child,
                       double x, double y, double z,
                       double qx, double qy, double qz, double qw)
    {
      geometry_msgs::msg::TransformStamped tf;

      tf.header.stamp = this->now();
      tf.header.frame_id = parent;
      tf.child_frame_id = child;

      tf.transform.translation.x = x;
      tf.transform.translation.y = y;
      tf.transform.translation.z = z;

      tf.transform.rotation.x = qx;
      tf.transform.rotation.y = qy;
      tf.transform.rotation.z = qz;
      tf.transform.rotation.w = qw;

      tfs.push_back(tf);
    };

    // ---------------- IMU ----------------
    make_tf("base_link", "imu_link",
            -0.067, 0.0, 0.179,
            0.0, 0.0, 0.0, 1.0);

    // ---------------- LIDAR ----------------
    // 🔥 FIX: 180° rotation around Z axis
    make_tf("base_link", "laser",
            0.2188, 0.0, 0.2048,
            0.0, 0.0, 1.0, 0.0);

    // ---------------- CAMERA ----------------
    make_tf("base_link", "camera_link",
            0.258, 0.0, 0.3745,
            0.0, 0.0, 0.0, 1.0);

    // ---------------- LEFT WHEEL ----------------
    make_tf("base_link", "left_wheel_link",
            -0.185, 0.255, 0.0475,
            0.0, 0.0, 0.0, 1.0);

    // ---------------- RIGHT WHEEL ----------------
    make_tf("base_link", "right_wheel_link",
            -0.185, -0.255, 0.0475,
            0.0, 0.0, 0.0, 1.0);

    // ===== SEND ALL =====
    broadcaster_->sendTransform(tfs);
  }

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
};

// ===== MAIN =====
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StaticTFNode>());
  rclcpp::shutdown();
  return 0;
}