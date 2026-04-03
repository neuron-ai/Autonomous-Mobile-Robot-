#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <vector>

class StaticSensorTF : public rclcpp::Node
{
public:
  StaticSensorTF() : Node("static_sensor_tf")
  {
    broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    publish_tfs();

    RCLCPP_INFO(this->get_logger(), "✅ Static sensor TFs published correctly");
  }

private:
  void publish_tfs()
  {
    std::vector<geometry_msgs::msg::TransformStamped> tfs;

    // ---------------- COMMON ROTATION (IDENTITY) ----------------
    const double qx = 0.0;
    const double qy = 0.0;
    const double qz = 0.0;
    const double qw = 1.0;

    // ---------------- IMU TF ----------------
    geometry_msgs::msg::TransformStamped imu_tf;
    imu_tf.header.stamp = rclcpp::Time(0);
    imu_tf.header.frame_id = "base_link";
    imu_tf.child_frame_id = "imu_link";

    imu_tf.transform.translation.x = 0.0;
    imu_tf.transform.translation.y = 0.0;
    imu_tf.transform.translation.z = 0.107;

    imu_tf.transform.rotation.x = qx;
    imu_tf.transform.rotation.y = qy;
    imu_tf.transform.rotation.z = qz;
    imu_tf.transform.rotation.w = qw;

    tfs.push_back(imu_tf);

    // ---------------- LIDAR TF ----------------
    geometry_msgs::msg::TransformStamped laser_tf;
    laser_tf.header.stamp = rclcpp::Time(0);
    laser_tf.header.frame_id = "base_link";
    laser_tf.child_frame_id = "laser";

    laser_tf.transform.translation.x = 0.0;
    laser_tf.transform.translation.y = 0.0;
    laser_tf.transform.translation.z = 0.155;

    laser_tf.transform.rotation.x = qx;
    laser_tf.transform.rotation.y = qy;
    laser_tf.transform.rotation.z = qz;
    laser_tf.transform.rotation.w = qw;

    tfs.push_back(laser_tf);

    // ---------------- CAMERA TF ----------------
    geometry_msgs::msg::TransformStamped cam_tf;
    cam_tf.header.stamp = rclcpp::Time(0);
    cam_tf.header.frame_id = "base_link";
    cam_tf.child_frame_id = "camera_link";

    cam_tf.transform.translation.x = 0.0;
    cam_tf.transform.translation.y = 0.0;
    cam_tf.transform.translation.z = 0.20;

    cam_tf.transform.rotation.x = qx;
    cam_tf.transform.rotation.y = qy;
    cam_tf.transform.rotation.z = qz;
    cam_tf.transform.rotation.w = qw;

    tfs.push_back(cam_tf);

    // ---------------- SEND ALL ----------------
    broadcaster_->sendTransform(tfs);
  }

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
};

// ---------------- MAIN ----------------
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StaticSensorTF>());
  rclcpp::shutdown();
  return 0;
}