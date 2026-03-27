#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <chrono>
#include <memory>

// Adafruit BNO08x
#include "Adafruit_BNO08x.h"

class BNO085Node : public rclcpp::Node
{
public:
  BNO085Node() : Node("bno085_imu")
  {
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);

    // Initialize sensor
    if (!bno08x.begin_I2C())
    {
      RCLCPP_FATAL(this->get_logger(), "Failed to find BNO085!");
      rclcpp::shutdown();
      return;
    }

    RCLCPP_INFO(this->get_logger(), "BNO085 connected!");

    // Enable sensor reports
    if (!bno08x.enableReport(SH2_ROTATION_VECTOR))
      RCLCPP_WARN(this->get_logger(), "Failed to enable rotation vector");

    if (!bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED))
      RCLCPP_WARN(this->get_logger(), "Failed to enable gyro");

    if (!bno08x.enableReport(SH2_LINEAR_ACCELERATION))
      RCLCPP_WARN(this->get_logger(), "Failed to enable linear accel");

    // Timer at 50 Hz
    timer_ = create_wall_timer(
      std::chrono::milliseconds(20),
      std::bind(&BNO085Node::publishIMU, this));
  }

private:
  void publishIMU()
  {
    sh2_SensorValue_t sensorValue;

    auto msg = sensor_msgs::msg::Imu();
    msg.header.stamp = now();
    msg.header.frame_id = "imu_link";

    bool has_orientation = false;
    bool has_gyro = false;
    bool has_accel = false;

    while (bno08x.getSensorEvent(&sensorValue))
    {
      switch (sensorValue.sensorId)
      {
        case SH2_ROTATION_VECTOR:
          msg.orientation.w = sensorValue.un.rotationVector.real;
          msg.orientation.x = sensorValue.un.rotationVector.i;
          msg.orientation.y = sensorValue.un.rotationVector.j;
          msg.orientation.z = sensorValue.un.rotationVector.k;
          has_orientation = true;
          break;

        case SH2_GYROSCOPE_CALIBRATED:
          msg.angular_velocity.x = sensorValue.un.gyroscope.x;
          msg.angular_velocity.y = sensorValue.un.gyroscope.y;
          msg.angular_velocity.z = sensorValue.un.gyroscope.z;
          has_gyro = true;
          break;

        case SH2_LINEAR_ACCELERATION:
          msg.linear_acceleration.x = sensorValue.un.linearAcceleration.x;
          msg.linear_acceleration.y = sensorValue.un.linearAcceleration.y;
          msg.linear_acceleration.z = sensorValue.un.linearAcceleration.z;
          has_accel = true;
          break;
      }
    }

    // Only publish if we got full data
    if (has_orientation && has_gyro && has_accel)
    {
      msg.orientation_covariance = {
        0.01, 0, 0,
        0, 0.01, 0,
        0, 0, 0.01
      };

      msg.angular_velocity_covariance = {
        0.02, 0, 0,
        0, 0.02, 0,
        0, 0, 0.02
      };

      msg.linear_acceleration_covariance = {
        0.1, 0, 0,
        0, 0.1, 0,
        0, 0, 0.1
      };

      imu_pub_->publish(msg);
    }
  }

  Adafruit_BNO08x bno08x;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// ---------------- MAIN ----------------
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BNO085Node>());
  rclcpp::shutdown();
  return 0;
}