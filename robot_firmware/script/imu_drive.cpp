#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <system_error>

// ---------------- BNO055 REGISTERS ----------------
#define BNO055_ADDR            0x28
#define BNO055_OPR_MODE        0x3D
#define BNO055_UNIT_SEL        0x3B
#define BNO055_SYS_TRIGGER     0x3F

// NDOF mode fuses Accel + Gyro + Mag for Absolute Heading
#define OPERATION_MODE_NDOF    0x0C 

#define QUATERNION_DATA_W_LSB   0x20
#define GYRO_DATA_X_LSB         0x14
#define LINEAR_ACCEL_DATA_X_LSB 0x28

class BNO055AbsoluteIMU : public rclcpp::Node
{
public:
  BNO055AbsoluteIMU() : Node("bno055_imu_node")
  {
    try {
      openI2C();
      initSensor();
      imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);

      // 50Hz Update Rate (Standard for AMRs)
      timer_ = create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&BNO055AbsoluteIMU::publishIMU, this));

      RCLCPP_INFO(get_logger(), "🚀 BNO055 Absolute Orientation Node Started (NDOF Mode)");
    } catch (...) {
      if (fd_ >= 0) {
        close(fd_);
      }
      throw;
    }
  }

  ~BNO055AbsoluteIMU() { if (fd_ >= 0) close(fd_); }

private:
  void openI2C()
  {
    fd_ = open("/dev/i2c-7", O_RDWR); // Adjust to your i2c bus
    if (fd_ < 0) {
      throw std::system_error(errno, std::generic_category(), "open /dev/i2c-7");
    }
    unsigned long functions = 0;
    if (ioctl(fd_, I2C_FUNCS, &functions) < 0) {
      throw std::system_error(errno, std::generic_category(), "I2C_FUNCS");
    }
    if (!(functions & I2C_FUNC_I2C)) {
      throw std::runtime_error("I2C adapter does not support combined I2C transfers");
    }
    if (ioctl(fd_, I2C_SLAVE, static_cast<unsigned long>(BNO055_ADDR)) < 0) {
      throw std::system_error(errno, std::generic_category(), "I2C_SLAVE 0x28");
    }
  }

  void writeByte(uint8_t reg, uint8_t val)
  {
    uint8_t buf[2] = {reg, val};
    if (write(fd_, buf, 2) != 2) RCLCPP_WARN(get_logger(), "I2C Write Failed");
  }

  bool readBytes(uint8_t reg, uint8_t *buf, uint16_t len)
  {
    i2c_msg requests[] = {
      {BNO055_ADDR, 0, 1, &reg},
      {BNO055_ADDR, I2C_M_RD, len, buf},
    };
    i2c_rdwr_ioctl_data transfer{requests, 2};
    const int completed = ioctl(fd_, I2C_RDWR, &transfer);
    if (completed == 2) {
      return true;
    }

    const int error = completed < 0 ? errno : 0;
    if (read_failures_ < std::numeric_limits<uint32_t>::max()) {
      ++read_failures_;
    }
    RCLCPP_WARN_THROTTLE(
      get_logger(), diagnostic_clock_, 5000,
      "IMU sample dropped: register 0x%02x, I2C_RDWR result=%d (expected 2), "
      "errno=%d, consecutive dropped samples=%u",
      static_cast<unsigned>(reg), completed, error, static_cast<unsigned>(read_failures_));
    return false;
  }

  void initSensor()
  {
    writeByte(BNO055_SYS_TRIGGER, 0x20); // System Reset
    usleep(700000); 

    // Set Units: m/s^2, Rad/s, Android Orientation Mode (better for ROS)
    // 0x80 bit sets Android style (Pitch/Roll/Yaw conventions)
    writeByte(BNO055_UNIT_SEL, 0x80); 
    
    // Set to NDOF (Absolute Orientation Fusion)
    writeByte(BNO055_OPR_MODE, OPERATION_MODE_NDOF);
    usleep(100000); 
  }

  void publishIMU()
  {
    const auto sample_stamp = now();
    uint8_t q_buf[8]{};
    uint8_t g_buf[6]{};
    uint8_t a_buf[6]{};
    if (!readBytes(QUATERNION_DATA_W_LSB, q_buf, sizeof(q_buf)) ||
        !readBytes(GYRO_DATA_X_LSB, g_buf, sizeof(g_buf)) ||
        !readBytes(LINEAR_ACCEL_DATA_X_LSB, a_buf, sizeof(a_buf))) {
      return;
    }
    read_failures_ = 0;

    auto msg = sensor_msgs::msg::Imu();
    msg.header.stamp = sample_stamp;
    msg.header.frame_id = "imu_link";

    // 1. Read Absolute Orientation (Quaternion)
    int16_t w = static_cast<int16_t>((q_buf[1] << 8) | q_buf[0]);
    int16_t x = static_cast<int16_t>((q_buf[3] << 8) | q_buf[2]);
    int16_t y = static_cast<int16_t>((q_buf[5] << 8) | q_buf[4]);
    int16_t z = static_cast<int16_t>((q_buf[7] << 8) | q_buf[6]);

    double q_scale = 1.0 / (1 << 14);
    msg.orientation.w = w * q_scale;
    msg.orientation.x = x * q_scale;
    msg.orientation.y = y * q_scale;
    msg.orientation.z = z * q_scale;

    // 2. Read Angular Velocity (Gyro)
    int16_t gx = static_cast<int16_t>((g_buf[1] << 8) | g_buf[0]);
    int16_t gy = static_cast<int16_t>((g_buf[3] << 8) | g_buf[2]);
    int16_t gz = static_cast<int16_t>((g_buf[5] << 8) | g_buf[4]);
    
    // Convert to Radians per second (BNO055 default 16 LSB = 1 Dps)
    msg.angular_velocity.x = (gx / 16.0) * M_PI / 180.0;
    msg.angular_velocity.y = (gy / 16.0) * M_PI / 180.0;
    msg.angular_velocity.z = (gz / 16.0) * M_PI / 180.0;

    // 3. Read Linear Acceleration
    int16_t ax = static_cast<int16_t>((a_buf[1] << 8) | a_buf[0]);
    int16_t ay = static_cast<int16_t>((a_buf[3] << 8) | a_buf[2]);
    int16_t az = static_cast<int16_t>((a_buf[5] << 8) | a_buf[4]);

    // Scaling to m/s^2 (Standard for ROS 2)
    msg.linear_acceleration.x = ax / 100.0;
    msg.linear_acceleration.y = ay / 100.0;
    msg.linear_acceleration.z = az / 100.0;

    // Covariances (Fill with small values to tell EKF data is reliable)
    msg.orientation_covariance.fill(0.01);
    msg.angular_velocity_covariance.fill(0.02);
    msg.linear_acceleration_covariance.fill(0.1);

    imu_pub_->publish(msg);
  }

  int fd_{-1};
  uint32_t read_failures_{0};
  rclcpp::Clock diagnostic_clock_{RCL_STEADY_TIME};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<BNO055AbsoluteIMU>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("bno055_imu_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}