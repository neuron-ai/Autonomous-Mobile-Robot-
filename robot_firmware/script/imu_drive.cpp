#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cmath>
#include <cstring>

// ---------------- BNO055 REGISTERS ----------------
#define BNO055_ADDR            0x28
#define BNO055_OPR_MODE        0x3D
#define BNO055_PWR_MODE        0x3E
#define BNO055_SYS_TRIGGER     0x3F

#define OPERATION_MODE_IMUPLUS 0x08

#define QUATERNION_DATA_W_LSB   0x20
#define GYRO_DATA_X_LSB         0x14
#define LINEAR_ACCEL_DATA_X_LSB 0x28

class BNO055Node : public rclcpp::Node
{
public:
  BNO055Node() : Node("bno055_imu")
  {
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);

    openI2C();
    initSensor();

    timer_ = create_wall_timer(
      std::chrono::milliseconds(20),
      std::bind(&BNO055Node::publishIMU, this));

    RCLCPP_INFO(get_logger(), "BNO055 IMU node started");
  }

  ~BNO055Node()
  {
    if (fd_ >= 0)
      close(fd_);
  }

private:
  // ---------------- I2C SETUP ----------------
  void openI2C()
  {
    fd_ = open("/dev/i2c-7", O_RDWR);
    if (fd_ < 0)
    {
      RCLCPP_FATAL(get_logger(), "Failed to open /dev/i2c-1");
      rclcpp::shutdown();
      return;
    }

    if (ioctl(fd_, I2C_SLAVE, BNO055_ADDR) < 0)
    {
      RCLCPP_FATAL(get_logger(), "Failed to select BNO055 address");
      rclcpp::shutdown();
      return;
    }
  }

  void writeByte(uint8_t reg, uint8_t val)
  {
    uint8_t buf[2] = {reg, val};
    if (write(fd_, buf, 2) != 2)
    {
      RCLCPP_WARN(get_logger(), "I2C write failed");
    }
  }

  void readBytes(uint8_t reg, uint8_t *buf, int len)
  {
    if (write(fd_, &reg, 1) != 1)
    {
      RCLCPP_WARN(get_logger(), "I2C write register failed");
      return;
    }

    if (read(fd_, buf, len) != len)
    {
      RCLCPP_WARN(get_logger(), "I2C read failed");
    }
  }

  // ---------------- SENSOR INIT ----------------
  void initSensor()
  {
    writeByte(BNO055_SYS_TRIGGER, 0x20);  // reset
    usleep(650000);

    writeByte(BNO055_PWR_MODE, 0x00);     // normal power
    writeByte(BNO055_OPR_MODE, OPERATION_MODE_IMUPLUS);

    usleep(100000);  // small stabilization delay

    RCLCPP_INFO(get_logger(), "BNO055 set to IMUPLUS mode");
  }

  // ---------------- MAIN LOOP ----------------
  void publishIMU()
  {
    auto msg = sensor_msgs::msg::Imu();
    msg.header.stamp = now();
    msg.header.frame_id = "imu_link";

    readQuaternion(msg);
    readGyro(msg);
    readLinearAccel(msg);

    imu_pub_->publish(msg);
  }

  // ---------------- DATA READ ----------------
  void readQuaternion(sensor_msgs::msg::Imu &msg)
  {
    uint8_t buf[8];
    readBytes(QUATERNION_DATA_W_LSB, buf, 8);

    int16_t w = (buf[1] << 8) | buf[0];
    int16_t x = (buf[3] << 8) | buf[2];
    int16_t y = (buf[5] << 8) | buf[4];
    int16_t z = (buf[7] << 8) | buf[6];

    constexpr double scale = 1.0 / (1 << 14);

    msg.orientation.w = w * scale;
    msg.orientation.x = x * scale;
    msg.orientation.y = y * scale;
    msg.orientation.z = z * scale;

    msg.orientation_covariance = {
      0.01, 0, 0,
      0, 0.01, 0,
      0, 0, 0.01
    };
  }

  void readGyro(sensor_msgs::msg::Imu &msg)
  {
    uint8_t buf[6];
    readBytes(GYRO_DATA_X_LSB, buf, 6);

    int16_t x = (buf[1] << 8) | buf[0];
    int16_t y = (buf[3] << 8) | buf[2];
    int16_t z = (buf[5] << 8) | buf[4];

    msg.angular_velocity.x = (x / 16.0) * M_PI / 180.0;
    msg.angular_velocity.y = (y / 16.0) * M_PI / 180.0;
    msg.angular_velocity.z = (z / 16.0) * M_PI / 180.0;

    msg.angular_velocity_covariance = {
      0.02, 0, 0,
      0, 0.02, 0,
      0, 0, 0.02
    };
  }

  void readLinearAccel(sensor_msgs::msg::Imu &msg)
  {
    uint8_t buf[6];
    readBytes(LINEAR_ACCEL_DATA_X_LSB, buf, 6);

    int16_t x = (buf[1] << 8) | buf[0];
    int16_t y = (buf[3] << 8) | buf[2];
    int16_t z = (buf[5] << 8) | buf[4];

    msg.linear_acceleration.x = x / 100.0;
    msg.linear_acceleration.y = y / 100.0;
    msg.linear_acceleration.z = z / 100.0;

    msg.linear_acceleration_covariance = {
      0.1, 0, 0,
      0, 0.1, 0,
      0, 0, 0.1
    };
  }

  // ---------------- MEMBERS ----------------
  int fd_{-1};

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// ---------------- MAIN ----------------
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BNO055Node>());
  rclcpp::shutdown();
  return 0;
}