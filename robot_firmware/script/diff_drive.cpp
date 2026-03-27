#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <libserial/SerialPort.h>

#include <atomic>
#include <cmath>
#include <chrono>
#include <algorithm>

using namespace LibSerial;

constexpr double MOTOR_RPM = 60.0;
constexpr double WHEEL_DIAMETER = 0.065;
constexpr double WHEEL_SEPARATION = 0.14;

class DiffDrive : public rclcpp::Node
{
public:
  DiffDrive() : Node("diff_drive")
  {
  
    try
    {
      serial_.Open("/dev/ttyACM0");
      serial_.SetBaudRate(BaudRate::BAUD_115200);
      serial_.SetCharacterSize(CharacterSize::CHAR_SIZE_8);
      serial_.SetStopBits(StopBits::STOP_BITS_1);
      serial_.SetParity(Parity::PARITY_NONE);
      serial_.SetFlowControl(FlowControl::FLOW_CONTROL_NONE);
    }
    catch (const std::exception &e)
    {
      RCLCPP_FATAL(this->get_logger(), "Failed to open serial port: %s", e.what());
      throw;
    }

    double r = WHEEL_DIAMETER / 2.0;
    max_speed_ = (2.0 * M_PI * r * MOTOR_RPM) / 60.0;

    sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10,
        std::bind(&DiffDrive::cmdVelCallback, this, std::placeholders::_1));

    last_cmd_time_ = now();
    watchdog_ = create_wall_timer(
        std::chrono::milliseconds(300),
        std::bind(&DiffDrive::watchdog, this));

    RCLCPP_INFO(get_logger(), "DiffDrive Serial Node Started 🚀");
  }

  ~DiffDrive()
  {
    sendToArduino(0, 0); 
    if (serial_.IsOpen())
      serial_.Close();
  }

private:
  
  int speedToPWM(double speed)
  {
    bool reverse = speed < 0;
    speed = std::abs(speed);

    if (speed < 0.01)
      return 0;

    int pwm = static_cast<int>((speed / max_speed_) * 255);
    pwm = std::clamp(pwm, 0, 255);

    return reverse ? -pwm : pwm;
  }

  void sendToArduino(int left_pwm, int right_pwm)
  {
    if (!serial_.IsOpen())
      return;

    std::string msg =
        std::to_string(left_pwm) + "," +
        std::to_string(right_pwm) + "\n";

    try
    {
      serial_.Write(msg);
    }
    catch (...)
    {
      RCLCPP_WARN(get_logger(), "Serial write failed");
    }
  }

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_cmd_time_ = now();

    double v = msg->linear.x;
    double w = msg->angular.z;

    double left_speed = v - (w * WHEEL_SEPARATION / 2.0);
    double right_speed = v + (w * WHEEL_SEPARATION / 2.0);

    int lpwm = speedToPWM(left_speed);
    int rpwm = speedToPWM(right_speed);

    sendToArduino(lpwm, rpwm);
  }

  void watchdog()
  {
    if ((now() - last_cmd_time_).seconds() > 0.5)
    {
      sendToArduino(0, 0);
    }
  }

  SerialPort serial_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::Time last_cmd_time_;

  double max_speed_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DiffDrive>());
  rclcpp::shutdown();
  return 0;
}