#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <libserial/SerialPort.h>

#include <atomic>
#include <cmath>
#include <chrono>
#include <algorithm>
#include <string>

using namespace LibSerial;
using namespace std::chrono_literals;

constexpr double MOTOR_RPM = 60.0;
constexpr double WHEEL_DIAMETER = 0.065;
constexpr double WHEEL_SEPARATION = 0.14;

class DiffDrive : public rclcpp::Node
{
public:
  DiffDrive() : Node("diff_drive"), current_lpwm_(0), current_rpwm_(0)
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

    // Timer to send serial data at 20Hz (prevents buffer overflow)
    serial_timer_ = create_wall_timer(
        50ms, std::bind(&DiffDrive::serialTransmitCycle, this));

    last_cmd_time_ = now();
    
    RCLCPP_INFO(get_logger(), "DiffDrive Serial Node Started 🚀");
  }

  ~DiffDrive()
  {
    stopRobot();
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

  void stopRobot()
  {
    current_lpwm_ = 0;
    current_rpwm_ = 0;
    sendToArduino(0, 0);
  }

  void sendToArduino(int left_pwm, int right_pwm)
  {
    if (!serial_.IsOpen())
      return;

    static int last_sent_l = -999;
    static int last_sent_r = -999;

    // ONLY send if the values have changed to save CPU and Serial bandwidth
    if (left_pwm == last_sent_l && right_pwm == last_sent_r) {
      return; 
    }

    std::string msg = std::to_string(left_pwm) + "," + std::to_string(right_pwm) + "\n";

    try
    {
      serial_.Write(msg);
      last_sent_l = left_pwm;
      last_sent_r = right_pwm;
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

    // Update atomic PWM values - the timer will handle the actual sending
    current_lpwm_.store(speedToPWM(left_speed));
    current_rpwm_.store(speedToPWM(right_speed));
  }

  void serialTransmitCycle()
  {
    // Watchdog check: If no command in 0.5s, stop motors
    if ((now() - last_cmd_time_).seconds() > 0.5)
    {
      current_lpwm_ = 0;
      current_rpwm_ = 0;
    }

    int lpwm = current_lpwm_.load();
    int rpwm = current_rpwm_.load();

    // Log and send
    RCLCPP_DEBUG(get_logger(), "Transmitting to UNO: %d, %d", lpwm, rpwm);
    sendToArduino(lpwm, rpwm);
  }

  SerialPort serial_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr serial_timer_;
  rclcpp::Time last_cmd_time_;

  std::atomic<int> current_lpwm_;
  std::atomic<int> current_rpwm_;
  double max_speed_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DiffDrive>());
  rclcpp::shutdown();
  return 0;
}
