#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <gpiod.h>
#include <thread>
#include <atomic>
#include <cmath>
#include <chrono>
#include <map>

constexpr int LEFT_PWM  = 13;   
constexpr int RIGHT_PWM = 12;   

constexpr int LEFT_IN1  = 6;   
constexpr int LEFT_IN2  = 5;    
constexpr int RIGHT_IN1 = 16;   
constexpr int RIGHT_IN2 = 20;   

constexpr int STBY = 21;      

constexpr double MOTOR_RPM = 60.0;
constexpr double WHEEL_DIAMETER = 0.065;
constexpr double WHEEL_SEPARATION = 0.14;

constexpr int PWM_FREQ = 100;   
constexpr int MAX_PWM = 100;
constexpr int MIN_PWM = 35;

class DiffDrive : public rclcpp::Node
{
public:
  DiffDrive() : Node("diff_drive")
  {
    chip_ = gpiod_chip_open_by_name("gpiochip4");
    if (!chip_)
    {
      RCLCPP_FATAL(get_logger(), "Failed to open gpiochip4");
      rclcpp::shutdown();
      return;
    }
    requestLines();

    double r = WHEEL_DIAMETER / 2.0;
    max_speed_ = (2.0 * M_PI * r * MOTOR_RPM) / 60.0;

    gpioWrite(STBY, 1);

    pwm_thread_ = std::thread(&DiffDrive::pwmLoop, this);

    sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      std::bind(&DiffDrive::cmdVelCallback, this, std::placeholders::_1));

    last_cmd_time_ = now();
    watchdog_ = create_wall_timer(
      std::chrono::milliseconds(300),
      std::bind(&DiffDrive::watchdog, this));

    RCLCPP_INFO(get_logger(), "TB6612 diff drive node started");
  }
  ~DiffDrive()
  {
    running_ = false;
    if (pwm_thread_.joinable())
      pwm_thread_.join();

    stopMotors();
    gpiod_chip_close(chip_);
  }

private:
  void requestLines()
  {
    auto req = [&](int pin)
    {
      auto line = gpiod_chip_get_line(chip_, pin);
      gpiod_line_request_output(line, "tb6612", 0);
      lines_[pin] = line;
    };
    for (int pin : {
      LEFT_PWM, RIGHT_PWM,
      LEFT_IN1, LEFT_IN2,
      RIGHT_IN1, RIGHT_IN2,
      STBY })
    {
      req(pin);
    }
  }

  void gpioWrite(int pin, int value)
  {
    gpiod_line_set_value(lines_[pin], value);
  }

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_cmd_time_ = now();

    double v = msg->linear.x;
    double w = msg->angular.z;

    left_speed_  = v - (w * WHEEL_SEPARATION / 2.0);
    right_speed_ = v + (w * WHEEL_SEPARATION / 2.0);
  }

  void pwmLoop()
  {
    const int period_us = 1000000 / PWM_FREQ;

    while (running_)
    {
      double lspd = left_speed_;
      double rspd = right_speed_;

      int lpwm = speedToPWM(lspd);
      int rpwm = speedToPWM(rspd);

      int l_on_us = (lpwm * period_us) / MAX_PWM;
      int r_on_us = (rpwm * period_us) / MAX_PWM;

      setDirection(LEFT_IN1, LEFT_IN2, lspd);
      setDirection(RIGHT_IN1, RIGHT_IN2, rspd);

      if (lpwm > 0) gpioWrite(LEFT_PWM, 1);
      if (rpwm > 0) gpioWrite(RIGHT_PWM, 1);

      int min_on = std::min(l_on_us, r_on_us);
      std::this_thread::sleep_for(std::chrono::microseconds(min_on));

      if (l_on_us < r_on_us && lpwm > 0)
        gpioWrite(LEFT_PWM, 0);
      if (r_on_us < l_on_us && rpwm > 0)
        gpioWrite(RIGHT_PWM, 0);

      std::this_thread::sleep_for(
        std::chrono::microseconds(std::abs(l_on_us - r_on_us)));

      gpioWrite(LEFT_PWM, 0);
      gpioWrite(RIGHT_PWM, 0);

      std::this_thread::sleep_for(
        std::chrono::microseconds(period_us - std::max(l_on_us, r_on_us)));
    }
  }

  void setDirection(int in1, int in2, double speed)
  {
    if (speed > 0)
    {
      gpioWrite(in1, 1);
      gpioWrite(in2, 0);
    }
    else if (speed < 0)
    {
      gpioWrite(in1, 0);
      gpioWrite(in2, 1);
    }
    else
    {
      gpioWrite(in1, 0);
      gpioWrite(in2, 0);
    }
  }

  int speedToPWM(double speed)
  {
    speed = std::abs(speed);
    if (speed < 0.01)
      return 0;

    int pwm = static_cast<int>((speed / max_speed_) * MAX_PWM);
    return std::clamp(pwm, MIN_PWM, MAX_PWM);
  }

  void watchdog()
  {
    if ((now() - last_cmd_time_).seconds() > 0.5)
    {
      left_speed_ = 0.0;
      right_speed_ = 0.0;
    }
  }

  void stopMotors()
  {
    gpioWrite(LEFT_PWM, 0);
    gpioWrite(RIGHT_PWM, 0);
    gpioWrite(LEFT_IN1, 0);
    gpioWrite(LEFT_IN2, 0);
    gpioWrite(RIGHT_IN1, 0);
    gpioWrite(RIGHT_IN2, 0);
  }

  gpiod_chip *chip_;
  std::map<int, gpiod_line*> lines_;

  std::thread pwm_thread_;
  std::atomic<bool> running_{true};

  std::atomic<double> left_speed_{0.0};
  std::atomic<double> right_speed_{0.0};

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
