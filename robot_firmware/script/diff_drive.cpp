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
    last_cmd_time_ = now();Permanent IMU deployment passed, and stationary hardware validation is complete. Standard hardware bringup now owns the corrected IMU. The independent staged IMU service is inactive. Motor safety changes remain proposed and await approval.
Deployment and acceptance
I verified the approved source and executable checksums, stopped the transient IMU, confirmed I²C release, and gracefully stopped the old bringup. I atomically promoted the validated binary to /ssd/robot_ws/build/robot_firmware/imu_node. The production install symlink and the drive and BNO085 executable checksums were preserved. No package was rebuilt.
- Active: Standard hardware bringup PID 18102, managed by transient user unit automus-hardware-bringup.service, with IMU child PID 18120. The unit keeps the standard launch independent of SSH. No persistent systemd configuration was added.
- Promoted SHA-256: 7a27f74452b0e9053d76911b01c9919f35063ab8f39ddccc002ba2e6d6e7b336
- Rollback backup: /ssd/robot_ws/deployment-backups/imu-f01-f02.HNW3vZ/ contains the original binary, symlink, permissions record, and checksum manifests. The original binary retained SHA-256 628949624050423ce358959de1c542df875e7ca01e5bea83ecb4475cd33aaaea. No rollback was performed.
One 30-second synchronized acceptance run passed. Two independent passive receivers captured identical header sets. Statistics were calculated after collection.
Stream	Samples per receiver	Rate	Max absolute Z rate	Largest header gap
Encoder	600	20.000 Hz	0 rad/s	52.18 ms
IMU	1,500	50.000 Hz	0.004363 rad/s	21.25 ms
EKF	900	30.007 Hz	0.001502 rad/s	41.22 ms


The historical −0.279253 rad/s IMU value did not recur, and the EKF stayed below the 0.10 rad/s cutoff. The IMU had one ROS publisher and one visible I²C owner. No velocity publisher or relevant hardware warning was observed during acceptance. All ten previously validated TF edges were present, including odom → base_link and the sensor frames.

Timing: Neither receiver saw the historical 159.97 ms IMU gap. Peak IMU receipt age differed between receivers, 8.61 ms versus 10.92 ms, while their header sets matched exactly. The result shows receipt timing can differ between observers. The cause of the earlier gap remains unresolved. No five-minute repeat or timing configuration change was made.
Motor safety proposal · approval pending
Work	Minimum proposed production changes
Drive watchdog and safe startup	Update robot_firmware/script/diff_drive_node.cpp and the ZLAC driver implementation and header as needed. Start disabled, check initialization and zero-speed acknowledgements, and require explicit arming. Use a steady-clock command timeout. Request zero promptly on explicit stop, timeout, disarm, or invalid selected input. Reject nonfinite, unsupported, and out-of-range inputs before RPM conversion. Leave encoder calculations intact.
Communication failure handling	Latch transport faults, bound I/O waits, and prevent encoder reads from delaying stop writes. Attempt zero and disable when the bus is available. Require explicit rearm after recovery. Verify controller-side command-loss protection and the independent physical stop path before powered validation.
Motion ownership and arbitration	Add an exclusive-owner supervisor under robot_bringup, with its build and manifest entries. Update the applicable Nav2 launch and velocity YAML, hardware bringup and motor YAML, and the selected MQTT bridge. Separate manual and autonomous inputs and route both through common smoothing and collision protection to a single final drive topic. Idle zeros confer no ownership. Manual takeover inhibits motion, cancels the active goal, and waits for terminal cancellation and stationary feedback before granting a fresh manual lease. Release, disconnect, or lease expiry leaves motion stopped. Autonomy resumes only explicitly with a fresh goal.


Offline regression tests: Use fake time, mocked Modbus, and mocked ROS and Nav2 action endpoints. Cover failed startup acknowledgements, zero and timeout, NaN/Inf and bounds, stale or queued commands, blocked reads and failed writes, shutdown, fault recovery and rearm, competing claims, idle zeros, failed cancellation, loss of collision filtering, and single ownership of the final drive topic.

Remaining gate: Powered operation awaits motor-safety implementation and separate validation. IMU covariance, encoder covariance, intermittent delivery gaps, and full IMU initialization and calibration verification are recorded as nonblocking for stationary or simulated work unless new evidence changes that assessment.

I updated the local [development history](/home/sk/automus_knowledge/docs/DEVELOPMENT_HISTORY.md), [system architecture](/home/sk/automus_knowledge/docs/SYSTEM_ARCHITECTURE.md), and [development plan](/home/sk/automus_knowledge/docs/DEVELOPMENT_PLAN.md). No production source or ROS parameters were changed, and no control commands or physical movement occurred.
ChatGPT Web handover: Corrected IMU promoted into the normal production package with the original binary backed up and motor and BNO085 binaries preserved. Standard bringup owns the sole IMU. The 30-second two-receiver stationary acceptance passed, including TF connectivity and the yaw safety gate. Stationary hardware validation is complete. Motor watchdog and command ownership implementation await approval.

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
