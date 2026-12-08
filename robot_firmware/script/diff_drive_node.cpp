#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "zlac8015d_cpp/zlac_driver.hpp"

class DiffDriveNode : public rclcpp::Node
{
public:
    DiffDriveNode() : Node("diff_drive_node")
    {
        // ================= PARAMETERS =================
        this->declare_parameter<std::string>("port", "/dev/ZLAC");
        this->declare_parameter<int>("baud", 115200);
        this->declare_parameter<int>("slave_id", 1);

        this->declare_parameter<double>("wheel_radius", 0.085);
        this->declare_parameter<double>("wheel_base", 0.51);
        this->declare_parameter<double>("ticks_per_rev", 16385.0);

        this->declare_parameter<std::string>("cmd_topic", "/cmd_vel_drive");
        this->declare_parameter<std::string>("odom_topic", "/encoder_odom");

        this->declare_parameter<bool>("publish_tf", false);

        this->get_parameter("port", port_);
        this->get_parameter("baud", baud_);
        this->get_parameter("slave_id", slave_id_);

        this->get_parameter("wheel_radius", wheel_radius_);
        this->get_parameter("wheel_base", wheel_base_);
        this->get_parameter("ticks_per_rev", ticks_per_rev_);

        this->get_parameter("publish_tf", publish_tf_);

        std::string cmd_topic, odom_topic;
        this->get_parameter("cmd_topic", cmd_topic);
        this->get_parameter("odom_topic", odom_topic);

        // ================= DRIVER =================
        driver_ = std::make_shared<ZLACDriver>(port_, baud_, slave_id_);

        if (!driver_->connect()) {
            RCLCPP_ERROR(this->get_logger(), "Driver connection failed");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Driver connected");

        // ================= MOTOR INIT =================
        driver_->disableMotor();
        rclcpp::sleep_for(std::chrono::milliseconds(100));

        driver_->clearAlarm();
        driver_->setAccelTime(200, 200);
        driver_->setDecelTime(200, 200);

        driver_->setMode(3);
        rclcpp::sleep_for(std::chrono::milliseconds(100));

        driver_->enableMotor();
        rclcpp::sleep_for(std::chrono::milliseconds(200));

        // ================= ROS =================
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            cmd_topic, 10,
            std::bind(&DiffDriveNode::cmdCallback, this, std::placeholders::_1));

        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(odom_topic, 10);

        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

        driver_->getWheelsTick(prev_left_tick_, prev_right_tick_);

        last_time_ = this->now();

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&DiffDriveNode::update, this));

        RCLCPP_INFO(this->get_logger(), "Diff Drive Node Started");
    }

    ~DiffDriveNode()
    {
        RCLCPP_WARN(this->get_logger(), "Stopping robot...");
        driver_->setRPM(0, 0);
        rclcpp::sleep_for(std::chrono::milliseconds(100));
        driver_->disableMotor();
    }

private:

    // ================= CMD_VEL → RPM =================
    void cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        double v = msg->linear.x;
        double w = msg->angular.z;

        double v_l = v - (w * wheel_base_ / 2.0);
        double v_r = v + (w * wheel_base_ / 2.0);

        int rpm_l = (v_l / (2 * M_PI * wheel_radius_)) * 60.0;
        int rpm_r = (v_r / (2 * M_PI * wheel_radius_)) * 60.0;

        // 🔥 YOUR MOTOR FIX
        driver_->setRPM(rpm_l, -rpm_r);
    }

    // ================= ENCODER → ODOM =================
    void update()
    {
        int32_t left_tick, right_tick;

        if (!driver_->getWheelsTick(left_tick, right_tick)) return;

        double dist_per_tick = (2 * M_PI * wheel_radius_) / ticks_per_rev_;

        double dL = (left_tick - prev_left_tick_) * dist_per_tick;
        double dR = -(right_tick - prev_right_tick_) * dist_per_tick;

        prev_left_tick_ = left_tick;
        prev_right_tick_ = right_tick;

        double d_center = (dL + dR) / 2.0;
        double d_theta  = (dR - dL) / wheel_base_;

        auto now = this->now();
        double dt = (now - last_time_).seconds();
        last_time_ = now;

        x_ += d_center * cos(theta_);
        y_ += d_center * sin(theta_);
        theta_ += d_theta;

        double v = d_center / dt;
        double w = d_theta / dt;

        publishOdom(now, v, w);
    }

    void publishOdom(rclcpp::Time now, double v, double w)
    {
        nav_msgs::msg::Odometry odom;

        odom.header.stamp = now;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";

        odom.pose.pose.position.x = x_;
        odom.pose.pose.position.y = y_;

        // orientation
        odom.pose.pose.orientation.z = sin(theta_ / 2.0);
        odom.pose.pose.orientation.w = cos(theta_ / 2.0);

        odom.twist.twist.linear.x = v;
        odom.twist.twist.angular.z = w;

        odom_pub_->publish(odom);

        if (publish_tf_) {
            geometry_msgs::msg::TransformStamped tf;

            tf.header.stamp = now;
            tf.header.frame_id = "odom";
            tf.child_frame_id = "base_link";

            tf.transform.translation.x = x_;
            tf.transform.translation.y = y_;

            tf.transform.rotation.z = sin(theta_ / 2.0);
            tf.transform.rotation.w = cos(theta_ / 2.0);

            //tf_broadcaster_->sendTransform(tf);
        }
    }

    // ================= VARIABLES =================
    std::shared_ptr<ZLACDriver> driver_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::string port_;
    int baud_;
    int slave_id_;

    double wheel_radius_;
    double wheel_base_;
    double ticks_per_rev_;

    bool publish_tf_;

    int32_t prev_left_tick_ = 0;
    int32_t prev_right_tick_ = 0;

    double x_ = 0, y_ = 0, theta_ = 0;
    rclcpp::Time last_time_;
};

// ================= MAIN =================
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DiffDriveNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}