#include "rclcpp/rclcpp.hpp"
#include "zlac8015d_cpp/zlac_driver.hpp"
#include <chrono>
#include <thread>

class ZLACTestNode : public rclcpp::Node
{
public:
    ZLACTestNode() : Node("zlac_test")
    {
        driver_ = std::make_shared<ZLACDriver>("/dev/ttyUSB0", 115200, 1);

        if (!driver_->connect()) {
            RCLCPP_ERROR(this->get_logger(), "Connection FAILED");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Connected SUCCESS");

        // ===== SETUP (same as Python) =====
        driver_->disableMotor();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        driver_->clearAlarm();   // 🔥 important
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        driver_->setAccelTime(200, 200);
        driver_->setDecelTime(200, 200);

        driver_->setMode(3);  // velocity mode
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        driver_->enableMotor();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        // ===== COMMAND =====
        driver_->setRPM(2, 2);   // 🔥 use 20 (5 may not move)

        RCLCPP_INFO(this->get_logger(),
                    "Running motor... Press Ctrl+C to stop");

        last_time_ = this->now();

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&ZLACTestNode::loop, this)
        );
    }

    // 🔥 SAFE STOP (VERY IMPORTANT)
    ~ZLACTestNode()
    {
        RCLCPP_WARN(this->get_logger(), "Stopping motor...");

        driver_->setRPM(0, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        driver_->disableMotor();
    }

private:
    void loop()
    {
        float rpmL = 0, rpmR = 0;

        if (driver_->getRPM(rpmL, rpmR)) {

            auto now = this->now();
            double period = (now - last_time_).seconds();

            RCLCPP_INFO(this->get_logger(),
                        "period: %.4f | rpmL: %.1f | rpmR: %.1f",
                        period, rpmL, rpmR);

            last_time_ = now;
        } else {
            RCLCPP_WARN(this->get_logger(), "RPM read failed");
        }
    }

    std::shared_ptr<ZLACDriver> driver_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Time last_time_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ZLACTestNode>();
    rclcpp::spin(node);
    // 🔥 ensure destructor runs
    node.reset();
    rclcpp::shutdown();
    return 0;
}