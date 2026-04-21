#include "rclcpp/rclcpp.hpp"
#include "zlac8015d_cpp/zlac_driver.hpp"

class ZLACNode : public rclcpp::Node
{
public:
    ZLACNode() : Node("zlac_reader")
    {
        driver_ = std::make_shared<ZLACDriver>("/dev/ttyUSB0", 115200, 1);

        if (!driver_->connect()) {
            RCLCPP_ERROR(this->get_logger(), "Connection FAILED");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Connected SUCCESS");

        last_time_ = this->now();

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&ZLACNode::loop, this)
        );
    }

private:
    void loop()
    {
        int32_t l_tick = 0, r_tick = 0;

        if (driver_->getWheelsTick(l_tick, r_tick)) {

            auto now = this->now();
            double period = (now - last_time_).seconds();

            RCLCPP_INFO(this->get_logger(),
                        "period: %.4f L:%d | R:%d",
                        period, l_tick, r_tick);

            last_time_ = now;
        } else {
            RCLCPP_WARN(this->get_logger(), "Read failed");
        }
    }

    std::shared_ptr<ZLACDriver> driver_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Time last_time_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ZLACNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}