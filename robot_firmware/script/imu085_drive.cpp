#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cstring>
#include <cmath>

#define BNO085_ADDR 0x4A

#define SHTP_HEADER_SIZE 4
#define CHANNEL_CONTROL 2
#define CHANNEL_REPORTS 3

#define REPORTID_GAME_ROTATION_VECTOR 0x08

class BNO085Node : public rclcpp::Node
{
public:
    BNO085Node() : Node("bno085_node")
    {
        imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);

        openI2C();

        usleep(500000); // 🔥 IMPORTANT: allow sensor boot

        enableGameRotationVector();

        timer_ = create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&BNO085Node::readPacket, this));

        RCLCPP_INFO(get_logger(), "🚀 BNO085 SH2 Node Started");
    }

    ~BNO085Node()
    {
        if (fd_ >= 0) close(fd_);
    }

private:
    int fd_{-1};
    uint8_t seq_{0};

    void openI2C()
    {
        fd_ = open("/dev/i2c-7", O_RDWR);

        if (fd_ < 0)
        {
            RCLCPP_FATAL(get_logger(), "Failed to open I2C bus");
            rclcpp::shutdown();
        }

        if (ioctl(fd_, I2C_SLAVE, BNO085_ADDR) < 0)
        {
            RCLCPP_FATAL(get_logger(), "Failed to connect to BNO085");
            rclcpp::shutdown();
        }

        RCLCPP_INFO(get_logger(), "Connected to BNO085 at 0x4A");
    }

    // 🔥 Enable Game Rotation Vector (stable for robotics)
    void enableGameRotationVector()
    {
        uint8_t packet[21] = {0};

        uint16_t len = 21;

        // SHTP header
        packet[0] = len & 0xFF;
        packet[1] = len >> 8;
        packet[2] = CHANNEL_CONTROL;
        packet[3] = seq_++;

        // Command
        packet[4] = 0xFD; // Set Feature Command
        packet[5] = REPORTID_GAME_ROTATION_VECTOR;
        packet[6] = 0x00;

        uint32_t interval = 10000; // 100Hz

        packet[7]  = interval & 0xFF;
        packet[8]  = (interval >> 8) & 0xFF;
        packet[9]  = (interval >> 16) & 0xFF;
        packet[10] = (interval >> 24) & 0xFF;

        memset(&packet[11], 0, 10);

        write(fd_, packet, len);

        RCLCPP_INFO(get_logger(), "Game Rotation Vector ENABLED");
    }

    void readPacket()
    {
        uint8_t header[4];

        if (read(fd_, header, 4) != 4)
            return;

        uint16_t packet_len = (header[1] << 8) | header[0];
        uint8_t channel = header[2];

        packet_len &= 0x7FFF;
        packet_len -= 4;

        if (packet_len == 0 || packet_len > 256)
            return;

        uint8_t buffer[256];

        if (read(fd_, buffer, packet_len) != packet_len)
            return;

        // Only process sensor reports
        if (channel != CHANNEL_REPORTS)
            return;

        uint8_t report_id = buffer[5];

        auto msg = sensor_msgs::msg::Imu();
        msg.header.stamp = now();
        msg.header.frame_id = "imu_link";

        // =========================
        // 🎯 Quaternion (GAME ROTATION VECTOR)
        // =========================
        if (report_id == REPORTID_GAME_ROTATION_VECTOR)
        {
            int16_t i    = (buffer[9]  << 8) | buffer[8];
            int16_t j    = (buffer[11] << 8) | buffer[10];
            int16_t k    = (buffer[13] << 8) | buffer[12];
            int16_t real = (buffer[15] << 8) | buffer[14];

            float scale = 1.0f / 16384.0f;

            msg.orientation.x = i * scale;
            msg.orientation.y = j * scale;
            msg.orientation.z = k * scale;
            msg.orientation.w = real * scale;
        }

        // Covariance (important for EKF)
        msg.orientation_covariance[0] = 0.02;
        msg.orientation_covariance[4] = 0.02;
        msg.orientation_covariance[8] = 0.04;

        msg.angular_velocity_covariance[0] = 0.02;
        msg.angular_velocity_covariance[4] = 0.02;
        msg.angular_velocity_covariance[8] = 0.02;

        imu_pub_->publish(msg);
    }

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BNO085Node>());
    rclcpp::shutdown();
    return 0;
}