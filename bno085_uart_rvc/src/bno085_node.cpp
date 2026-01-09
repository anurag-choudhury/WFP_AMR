#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ioctl.h>

#include <atomic>
#include <thread>
#include <string>
#include <cerrno>
#include <cstring>
#include <cmath>
#include <memory>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>

constexpr double DEGREE_SCALE = 0.01;        // 0.01 deg/LSB
constexpr double MILLI_G_TO_MS2 = 0.0098067; // m/s^2 per milli-g

class Bno085RvcNode : public rclcpp::Node
{
public:
    Bno085RvcNode()
        : Node("bno085_rvc_node"),
          running_(false),
          fd_(-1)
    {
        port_ = this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
        baud_rate_ = this->declare_parameter<int>("baud_rate", 115200);
        frame_id_ = this->declare_parameter<std::string>("frame_id", "imu_link");

        // Temporary TF-related params
        publish_tf_ = this->declare_parameter<bool>("publish_tf", true);
        parent_frame_ = this->declare_parameter<std::string>("parent_frame", "world");

        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", 10);

        if (publish_tf_)
        {
            // Create TF broadcaster for temporary visualization
            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
        }

        if (!openSerial())
        {
            RCLCPP_FATAL(get_logger(), "Failed to open serial port %s", port_.c_str());
            throw std::runtime_error("Failed to open serial port");
        }

        running_ = true;
        reader_thread_ = std::thread(&Bno085RvcNode::readLoop, this);
    }

    ~Bno085RvcNode() override
    {
        running_ = false;
        if (reader_thread_.joinable())
        {
            reader_thread_.join();
        }
        if (fd_ >= 0)
        {
            ::close(fd_);
            fd_ = -1;
        }
    }

private:
    // Map integer baud rate to termios constant
    static speed_t baudToSpeed(int baud)
    {
        switch (baud)
        {
        case 9600:
            return B9600;
        case 19200:
            return B19200;
        case 38400:
            return B38400;
        case 57600:
            return B57600;
        case 115200:
            return B115200;
        case 230400:
            return B230400;
#ifdef B460800
        case 460800:
            return B460800;
#endif
        default:
            return B115200;
        }
    }

    bool openSerial()
    {
        fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
        if (fd_ < 0)
        {
            RCLCPP_ERROR(get_logger(), "open(%s) failed: %s", port_.c_str(), std::strerror(errno));
            return false;
        }

        termios tty{};
        if (tcgetattr(fd_, &tty) != 0)
        {
            RCLCPP_ERROR(get_logger(), "tcgetattr failed: %s", std::strerror(errno));
            return false;
        }

        cfmakeraw(&tty);

        speed_t speed = baudToSpeed(baud_rate_);
        cfsetispeed(&tty, speed);
        cfsetospeed(&tty, speed);

        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cflag &= ~CSTOPB;
        tty.c_cflag &= ~CRTSCTS;
        tty.c_cflag &= ~PARENB;
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS8;

        tty.c_cc[VMIN] = 1;  // block until at least 1 byte
        tty.c_cc[VTIME] = 0; // no read timeout

        if (tcsetattr(fd_, TCSANOW, &tty) != 0)
        {
            RCLCPP_ERROR(get_logger(), "tcsetattr failed: %s", std::strerror(errno));
            return false;
        }

        RCLCPP_INFO(get_logger(), "Opened %s @ %d baud", port_.c_str(), baud_rate_);
        return true;
    }

    void readLoop()
    {
        enum State
        {
            WAIT_AA1,
            WAIT_AA2,
            READ_PAYLOAD
        };
        State state = WAIT_AA1;

        uint8_t payload[17];
        size_t payload_idx = 0;

        while (rclcpp::ok() && running_)
        {
            uint8_t byte = 0;
            ssize_t n = ::read(fd_, &byte, 1);
            if (n <= 0)
            {
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                {
                    continue;
                }
                // Small sleep on error to avoid busy loop
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }

            switch (state)
            {
            case WAIT_AA1:
                if (byte == 0xAA)
                {
                    state = WAIT_AA2;
                }
                break;

            case WAIT_AA2:
                if (byte == 0xAA)
                {
                    state = READ_PAYLOAD;
                    payload_idx = 0;
                }
                else if (byte == 0xAA)
                {
                    // stay in WAIT_AA2
                }
                else
                {
                    state = WAIT_AA1;
                }
                break;

            case READ_PAYLOAD:
                payload[payload_idx++] = byte;
                if (payload_idx == sizeof(payload))
                {
                    processFrame(payload);
                    state = WAIT_AA1;
                    payload_idx = 0;
                }
                break;
            }
        }
    }

    void processFrame(const uint8_t payload[17])
    {
        // payload layout (19-byte packet total: 0xAA 0xAA + 17 bytes)
        // [0] index
        // [1..12] 6x int16 (yaw, pitch, roll, ax, ay, az), LSB first
        // [13..15] reserved/unused but included in checksum
        // [16] checksum = sum(payload[0..15]) & 0xFF

        uint8_t sum = 0;
        for (int i = 0; i < 16; ++i)
        {
            sum += payload[i];
        }
        if (sum != payload[16])
        {
            RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "Checksum mismatch");
            return;
        }

        int16_t vals[6];
        for (int i = 0; i < 6; ++i)
        {
            uint8_t lo = payload[1 + i * 2];
            uint8_t hi = payload[1 + i * 2 + 1];
            vals[i] = static_cast<int16_t>(lo | (hi << 8));
        }

        double yaw_deg = static_cast<double>(vals[0]) * DEGREE_SCALE;
        double pitch_deg = static_cast<double>(vals[1]) * DEGREE_SCALE;
        double roll_deg = static_cast<double>(vals[2]) * DEGREE_SCALE;

        double ax_ms2 = static_cast<double>(vals[3]) * MILLI_G_TO_MS2;
        double ay_ms2 = static_cast<double>(vals[4]) * MILLI_G_TO_MS2;
        double az_ms2 = static_cast<double>(vals[5]) * MILLI_G_TO_MS2;

        // Convert RPY (deg) to quaternion (ROS convention: roll=X, pitch=Y, yaw=Z)
        const double deg2rad = M_PI / 180.0;
        double roll_rad = roll_deg * deg2rad;
        double pitch_rad = pitch_deg * deg2rad;
        double yaw_rad = -yaw_deg * deg2rad;

        tf2::Quaternion q;
        q.setRPY(roll_rad, pitch_rad, yaw_rad);

        auto msg = sensor_msgs::msg::Imu();
        msg.header.stamp = this->now();
        msg.header.frame_id = frame_id_;

        msg.orientation = tf2::toMsg(q);

        // Orientation covariance (tunable, here just small diagonal)
        msg.orientation_covariance[0] = 0.01;
        msg.orientation_covariance[4] = 0.01;
        msg.orientation_covariance[8] = 0.01;

        // Angular velocity not available in RVC; leave as 0, mark unknown
        msg.angular_velocity_covariance[0] = -1.0;

        msg.linear_acceleration.x = ax_ms2;
        msg.linear_acceleration.y = ay_ms2;
        msg.linear_acceleration.z = az_ms2;

        msg.linear_acceleration_covariance[0] = 0.04;
        msg.linear_acceleration_covariance[4] = 0.04;
        msg.linear_acceleration_covariance[8] = 0.04;

        imu_pub_->publish(msg);

        // Temporary TF for visualization
        if (tf_broadcaster_)
        {
            geometry_msgs::msg::TransformStamped tf_msg;
            tf_msg.header.stamp = msg.header.stamp;
            tf_msg.header.frame_id = parent_frame_; // e.g. "world"
            tf_msg.child_frame_id = frame_id_;      // "imu_link"

            tf_msg.transform.translation.x = 0.0;
            tf_msg.transform.translation.y = 0.0;
            tf_msg.transform.translation.z = 0.0;
            tf_msg.transform.rotation = msg.orientation;

            tf_broadcaster_->sendTransform(tf_msg);
        }
    }

    std::string port_;
    int baud_rate_;
    std::string frame_id_;

    bool publish_tf_;
    std::string parent_frame_;

    int fd_;
    std::atomic<bool> running_;
    std::thread reader_thread_;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try
    {
        auto node = std::make_shared<Bno085RvcNode>();
        rclcpp::spin(node);
    }
    catch (const std::exception &e)
    {
        fprintf(stderr, "Exception in Bno085RvcNode: %s\n", e.what());
    }
    rclcpp::shutdown();
    return 0;
}

// #include <rclcpp/rclcpp.hpp>
// #include <sensor_msgs/msg/imu.hpp>

// #include <tf2/LinearMath/Quaternion.h>
// #include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// #include <termios.h>
// #include <unistd.h>
// #include <fcntl.h>
// #include <sys/ioctl.h>

// #include <atomic>
// #include <thread>
// #include <string>
// #include <cerrno>
// #include <cstring>
// #include <cmath>

// #include <geometry_msgs/msg/transform_stamped.hpp>
// #include <tf2_ros/transform_broadcaster.h>

// constexpr double DEGREE_SCALE = 0.01;        // 0.01 deg/LSB
// constexpr double MILLI_G_TO_MS2 = 0.0098067; // m/s^2 per milli-g

// class Bno085RvcNode : public rclcpp::Node
// {
// public:
//     Bno085RvcNode()
//         : Node("bno085_rvc_node"),
//           running_(false),
//           fd_(-1)
//     {
//         port_ = this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
//         baud_rate_ = this->declare_parameter<int>("baud_rate", 115200);
//         frame_id_ = this->declare_parameter<std::string>("frame_id", "imu_link");

//         imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);

//         if (!openSerial())
//         {
//             RCLCPP_FATAL(get_logger(), "Failed to open serial port %s", port_.c_str());
//             throw std::runtime_error("Failed to open serial port");
//         }

//         running_ = true;
//         reader_thread_ = std::thread(&Bno085RvcNode::readLoop, this);
//     }

//     ~Bno085RvcNode() override
//     {
//         running_ = false;
//         if (reader_thread_.joinable())
//         {
//             reader_thread_.join();
//         }
//         if (fd_ >= 0)
//         {
//             ::close(fd_);
//             fd_ = -1;
//         }
//     }

// private:
//     // Map integer baud rate to termios constant
//     static speed_t baudToSpeed(int baud)
//     {
//         switch (baud)
//         {
//         case 9600:
//             return B9600;
//         case 19200:
//             return B19200;
//         case 38400:
//             return B38400;
//         case 57600:
//             return B57600;
//         case 115200:
//             return B115200;
//         case 230400:
//             return B230400;
// #ifdef B460800
//         case 460800:
//             return B460800;
// #endif
//         default:
//             return B115200;
//         }
//     }

//     bool openSerial()
//     {
//         fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
//         if (fd_ < 0)
//         {
//             RCLCPP_ERROR(get_logger(), "open(%s) failed: %s", port_.c_str(), std::strerror(errno));
//             return false;
//         }

//         termios tty{};
//         if (tcgetattr(fd_, &tty) != 0)
//         {
//             RCLCPP_ERROR(get_logger(), "tcgetattr failed: %s", std::strerror(errno));
//             return false;
//         }

//         cfmakeraw(&tty);

//         speed_t speed = baudToSpeed(baud_rate_);
//         cfsetispeed(&tty, speed);
//         cfsetospeed(&tty, speed);

//         tty.c_cflag |= (CLOCAL | CREAD);
//         tty.c_cflag &= ~CSTOPB;
//         tty.c_cflag &= ~CRTSCTS;
//         tty.c_cflag &= ~PARENB;
//         tty.c_cflag &= ~CSIZE;
//         tty.c_cflag |= CS8;

//         tty.c_cc[VMIN] = 1;  // block until at least 1 byte
//         tty.c_cc[VTIME] = 0; // no read timeout

//         if (tcsetattr(fd_, TCSANOW, &tty) != 0)
//         {
//             RCLCPP_ERROR(get_logger(), "tcsetattr failed: %s", std::strerror(errno));
//             return false;
//         }

//         RCLCPP_INFO(get_logger(), "Opened %s @ %d baud", port_.c_str(), baud_rate_);
//         return true;
//     }

//     void readLoop()
//     {
//         enum State
//         {
//             WAIT_AA1,
//             WAIT_AA2,
//             READ_PAYLOAD
//         };
//         State state = WAIT_AA1;

//         uint8_t payload[17];
//         size_t payload_idx = 0;

//         while (rclcpp::ok() && running_)
//         {
//             uint8_t byte = 0;
//             ssize_t n = ::read(fd_, &byte, 1);
//             if (n <= 0)
//             {
//                 if (errno == EAGAIN || errno == EWOULDBLOCK)
//                 {
//                     continue;
//                 }
//                 // Small sleep on error to avoid busy loop
//                 std::this_thread::sleep_for(std::chrono::milliseconds(5));
//                 continue;
//             }

//             switch (state)
//             {
//             case WAIT_AA1:
//                 if (byte == 0xAA)
//                 {
//                     state = WAIT_AA2;
//                 }
//                 break;

//             case WAIT_AA2:
//                 if (byte == 0xAA)
//                 {
//                     state = READ_PAYLOAD;
//                     payload_idx = 0;
//                 }
//                 else if (byte == 0xAA)
//                 {
//                     // stay in WAIT_AA2
//                 }
//                 else
//                 {
//                     state = WAIT_AA1;
//                 }
//                 break;

//             case READ_PAYLOAD:
//                 payload[payload_idx++] = byte;
//                 if (payload_idx == sizeof(payload))
//                 {
//                     processFrame(payload);
//                     state = WAIT_AA1;
//                     payload_idx = 0;
//                 }
//                 break;
//             }
//         }
//     }

//     void processFrame(const uint8_t payload[17])
//     {
//         // payload layout (19-byte packet total: 0xAA 0xAA + 17 bytes)
//         // [0] index
//         // [1..12] 6x int16 (yaw, pitch, roll, ax, ay, az), LSB first
//         // [13..15] reserved/unused but included in checksum
//         // [16] checksum = sum(payload[0..15]) & 0xFF
//         //
//         // Conversions match Adafruit BNO08x RVC: 0.01 deg per yaw/pitch/roll LSB,
//         // milli-g per accel LSB :contentReference[oaicite:1]{index=1}

//         uint8_t sum = 0;
//         for (int i = 0; i < 16; ++i)
//         {
//             sum += payload[i];
//         }
//         if (sum != payload[16])
//         {
//             RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 5000,
//                                   "Checksum mismatch");
//             return;
//         }

//         int16_t vals[6];
//         for (int i = 0; i < 6; ++i)
//         {
//             uint8_t lo = payload[1 + i * 2];
//             uint8_t hi = payload[1 + i * 2 + 1];
//             vals[i] = static_cast<int16_t>(lo | (hi << 8));
//         }

//         double yaw_deg = static_cast<double>(vals[0]) * DEGREE_SCALE;
//         double pitch_deg = static_cast<double>(vals[1]) * DEGREE_SCALE;
//         double roll_deg = static_cast<double>(vals[2]) * DEGREE_SCALE;

//         double ax_ms2 = static_cast<double>(vals[3]) * MILLI_G_TO_MS2;
//         double ay_ms2 = static_cast<double>(vals[4]) * MILLI_G_TO_MS2;
//         double az_ms2 = static_cast<double>(vals[5]) * MILLI_G_TO_MS2;

//         // Convert RPY (deg) to quaternion (ROS convention: roll=X, pitch=Y, yaw=Z)
//         const double deg2rad = M_PI / 180.0;
//         double roll_rad = roll_deg * deg2rad;
//         double pitch_rad = pitch_deg * deg2rad;
//         double yaw_rad = yaw_deg * deg2rad;

//         tf2::Quaternion q;
//         q.setRPY(roll_rad, pitch_rad, yaw_rad);

//         auto msg = sensor_msgs::msg::Imu();
//         msg.header.stamp = this->now();
//         msg.header.frame_id = frame_id_;

//         msg.orientation = tf2::toMsg(q);

//         // Orientation covariance (tunable, here just small diagonal)
//         msg.orientation_covariance[0] = 0.01;
//         msg.orientation_covariance[4] = 0.01;
//         msg.orientation_covariance[8] = 0.01;

//         // Angular velocity not available in RVC; leave as 0, mark unknown
//         msg.angular_velocity_covariance[0] = -1.0;

//         msg.linear_acceleration.x = ax_ms2;
//         msg.linear_acceleration.y = ay_ms2;
//         msg.linear_acceleration.z = az_ms2;

//         msg.linear_acceleration_covariance[0] = 0.04;
//         msg.linear_acceleration_covariance[4] = 0.04;
//         msg.linear_acceleration_covariance[8] = 0.04;

//         imu_pub_->publish(msg);
//     }

//     std::string port_;
//     int baud_rate_;
//     std::string frame_id_;

//     int fd_;
//     std::atomic<bool> running_;
//     std::thread reader_thread_;

//     rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
// };

// int main(int argc, char **argv)
// {
//     rclcpp::init(argc, argv);
//     try
//     {
//         auto node = std::make_shared<Bno085RvcNode>();
//         rclcpp::spin(node);
//     }
//     catch (const std::exception &e)
//     {
//         fprintf(stderr, "Exception in Bno085RvcNode: %s\n", e.what());
//     }
//     rclcpp::shutdown();
//     return 0;
// }
