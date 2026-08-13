#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <can_msgs/msg/frame.hpp>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <unistd.h>
#include <cstring>
#include <iomanip>
#include <sstream>
#include "can_interface/bus.h"
#include "can_interface/dbc.h"

class SocketCANNode : public rclcpp::Node
{
public:
    SocketCANNode() : Node("socketcan_node"), can_bus_(nullptr), dbc_()
    {
        publisher_ = this->create_publisher<can_msgs::msg::Frame>("frame_can0", 10);

        initCAN();

        // 타이머로 주기적으로 CAN 데이터 읽기
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&SocketCANNode::readCAN, this));
    }

    ~SocketCANNode()
    {
        if (can_bus_)
        {
            delete can_bus_;
        }
    }

private:
    can_interface::Bus *can_bus_;
    can_interface::DBC dbc_;
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;

    void initCAN()
    {
        try
        {
            // CANBus 객체 생성
            can_bus_ = new can_interface::Bus("vcan0");
            RCLCPP_INFO(this->get_logger(), "%s에 연결됨", can_bus_->getChannel().c_str());
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "CAN 초기화 실패: %s", e.what());
            can_bus_ = nullptr;
        }
    }

    void readCAN()
    {
        if (!can_bus_)
        {
            return;
        }

        struct can_frame frame;

        // CAN Bus에서 메시지 수신
        if (can_bus_->recv(frame))
        {
            // ROS2 메시지로 변환
            auto message = can_msgs::msg::Frame();

            message.header.stamp = this->now();
            message.header.frame_id = "can0";

            // CAN ID 및 플래그 설정
            message.id = frame.can_id & CAN_EFF_MASK;
            message.is_extended = (frame.can_id & CAN_EFF_FLAG) != 0;
            message.is_rtr = (frame.can_id & CAN_RTR_FLAG) != 0;
            message.is_error = (frame.can_id & CAN_ERR_FLAG) != 0;
            message.dlc = frame.can_dlc;

            // 데이터 복사
            for (int i = 0; i < 8; i++)
            {
                message.data[i] = (i < frame.can_dlc) ? frame.data[i] : 0;
            }

            publisher_->publish(message);

            // 로그 출력
            std::stringstream ss;
            ss << "CAN ID: 0x" << std::hex << std::setw(3) << std::setfill('0') << message.id
               << " DLC: " << std::dec << (int)message.dlc << " Data:";
            for (int i = 0; i < message.dlc; i++)
            {
                ss << " " << std::hex << std::setw(2) << std::setfill('0') << (int)message.data[i];
            }
            RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
        }
    }
};
