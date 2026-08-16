#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <can_msgs/msg/frame.hpp>
#include <can_msgs/msg/parsed_message.hpp>
#include <can_msgs/msg/signal.hpp>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <unistd.h>
#include <cstring>
#include <iomanip>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "can_interface/bus.h"
#include "can_interface/dbc.h"

class SocketCANNode : public rclcpp::Node
{
public:
    SocketCANNode() : Node("socketcan_node"), can_bus_(nullptr)
    {
        // 파라미터로 인터페이스와 DBC 경로를 받는다
        interface_ = this->declare_parameter<std::string>("interface", "vcan0");
        const auto dbc_path = this->declare_parameter<std::string>("dbc_path", "");
        parsed_prefix_ = this->declare_parameter<std::string>("parsed_prefix", "/can");

        // 신호별 토픽과 별개로, 메시지 단위로 묶은 토픽도 낼지
        publish_grouped_ = this->declare_parameter<bool>("publish_grouped", false);

        publisher_ = this->create_publisher<can_msgs::msg::Frame>("frame_can0", 10);

        initDBC(dbc_path);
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
    std::unique_ptr<can_interface::DBC> dbc_;
    std::string interface_;
    std::string parsed_prefix_;
    bool publish_grouped_;

    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr publisher_;

    // Message ID → 신호별 퍼블리셔. DBC 의 신호 순서와 인덱스가 일치한다
    std::map<uint32_t, std::vector<rclcpp::Publisher<can_msgs::msg::Signal>::SharedPtr>> signal_pubs_;

    // Message ID → 메시지 단위 퍼블리셔 (publish_grouped_ 일 때만)
    std::map<uint32_t, rclcpp::Publisher<can_msgs::msg::ParsedMessage>::SharedPtr> grouped_pubs_;

    rclcpp::TimerBase::SharedPtr timer_;

    void initDBC(const std::string &dbc_path)
    {
        // DBC 가 없어도 원본 프레임 발행은 계속되어야 하므로 실패를 삼킨다
        try
        {
            dbc_ = std::make_unique<can_interface::DBC>(dbc_path);
        }
        catch (const std::exception &e)
        {
            dbc_.reset();
            RCLCPP_WARN(this->get_logger(),
                        "DBC 로드 실패, 원본 프레임만 발행한다: %s", e.what());
            return;
        }

        RCLCPP_INFO(this->get_logger(), "DBC 로드: %s (메시지 %zu개)",
                    dbc_->path().c_str(), dbc_->message_count());

        // 서로 다른 메시지에 같은 이름의 신호가 있을 수 있어 미리 세어 둔다
        std::map<std::string, int> name_count;
        for (const auto id : dbc_->message_ids())
        {
            for (const auto &signal : dbc_->get_signals(id))
            {
                ++name_count[signal.name];
            }
        }

        // 첫 수신을 기다리지 않고 토픽을 미리 만든다.
        // 그래야 프레임이 오기 전에도 ros2 topic echo 가 타입을 알 수 있다.
        size_t topic_count = 0;
        for (const auto id : dbc_->message_ids())
        {
            const auto msg_name = messageName(id);

            for (const auto &signal : dbc_->get_signals(id))
            {
                // 이름이 고유하면 /can/<신호>, 겹치면 /can/<메시지>/<신호>
                const std::string topic = (name_count[signal.name] == 1)
                    ? parsed_prefix_ + "/" + signal.name
                    : parsed_prefix_ + "/" + msg_name + "/" + signal.name;

                signal_pubs_[id].push_back(
                    this->create_publisher<can_msgs::msg::Signal>(topic, 10));
                ++topic_count;
            }

            if (publish_grouped_)
            {
                grouped_pubs_[id] = this->create_publisher<can_msgs::msg::ParsedMessage>(
                    parsed_prefix_ + "/" + msg_name, 10);
            }
        }

        RCLCPP_INFO(this->get_logger(), "신호 토픽 %zu개 생성", topic_count);
    }

    void initCAN()
    {
        try
        {
            // CANBus 객체 생성
            can_bus_ = new can_interface::Bus(interface_);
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
            message.header.frame_id = interface_;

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
            publishParsed(frame, message.header);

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

    // DBC 에 정의된 메시지면 신호를 디코딩해 신호별 토픽으로 발행
    void publishParsed(const struct can_frame &frame, const std_msgs::msg::Header &header)
    {
        if (!dbc_)
        {
            return;
        }

        const uint32_t id = frame.can_id & CAN_EFF_MASK;
        auto pubs_it = signal_pubs_.find(id);
        if (pubs_it == signal_pubs_.end())
        {
            return;  // DBC 에 없는 ID
        }

        const auto signals = dbc_->get_signals(id);
        auto &pubs = pubs_it->second;

        can_msgs::msg::ParsedMessage grouped;
        const bool want_grouped = publish_grouped_ && grouped_pubs_.count(id);
        if (want_grouped)
        {
            grouped.header = header;
            grouped.id = id;
            grouped.name = messageName(id);
        }

        for (size_t i = 0; i < signals.size() && i < pubs.size(); ++i)
        {
            const double value = dbc_->extract_signal(frame, signals[i]);

            auto signal_msg = can_msgs::msg::Signal();
            signal_msg.header = header;
            signal_msg.name = signals[i].name;
            signal_msg.value = value;
            signal_msg.unit = signals[i].unit;
            pubs[i]->publish(signal_msg);

            if (want_grouped)
            {
                grouped.signal_names.push_back(signals[i].name);
                grouped.signal_values.push_back(value);
                grouped.signal_units.push_back(signals[i].unit);
            }
        }

        if (want_grouped)
        {
            grouped_pubs_[id]->publish(grouped);
        }
    }

    // DBC 에 이름이 있으면 그것을, 없으면 id_<16진수> 로
    std::string messageName(uint32_t id) const
    {
        const auto name = dbc_->message_name(id);
        if (!name.empty())
        {
            return name;
        }
        std::stringstream ss;
        ss << "id_" << std::hex << id;
        return ss.str();
    }
};
