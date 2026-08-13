#include "socketcan_interface/socketcan_node.h"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SocketCANNode>());
    rclcpp::shutdown();
    return 0;
}