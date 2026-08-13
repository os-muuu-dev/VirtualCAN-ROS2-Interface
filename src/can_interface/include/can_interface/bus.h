#include <string>
#include <stdexcept>
#include <cstring>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>

namespace can_interface
{
    class Bus
    {
    private:
        int sock_;
        std::string channel_;
        
    public:
        Bus(const std::string& channel) : channel_(channel)
        {
            // 소켓 생성
            sock_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
            if (sock_ < 0) {
                throw std::runtime_error("Socket 생성 실패");
            }
            
            // 인터페이스 설정
            struct ifreq ifr;
            strcpy(ifr.ifr_name, channel_.c_str());
            if (ioctl(sock_, SIOCGIFINDEX, &ifr) < 0) {
                throw std::runtime_error("인터페이스를 찾을 수 없음");
            }
            
            // 바인드
            struct sockaddr_can addr;
            addr.can_family = AF_CAN;
            addr.can_ifindex = ifr.ifr_ifindex;
            
            if (bind(sock_, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
                throw std::runtime_error("Bind 실패");
            }
        }

        ~Bus()
        {
            if (sock_ >= 0) {
                close(sock_);
            }
        }  

        void send(const struct can_frame& frame) {
            write(sock_, &frame, sizeof(frame));
        }
        
        bool recv(struct can_frame& frame) {
            int nbytes = read(sock_, &frame, sizeof(frame));
            return nbytes > 0;
        }

        std::string getChannel() const {
            return channel_;
        }


    };
}