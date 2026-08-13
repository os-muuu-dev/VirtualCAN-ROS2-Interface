#include <linux/can.h>
#include <linux/can/raw.h>
#include <cstdint>
#include <cstring>
#include "can_interface/dbc.h"

namespace can_frame_generator
{
    can_frame generate_test()
    {
        const uint32_t CAN_ID = 0x123; 
        const uint8_t DATA[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};

        struct can_frame frame;
        frame.can_id = CAN_ID;
        frame.can_dlc = 8;
        memcpy(frame.data, DATA, 8); // frame.data로 DATA 복사
        return frame;
    }   

    can_frame generate_velocity()
    {
        can_interface::DBC dbc;
        auto frame_opt = dbc.create_frame_by_signal_name("Vehicle_speed", 80.0);
        if (frame_opt) {
            return *frame_opt;
        } else {
            struct can_frame frame;
            memset(&frame, 0, sizeof(struct can_frame));
            return frame;
        }
    }
}