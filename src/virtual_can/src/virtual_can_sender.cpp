#include "virtual_can/can_frame_generator.h"
#include "can_interface/bus.h"
#include <iostream>
#include <chrono>
#include <thread>
#include <csignal>
#include <atomic>
#include <iomanip>

// 전역 변수: 프로그램 실행 상태
std::atomic<bool> running(true);

// 시그널 핸들러: Ctrl+C(강제종료) 처리
void signal_handler(int signum)
{
    std::cout << "\n종료 시그널 수신 (" << signum << "). 정리 중..." << std::endl;
    running = false;
}

int main(int, char * [])
{
    // 시그널 핸들러 등록 (Ctrl+C 처리)
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    try {
        // CAN Bus 생성 및 연결
        can_interface::Bus bus("vcan0");
        std::cout << bus.getChannel() << "에 연결됨. CAN 데이터 전송 시작..." << std::endl;

        int counter = 0;
        while (running) {
            // CAN 프레임 생성
            struct can_frame frame = can_frame_generator::generate_velocity();

            // CAN 데이터 전송
            bus.send(frame);

            std::cout << "전송 #" << counter++
                      << " - CAN ID: 0x" << std::hex << frame.can_id
                      << " 데이터: ";
            for (int i = 0; i < frame.can_dlc; i++) {
                printf("%02X ", frame.data[i]);
            }
            std::cout << std::dec << std::endl;

            // 100ms 대기 (초당 10개 전송)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        std::cout << "프로그램 정상 종료" << std::endl;
    }
    catch (const std::exception& e) {
        std::cerr << "오류 발생: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}