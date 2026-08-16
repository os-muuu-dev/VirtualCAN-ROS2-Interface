#include "virtual_can/can_frame_generator.h"
#include "can_interface/bus.h"
#include "can_interface/dbc.h"
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <map>
#include <mutex>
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

namespace
{
    std::mutex values_mutex;                    // held_values 보호
    std::mutex bus_mutex;                       // 입력 스레드와 송신 루프의 bus 동시 접근 보호
    std::map<std::string, double> held_values;  // 주기 송신 중인 신호 값

    void print_usage()
    {
        std::cout <<
            "\n사용법\n"
            "  <신호명> <값> [<신호명> <값> ...]   1회 송신\n"
            "  hold <신호명> <값> [...]           10Hz 로 반복 송신 (값 갱신)\n"
            "  show                               반복 송신 중인 값 출력\n"
            "  clear                              반복 송신 중지\n"
            "  list                               DBC 에 정의된 전체 신호 출력\n"
            "  test                               고정 테스트 프레임(0x123) 1회 송신\n"
            "  quit                               종료\n"
            "\n예) Vehicle_speed 80\n"
            << std::endl;
    }

    // 프레임 생성 후 송신. 인코딩된 프레임 수를 반환
    size_t send_values(can_interface::Bus& bus,
                       const can_interface::DBC& dbc,
                       const std::map<std::string, double>& values)
    {
        auto frames = dbc.create_frames_by_signal_names(values);
        std::lock_guard<std::mutex> lock(bus_mutex);
        for (const auto& frame : frames) {
            bus.send(frame);
        }
        return frames.size();
    }

    // 토큰을 <신호명, 값> 쌍으로 변환. 형식이 어긋나면 false
    bool parse_pairs(const std::vector<std::string>& tokens,
                     size_t start,
                     const can_interface::DBC& dbc,
                     std::map<std::string, double>& out)
    {
        if (tokens.size() == start || (tokens.size() - start) % 2 != 0) {
            std::cout << "신호명과 값을 쌍으로 입력해야 함" << std::endl;
            return false;
        }

        for (size_t i = start; i < tokens.size(); i += 2) {
            const std::string& name = tokens[i];

            // DBC 에 없는 신호는 create_frames_by_signal_names 가 조용히 건너뛰므로 먼저 검사
            uint32_t msg_id;
            if (!dbc.find_message_id_by_signal(name, msg_id)) {
                std::cout << "DBC 에 없는 신호: " << name << std::endl;
                return false;
            }

            try {
                out[name] = std::stod(tokens[i + 1]);
            } catch (const std::exception&) {
                std::cout << "숫자로 해석할 수 없는 값: " << tokens[i + 1] << std::endl;
                return false;
            }
        }
        return true;
    }

    void input_loop(const can_interface::DBC& dbc, can_interface::Bus& bus)
    {
        std::string line;
        while (running && std::getline(std::cin, line)) {
            std::istringstream iss(line);
            std::vector<std::string> tokens;
            std::string token;
            while (iss >> token) {
                tokens.push_back(token);
            }
            if (tokens.empty()) {
                continue;
            }

            const std::string& cmd = tokens[0];

            if (cmd == "quit" || cmd == "exit") {
                running = false;
                break;
            }
            if (cmd == "help") {
                print_usage();
                continue;
            }
            if (cmd == "list") {
                dbc.print_signal_map();
                continue;
            }
            if (cmd == "test") {
                std::lock_guard<std::mutex> lock(bus_mutex);
                bus.send(can_frame_generator::generate_test());
                std::cout << "테스트 프레임 송신" << std::endl;
                continue;
            }
            if (cmd == "clear") {
                std::lock_guard<std::mutex> lock(values_mutex);
                held_values.clear();
                std::cout << "반복 송신 중지" << std::endl;
                continue;
            }
            if (cmd == "show") {
                std::lock_guard<std::mutex> lock(values_mutex);
                if (held_values.empty()) {
                    std::cout << "(반복 송신 중인 신호 없음)" << std::endl;
                }
                for (const auto& [name, value] : held_values) {
                    std::cout << "  " << name << " = " << value << std::endl;
                }
                continue;
            }

            // hold: 반복 송신 목록에 추가/갱신
            if (cmd == "hold") {
                std::map<std::string, double> values;
                if (!parse_pairs(tokens, 1, dbc, values)) {
                    continue;
                }
                {
                    std::lock_guard<std::mutex> lock(values_mutex);
                    for (const auto& [name, value] : values) {
                        held_values[name] = value;
                    }
                }
                std::cout << "반복 송신 갱신: ";
                for (const auto& [name, value] : values) {
                    std::cout << name << "=" << value << " ";
                }
                std::cout << std::endl;
                continue;
            }

            // 그 외에는 <신호명> <값> 쌍으로 보고 즉시 1회 송신
            std::map<std::string, double> values;
            if (!parse_pairs(tokens, (cmd == "once") ? 1 : 0, dbc, values)) {
                continue;
            }
            size_t sent = send_values(bus, dbc, values);
            std::cout << "1회 송신: 신호 " << values.size()
                      << "개 -> 프레임 " << sent << "개" << std::endl;
        }

        // 표준 입력이 닫히면(EOF, 파이프 종료) 송신 루프도 함께 끝낸다
        running = false;
    }
}

int main(int argc, char * argv[])
{
    // 시그널 핸들러 등록 (Ctrl+C 처리)
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    // 인자로 DBC 경로를 받는다. 없으면 환경변수 CAN_DBC_PATH, 그것도 없으면 기본 경로
    const std::string dbc_path = (argc > 1) ? argv[1] : "";

    try {
        // CAN Bus 생성 및 연결
        can_interface::Bus bus("vcan0");

        // DBC 는 시작할 때 한 번만 파싱
        can_interface::DBC dbc(dbc_path);

        std::cout << bus.getChannel() << "에 연결됨." << std::endl;
        std::cout << "DBC: " << dbc.path()
                  << " (메시지 " << dbc.message_count() << "개)" << std::endl;
        print_usage();

        // 표준 입력을 받는 스레드. getline 이 블로킹이라 분리해서 돌린다
        std::thread input_thread(input_loop, std::cref(dbc), std::ref(bus));
        input_thread.detach();

        while (running) {
            std::map<std::string, double> values;
            {
                std::lock_guard<std::mutex> lock(values_mutex);
                values = held_values;
            }

            // 목록이 비어 있으면 아무것도 보내지 않는다
            if (!values.empty()) {
                send_values(bus, dbc, values);
            }

            // 100ms 대기 (초당 10회 송신)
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
