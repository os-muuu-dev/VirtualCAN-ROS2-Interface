#ifndef CAN_INTERFACE_DBC_HPP
#define CAN_INTERFACE_DBC_HPP

#include <string>
#include <map>
#include <vector>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <algorithm>
#include <iostream>
#include <cstring>
#include <optional>
#include <linux/can.h>

namespace can_interface
{

// 신호 정보 구조체
struct SignalInfo
{
    std::string name;
    int start_bit;
    int length;
    std::string byte_order;
    bool is_signed;
    double factor;
    double offset;
    std::string unit;
};

class DBC
{
public:
    DBC(const std::string& csv_path = "/home/sportage_ws/dbc/Sportage_CAN_ver01.csv")
        : csv_path_(csv_path)
    {
        init();
    }

    ~DBC()
    {
    }

    void init()
    {
        load_csv();
    }

    // 특정 CAN ID의 신호 목록 가져오기
    std::vector<SignalInfo> get_signals(uint32_t msg_id) const
    {
        auto it = signal_map_.find(msg_id);
        if (it != signal_map_.end()) {
            return it->second;
        }
        return std::vector<SignalInfo>();
    }

    // 신호 이름으로 Message ID 찾기
    bool find_message_id_by_signal(const std::string& signal_name, uint32_t& msg_id) const
    {
        for (const auto& [id, signals] : signal_map_) {
            for (const auto& signal : signals) {
                if (signal.name == signal_name) {
                    msg_id = id;
                    return true;
                }
            }
        }
        return false;
    }

    // 신호 이름으로 SignalInfo 가져오기
    bool get_signal_info(const std::string& signal_name, SignalInfo& info) const
    {
        for (const auto& [id, signals] : signal_map_) {
            for (const auto& signal : signals) {
                if (signal.name == signal_name) {
                    info = signal;
                    return true;
                }
            }
        }
        return false;
    }

    // CAN Frame에서 특정 신호 추출 (디코딩)
    double extract_signal(const struct can_frame& frame, const SignalInfo& signal_info) const
    {
        // 8바이트 데이터를 uint64_t로 변환
        uint64_t data = 0;
        
        if (signal_info.byte_order == "little_endian") {
            // Little Endian
            for (int i = 0; i < 8; i++) {
                data |= ((uint64_t)frame.data[i]) << (i * 8);
            }
        } else {
            // Big Endian
            for (int i = 0; i < 8; i++) {
                data |= ((uint64_t)frame.data[i]) << ((7 - i) * 8);
            }
        }

        // 비트 마스킹으로 신호 추출
        uint64_t mask = (1ULL << signal_info.length) - 1;
        uint64_t raw = (data >> signal_info.start_bit) & mask;

        // Signed 처리
        int64_t signed_raw = raw;
        if (signal_info.is_signed && (raw & (1ULL << (signal_info.length - 1)))) {
            signed_raw = raw - (1LL << signal_info.length);
        }

        // Factor와 Offset 적용
        return (signed_raw * signal_info.factor) + signal_info.offset;
    }

    // 특정 신호 이름으로 값 추출
    bool extract_signal_by_name(const struct can_frame& frame, 
                                const std::string& signal_name, 
                                double& value) const
    {
        uint32_t msg_id = frame.can_id;
        auto signals = get_signals(msg_id);
        
        for (const auto& signal : signals) {
            if (signal.name == signal_name) {
                value = extract_signal(frame, signal);
                return true;
            }
        }
        return false;
    }

    // 모든 신호 추출
    std::map<std::string, double> extract_all_signals(const struct can_frame& frame) const
    {
        std::map<std::string, double> results;
        uint32_t msg_id = frame.can_id;
        auto signals = get_signals(msg_id);
        
        for (const auto& signal : signals) {
            results[signal.name] = extract_signal(frame, signal);
        }
        return results;
    }

    // Message ID와 신호 값들로 Frame 생성
    std::optional<struct can_frame> create_frame(uint32_t msg_id,
                                                  const std::map<std::string, double>& signal_values) const
    {
        // 1. Message ID로 신호 목록 가져오기
        auto signals = get_signals(msg_id);
        if (signals.empty()) {
            return std::nullopt;  // 해당 Message ID가 없음
        }

        // 2. CAN Frame 초기화
        struct can_frame frame;
        std::memset(&frame, 0, sizeof(struct can_frame));
        frame.can_id = msg_id;
        frame.can_dlc = 8;

        // 3. 각 신호를 인코딩
        for (const auto& [signal_name, value] : signal_values) {
            // 해당 Message ID에 속한 신호인지 확인
            bool found = false;
            for (const auto& signal : signals) {
                if (signal.name == signal_name) {
                    encode_signal(frame, signal, value);
                    found = true;
                    break;
                }
            }
            if (!found) {
                // 신호가 해당 Message에 속하지 않음
                return std::nullopt;
            }
        }

        return frame;
    }

    // 신호 이름만으로 Frame 생성 (Message ID 자동)
    std::optional<struct can_frame> create_frame_by_signal_name(const std::string& signal_name,
                                                                 double value) const
    {
        // 1. 신호 이름으로 Message ID 찾기
        uint32_t msg_id;
        if (!find_message_id_by_signal(signal_name, msg_id)) {
            return std::nullopt;  // 신호를 찾을 수 없음
        }

        // 2. 해당 Message ID로 Frame 생성
        std::map<std::string, double> signal_values;
        signal_values[signal_name] = value;
        return create_frame(msg_id, signal_values);
    }

    // 여러 신호 이름으로 Frame 생성 (자동 그룹핑)
    std::vector<struct can_frame> create_frames_by_signal_names(
        const std::map<std::string, double>& signal_values) const
    {
        // Message ID별로 신호 그룹핑
        std::map<uint32_t, std::map<std::string, double>> grouped_signals;

        for (const auto& [signal_name, value] : signal_values) {
            uint32_t msg_id;
            if (find_message_id_by_signal(signal_name, msg_id)) {
                grouped_signals[msg_id][signal_name] = value;
            }
        }

        // 각 Message ID별로 Frame 생성
        std::vector<struct can_frame> frames;
        for (const auto& [msg_id, signals] : grouped_signals) {
            auto frame_opt = create_frame(msg_id, signals);
            if (frame_opt) {
                frames.push_back(*frame_opt);
            }
        }

        return frames;
    }

    // 신호 정보 출력 (디버깅용)
    void print_signal_info(const std::string& signal_name) const
    {
        uint32_t msg_id;
        if (find_message_id_by_signal(signal_name, msg_id)) {
            auto signals = get_signals(msg_id);
            for (const auto& signal : signals) {
                if (signal.name == signal_name) {
                    std::cout << "Signal Name: " << signal.name << std::endl;
                    std::cout << "Message ID: 0x" << std::hex << msg_id << std::dec << std::endl;
                    std::cout << "Start Bit: " << signal.start_bit << std::endl;
                    std::cout << "Length: " << signal.length << std::endl;
                    std::cout << "Factor: " << signal.factor << std::endl;
                    std::cout << "Offset: " << signal.offset << std::endl;
                    std::cout << "Unit: " << signal.unit << std::endl;
                    return;
                }
            }
        }
        std::cout << "Signal not found: " << signal_name << std::endl;
    }

    // 로드된 신호 정보 출력
    void print_signal_map() const
    {
        for (const auto& [msg_id, signals] : signal_map_) {
            std::cout << "Message ID: 0x" << std::hex << msg_id << std::dec << std::endl;
            for (const auto& signal : signals) {
                std::cout << "  Signal: " << signal.name 
                          << ", Start: " << signal.start_bit
                          << ", Length: " << signal.length
                          << ", Factor: " << signal.factor
                          << ", Offset: " << signal.offset
                          << ", Unit: " << signal.unit << std::endl;
            }
        }
    }

private:
    std::string csv_path_;
    std::map<uint32_t, std::vector<SignalInfo>> signal_map_;

    // CSV 파일 로드
    void load_csv()
    {
        std::ifstream file(csv_path_);
        if (!file.is_open()) {
            throw std::runtime_error("CSV 파일을 열 수 없습니다: " + csv_path_);
        }

        std::string line;
        bool is_header = true;

        while (std::getline(file, line)) {
            // 헤더 스킵
            if (is_header) {
                is_header = false;
                continue;
            }

            // 빈 줄 스킵
            if (line.empty()) {
                continue;
            }

            // CSV 파싱
            std::vector<std::string> tokens = parse_csv_line(line);

            if (tokens.size() < 13) {
                continue;  // 필드가 부족하면 스킵
            }

            try {
                // CSV 포맷: Message Name, Message ID, Message Length, Signal Name, Start Bit, Signal Length,
                //           Byte Order, Signed, Factor, Offset, Minimum, Maximum, Unit, ...

                // Message ID 파싱 (16진수) - tokens[1]
                uint32_t msg_id = std::stoul(tokens[1], nullptr, 16);

                // SignalInfo 생성
                SignalInfo signal;
                signal.name = tokens[3];  // Signal Name
                signal.start_bit = std::stoi(tokens[4]);  // Start Bit
                signal.length = std::stoi(tokens[5]);  // Signal Length
                signal.byte_order = tokens[6];  // Byte Order
                signal.is_signed = (to_lower(tokens[7]) == "true");  // Signed
                signal.factor = std::stod(tokens[8]);  // Factor
                signal.offset = std::stod(tokens[9]);  // Offset
                signal.unit = tokens[12];  // Unit

                // signal_map_에 추가
                signal_map_[msg_id].push_back(signal);

            } catch (const std::exception& e) {
                // 파싱 에러 무시하고 다음 줄로
                continue;
            }
        }

        file.close();
    }

    // 신호를 CAN Frame에 인코딩
    void encode_signal(struct can_frame& frame, 
                      const SignalInfo& signal_info, 
                      double value) const
    {
        // Factor와 Offset 역적용
        int64_t raw = (int64_t)((value - signal_info.offset) / signal_info.factor);

        // Unsigned로 변환 (음수 처리)
        uint64_t unsigned_raw;
        if (signal_info.is_signed && raw < 0) {
            unsigned_raw = (1LL << signal_info.length) + raw;
        } else {
            unsigned_raw = raw;
        }

        // 비트 마스크 적용 (범위 제한)
        uint64_t mask = (1ULL << signal_info.length) - 1;
        unsigned_raw &= mask;

        // 시작 비트 위치로 시프트
        uint64_t shifted_data = unsigned_raw << signal_info.start_bit;

        // Byte Order에 따라 프레임 데이터에 쓰기
        if (signal_info.byte_order == "little_endian") {
            // Little Endian
            for (int i = 0; i < 8; i++) {
                frame.data[i] |= (shifted_data >> (i * 8)) & 0xFF;
            }
        } else {
            // Big Endian
            for (int i = 0; i < 8; i++) {
                frame.data[i] |= (shifted_data >> ((7 - i) * 8)) & 0xFF;
            }
        }
    }

    // CSV 한 줄 파싱 (쉼표로 구분, 따옴표 처리)
    std::vector<std::string> parse_csv_line(const std::string& line) const
    {
        std::vector<std::string> tokens;
        std::string token;
        bool in_quotes = false;

        for (char c : line) {
            if (c == '"') {
                in_quotes = !in_quotes;
            } else if (c == ',' && !in_quotes) {
                tokens.push_back(trim(token));
                token.clear();
            } else {
                token += c;
            }
        }
        tokens.push_back(trim(token));

        return tokens;
    }

    // 문자열 앞뒤 공백 제거
    std::string trim(const std::string& str) const
    {
        size_t first = str.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) {
            return "";
        }
        size_t last = str.find_last_not_of(" \t\r\n");
        return str.substr(first, (last - first + 1));
    }

    // 소문자 변환
    std::string to_lower(const std::string& str) const
    {
        std::string result = str;
        std::transform(result.begin(), result.end(), result.begin(), ::tolower);
        return result;
    }
};

}

#endif