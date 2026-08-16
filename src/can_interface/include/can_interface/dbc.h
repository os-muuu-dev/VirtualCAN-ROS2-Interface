#ifndef CAN_INTERFACE_DBC_HPP
#define CAN_INTERFACE_DBC_HPP

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <map>
#include <optional>
#include <string>
#include <vector>
#include <linux/can.h>

#include "can_interface/dbc_loader.h"
#include "can_interface/dbc_types.h"

namespace can_interface
{

/// @brief 기존 코드 호환용 별칭
using SignalInfo = SignalDef;

/// @brief DBC 파일을 로드해 신호를 인코딩/디코딩한다.
///
/// 비트 배치 규칙은 can_parser 의 CanDecoder 와 동일하다.
///  - Little Endian : start_bit 은 LSB 위치, 8바이트를 LE 64비트로 보고 시프트
///  - Big Endian    : start_bit 은 MSB 위치, Motorola 순서로 비트를 수집
class DBC
{
public:
    /// @param dbc_path DBC 파일 경로.
    ///        비우면 환경변수 CAN_DBC_PATH, 그것도 없으면 dbc/Sportage_CAN_ver01.dbc
    explicit DBC(const std::string& dbc_path = "")
    {
        std::string path = dbc_path;
        if (path.empty()) {
            const char* env = std::getenv("CAN_DBC_PATH");
            path = env ? env : "dbc/Sportage_CAN_ver01.dbc";
        }
        network_ = DbcLoader::load(path);
    }

    const std::string& path() const { return network_->dbc_path; }

    size_t message_count() const { return network_->messages.size(); }

    // ── 조회 ────────────────────────────────────────────────────

    /// @brief DBC 에 정의된 전체 Message ID 목록 (오름차순)
    std::vector<uint32_t> message_ids() const
    {
        std::vector<uint32_t> ids;
        ids.reserve(network_->messages.size());
        for (const auto& [id, msg] : network_->messages) {
            (void)msg;
            ids.push_back(static_cast<uint32_t>(id));
        }
        return ids;
    }

    /// @brief Message ID 에 해당하는 DBC 상의 메시지 이름. 없으면 빈 문자열
    std::string message_name(uint32_t msg_id) const
    {
        auto it = network_->messages.find(msg_id);
        return (it != network_->messages.end()) ? it->second.name : std::string();
    }

    std::vector<SignalDef> get_signals(uint32_t msg_id) const
    {
        auto it = network_->messages.find(msg_id);
        if (it != network_->messages.end()) {
            return it->second.signals;
        }
        return {};
    }

    /// @brief 신호 이름으로 소속 Message ID 찾기
    bool find_message_id_by_signal(const std::string& signal_name, uint32_t& msg_id) const
    {
        for (const auto& [id, msg] : network_->messages) {
            for (const auto& signal : msg.signals) {
                if (signal.name == signal_name) {
                    msg_id = static_cast<uint32_t>(id);
                    return true;
                }
            }
        }
        return false;
    }

    bool get_signal_info(const std::string& signal_name, SignalDef& info) const
    {
        for (const auto& [id, msg] : network_->messages) {
            (void)id;
            for (const auto& signal : msg.signals) {
                if (signal.name == signal_name) {
                    info = signal;
                    return true;
                }
            }
        }
        return false;
    }

    // ── 디코딩 ──────────────────────────────────────────────────

    double extract_signal(const struct can_frame& frame, const SignalDef& sig) const
    {
        uint8_t buf[8] = {0};
        const size_t copy_len = (frame.can_dlc < 8) ? frame.can_dlc : 8;
        std::memcpy(buf, frame.data, copy_len);

        const uint64_t raw = sig.is_big_endian ? read_bits_be(buf, sig)
                                               : read_bits_le(buf, sig);
        return to_physical(raw, sig);
    }

    bool extract_signal_by_name(const struct can_frame& frame,
                                const std::string& signal_name,
                                double& value) const
    {
        for (const auto& signal : get_signals(frame.can_id)) {
            if (signal.name == signal_name) {
                value = extract_signal(frame, signal);
                return true;
            }
        }
        return false;
    }

    std::map<std::string, double> extract_all_signals(const struct can_frame& frame) const
    {
        std::map<std::string, double> results;
        for (const auto& signal : get_signals(frame.can_id)) {
            results[signal.name] = extract_signal(frame, signal);
        }
        return results;
    }

    // ── 인코딩 ──────────────────────────────────────────────────

    /// @brief Message ID 와 신호 값들로 프레임 생성
    /// @return 해당 ID 가 없거나, 값 중 하나가 그 메시지 소속이 아니면 nullopt
    std::optional<struct can_frame> create_frame(
        uint32_t msg_id,
        const std::map<std::string, double>& signal_values) const
    {
        auto it = network_->messages.find(msg_id);
        if (it == network_->messages.end()) {
            return std::nullopt;
        }
        const auto& msg = it->second;

        struct can_frame frame;
        std::memset(&frame, 0, sizeof(frame));
        frame.can_id = msg_id;
        frame.can_dlc = static_cast<uint8_t>((msg.dlc > 8) ? 8 : msg.dlc);

        for (const auto& [name, value] : signal_values) {
            const SignalDef* target = nullptr;
            for (const auto& signal : msg.signals) {
                if (signal.name == name) {
                    target = &signal;
                    break;
                }
            }
            if (!target) {
                return std::nullopt;  // 이 메시지 소속이 아닌 신호
            }
            encode_signal(frame, *target, value);
        }

        return frame;
    }

    /// @brief 신호 이름만으로 프레임 생성 (Message ID 자동 탐색)
    std::optional<struct can_frame> create_frame_by_signal_name(
        const std::string& signal_name, double value) const
    {
        uint32_t msg_id;
        if (!find_message_id_by_signal(signal_name, msg_id)) {
            return std::nullopt;
        }
        return create_frame(msg_id, {{signal_name, value}});
    }

    /// @brief 여러 신호를 Message ID 별로 자동 그룹핑해 프레임 생성
    /// @note DBC 에 없는 신호 이름은 조용히 건너뛴다
    std::vector<struct can_frame> create_frames_by_signal_names(
        const std::map<std::string, double>& signal_values) const
    {
        std::map<uint32_t, std::map<std::string, double>> grouped;
        for (const auto& [name, value] : signal_values) {
            uint32_t msg_id;
            if (find_message_id_by_signal(name, msg_id)) {
                grouped[msg_id][name] = value;
            }
        }

        std::vector<struct can_frame> frames;
        for (const auto& [msg_id, values] : grouped) {
            if (auto frame = create_frame(msg_id, values)) {
                frames.push_back(*frame);
            }
        }
        return frames;
    }

    // ── 출력 ────────────────────────────────────────────────────

    void print_signal_info(const std::string& signal_name) const
    {
        SignalDef info;
        uint32_t msg_id;
        if (!get_signal_info(signal_name, info) ||
            !find_message_id_by_signal(signal_name, msg_id)) {
            std::cout << "Signal not found: " << signal_name << std::endl;
            return;
        }
        std::cout << "Signal Name: " << info.name << "\n"
                  << "Message ID: 0x" << std::hex << msg_id << std::dec << "\n"
                  << "Start Bit: " << info.start_bit << "\n"
                  << "Length: " << info.length << "\n"
                  << "Byte Order: " << (info.is_big_endian ? "big_endian" : "little_endian") << "\n"
                  << "Signed: " << (info.is_signed ? "true" : "false") << "\n"
                  << "Factor: " << info.factor << "\n"
                  << "Offset: " << info.offset << "\n"
                  << "Range: [" << info.minimum << ", " << info.maximum << "]\n"
                  << "Unit: " << info.unit << std::endl;
    }

    void print_signal_map() const
    {
        for (const auto& [msg_id, msg] : network_->messages) {
            std::cout << "Message 0x" << std::hex << msg_id << std::dec
                      << " " << msg.name << " (dlc " << msg.dlc << ")" << std::endl;
            for (const auto& signal : msg.signals) {
                std::cout << "  " << signal.name
                          << "  [" << signal.minimum << " ~ " << signal.maximum << "]"
                          << " " << signal.unit
                          << "  start=" << signal.start_bit
                          << " len=" << signal.length
                          << " " << (signal.is_big_endian ? "BE" : "LE")
                          << (signal.is_signed ? " signed" : "")
                          << std::endl;
            }
        }
    }

private:
    std::unique_ptr<DbcNetwork> network_;

    static uint64_t mask_of(uint32_t length)
    {
        return (length < 64) ? ((1ULL << length) - 1) : ~0ULL;
    }

    static double to_physical(uint64_t raw, const SignalDef& sig)
    {
        double value;
        if (sig.is_signed && sig.length < 64 && (raw & (1ULL << (sig.length - 1)))) {
            value = -static_cast<double>((1ULL << sig.length) - raw);
        } else {
            value = static_cast<double>(raw);
        }
        return value * sig.factor + sig.offset;
    }

    static uint64_t to_raw(double value, const SignalDef& sig)
    {
        const int64_t scaled = static_cast<int64_t>(
            std::llround((value - sig.offset) / sig.factor));

        uint64_t raw;
        if (sig.is_signed && scaled < 0) {
            raw = static_cast<uint64_t>((1LL << sig.length) + scaled);
        } else {
            raw = static_cast<uint64_t>(scaled);
        }
        return raw & mask_of(sig.length);
    }

    // Little Endian: start_bit 은 LSB 위치
    static uint64_t read_bits_le(const uint8_t* data, const SignalDef& sig)
    {
        uint64_t raw64 = 0;
        for (int i = 0; i < 8; ++i) {
            raw64 |= static_cast<uint64_t>(data[i]) << (8 * i);
        }
        return (raw64 >> sig.start_bit) & mask_of(sig.length);
    }

    // Big Endian(Motorola): start_bit 은 MSB 위치
    static uint64_t read_bits_be(const uint8_t* data, const SignalDef& sig)
    {
        uint64_t raw = 0;
        uint32_t collected = 0;
        uint32_t byte_idx = sig.start_bit / 8;
        int32_t  bit_idx  = static_cast<int32_t>(sig.start_bit % 8);

        while (collected < sig.length && byte_idx < 8) {
            raw = (raw << 1) | ((data[byte_idx] >> bit_idx) & 0x01);
            ++collected;
            if (--bit_idx < 0) {
                bit_idx = 7;
                ++byte_idx;
            }
        }
        return raw;
    }

    /// @brief read_bits_* 의 역연산. 해당 비트 자리만 덮어쓴다.
    static void encode_signal(struct can_frame& frame, const SignalDef& sig, double value)
    {
        const uint64_t raw = to_raw(value, sig);

        if (!sig.is_big_endian) {
            uint64_t raw64 = 0;
            for (int i = 0; i < 8; ++i) {
                raw64 |= static_cast<uint64_t>(frame.data[i]) << (8 * i);
            }
            raw64 &= ~(mask_of(sig.length) << sig.start_bit);
            raw64 |= (raw & mask_of(sig.length)) << sig.start_bit;
            for (int i = 0; i < 8; ++i) {
                frame.data[i] = static_cast<uint8_t>((raw64 >> (8 * i)) & 0xFF);
            }
            return;
        }

        uint32_t byte_idx = sig.start_bit / 8;
        int32_t  bit_idx  = static_cast<int32_t>(sig.start_bit % 8);

        for (uint32_t i = 0; i < sig.length && byte_idx < 8; ++i) {
            const uint8_t bit = (raw >> (sig.length - 1 - i)) & 0x01;
            frame.data[byte_idx] &= static_cast<uint8_t>(~(1u << bit_idx));
            frame.data[byte_idx] |= static_cast<uint8_t>(bit << bit_idx);
            if (--bit_idx < 0) {
                bit_idx = 7;
                ++byte_idx;
            }
        }
    }
};

}  // namespace can_interface

#endif
