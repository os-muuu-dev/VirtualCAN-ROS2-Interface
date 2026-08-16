#ifndef CAN_INTERFACE_DBC_TYPES_H
#define CAN_INTERFACE_DBC_TYPES_H

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace can_interface
{

/// @brief DBC 시그널 정의
struct SignalDef {
    std::string name;           ///< 시그널 이름 (예: "Vehicle_speed")
    uint32_t    start_bit;      ///< DBC 상의 시작 비트
    uint32_t    length;         ///< 비트 길이
    double      factor;         ///< 스케일 팩터
    double      offset;         ///< 오프셋
    double      minimum;        ///< 최솟값
    double      maximum;        ///< 최댓값
    bool        is_signed;      ///< 부호 여부
    bool        is_big_endian;  ///< Big Endian(Motorola) 여부
    std::string unit;           ///< 단위 (예: "km/h")
};

/// @brief DBC 메시지 정의
struct MessageDef {
    uint64_t    id;             ///< CAN ID
    std::string name;           ///< 메시지 이름
    uint32_t    dlc;            ///< Data Length Code
    std::vector<SignalDef> signals;
};

/// @brief DBC 로드 결과 — 전체 네트워크
struct DbcNetwork {
    std::string                    dbc_path;
    std::map<uint64_t, MessageDef> messages;   ///< ID → MessageDef
};

}  // namespace can_interface

#endif
