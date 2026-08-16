#ifndef CAN_INTERFACE_DBC_LOADER_H
#define CAN_INTERFACE_DBC_LOADER_H

#include <memory>
#include <string>

#include "can_interface/dbc_types.h"

namespace can_interface
{

/// @brief DBC 파일을 로드하여 DbcNetwork를 생성하는 유틸리티 클래스
class DbcLoader
{
public:
    /// @brief DBC 파일 전체를 로드하여 DbcNetwork 반환
    /// @param dbc_path DBC 파일 경로
    /// @throws std::runtime_error 파일 열기/파싱 실패 시
    static std::unique_ptr<DbcNetwork> load(const std::string& dbc_path);
};

}  // namespace can_interface

#endif
