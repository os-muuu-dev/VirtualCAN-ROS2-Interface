# DBC 로 디코딩된 CAN 메시지 1개
#
# header.stamp    : 원본 프레임 수신 시각
# header.frame_id : 소스 버스 이름 (예: "vcan0")
std_msgs/Header header

uint32 id            # CAN ID
string name          # DBC 상의 메시지 이름 (예: "CONTROL_MSG_1")

# 같은 인덱스끼리 대응. factor/offset 이 적용된 물리값
string[]  signal_names
float64[] signal_values
string[]  signal_units
