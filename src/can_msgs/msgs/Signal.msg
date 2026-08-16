# DBC 로 디코딩된 신호 1개의 물리값
#
# header.stamp    : 원본 프레임 수신 시각
# header.frame_id : 소스 버스 이름 (예: "vcan0")
std_msgs/Header header

string  name     # 신호 이름 (예: "Vehicle_speed")
float64 value    # factor/offset 이 적용된 물리값
string  unit     # 단위 (예: "km/h")
