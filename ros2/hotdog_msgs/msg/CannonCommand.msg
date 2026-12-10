# 물대포 명령. 각도는 몸이 수평이라고 보고 계산한 것이다 (시뮬레이터가 몸의 기울기에 맞춰 고친다).
builtin_interfaces/Time stamp   # 이 명령을 만들 때 쓴 odom 의 시각
float32 pan                     # 왼쪽이 + (rad)
float32 tilt                    # 아래쪽이 + (rad)
bool spray                      # 물을 쏜다
