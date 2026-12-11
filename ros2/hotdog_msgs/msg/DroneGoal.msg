# 드론이 다음에 갈 자리. 정찰 노드가 drone/odom 을 받을 때마다 낸다.
builtin_interfaces/Time stamp   # 이 명령을 만들 때 쓴 odom 의 시각 (시뮬레이터가 발을 맞추는 데 쓴다)
bool fly                        # false 면 이착륙장에 앉아 있는다 (아래 값은 뜻이 없다)
geometry_msgs/Point position    # 세계 좌표 (m)
float32 yaw                     # 바라볼 방향 (rad)
float32 speed                   # 그 자리로 가는 속도 한도 (m/s)
