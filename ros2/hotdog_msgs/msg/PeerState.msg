# 로봇 한 대가 다른 로봇들에게 알리는 소식: 어디 있는지, 계단의 어느 구간을 차지했는지 (제어 틱마다).
builtin_interfaces/Time stamp
int32 id                    # 로봇 번호 (0 부터)
geometry_msgs/Point position
int32 claim_lo              # 계단 차지: lo 층 계단 앞 ~ hi 층 계단 앞 (없으면 0)
int32 claim_hi
int32 claim_dir             # +1 올라가는 중, -1 내려가는 중, 0 계단 앞에 있기만 함
int32 claim_stop            # 그 방향으로 가다가 계단을 벗어날 층
