# 로봇 둘레에 지금 보이는, 서 있거나 걷는 사람 하나.
int32 id                        # 추적 번호 (Detection 의 track 과 같은 번호)
geometry_msgs/Point position    # 발 자리, 세계 좌표 (m)
float32 vx                      # 속도 (m/s)
float32 vy
