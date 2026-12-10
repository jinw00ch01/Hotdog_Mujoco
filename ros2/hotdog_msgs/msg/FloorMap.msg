# 한 층의 격자 지도와 살필 곳.
int32 floor
uint32 width                # 가로 칸 수
uint32 height               # 세로 칸 수
float64 resolution          # 한 칸의 크기 (m)
float64 origin_x            # 칸 (0, 0) 의 왼쪽 아래 모서리 (m)
float64 origin_y
uint8[] occupied            # height 줄 x width 칸, 줄 먼저. 1 이면 몸 높이에서 막힌 칸
uint8[] high                # 같은 크기. 1 이면 카메라 높이에서도 막힌 칸 (벽, 키 큰 가구)
float64[] viewpoints        # 살필 곳: x, y, 둘러볼지(0/1) 가 차례로
