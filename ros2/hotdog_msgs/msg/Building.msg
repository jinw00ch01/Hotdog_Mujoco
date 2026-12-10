# 건물 도면: 층마다의 지도, 계단, 돌아올 곳. 시뮬레이터가 한 번 내보낸다 (transient local).
FloorMap[] floors
float64 floor_height        # 층고 (m)
float64[8] stairs           # 오르는 쪽 입구, 오르는 쪽 계단참, 내려오는 쪽 계단참, 내려오는 쪽 입구의 x, y
float64 home_x              # 임무를 마치고 돌아올 곳
float64 home_y
