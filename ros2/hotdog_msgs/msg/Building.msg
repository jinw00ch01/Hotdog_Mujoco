# 건물 도면: 층마다의 지도, 계단, 돌아올 곳. 시뮬레이터가 한 번 내보낸다 (transient local).
FloorMap[] floors
float64 floor_height        # 층고 (m)
float64 size_x              # 건물 바닥의 크기 (m). 남쪽 외벽이 y = 0 에 x 0 ~ size_x 로 서 있다 (드론 정찰 경로용)
float64 size_y
float64[8] stairs           # 오르는 쪽 입구, 오르는 쪽 계단참, 내려오는 쪽 계단참, 내려오는 쪽 입구의 x, y
float64 home_x              # 임무를 마치고 돌아올 곳
float64 home_y
float64[4] stair_zone       # 계단실이 차지하는 네모의 x0, y0, x1, y1 (모두 0 이면 없음). 이 안의 불은 계단 앞에서 끈다
int32[] target_floors       # 수색할 층 (비면 모든 층). 나머지 층은 계단만 지나간다. 팀으로 돌릴 때는 정찰 없이 미리 아는
                            # 화재 층이고 (비면 드론이 알려 준다), 로봇마다 맡을 층은 team/plan 으로 온다
float64 stair_hold_up       # 걸어 다니는 사람이 있을 때: 계단을 오르기 전에 계단 앞 어귀에서 머무는 시간 (s). 없으면 0
float64 stair_hold_down     # 내려가기 전에 머무는 시간 (s)
