# 임무 상태기계의 지금 상태.
uint8 IDLE=0
uint8 SEARCH=1
uint8 SCAN=2
uint8 APPROACH=3
uint8 EXTINGUISH=4
uint8 STAIRS=5
uint8 RETURN=6
uint8 DONE=7
uint8 FAILED=8
uint8 RECOVER=9

std_msgs/Header header
uint8 state
bool started
bool paused
int32 floor
int32 target                # 지금 끄려는 불의 번호 (없으면 -1)
int32 viewpoints_done       # 이 층에서 다녀온 살필 곳
int32 viewpoints_total
geometry_msgs/Point goal    # 지금 가고 있는 곳
bool waiting_person         # 사람이 지나가기를 기다리느라 서 있다
bool waiting                # 다른 로봇이 계단이나 길을 비켜 주기를 기다리느라 서 있다
int32 robot                 # 로봇 번호 (0 부터)
int32[] target_floors       # 이 로봇이 맡은 층 (팀 계획을 받았거나 임무를 시작한 뒤에)
MissionObject[] objects
