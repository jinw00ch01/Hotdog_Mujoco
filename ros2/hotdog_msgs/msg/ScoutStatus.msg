# 정찰 드론의 상태와 보고. state 는 hotdog::ScoutState 의 값이다.
uint8 IDLE=0
uint8 TAKEOFF=1
uint8 ASCEND=2
uint8 ROOF=3
uint8 DESCEND=4
uint8 WATCH=5

std_msgs/Header header
uint8 state
bool started
bool paused
bool scan_done
bool scout                      # 정찰을 켜 두었다 (꺼 두면 드론은 앉아 있고, 로봇들은 미리 아는 화재 층으로 간다)
bool dispatch                   # 임무 개시를 받았다: 정찰이 끝나면 (정찰을 껐으면 바로) 로봇들을 출동시킨다
float32 progress                # 정찰이 얼마나 진행됐는지 (0 ~ 1)
int32[] fire_floors             # 불이나 실내 연기가 확인된 층
int32[] summary                 # 확인된 것을 층마다 센 것: 층, 불, 연기, 사람, 창밖 연기 가 차례로 되풀이된다
ScoutSighting[] sightings
