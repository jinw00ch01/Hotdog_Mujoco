# 카메라가 본 것 하나.
uint8 FIRE=0
uint8 SMOKE=1
uint8 PERSON=2

uint8 kind
geometry_msgs/Point position    # 세계 좌표 (m)
float32 size                    # 바닥에서 차지하는 반지름 (m)
float32 distance                # 카메라에서의 거리 (m). 모르면 0
int32[4] box                    # 그림에서의 상자: 왼쪽, 위, 오른쪽, 아래 (픽셀). 없으면 모두 0
int32 track                     # 사람: 같은 사람이면 같은 번호 (모르면 0)
bool upright                    # 사람: 서 있거나 걷는 사람 (쓰러진 사람이 아니다)
int32 floor                     # 드론이 본 것: 높이로 정한 층 (옥상은 층 수 + 1, 모르면 0). 로봇의 감지에서는 0
bool outside                    # 드론이 본 것: 건물 밖에 있는 것 (창밖으로 새는 연기)
