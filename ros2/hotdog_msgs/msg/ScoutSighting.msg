# 드론이 본 것 하나 (여러 번 본 것을 묶은 것).
int32 id
uint8 kind                      # Detection 의 FIRE, SMOKE, PERSON
int32 floor                     # 옥상은 층 수 + 1. 창밖 연기는 새어 나오는 층 (아직 모르면 0)
bool outside                    # 창밖으로 새는 연기
bool confirmed                  # 여러 번 보여서 믿는 것
geometry_msgs/Point position
float32 size
int32 frames                    # 보인 횟수
int32 track                     # 사람: 추적 번호 (없으면 0)
