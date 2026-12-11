# 임무가 찾아서 기억하고 있는 것 하나.
uint8 ACTIVE=0          # 불: 타고 있음. 사람 · 연기: 찾음
uint8 EXTINGUISHED=1    # 꺼진 불
uint8 GAVE_UP=2         # 끄기를 포기한 불

int32 id
uint8 kind              # Detection 의 FIRE, SMOKE, PERSON
int32 floor
uint8 status
geometry_msgs/Point position
float32 size
float64 first_seen      # 처음 본 시각 (s)
float64 last_seen       # 마지막으로 본 시각 (s)
int32 track             # 사람: 추적 번호 (없으면 0)
bool moving             # 사람: 걸어 다니는 것을 보았다. position 과 floor 는 마지막으로 본 곳이다
