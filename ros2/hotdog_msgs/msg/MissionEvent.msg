# 임무 중에 일어난 일 하나 (불 발견, 불 꺼짐, 사람 발견, 층 도착 ...). type 은 hotdog::EventType 의 값이다.
builtin_interfaces/Time stamp
uint8 type
int32 floor
int32 id                    # 물체 번호 또는 살필 곳 번호 (없으면 0)
float64 x
float64 y
float32 size                # 불 꺼짐: 그 불의 크기 (m). 다른 로봇이 같은 불인지 가릴 때 쓴다. 그 밖에는 0
