# 어느 로봇이 어느 층을 맡는지. 정찰 · 배정 노드가 한 번 내보낸다 (transient local).
builtin_interfaces/Time stamp
int32[] floors              # 수색할 층들 (오름차순)
int32[] owner               # floors 와 같은 길이: 그 층을 맡은 로봇 번호 (0 부터)
bool scouted                # 드론이 정찰해서 찾은 층인가 (아니면 미리 알던 층이거나 모든 층)
