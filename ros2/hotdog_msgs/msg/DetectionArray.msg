# 카메라 그림 한 장에서 본 것들. 아무것도 못 봤으면 빈 목록이다 (그것도 새 결과다).
std_msgs/Header header
uint32 image_width              # 상자를 잰 그림의 크기 (픽셀). 상자가 없으면 0
uint32 image_height
Detection[] detections
