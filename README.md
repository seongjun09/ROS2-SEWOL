# ROS2 Jazzy on macOS (Docker)
 
### 컨테이너 시작
```bash
docker start -ai ros2
```
 
---
 
## 터미널 창 추가로 붙이기
새 터미널 탭 열기
```bash
docker exec -it ros2 bash
source /opt/ros/jazzy/setup.bash
```
---
 
## 동작 확인 (talker/listener 테스트)
**터미널 1:**
```bash
ros2 run demo_nodes_cpp talker
```
 
**터미널 2:**
```bash
docker exec -it ros2 bash
source /opt/ros/jazzy/setup.bash
ros2 run demo_nodes_cpp listener
```
→ `Hello World` 주고받으면 정상 작동
 
멈추려면 `Ctrl + C`
 
---
 
## 공식 튜토리얼
https://docs.ros.org/en/jazzy/Tutorials.html
