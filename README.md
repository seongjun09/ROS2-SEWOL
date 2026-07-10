# ROS2 - SEWOL 자율주행 로봇 프로젝트

## 환경 구성
- Ubuntu 22.04 (듀얼부팅)
- ROS2 Humble
- Arduino Mega 2560
- C1M1 R2 라이다
- DFRobot FIT0277 DC 모터 (12V, 663PPR 엔코더 내장)
- MPU-6050 IMU

---

## 하드웨어 구성

### 핀맵

#### 모터 드라이버 (L298N ↔ Arduino Mega)
| 기능 | Arduino Mega 핀 | L298N 핀 |
|------|------|------|
| 왼쪽 모터 방향1 | 4 | IN1 |
| 왼쪽 모터 방향2 | 5 | IN2 |
| 왼쪽 모터 속도(PWM) | 6 | ENA |
| 오른쪽 모터 방향1 | 7 | IN3 |
| 오른쪽 모터 방향2 | 8 | IN4 |
| 오른쪽 모터 속도(PWM) | 9 | ENB |

#### 엔코더 (FIT0277 ↔ Arduino Mega)
| 기능 | Arduino Mega 핀 | 인터럽트 |
|------|------|------|
| 왼쪽 엔코더 A | 2 | INT0 |
| 왼쪽 엔코더 B | 3 | INT1 |
| 오른쪽 엔코더 A | 18 | INT2 |
| 오른쪽 엔코더 B | 19 | INT3 |


#### IMU (MPU-9250 ↔ Arduino Mega)
| MPU-9250 핀 | Arduino Mega 핀 |
|------|------|
| VCC | 3.3V |
| GND | GND |
| SDA | 20 |
| SCL | 21 |

---

## ROS2 패키지 구성

### 설치된 패키지
```
ros2_ws/src/
├── sllidar_ros2        # CIMI R2 라이다 드라이버
├── slam_toolbox        # SLAM 맵핑
└── odom_publisher      # 오도메트리 + cmd_vel 브릿지 (자체 제작)
```

### 토픽 구조
```
/scan           # 라이다 스캔 데이터
/odom           # 휠 오도메트리
/cmd_vel        # 모터 속도 명령
/map            # SLAM 지도
/tf             # 좌표 변환
```

### TF 체인
```
map → odom → base_link → laser
```

---

## 개발 현황

| 기능 | 상태 |
|------|------|
| 라이다 ROS2 연동 | ✔️ |
| 엔코더 기반 오도메트리 | ✔️ |
| SLAM 지도 생성 | ✔️ |
| cmd_vel 모터 제어 | ✔️ |
| MPU-6050 IMU 연동 | ✔️ |
| Nav2 자율주행 | 예정 |
| 목표지점 이동 | 예정 |
