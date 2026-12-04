# 2026.11.28 실습 — 자율이동로봇 개요, LiDAR 기반 장애물 회피, Odometry · Quaternion · TF

## 1. 실습 개요

| 항목 | 내용 |
|---|---|
| 날짜 | 2026-11-28 |
| 주제 | Physical AI와 자율이동로봇(AMR), LiDAR 데이터 구조, TurtleBot3 시뮬레이션 주행, 장애물 회피 알고리즘, Odometry, Euler vs Quaternion, TF |
| 실습 환경 | ROS2 + Gazebo(시뮬레이션) + RViz(시각화), TurtleBot3 |
| 결과물 | `simple_oa.py`, `simple_yaw_oa.py`, `escape_oa.py` (장애물 회피 알고리즘 3단계) |

---

## 2. 이론적 배경

### 2.1 Physical AI와 고수준 제어가 필요한 이유
Physical AI는 현실 세계에서 **스스로 인지하고, 계획하고, 움직이는** AI 시스템이다. 저수준 제어(모터, PWM, PID)만으로는 "어디로, 왜 가야 하는지"를 결정할 수 없기 때문에, 그 판단을 담당하는 **고수준(인지 · 계획 · 제어)** 이 필요하다.

| 유형 | 예시 | 특징 |
|---|---|---|
| 휴머노이드형 | 인간형 로봇 | 사람의 환경·도구를 그대로 사용, 보행·균형 제어가 어려움 |
| 자율주행차형 | 로보택시 | 고속, 도로 규칙 준수, 높은 안전성 요구 |
| 드론형 | 배송·촬영 드론 | 3차원 이동, 배터리·무게 제약 |
| 무인 운반차 / 자율주행 로봇형 | AGV, **AMR**, 로봇청소기, 서빙 로봇 | 실내 평면 주행, 물류·서비스 분야 |

**AMR (Autonomous Mobile Robot, 자율이동로봇)의 특성**
- AGV는 바닥의 선·마커를 따라 **정해진 경로**로만 움직이지만, AMR은 센서로 주변을 인식하고 **스스로 경로를 계획**한다.
- 장애물을 만나면 멈추는 것이 아니라 **우회 경로를 찾는다.**
- 지도 작성(Mapping)과 위치 추정(Localization)이 필수다.

### 2.2 로봇 자율주행 흐름

```
 Sensor Inputs                  인지 (Perception)      계획 (Planning)      제어 (Control)
 IMU / GNSS / Encoder / LiDAR → 위치 추정, 지도 작성 → 경로 계획, 행동 결정 → 속도 명령(cmd_vel) → 모터
```

| 센서 | 측정 | 용도 | 한계 |
|---|---|---|---|
| IMU | 각속도, 가속도 | 회전·자세 추정 | 적분 오차(drift) |
| GNSS | 위도·경도 | 실외 절대 위치 | 실내·건물 사이에서 사용 어려움 |
| Encoder | 바퀴 회전수 | 이동 거리 계산 (Odometry) | 바퀴 미끄러짐 오차 누적 |
| LiDAR | 주변 물체까지의 거리 | 장애물 감지, 매핑, 위치 보정 | 유리·검은 물체 인식 어려움, 가격 |

- 센서 데이터가 크고 실시간으로 처리해야 하므로 **많은 연산량을 처리하는 기술**이 중요하다.
- 로보틱스는 엔지니어링 분야이므로 성능뿐 아니라 **가격**도 고려해서 센서를 골라야 한다 (예: 3D LiDAR는 성능이 좋지만 매우 비쌈).

### 2.3 2D LiDAR vs 3D LiDAR

| 항목 | 2D LiDAR | 3D LiDAR |
|---|---|---|
| 스캔 방식 | 한 평면을 360° 회전하며 측정 | 여러 개의 레이저 채널로 수직 방향까지 측정 |
| 출력 데이터 | 각도별 거리 배열 (`LaserScan`) | 3차원 점군 (`PointCloud2`) |
| 데이터 양 | 적음 (TurtleBot3: 1회전 360개) | 매우 많음 (초당 수십만 점) |
| 가격 | 저렴 | 비쌈 |
| 한계 | 스캔 평면보다 낮거나 높은 장애물(테이블 상판 등)을 못 봄 | 연산량이 큼 |
| 활용 | 실내 AMR, 로봇청소기 | 자율주행차, 3D 매핑 |

### 2.4 LiDAR 데이터 구조 (`sensor_msgs/LaserScan`)

| 필드 | 의미 |
|---|---|
| `angle_min`, `angle_max` | 스캔 시작·끝 각도 **(단위: 라디안)** |
| `angle_increment` | 측정값 사이의 각도 간격 (rad) |
| `range_min`, `range_max` | 측정 가능한 최소·최대 거리 (m) |
| `ranges[]` | 각도별 거리 값 배열 (m). 측정 실패 시 `inf` 또는 `nan` |
| `intensities[]` | 반사 강도 |

- `ranges[i]`의 각도 = `angle_min + i × angle_increment`
- ROS2는 각도를 **라디안**으로 다룬다. `180° = π rad`, `1° = π/180 ≈ 0.01745 rad`
- 로봇 정면이 0 rad이고, 반시계 방향(왼쪽)이 + 방향이다 (REP-103 좌표 규약: x 앞, y 왼쪽, z 위).
- TurtleBot3 LiDAR는 1° 간격으로 360개 값을 주므로, `ranges[0:31]`은 정면에서 왼쪽 30°까지, `ranges[-30:]`은 오른쪽 30°부터 정면 직전까지가 된다.

### 2.5 Gazebo vs RViz

| 항목 | Gazebo | RViz |
|---|---|---|
| 역할 | **물리 시뮬레이터** — 가상 세계와 로봇·센서를 만들어 냄 | **시각화 도구** — 이미 있는 데이터를 화면에 보여 줌 |
| 하는 일 | 중력·충돌·마찰 계산, 가상 LiDAR·IMU 데이터 생성 | `/scan`, `/odom`, TF, 지도 등을 그려서 확인 |
| 실제 로봇 사용 시 | 필요 없음 | 그대로 사용 |

### 2.6 Odometry (주행 거리계)
- 바퀴 엔코더(와 IMU)로 **시작 지점으로부터 얼마나 이동하고 회전했는지**를 누적 계산한 로봇의 위치 추정값이다.
- ROS2 메시지: `nav_msgs/Odometry` — `pose.pose.position`(x, y, z), `pose.pose.orientation`(**쿼터니언**), `twist`(현재 속도)
- 계속 더해 가는 방식이라 바퀴 미끄러짐 등으로 **오차가 누적**된다. 이 오차를 LiDAR와 지도로 보정하는 것이 SLAM / Localization이다 (11/29 내용).

### 2.7 Euler Angle vs Quaternion

| 항목 | Euler (roll, pitch, yaw) | Quaternion (x, y, z, w) |
|---|---|---|
| 표현 | x, y, z축 회전 각도 3개 | 4개 값 (회전축 벡터 + 회전량) |
| 직관성 | 사람이 이해하기 쉬움 | 직관적이지 않음 |
| 회전 순서 | **순서에 따라 결과가 달라짐** | 순서 문제 없음 |
| 짐벌락 | **발생** | 없음 |
| 보간·연산 | 불연속 구간이 생김 (예: 179° → −179°) | 부드럽게 보간 가능, 연산 안정적 |
| ROS2 사용 | 사람이 읽을 때 변환해서 사용 | 메시지 안의 회전은 모두 쿼터니언 |

- **roll** : x축 회전 (좌우로 기울기) / **pitch** : y축 회전 (앞뒤로 기울기) / **yaw** : z축 회전 (방향, 평면 로봇에서 가장 중요)

**짐벌락 (Gimbal Lock)**
- Euler 각은 세 축이 **부모–자식 관계(트리)** 로 연결되어 있다. 바깥 축이 돌면 안쪽 축도 같이 돈다. 회전을 순서대로 적용해야 하기 때문이다 (예: yaw → pitch → roll).
- 그래서 pitch가 ±90°가 되는 순간 **yaw축과 roll축이 같은 방향으로 겹쳐서** 하나의 자유도를 잃는다. 서로 다른 두 각도 조합이 같은 자세를 나타내게 되는 현상이다.

**Quaternion**
```
q = w + xi + yj + zk          (i² = j² = k² = ijk = −1)
w² + x² + y² + z² = 1         (회전을 나타내는 단위 쿼터니언)

회전축 n = (nx, ny, nz), 회전량 θ 일 때
(x, y, z) = n · sin(θ/2)      ← 벡터 부분: 회전축
w         = cos(θ/2)          ← 회전량
```
- 회전이 없으면 `(x, y, z, w) = (0, 0, 0, 1)`

**Euler → Quaternion 변환**
```
cr = cos(roll/2),  sr = sin(roll/2)
cp = cos(pitch/2), sp = sin(pitch/2)
cy = cos(yaw/2),   sy = sin(yaw/2)

w = cr·cp·cy + sr·sp·sy
x = sr·cp·cy − cr·sp·sy
y = cr·sp·cy + sr·cp·sy
z = cr·cp·sy − sr·sp·cy
```
평면 로봇은 roll = pitch = 0 이므로 `x = y = 0, z = sin(yaw/2), w = cos(yaw/2)` 로 단순해진다.

**Quaternion → yaw** (실습 코드에서 `/odom`의 방향을 읽을 때 사용)
```
yaw = atan2( 2(w·z + x·y), 1 − 2(y² + z²) )
```
```python
from tf_transformations import euler_from_quaternion
q = msg.pose.pose.orientation
_, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])   # 순서 주의: x, y, z, w
```

### 2.8 TF (Transform) — 좌표계 변환 관리 시스템
로봇에는 LiDAR, IMU, 바퀴 등 각자의 좌표계(frame)가 있다. LiDAR가 "앞 1m에 장애물"이라고 해도, 그것이 **로봇 중심이나 지도 기준으로 어디인지** 알려면 좌표계 사이의 위치·회전 관계가 필요하다. TF는 이 관계를 **트리 구조**로 관리한다.

- **부모 Frame** : 기준이 되는 좌표계
- **자식 Frame** : 부모를 기준으로 한 위치(translation)와 회전(rotation, 쿼터니언)으로 정의
- 트리이므로 어떤 두 프레임 사이든 경로를 따라 변환을 곱해서 계산할 수 있다.

```
map ── odom ── base_footprint ── base_link ──┬── base_scan (LiDAR)
                                             ├── imu_link
                                             └── wheel_left_link / wheel_right_link
```
- **odom** : 로봇이 **출발한 지점**을 원점으로 하는 좌표계. 연속적이지만 시간이 지나면 오차가 쌓인다.
- **map** : 지도 기준 좌표계. SLAM/Localization이 `map → odom` 변환으로 odom의 누적 오차를 보정한다.

| 구분 | Static TF | Dynamic TF |
|---|---|---|
| 의미 | 시간이 지나도 **변하지 않는** 관계 | 시간에 따라 **계속 바뀌는** 관계 |
| 예 | `base_link → base_scan` (LiDAR는 로봇에 고정) | `odom → base_footprint` (로봇이 움직임), 바퀴 회전 |
| 발행 | `/tf_static`에 한 번 발행 | `/tf`에 주기적으로 계속 발행 |

| 구분 | Broadcaster | Listener |
|---|---|---|
| 역할 | 좌표 변환을 **발행(방송)** | 발행된 변환을 **받아서** 필요한 두 프레임 사이 변환을 조회 |
| 예 | Odometry 노드가 `odom → base_footprint` 발행 | "지금 `map` 기준 `base_link`는 어디?" 조회 |

### 2.9 장애물 회피 알고리즘과 Local Minima
로봇청소기처럼 "앞이 막히면 더 넓은 쪽으로 돈다"는 단순한 규칙의 반응형(reactive) 알고리즘을 3단계로 발전시켰다.

**Local Minima 문제**
- 반응형 알고리즘은 **지금 보이는 것만** 보고 판단한다.
- 코너(ㄱ자, ㄷ자 구석)에 들어가면 왼쪽으로 돌면 왼쪽 벽, 오른쪽으로 돌면 오른쪽 벽이 가까워져서 **좌우로 왔다 갔다 하며 갇힌다.** 국소적으로는 최선의 선택을 하지만 전체적으로는 빠져나오지 못하는 상태다.
- 회전 각도를 바꾸는 것만으로는 근본적으로 해결되지 않고, **"갇혔다"를 감지하고 다른 행동(후진, 넓은 방향 탐색)을 하는 알고리즘 변경**이 필요하다.

---

## 3. 핵심 기술 및 코드 설명

세 코드 모두 ROS2 노드로, `/scan`(LaserScan)을 구독하고 `/cmd_vel`(TwistStamped)로 속도 명령을 발행한다.

| 토픽 | 타입 | 방향 | 내용 |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | 구독 | LiDAR 거리 데이터 |
| `/odom` | `nav_msgs/Odometry` | 구독 | 현재 위치·방향 (2, 3단계) |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | 발행 | `linear.x`(전진 속도 m/s), `angular.z`(회전 속도 rad/s) |

### 3.1 1단계 — `simple_oa.py` (Simple Obstacle Avoidance)
```
정면 ±30° 중 가장 가까운 거리 > 0.25m  →  전진 (0.2 m/s)
그렇지 않으면                          →  왼쪽 평균 거리 > 오른쪽 평균 거리 ? 왼쪽 회전 : 오른쪽 회전
```
- 매 스캔마다 회전 방향을 새로 정하기 때문에, 코너에서 좌우 판단이 계속 바뀌며 **제자리에서 흔들리는(local minima)** 문제가 생긴다.

### 3.2 2단계 — `simple_yaw_oa.py` (Yaw 기반 회전)
- `/odom`에서 쿼터니언을 받아 `euler_from_quaternion`으로 **현재 yaw**를 계산한다.
- 장애물을 만나면 그 순간 회전 방향을 정하고 **목표 yaw = 현재 yaw ± 30°(π/6)** 를 설정한다.
- **상태 머신**(`MOVE` ↔ `TURN`)으로 목표 각도에 도달할 때까지 방향을 바꾸지 않고 회전한다 → 1단계의 흔들림 감소
- `normalize_angle()` : `atan2(sin θ, cos θ)` 로 각도를 −π ~ π 범위로 맞춘다 (예: 190° → −170°). 각도 차이를 계산할 때 359°와 1°의 차이를 358°가 아닌 2°로 계산하기 위해 필요하다.
- 하지만 **코너에서는 30°씩 돌아도 다시 벽**이라 여전히 갇힐 수 있다.

### 3.3 3단계 — `escape_oa.py` (갇힘 감지 + 탈출)

```
        장애물          목표 yaw 도달
  MOVE ────────→ TURN ──────────────→ MOVE
    │              │
    └──── 갇힘 감지 ┘
            ↓
         BACKUP ──(충분히 후진 / 뒤에 장애물 / 3초 경과)──→ ESCAPE_TURN ──(목표 yaw 도달)──→ MOVE
```

**갇힘(stuck) 판단 조건 3가지**

| 조건 | 기준 | 의미 |
|---|---|---|
| too close | 정면 최소 거리 < 0.15m | 벽에 너무 붙음 |
| oscillation | 최근 8초 동안 회전 4회 이상 | 좌우로 왔다 갔다 하는 local minima |
| no progress | 5초 동안 이동 거리 < 0.05m | 제자리에 멈춤 |

**탈출 동작**
1. **BACKUP** : 뒤쪽 ±30°에 장애물이 없으면 0.1 m/s로 최대 0.15m 후진 (3초 타임아웃)
2. **ESCAPE_TURN** : `best_direction()`으로 전체 방향을 10° 간격으로 훑어서 **평균 거리가 가장 먼 방향**(정면 ±30° 제외)을 찾아 그쪽으로 회전
3. 다시 `MOVE`로 돌아가 갇힘 기록 초기화

**2단계 대비 개선점**
- `sector()` 함수로 **배열 인덱스가 아닌 각도(라디안)** 기준으로 구간을 잘라서, LiDAR 샘플 수가 달라져도 동작한다.
- 측정 실패값(`inf`)을 `range_max`로 채워 "아주 멀다"로 해석 → 열린 공간을 더 정확히 찾음
- `qos_profile_sensor_data`로 센서 토픽 QoS를 맞춤 (센서 데이터는 보통 Best Effort로 발행됨)
- `/odom` 수신 전에는 동작하지 않도록 `odom_ready` 확인
- 회전 종료 판단에 `abs(angle_diff)`를 사용해 양쪽 방향 회전 모두 정상 종료

---

## 4. 수행 과정

1. Gazebo에서 TurtleBot3 시뮬레이션 실행, RViz로 `/scan`과 로봇 위치 확인
2. LiDAR `ranges` 배열과 각도(라디안) 관계 확인
3. `simple_oa.py` 실행 → 코너에서 갇히는 문제(local minima) 확인
4. `simple_yaw_oa.py` 작성 → odometry의 쿼터니언을 yaw로 변환해 목표 각도만큼 회전하도록 변경
5. 회전 각도 조정만으로는 코너 문제가 해결되지 않음을 확인
6. `escape_oa.py` 작성 → 갇힘 감지 + 후진 + 가장 넓은 방향으로 탈출하는 알고리즘으로 변경

---

## 5. 결과 분석

| 단계 | 개방된 공간 | 코너 | 원인 / 개선 |
|---|---|---|---|
| 1. simple_oa | 장애물 회피 가능 | 좌우로 흔들리며 갇힘 | 매 순간 방향을 새로 결정 (반응형의 local minima) |
| 2. simple_yaw_oa | 회피 동작이 더 안정적 | 여전히 갇힐 수 있음 | 회전 각도만 바꿔서는 코너 구조를 벗어날 수 없음 |
| 3. escape_oa | 회피 가능 | 갇힘을 감지하고 후진 후 열린 방향으로 탈출 | 행동 자체를 바꾸는 알고리즘 변경 |

- 반응형 알고리즘의 한계는 **현재 센서 값만으로 판단**한다는 점이다. 3단계도 결국 규칙을 추가한 것이며, 근본적인 해결은 지도를 만들고(SLAM) 경로를 계획(Navigation)하는 것이다. 이것이 다음 단계(11/29 SLAM)로 넘어가는 이유다.

### 코드 검토
| 파일 | 내용 | 수정 방법 |
|---|---|---|
| `simple_oa.py` | 회전 시 `ts.twist.angular = ...`로 Vector3 전체에 숫자를 대입 | `ts.twist.angular.z = ...` |
| `simple_yaw_oa.py` | `/odom` 구독의 콜백이 `self.scan_callback`으로 지정됨 → yaw가 갱신되지 않고, Odometry 메시지가 scan 콜백으로 들어감 | 콜백을 `self.odom_callback`으로 변경 |
| `simple_yaw_oa.py` | 회전 종료 조건이 `angle_diff > tolerance`라서 음수 방향(오른쪽) 회전은 바로 종료됨 | `abs(angle_diff) > tolerance` |

위 문제들은 3단계 `escape_oa.py`에서 모두 수정되어 있다.

---

## 6. 실행 방법

```bash
# 1. ROS2 환경 설정
source /opt/ros/$ROS_DISTRO/setup.bash
export TURTLEBOT3_MODEL=burger

# 2. Gazebo 시뮬레이션 실행 (터미널 1)
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# 3. 장애물 회피 노드 실행 (터미널 2) — 셋 중 하나
python3 simple_oa.py
python3 simple_yaw_oa.py
python3 escape_oa.py

# (선택) 토픽 확인
ros2 topic echo /scan --once
ros2 topic echo /odom --once
```
- 코너에서의 차이를 보려면 Gazebo에서 로봇을 벽 모서리 근처로 옮긴 뒤 실행한다.

---

## 7. 필수 의존성

| 항목 | 내용 |
|---|---|
| OS / ROS | Ubuntu + ROS2 |
| 시뮬레이터 | Gazebo, RViz |
| 로봇 패키지 | `turtlebot3`, `turtlebot3_simulations` (모델: burger) |
| Python 패키지 | `rclpy`, `sensor_msgs`, `geometry_msgs`, `nav_msgs` |
| 좌표 변환 | `tf_transformations` (`sudo apt install ros-$ROS_DISTRO-tf-transformations`, `pip install transforms3d`) |

## 8. 파일 구성
```
20261128/
├── README.md
├── simple_oa.py        # 1단계: 넓은 쪽으로 회전
├── simple_yaw_oa.py    # 2단계: odometry yaw 기반 목표 각도 회전
└── escape_oa.py        # 3단계: 갇힘 감지 + 후진 + 탈출
```

## 9. 참고 사항
- `/cmd_vel` 메시지 타입은 ROS2 / TurtleBot3 버전에 따라 `Twist` 또는 `TwistStamped`이다. 이 코드는 `TwistStamped`를 사용하므로, 로봇이 움직이지 않으면 `ros2 topic info /cmd_vel`로 타입을 확인한다.
- 실제 로봇에서 실행할 때는 속도(`linear_speed`, `angular_speed`)와 거리 임계값을 낮춰서 먼저 테스트한다.
