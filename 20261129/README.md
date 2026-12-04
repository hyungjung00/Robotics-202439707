# 2026.11.29 실습 — TF 트리 확인, SLAM과 Localization (Odometry · ICP · Particle Filter · AMCL)

## 1. 실습 개요

| 항목 | 내용 |
|---|---|
| 날짜 | 2026-11-29 |
| 주제 | TF Broadcaster / Listener, LiDAR 좌표 변환(lidar mapper), SLAM 개념, Localization 기법 (Odometry, Scan Matching, Kalman Filter, Particle Filter, AMCL) |
| 실습 환경 | ROS2 + Gazebo + RViz, TurtleBot3 |
| 결과물 | `tf_listener.py` (방송된 TF를 받아 좌표 변환), `lidar_mapper.py` (TF로 LiDAR 점을 odom 좌표계에 누적해 시각화), `frames_2026-11-29_16.21.44.pdf` (TF 트리) |

---

## 2. 이론적 배경

### 2.1 SLAM (Simultaneous Localization And Mapping)
로봇이 모르는 환경에서 **자기 위치를 추정(Localization)하면서 동시에 지도를 작성(Mapping)** 하는 기술이다.

**닭이 먼저냐, 달걀이 먼저냐**
- 정확한 지도를 그리려면 → 로봇의 **정확한 위치**를 알아야 한다.
- 정확한 위치를 알려면 → **정확한 지도**가 있어야 한다.
- 둘이 서로를 필요로 하기 때문에, SLAM은 두 가지를 **동시에 추정하면서 서로를 보정**한다.

| 구분 | 내용 |
|---|---|
| Input | 센서 데이터 — LiDAR 스캔, Odometry(엔코더), IMU 등 |
| Output | **Map**(지도, 예: occupancy grid) + **Robot Pose**(지도 위 로봇 위치 x, y, θ) |

**Odometry ≠ Localization**

| 항목 | Odometry | Localization |
|---|---|---|
| 기준 | 출발 지점 (`odom` 프레임) | 지도 (`map` 프레임) |
| 방법 | 바퀴 회전량·IMU를 **누적** | 센서 관측값을 **지도와 비교** |
| 오차 | 시간이 갈수록 **계속 쌓임** | 지도와 맞춰 보며 **보정됨** |
| 특징 | 짧은 구간에서 부드럽고 빠름 | 순간적으로 위치가 튈 수 있지만 장기적으로 정확 |

→ 그래서 Odometry로 움직임을 예측하고, LiDAR 관측으로 **오차를 수정하는 최적화(위치 보정)** 과정이 필요하다. ROS2에서는 이 보정 결과가 `map → odom` TF로 표현된다.

**SLAM 분류**

| 구분 | 종류 | 설명 |
|---|---|---|
| 처리 시점 | **Online SLAM** | 로봇이 움직이는 동안 실시간으로 현재 위치와 지도를 추정 |
| | **Offline SLAM** | 데이터를 모두 모은 뒤 전체 경로와 지도를 한 번에 최적화 (더 정확, 실시간 불가) |
| 데이터 처리 | **Synchronous** | 새 스캔이 들어올 때마다 모두 처리 → 정확하지만 처리가 밀릴 수 있음 |
| | **Asynchronous** | 처리할 수 있을 때 최신 스캔만 처리하고 나머지는 건너뜀 → 실시간성 유지 |

### 2.2 Localization 문제 정의
- 로봇이 **지도 위에서 자신의 위치 (x, y, θ)** 를 추정하는 문제
- 이번 수업에서는 **시작 위치를 정확히 알고 시작**하는 경우(위치 추적, Position Tracking)만 다룬다.
  - 로봇을 들어서 다른 곳에 옮겨 놓았을 때 위치를 다시 찾는 **Kidnapped Robot Problem** 은 다루지 않는다.

### 2.3 Measurement-only Estimation (센서 측정만으로 추정)

**① IMU** : 각속도를 적분해 회전(θ)을 구한다. 짧은 시간에는 정확하지만 drift가 생긴다.

**② Wheel Encoder — 차동 구동 로봇 (Differential Drive Robot)**

좌우 바퀴의 속도 차이로 회전하는 로봇이다 (TurtleBot3, 로봇청소기). 두 바퀴가 같은 속도면 직진, 다르면 회전한다.

```
r : 바퀴 반지름,  b : 두 바퀴 사이 거리(축간 거리),  N : 엔코더 1회전당 펄스 수
ΔN_L, ΔN_R : 이번 주기 동안 좌우 엔코더 펄스 수

[1] 바퀴 이동 거리
    Δs_L = 2πr × (ΔN_L / N)
    Δs_R = 2πr × (ΔN_R / N)

[2] 로봇 이동 거리와 회전 각도
    Δs = (Δs_R + Δs_L) / 2          ← 로봇 중심의 이동 거리
    Δθ = (Δs_R − Δs_L) / b          ← 회전 각도 (rad)

[3] 로봇 최종 위치
    x  ← x + Δs · cos(θ + Δθ/2)
    y  ← y + Δs · sin(θ + Δθ/2)
    θ  ← θ + Δθ
```
- 이 계산을 매 주기 반복해서 더하는 것이 Odometry이고, 바퀴 미끄러짐·지름 오차가 그대로 누적된다.

**③ LiDAR — Scan Matching**

연속된 두 스캔(또는 스캔과 지도)을 겹쳐서 **얼마나 이동·회전했는지**를 구한다.

| 방식 | 비교 대상 | 특징 |
|---|---|---|
| Scan to Scan | 이전 스캔 ↔ 현재 스캔 | 단순하지만 오차가 누적됨 |
| Scan to Map | 지금까지 만든 지도 ↔ 현재 스캔 | 누적 오차가 적음 |

**ICP (Iterative Closest Point) 과정**
```
P = 이전 스캔 점들, Q = 현재 스캔 점들  ((x, y) 좌표를 행렬/array로 만듦)

반복:
 1. 대응점 찾기   : P의 각 점마다 Q에서 가장 가까운 점을 짝지음
 2. 중심 맞추기   : 각 점 집합의 평균(무게중심)을 빼서 원점으로 이동 → P', Q'
 3. SVD          : H = P'ᵀ Q' = U Σ Vᵀ
 4. 회전·이동 계산: R = V Uᵀ,   t = q̄ − R·p̄
 5. P에 R, t 적용 → 오차가 충분히 작아질 때까지 1~4 반복
```
- 결과는 **회전값 R + 이동값 t**, 즉 이전 위치에서 얼마나 움직였는지다.
- SVD 계산은 라이브러리(numpy 등)가 처리한다.
- **약점** : 긴 복도처럼 **대칭적이거나 특징 없는 구조**에서는 어느 위치로 맞춰도 비슷하게 겹쳐서 이동량을 정확히 구하지 못한다.

### 2.4 Bayesian Estimation (확률적 추정)
측정값 하나만 쓰는 대신 **과거의 추정(prior)** 과 **현재 측정**을 확률적으로 결합한다.

```
예측(Prediction) : 이전 상태 + 이동 명령(odometry)  → 지금 여기쯤 있을 것
보정(Update)     : 센서 측정값으로 예측을 수정      → 실제로는 여기
```

**Kalman Filter**
```
Previous State + Current Measurement = Current State
```
- 상태를 **하나의 가우시안 분포(평균 + 분산)** 로 표현한다. 예측값과 측정값 중 **불확실성이 작은 쪽을 더 믿도록** 가중 평균한다.
- 단점
  - 선형 시스템과 가우시안 노이즈를 가정한다. 시뮬레이션에서는 잘 맞지만 현실(비선형 움직임, 불규칙한 노이즈)에서는 어렵다.
  - 분포가 하나라서 **위치 후보를 1개만 예측**할 수 있다. "A 아니면 B" 같은 여러 가능성을 표현하지 못한다.

| 구분 | Deterministic (결정론적) | Stochastic (확률론적) |
|---|---|---|
| 결과 | 같은 입력 → 항상 같은 하나의 답 | 가능한 위치들의 **확률 분포** |
| 예 | Odometry 계산, ICP | Kalman Filter, Particle Filter |
| 불확실성 | 표현 못 함 | 표현 가능 |

### 2.5 Particle Filter (Monte Carlo Localization)
**Monte Carlo 방법** : 확률 분포를 수식으로 직접 계산하는 대신, **샘플(particle)을 많이 뿌려서 근사**한다. 샘플 수가 많을수록 실제 분포에 가까워진다.

- 각 particle = "로봇이 여기 있을지도 모른다"는 하나의 가설 (x, y, θ) + 가중치 w
- 여러 위치 후보를 동시에 표현할 수 있어서 Kalman Filter의 단점을 보완한다.

**4단계**
| 단계 | 내용 |
|---|---|
| 1. Initialization | 시작 위치 주변에 particle을 N개 뿌림 (가중치 모두 1/N) |
| 2. Prediction | 각 particle을 odometry만큼 이동 + 노이즈 추가 (움직임의 불확실성) |
| 3. Update | 각 particle 위치에서 예상되는 LiDAR 스캔과 실제 스캔을 비교 → **잘 맞을수록 높은 가중치** |
| 4. Resampling | 가중치에 비례해 particle을 다시 뽑음 (**중복 허용**) → 맞는 위치의 particle은 늘고 틀린 것은 사라짐 |

이후 2~4를 반복한다.

**Resampling의 문제점과 해결**
- 문제: 가중치 높은 particle만 반복해서 복제되면 **다양성이 줄어든다(sample impoverishment)**. 모든 particle이 한곳에 몰려 잘못된 위치에 수렴하면 빠져나오지 못한다 → **local minima**
- 해결책
  - 샘플 수 증가
  - **Jittering** : 리샘플링 후 particle에 작은 노이즈를 더해 퍼뜨림
  - **Adaptive Resampling** : 매번 하지 않고 **ESS가 낮을 때만** 리샘플링

**ESS (Effective Sample Size, 유효 샘플 수)**
```
ESS = 1 / Σ (w_i)²          (w_i : 정규화된 가중치, Σ w_i = 1)
```
- 가중치가 고르게 퍼져 있으면 ESS ≈ N, 한 particle에 몰려 있으면 ESS ≈ 1
- ESS가 크다 = 여러 particle이 의미 있는 정보를 갖고 있다 → **정보량과 비례**
- ESS가 기준값(예: N/2)보다 낮을 때만 리샘플링 → **particle의 과도한 제거 방지**

**최종 위치 추정 — MAP (Maximum a Posteriori)**
- 사후 확률이 가장 높은 위치(가중치가 가장 큰 particle, 또는 particle이 가장 밀집된 곳)를 로봇의 위치로 선택한다.

### 2.6 AMCL (Adaptive Monte Carlo Localization)
Particle Filter를 실제 로봇에 맞게 개선한 방법으로, ROS2 Navigation2의 기본 Localization 알고리즘이다.

| 항목 | 기본 Particle Filter | AMCL |
|---|---|---|
| Particle 수 | 고정 | **고정되지 않음** — 불확실할 때 늘리고, 위치가 확실해지면 줄임 (KLD-sampling) |
| Resampling 주기 | 매 단계 | **고정되지 않음** — 필요할 때만 |
| 장점 | 구현 단순 | 연산량을 상황에 맞게 조절, 실시간 동작에 적합 |

### 2.7 TF Listener와 LiDAR Mapper의 원리
(TF 개념은 11/28 README 2.8절 참고)

- **Broadcaster** : Odometry 노드, `robot_state_publisher` 등이 `/tf`, `/tf_static` 토픽으로 프레임 관계를 방송한다.
- **Listener** : `TransformListener`가 이 토픽들을 받아서 `Buffer`에 시간별로 저장하고, `lookup_transform(부모, 자식, 시간)`으로 원하는 두 프레임 사이의 변환을 꺼낸다. 직접 연결되지 않은 프레임도 트리 경로를 따라 자동으로 계산된다 (예: `map → odom → base_footprint`).

**LiDAR 점을 고정 좌표계로 옮기는 과정**
```
1. 스캔의 i번째 값 → LiDAR 좌표계 점
   α = angle_min + i · angle_increment
   (px, py) = (r · cos α, r · sin α)

2. TF 조회: odom 기준 base_scan의 위치 (tx, ty)와 방향 yaw

3. 2D 회전 + 이동으로 odom 좌표계 점 계산
   x' = tx + px · cos(yaw) − py · sin(yaw)
   y' = ty + px · sin(yaw) + py · cos(yaw)

4. 변환된 점을 계속 누적하면, 로봇이 움직여도 벽의 점들이 같은 자리에 쌓여 지도처럼 보임
```

**`tf2_geometry_msgs`와 `PointStamped`**
- `PointStamped` = 점 좌표 + **어느 좌표계(frame_id), 어느 시각(stamp)** 의 점인지 정보
- `tf2_geometry_msgs`를 import하면 `tf_buffer.transform(점, 목표 프레임)` 한 줄로 위 2~3단계(TF 조회 + 회전·이동)를 자동으로 계산해 준다.
- 스캔 시각(stamp)의 TF를 사용하므로, 로봇이 움직이는 중에도 그 스캔을 찍은 순간의 위치로 정확히 변환된다.

**RViz Marker**
- `visualization_msgs/Marker`는 RViz에 점·구·화살표 같은 도형을 그리기 위한 메시지다. 여러 개를 묶어 `MarkerArray`로 한 번에 보낸다.
- 같은 `ns`(이름공간)와 `id`로 다시 보내면 기존 마커를 덮어쓴다. 그래서 id를 0~1999로 재사용하면 화면의 마커가 최대 2000개로 유지된다.

---

## 3. 핵심 코드 설명

### 3.1 `tf_listener.py` — Broadcast된 TF를 받아서 좌표 구하기
같은 `ROS_DOMAIN_ID`에서 방송되는 `hello_odom`, `hello_base_link`, `hello_laser` 프레임의 TF를 받아, 한 좌표계의 점을 다른 좌표계로 변환한다.

```
hello_odom ── hello_base_link ── hello_laser
```

| 단계 | 코드 | 설명 |
|---|---|---|
| 1 | `tf2_ros.Buffer()`, `TransformListener(...)` | `/tf`, `/tf_static`으로 방송되는 변환을 받아 Buffer에 저장 |
| 2 | `create_timer(0.5, self.lookup_tf)` | 0.5초마다 조회 |
| 3 | `PointStamped` (frame_id = `hello_base_link`, 좌표 (0, 0, 0)) | 변환할 점 = **hello_base_link의 원점**, 즉 로봇 중심 |
| 4 | `stamp = Time().to_msg()` | 시각 0 = Buffer에 있는 **가장 최근** TF를 사용하라는 뜻 |
| 5 | `tf_buffer.transform(point, 'hello_laser')` | 로봇 중심이 **LiDAR 좌표계에서는 어디인지** 계산 |
| 6 | `except Exception` | 방송을 아직 못 받았거나 트리가 연결되지 않으면 `TF not ready` 경고 |

**출력값의 의미**
- LiDAR가 로봇 중심에서 앞쪽으로 a만큼 떨어져 달려 있다면, LiDAR 입장에서 로봇 중심은 **뒤쪽(−a)** 에 있다. 그래서 출력은 LiDAR 장착 위치의 **반대 부호**가 나온다.
- 주석 처리된 줄로 frame_id와 목표 프레임을 바꾸면 다른 관계를 확인할 수 있다.

| 점의 frame_id | 목표 프레임 | 알 수 있는 것 |
|---|---|---|
| `hello_base_link` | `hello_laser` | LiDAR 기준 로봇 중심 위치 (기본) |
| `hello_laser` | `hello_base_link` | 로봇 중심 기준 LiDAR 장착 위치 (Static TF) |
| `hello_base_link` | `hello_odom` | 출발 지점 기준 로봇의 현재 위치 (Dynamic TF, 로봇이 움직이면 값이 바뀜) |

- 원래 코드는 `point.header.stamp = rclpy.time.Time()`이었는데, 메시지의 stamp 필드에는 ROS 메시지 형식(`builtin_interfaces/Time`)만 넣을 수 있어서 `Time().to_msg()`로 바꿨다.

### 3.2 `lidar_mapper.py` — TF로 LiDAR 점을 odom 좌표계에 누적
수업에서 제공된 코드 구조(`__init__`, `publish_markers`, `main`)를 그대로 사용하고, `scan_callback`의 좌표 변환 부분을 구현했다.

```
/scan 수신 → TF 존재 확인 → 각 거리값을 (x, y) 점으로 → TF로 odom 좌표 변환 → 누적 → /lidar_points 발행
```

| 단계 | 코드 | 설명 |
|---|---|---|
| 1 | `tf_buffer.can_transform('odom', frame_id, 스캔 시각, timeout=0.1초)` | 스캔 시점의 `base_scan → odom` 변환이 있는지 먼저 확인. 없으면 이번 스캔은 건너뜀 |
| 2 | `math.isfinite(r)`, `range_min ≤ r ≤ range_max` | 측정 실패값과 범위 밖 값 제외 (11/28 코드와 같은 방식) |
| 3 | `angle = angle_min + i · angle_increment`, `(r·cos, r·sin)` | 극좌표 → LiDAR 좌표계 직교좌표 |
| 4 | `PointStamped` + `tf_buffer.transform(p, 'odom')` | header에 스캔의 frame_id와 시각을 넣어 odom 좌표로 변환 |
| 5 | `self.points.append(...)`, 최근 2000개만 보관 | 표시하는 개수만큼만 저장해서 메모리가 계속 늘지 않게 함 |
| 6 | `publish_markers()` | 점마다 빨간 구(SPHERE, 지름 5cm) 마커를 만들어 `/lidar_points`로 발행 |

| 설정 | 값 |
|---|---|
| 구독 | `/scan` (`LaserScan`) |
| 발행 | `/lidar_points` (`MarkerArray`) |
| 기준 좌표계 | `odom` |
| 표시 개수 | 최근 2000개 점 |

- 이 지도는 **odometry만 믿고** 점을 쌓기 때문에, 로봇이 오래 움직이면 odom 오차가 그대로 남아 벽이 두 겹으로 그려지거나 틀어진다. 이 오차를 스캔 매칭·Particle Filter 등으로 보정해 `map` 프레임을 만드는 것이 SLAM이다 (2.1~2.6절).

## 4. 수행 과정

1. TurtleBot3 시뮬레이션 실행
2. `ros2 run tf2_tools view_frames` 로 전체 TF 트리를 PDF로 출력해 프레임 관계 확인
3. `tf_listener.py` 실행 — 같은 도메인에서 방송되는 `hello_*` 프레임 TF를 받아 좌표 변환 결과 출력
4. `lidar_mapper.py` 구현 — 제공된 코드의 `scan_callback`에 TF 좌표 변환 구현
5. 로봇을 조종하며 RViz에서 `/lidar_points`가 쌓이는 모습 확인

---

## 5. 결과 분석

### 5.1 `view_frames` TF 트리

```
map
 └─ odom                         (map→odom      : 약 5.2 Hz)
     └─ base_footprint           (odom→base_footprint : 약 50 Hz)
         └─ base_link            (static)
             ├─ wheel_left_link  (약 20 Hz)
             ├─ wheel_right_link (약 20 Hz)
             ├─ caster_back_link (static)
             ├─ imu_link         (static)
             └─ base_scan        (static, LiDAR)
```

| 변환 | 발행 주기 | 종류 | 해석 |
|---|---|---|---|
| `map → odom` | 약 5.2 Hz | Dynamic | 지도 기준 위치 보정값. LiDAR 스캔을 지도와 맞춰 볼 때마다 갱신되므로 느림 |
| `odom → base_footprint` | 약 50 Hz | Dynamic | Odometry. 엔코더 기반이라 빠르고 연속적 |
| `base_link → wheel_*_link` | 약 20 Hz | Dynamic | 바퀴가 회전하므로 계속 갱신 |
| `base_footprint → base_link`, `base_link → base_scan / imu_link / caster_back_link` | Average rate 10000, Buffer 0 | **Static** | 로봇에 고정된 부품이라 한 번만 발행 (`/tf_static`). view_frames는 정적 TF를 이렇게 표시함 |

- `map` 프레임이 있다는 것은 지도 기준으로 위치를 보정하는 노드(SLAM 또는 Localization)가 동작하고 있다는 뜻이다.
- **odom은 빠르지만 오차가 쌓이고, map→odom은 느리지만 그 오차를 보정한다.** 2.1절의 "Odometry ≠ Localization" 관계가 TF 트리에 그대로 나타난다.
- 센서 프레임(`base_scan`, `imu_link`)이 `base_link`의 자식으로 연결되어 있으므로, LiDAR가 본 점을 TF를 따라 `base_link → odom → map` 순서로 변환할 수 있다. 이것이 lidar mapper와 SLAM이 지도를 그리는 기반이다.

### 5.2 TF Listener와 LiDAR Mapper
- `tf_listener.py`에서 `hello_base_link ↔ hello_laser` 변환은 항상 같은 값이 나오고(Static TF), `hello_base_link → hello_odom` 변환은 로봇이 움직이면 값이 바뀐다(Dynamic TF).
- `lidar_mapper.py`는 로봇이 이동하면서 본 벽이 `odom` 좌표계에 고정되어 쌓이므로, 로봇이 움직여도 지도가 같은 자리에 유지된다. TF 변환 없이 LiDAR 좌표 그대로 그리면 로봇이 회전할 때 지도도 같이 돌아간다.
- 오래 주행하면 odometry 오차 때문에 지도가 조금씩 어긋난다 → SLAM으로 보정이 필요한 이유

---

## 6. 실행 방법

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
export TURTLEBOT3_MODEL=burger

# 1. 시뮬레이션 실행 (터미널 1)
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# 2. TF Listener (터미널 2) — hello_* 프레임을 방송하는 broadcaster와 같은 ROS_DOMAIN_ID에서 실행
export ROS_DOMAIN_ID=<수업에서 사용한 번호>
python3 tf_listener.py

# 3. LiDAR Mapper (터미널 3)
python3 lidar_mapper.py --ros-args -p use_sim_time:=true

# 4. 로봇 조종 (터미널 4) — 또는 11/28의 escape_oa.py 실행
ros2 run turtlebot3_teleop teleop_keyboard

# 5. RViz에서 지도 확인 (터미널 5)
rviz2
#   Fixed Frame: odom
#   Add → By topic → /lidar_points (MarkerArray), /scan (LaserScan)
```

**TF 트리 확인**
```bash
# map 프레임까지 보려면 SLAM 노드 실행 — 예: Cartographer
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True

ros2 run tf2_tools view_frames             # 현재 폴더에 frames_<날짜>.pdf 생성
ros2 run tf2_ros tf2_echo odom base_link   # 두 프레임 사이 변환을 실시간 출력
```

## 7. 필수 의존성

| 항목 | 내용 |
|---|---|
| OS / ROS | Ubuntu + ROS2 |
| 시뮬레이터 | Gazebo, RViz |
| 로봇 패키지 | `turtlebot3`, `turtlebot3_simulations`, SLAM 패키지 (`turtlebot3_cartographer` 등) |
| TF | `tf2_ros`, `tf2_tools`, `tf_transformations` (`sudo apt install ros-$ROS_DISTRO-tf-transformations`, `pip install transforms3d`) |
| Python 패키지 | `rclpy`, `sensor_msgs`, `visualization_msgs`, `tf2_geometry_msgs` |

## 8. 파일 구성
```
20261129/
├── README.md
├── tf_listener.py                   # 방송된 hello_* TF를 받아 좌표 변환
├── lidar_mapper.py                  # TF로 LiDAR 점을 odom에 누적해 Marker로 시각화
└── frames_2026-11-29_16.21.44.pdf   # view_frames로 출력한 TF 트리
```

## 9. 참고 사항
- `view_frames`는 실행 후 약 5초 동안 TF를 수집해서 PDF로 저장한다. 노드가 모두 실행된 뒤에 실행해야 전체 트리가 나온다.
- TF 트리가 끊겨 있으면(예: `odom`과 `base_footprint`가 연결 안 됨) `lookup_transform`에서 오류가 나므로, 좌표 변환 코드가 동작하지 않을 때는 먼저 `view_frames`로 트리를 확인한다.
- ROS2 노드는 같은 `ROS_DOMAIN_ID`끼리만 통신한다. `tf_listener.py`에서 `TF not ready`가 계속 나오면 broadcaster와 도메인 번호가 같은지 확인한다.
- 시뮬레이션에서는 `use_sim_time:=true`를 주어야 Gazebo 시간과 TF 시간이 맞는다.
