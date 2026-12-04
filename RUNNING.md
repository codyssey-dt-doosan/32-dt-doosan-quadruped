# 상세 실행 가이드

> 프로젝트 소개·결과 요약은 [README.md](README.md)를 보세요. 이 문서는 환경 설정과 모든 실행 옵션을 다룹니다.

두산 사족보행 로봇(Go2 트윈) 디지털 트윈. Gazebo Harmonic 가상 발전소(복도·공장·Unity 발전소 배치)에서 로봇이 순찰하며 아날로그 게이지·열화상으로 설비를 점검하고, 가스 누출원을 찾아간 뒤 스스로 복귀한다.

- 알고리즘·정량 실험·관제 캡처: [REPORT.md](REPORT.md)
- **표준 실행 환경: Docker**(macOS Apple Silicon · Windows WSL2 · Linux 공통). 호스트에는 ROS 2·Gazebo를 깔지 않는다.

## 1. 개요

### 1.1 모듈

| 폴더 | 담당 | 핵심 기능 | 상세 |
|------|------|-----------|------|
| `simulation` | 도훈 · 태우 | Gazebo 월드 3종(`corridor` 45 × 3.5 × 4 m, `factory` 25 × 18 × 7 m, `unity_plant`), Go2 URDF, `ros_gz_bridge`, 통합 런치 | [simulation/README.md](simulation/README.md) |
| `module1_locomotion` | 도훈 | LiDAR Elevation Map, SRB 힘·토크 MPC + 1 kHz 관절 서보, 지도 기반 발 디딤, Trot/Crawl 전환, 전도 회복, RL 보행(보너스) | [module1_locomotion/README.md](module1_locomotion/README.md) |
| `module2_inspection` | 운학 · 태우 | 순찰 경로, 아날로그 게이지 바늘 판독, RGB·열화상 융합 과열 판정 | [module2_inspection/README.md](module2_inspection/README.md) |
| `module3_gas_safety` | 채현 | 가스 플룸 모델, 누출원 탐색(바람 + 구배 + 나선 탈출), 배터리 기반 자율 복귀 | [module3_gas_safety/README.md](module3_gas_safety/README.md) |
| `monitoring` | 수현 | Three.js 3D 관제 웹 대시보드 + 로봇 카메라 MJPEG 패널 | [monitoring/README.md](monitoring/README.md) |
| `unity` | 도훈 · 태우 | Unity 6 연동(Gazebo 미러 `Plant_GazeboMirror`, 단독 씬 `Plant_ROS2`·`Plant_Inspection`) | [unity/ROS2.md](unity/ROS2.md) · [unity/INSPECTION.md](unity/INSPECTION.md) |

### 1.2 Docker 실행 구조

```
┌──────────────── 컨테이너 doosan-quadruped:local ─────────────────┐
│ Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic (헤드리스 gui:=false) │
│  ├ 모듈 1·2·3 ROS 노드                                           │
│  ├ :9090 WebSocket  rosbridge_websocket (또는 gazebo_unity_bridge) │
│  ├ :8090 MJPEG      web_video_server   (또는 gazebo_unity_bridge) │
│  └ :8080 HTTP       monitoring/web 정적 서버                      │
└──────────────── 127.0.0.1 에만 포트 공개 ────────────────────────┘
        │                         │
  호스트 브라우저                 (선택) Unity 6 Editor
  http://localhost:8080          ws://127.0.0.1:9090
  (Three.js 3D 관제)              (Plant_GazeboMirror 렌더 미러)
```

## 2. 환경 설정

### 2.1 호스트 준비물

| 항목 | 내용 |
|------|------|
| Docker | macOS·Windows: Docker Desktop(Windows는 WSL2 백엔드). **CPU 4코어 이상, 메모리 8 GB 이상 할당 권장**. Linux: Docker Engine + Docker Compose 플러그인 |
| 웹 브라우저 | 최신 Chrome·Edge·Firefox·Safari. 대시보드가 Three.js·`roslib.js`를 CDN(jsDelivr)에서 받으므로 **인터넷 연결 필요** |
| (선택) Unity 6 Editor | Unity 미러·점검 씬 연동 시 — [unity/ROS2.md](unity/ROS2.md) |
| 디스크 | 이미지 약 6 GB |

### 2.2 이미지 빌드

```bash
git clone <저장소 URL> 32-dt-doosan-quadruped
cd 32-dt-doosan-quadruped
docker compose build          # 이미지 doosan-quadruped:local (첫 빌드 MacBook Air M4 약 4분)
```

- 베이스 이미지가 멀티 아키텍처 `ros:jazzy-ros-base`라 Apple Silicon(`arm64`)과 Windows·Linux(`amd64`) 모두 **에뮬레이션 없이 네이티브**로 돈다.
- 빌드 중 저장소 전체를 `/workspace`에 복사하고 `colcon build --symlink-install`까지 마친다. Windows에서 CRLF로 클론된 `unity/tools/*.sh`도 빌드 때 LF로 바꾼다.
- 엔트리포인트(`/ros_entrypoint.sh`)와 `/root/.bashrc`가 `/opt/ros/jazzy/setup.bash`·`/workspace/install/setup.bash`를 자동으로 source한다. `compose.yaml`이 DDS·Gazebo 통신을 컨테이너 안으로 묶는다(`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `GZ_IP=127.0.0.1`). 그래서 **`docker compose run`·`docker exec`로 들어가면 환경변수 설정 없이 바로 `ros2` 명령이 된다.**
- 호스트 포트는 `127.0.0.1:8080·8090·9090`에만 열린다(LAN에 노출하지 않음). 컨테이너 안 서버가 `0.0.0.0`에 바인드해도 이 매핑이 막는다.

### 2.3 컨테이너에 설치되는 시뮬레이터·라이브러리 (`Dockerfile`)

| 분류 | 패키지 |
|------|--------|
| OS · 미들웨어 | Ubuntu 24.04 (Noble), ROS 2 Jazzy — `ros-jazzy-desktop`, `ros-jazzy-rmw-cyclonedds-cpp`, `ros-jazzy-xacro`, `ros-jazzy-robot-state-publisher`, `ros-jazzy-joint-state-publisher`, `ros-jazzy-rviz2` |
| 시뮬레이터 · 브리지 | Gazebo Harmonic — `ros-jazzy-ros-gz`(Gazebo vendor 패키지 포함), `ros-jazzy-ros-gz-sim`, `ros-jazzy-ros-gz-bridge`, `ros-jazzy-ros-gz-image` |
| 관제 · 영상 스트리밍 | `ros-jazzy-rosbridge-suite`(WebSocket 9090), `ros-jazzy-web-video-server`(MJPEG 8090), `python3-aiohttp`(Unity 미러 브리지) |
| 수치 최적화 · 비전 · 추론 | `osqp==1.1.3`(SRB 힘·토크 MPC QP 솔버, pip), `python3-opencv`(게이지 판독·열화상), `python3-scipy`, `python3-yaml`, `python3-jinja2`, `python3-joblib` — RL 정책 추론은 numpy만 쓴다 |
| 빌드 도구 | `python3-colcon-common-extensions`, `python3-pip` |

### 2.4 코드 수정 반영

- 이미지를 다시 만든다: `docker compose build` (빌드 때 소스를 복사하므로 호스트 수정은 재빌드 전까지 컨테이너에 안 보인다).
- 빠른 시험: 컨테이너 안 `/workspace`에서 고친 뒤 `colcon build --symlink-install --packages-select <패키지>` → `source install/setup.bash`. `--rm` 컨테이너라 종료하면 사라진다.

<details>
<summary>Ubuntu 24.04 로컬 직접 설치 및 Linux GUI 실행 (참고)</summary>

Docker 없이 Ubuntu 24.04 호스트에 직접 설치(ROS 2 Jazzy apt 저장소 등록 후):

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-image \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-rviz2 \
  ros-jazzy-rosbridge-suite ros-jazzy-web-video-server ros-jazzy-rmw-cyclonedds-cpp \
  python3-pip python3-colcon-common-extensions python3-opencv python3-yaml \
  python3-aiohttp python3-scipy python3-jinja2 python3-joblib
# --no-deps: pip가 setuptools를 올리면 colcon --symlink-install이 깨진다
pip install --no-cache-dir --no-deps --break-system-packages osqp==1.1.3

# 저장소 루트에서
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch simulation full_system.launch.py            # Gazebo GUI 포함
```

Linux에서 컨테이너의 Gazebo GUI를 호스트 X11 화면에 띄우기:

```bash
xhost +local:docker      # 로컬 컨테이너의 X 접속 허용 (끝나면 xhost -local:docker)
docker compose run --rm -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  sim bash -lc "ros2 launch simulation full_system.launch.py world:=factory"
```

X11은 Unix 소켓(`/tmp/.X11-unix`)으로 붙으므로 `--network host`가 필요 없다. rosbridge 포트를 LAN에 넓히지 않도록 호스트 네트워크는 쓰지 않는다. macOS·Windows는 헤드리스 + 웹 대시보드로 확인한다.

</details>

## 3. 실행 방법

> **두 compose 진입점의 차이**
> - `docker compose up` = 루트 `compose.yaml`의 기본 명령 `unity/tools/start_gazebo_mirror.sh`. **Unity 미러 시연용**이라 기본(`MODE=legged`, `WORLD=unity_plant`)에서 `inspection:=false gas_safety:=false`로 뜬다 — **게이지·열화상·가스 모듈이 꺼져 있다.**
> - 모듈 1·2·3 전체를 보려면 아래 3.1처럼 `docker compose run ... sim bash -lc "..."`로 명령을 바꿔 `full_system.launch.py`를 직접 띄운다.

### 3.1 통합 시뮬레이션 (Gazebo + 모듈 1·2·3 + 웹 관제)

저장소 루트에서 한 번에 ① rosbridge(9090) ② web_video_server(8090) ③ 대시보드 정적 서버(8080) ④ 통합 런치를 띄운다.

```bash
docker compose run --rm --service-ports --name doosan-sim sim bash -lc "
  ros2 launch rosbridge_server rosbridge_websocket_launch.xml > /tmp/rosbridge.log 2>&1 &
  ros2 run web_video_server web_video_server --ros-args -p port:=8090 > /tmp/video.log 2>&1 &
  python3 -m http.server 8080 --bind 0.0.0.0 --directory /workspace/monitoring/web > /tmp/web.log 2>&1 &
  ros2 launch simulation full_system.launch.py gui:=false world:=factory"
```

- 브라우저: `http://localhost:8080/?world=factory` → 4장 참고. 종료는 `Ctrl+C`(`--rm`이라 컨테이너도 지워진다).
- `--service-ports`가 있어야 `compose.yaml`의 포트가 열리고, `--name doosan-sim`으로 다른 터미널에서 `docker exec -it doosan-sim bash`로 붙는다.
- 카메라 패널은 `web_video_server`를 쓴다 — 모든 ROS 이미지 토픽을 스트리밍하므로 게이지 판독 오버레이(`/inspection/gauge_debug`)도 보인다(`gazebo_unity_bridge.py`는 `/camera/image`·`/thermal/image`만 낸다).

마지막 줄(`ros2 launch ...`)만 바꿔 월드·보행 방식을 고른다:

```bash
# 복도 45 × 3.5 × 4 m (월드 기본값) — 대시보드 ?world=corridor
ros2 launch simulation full_system.launch.py gui:=false world:=corridor
# 공장 25 × 18 × 7 m — ?world=factory
ros2 launch simulation full_system.launch.py gui:=false world:=factory

# ① velocity (기본): /cmd_vel을 몸체 속도로 바로 넣는 운동학 구동 — 순찰·점검·가스 통합을 빠르게 검증
ros2 launch simulation full_system.launch.py gui:=false world:=factory locomotion:=velocity
# ② legged: 12-DoF 관절 위치 trot 보행
ros2 launch simulation full_system.launch.py gui:=false world:=factory locomotion:=legged
# ③ walk: 모듈 1 5기능 통합 — 12-DoF SRB 토크 MPC + 1 kHz joint_servo + 라이다 발 디딤(foothold:=true 기본)
#          + Trot/Crawl 자동 전환 + RL 관절 기립(fall_mode:=joint). 실측은 RTF 0.5
ros2 launch simulation full_system.launch.py gui:=false world:=corridor locomotion:=walk real_time_factor:=0.5

# 순찰만 (점검·가스 끔) — patrol.launch.py = full_system inspection:=false gas_safety:=false
ros2 launch simulation patrol.launch.py gui:=false world:=factory
# Unity 발전소 배치(복도 → 12° 경사로 → 위층 공장), 경사 통과 판정 — ?world=unity
ros2 launch simulation full_system.launch.py gui:=false world:=unity_plant locomotion:=legged traversability:=true inspection:=false gas_safety:=false
```

컨테이너는 GPU 없이 LiDAR·카메라·열화상을 CPU로 렌더링해 RTF가 네이티브보다 낮다(MacBook Air M4, Docker 5 CPU·8 GB에서 약 0.44). `walk`는 RTF 1.0에서 IMU 끊김·QP 지연이 섞이므로 `real_time_factor:=0.5`로 띄운다.

**`full_system.launch.py` 주요 인자**

| 인자 | 기본 | 값 · 뜻 |
|------|------|---------|
| `world` | `corridor` | `corridor` \| `factory` \| `unity_plant` |
| `gui` | `true` | Docker에서는 반드시 `false`(헤드리스) |
| `locomotion` | `velocity` | `velocity`(몸체 속도) \| `legged`(관절 trot) \| `walk`(SRB 토크 MPC 보행) |
| `foothold` | `true` | `walk`에서만: 라이다 발 디딤. `false`면 블라인드 대조 |
| `real_time_factor` | `1.0` | `walk`에서만: 시뮬 실시간 비율(실측 0.5) |
| `planner` | `mpc` | 내비게이션 플래너 `mpc`(운동학 샘플링 MPC, 2 s 지평) \| `heading_scan`(비교용) |
| `traversability` | `false` | 경사로 통과 판정 — `/elevation_map` 값이 높이 대신 막힘 표시. `/imu`가 필요해 `factory`(IMU 플러그인 없음)에서는 쓰지 않는다 |
| `speed_schedule` | `false` | 경사·회전·전방 근접에서 속도 상한을 낮춤(`v_max` 기본 0.5 m/s) |
| `inspection` | `true` | 게이지 OCR·열화상 융합 실행 |
| `gas_safety` | `true` | 플룸·누출원 탐색·복귀 실행 |

### 3.2 Gazebo ↔ Unity 미러 / Unity 단독 씬 브리지

**Gazebo 물리 + Unity 미러 + 웹 관제** (루트 `compose.yaml`, `start_gazebo_mirror.sh`):

```bash
docker compose up --build                       # 기본 MODE=legged WORLD=unity_plant (TRAV 자동 true, 점검·가스 끔)
MODE=walk RTF=0.5 docker compose up             # SRB 토크 MPC 다리 스택만(walk.launch.py, 순찰 없이 /cmd_vel만)
INSPECT=true docker compose up                  # Unity가 계산한 가스·열화상을 ROS 점검 노드가 판정해 Unity HUD로
docker compose exec sim bash                    # 실행 중인 서비스 컨테이너에 셸 (ros2·gz 명령)
docker compose down
```

- `unity_plant`의 바닥 가로 배관 6묶음(18개)과 잔해판 3개는 제거했다. `unity/DoosanReference/gazebo_extras.json`, 생성된 SDF, Unity 실행 자산 및 Three.js 맵에 동일하게 반영해 보이는 막대와 물리 충돌체가 함께 사라진다.
- 기본 `legged` 미러는 안정성 우선 속도 상한 0.8 m/s와 경량 영상(`SENSOR_PROFILE=balanced`)을 사용한다. `unity_plant`는 무릎 하한 -2.2 rad, 발 들림 7 cm, 반지름 2 cm 발 접촉 구, 3.5 Hz·지지 비율 60%·다리 깊이 0.24 m로 보행한다. 물리 계산 간격은 2 ms이며 기울기 전용 감속은 해제하고 회전·근접 0.5 m/s, 각속도 0.7 rad/s 상한을 사용한다. RGB 320×240·열화상 160×120·각 5 Hz이며 라이다·IMU 주기는 원본 설정이다.
- `unity_plant` 다리 구동은 사용자 요청으로 `slope_cap=false`, `stability_guard=false`를 적용해 기울기 감속과 추가 IMU 보호를 해제했다. 회전·근접 감속과 기존 전도 감지는 유지한다. 전도 시 자동 Gazebo 포즈 리셋은 끄고 정지한다. 방문 지점과 순서는 `module2_inspection/patrol_path/config/waypoints_unity_plant.yaml`에 미리 정하며, 지점 사이의 방향은 센서 지형 지도로 선택한다. 전역 경로를 자동 생성하는 구조는 아니다.
- 미러 경로 추종은 `PLANNER=heading_scan`이 기본이다. 벽 앞에서 곡선 이동을 반복하던 현상을 줄이기 위해 35° 이상 선회가 필요하면 먼저 방향을 맞추고 전진한다. 원본 샘플링 MPC는 `PLANNER=mpc`로 선택한다.
- Unity `Plant_GazeboMirror`에서 정지 후 재생을 누르면 기존 Docker `sim` 서비스를 자동 초기화하고 출발점부터 새 순찰을 시작한다. 초기화가 끝난 뒤 미러가 연결되며, 실패하면 콘솔에 오류를 표시한다. Docker Desktop이 실행 중이어야 한다.
- `PATROL_REPEAT=false`가 기본이므로 Home에 복귀해 정지하면 1회 임무를 마친다. `/tmp/patrol-timing.json`은 실제 경과 시간과 180초 목표 충족 여부를 기록한다. 180초는 비교 목표이며 완료 보장이 아니다.
- 넘길 수 있는 환경변수: `MODE`(`legged`|`walk`) · `WORLD`(`unity_plant`|`corridor`|`factory`) · `RTF` · `TRAV` · `SLOPE_DEG` · `INSPECT` · `SENSOR_PROFILE`(`full`|`balanced`) · `V_MAX` · `SPEED_SCHEDULE` · `PLANNER` · `PATROL_REPEAT` · `CLOCK_HZ` · `LP_NUM_THREADS`(기본 2). 센서 프로필·경로 추종·주행 설정은 `legged` 모드에 적용된다. `balanced`는 Gazebo 카메라의 그림자 계산도 끈다.
- 브리지는 `gazebo_unity_bridge.py`(WebSocket 9090 + MJPEG 8090) — Unity와 대시보드가 같이 붙는다. 대시보드: `http://localhost:8080/?world=unity`.
- Unity에서 `Assets/Scenes/Plant_GazeboMirror.unity`를 열고 Play. 미러는 `WORLD=unity_plant`에서만 맵이 맞는다. 다른 노트북의 Unity를 SSH 터널로 붙이는 2대 분리 시연은 [unity/ROS2.md](unity/ROS2.md) "Docker".

**Unity 단독 물리·점검 씬 브리지** (`unity/compose.yaml`, Gazebo 없이 rosbridge + web_video_server만):

```bash
docker compose -f unity/compose.yaml up -d --build                        # Plant_ROS2 (이동·센서 연결)
docker compose -f unity/compose.yaml --profile inspection up -d --build   # Plant_Inspection (게이지·열화상·가스 점검 순찰)
docker compose -f unity/compose.yaml --profile inspection down
```

> 루트 `compose.yaml`과 `unity/compose.yaml`은 같은 호스트 포트 `9090`·`8090`을 쓴다. **동시에 띄우지 않는다** — 하나를 `down`한 뒤 다른 쪽을 띄운다. 3.1의 `docker compose run --service-ports`도 마찬가지다.

상세: [unity/ROS2.md](unity/ROS2.md)(`Plant_ROS2`·Gazebo 미러) · [unity/INSPECTION.md](unity/INSPECTION.md)(`Plant_Inspection`)

### 3.3 모듈별 단독 실행 (컨테이너 셸)

대화형 컨테이너를 띄운다:

```bash
docker compose run --rm --service-ports --name doosan-sim sim bash
```

새 터미널에서 같은 컨테이너에 붙기: `docker exec -it doosan-sim bash`. (`docker compose exec sim bash`는 `docker compose up`으로 띄운 서비스 컨테이너용이다.)

대시보드로 보려면 컨테이너 셸에서 서버 3개를 먼저 백그라운드로 띄운다:

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml > /tmp/rosbridge.log 2>&1 &
ros2 run web_video_server web_video_server --ros-args -p port:=8090 > /tmp/video.log 2>&1 &
python3 -m http.server 8080 --bind 0.0.0.0 --directory /workspace/monitoring/web > /tmp/web.log 2>&1 &
```

#### [Module 1] Locomotion Control

`walk.launch.py`는 Gazebo·브리지·`walk_node`(SRB MPC)·`joint_servo`(1 kHz)를 함께 띄우는 다리 보행 단독 런치다. 지형은 스폰 앞 2 m에 코스로 만들며 **지형 인자(`slope_deg`·`stairs_h`·`pipes_d`·`plate_mu`·`ramp_deg`)는 하나만** 켠다. 월드 기본은 `corridor`.

```bash
# 평지 SRB MPC 보행 — 기립 후 /cmd_vel이 오면 trot
ros2 launch mpc_controller walk.launch.py gui:=false real_time_factor:=0.5
# (다른 터미널: docker exec -it doosan-sim bash)
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.0}}"

# 불연속 지형 + 라이다 발 디딤: 계단 5 cm × 3단 / 누운 파이프 지름 4 cm × 5개
ros2 launch mpc_controller walk.launch.py gui:=false real_time_factor:=0.5 foothold:=true stairs_h:=0.05 stairs_n:=3
ros2 launch mpc_controller walk.launch.py gui:=false real_time_factor:=0.5 foothold:=true pipes_d:=0.04

# 경사 15° 오르막·평지·내리막 + Trot/Crawl 자동 전환 (gait_mode: trot | crawl | auto)
ros2 launch mpc_controller walk.launch.py gui:=false real_time_factor:=0.5 slope_deg:=15 gait_mode:=auto

# 모르는 짐 2 kg (Gazebo base_link에만 얹고 제어기 모델은 그대로 — 외란·무게중심 변화 시험)
ros2 launch mpc_controller walk.launch.py gui:=false real_time_factor:=0.5 payload_kg:=2.0

# 자동 전도 복구: 관절 토크 기립(RL 기립 정책 recovery_v1) / 기본 set_pose(Gazebo 자세 리셋)
ros2 launch mpc_controller walk.launch.py gui:=false real_time_factor:=0.5 fall_recovery:=true fall_mode:=joint
ros2 launch mpc_controller walk.launch.py gui:=false real_time_factor:=0.5 fall_recovery:=true

# 5기능 동시 (발 디딤 + Trot/Crawl + 관절 기립)
ros2 launch mpc_controller walk.launch.py gui:=false real_time_factor:=0.5 gait_mode:=auto foothold:=true fall_recovery:=true fall_mode:=joint

# 보너스 #8 RL 보행 정책 (Genesis PPO 학습 → numpy 추론, 기본 policy:=flat_v3.npz)
ros2 launch mpc_controller walk.launch.py gui:=false real_time_factor:=0.5 controller:=rl
```

모듈 1 개별 노드 런치(`full_system`이 셋 다 포함한다 — 단독으로 띄울 땐 같은 노드가 겹치지 않는 구성에서):

```bash
ros2 launch elevation_map elevation_map.launch.py world:=corridor traversability:=true   # /points → /elevation_map (통과 판정은 /imu 필요)
ros2 launch elevation_map elevation_map.launch.py world:=corridor foothold_map:=true      # + 발 디딤 지도 /foothold_map
ros2 launch mpc_controller mpc_controller.launch.py world:=corridor planner:=mpc          # goal → /cmd_vel 10 Hz (planner:=heading_scan 비교)
ros2 launch fall_recovery fall_recovery.launch.py world:=corridor                        # /imu 전도 감지 → set_pose 기립 (mode:=joint)
```

RL 학습(`module1_locomotion/rl_training`)은 ROS 패키지가 아니며(`COLCON_IGNORE`) 컨테이너가 아닌 별도 Python 3.12 venv(Genesis)에서 돌린다 — [rl_training/README.md](module1_locomotion/rl_training/README.md).

#### [Module 2] Inspection AI

Gazebo·브리지·모듈 1·순찰을 먼저 띄우고(`patrol.launch.py` = 점검·가스 끈 `full_system`), 다른 터미널(`docker exec -it doosan-sim bash`)에서 점검 노드를 붙인다:

```bash
ros2 launch simulation patrol.launch.py gui:=false world:=factory          # 터미널 1: Gazebo + 모듈 1 + patrol_path
ros2 launch gauge_ocr gauge_ocr.launch.py world:=factory                   # 터미널 2: 게이지 바늘 판독
ros2 launch thermal_fusion thermal_fusion.launch.py world:=factory         # 터미널 3: RGB·열화상 융합 과열 판정
# patrol_path는 위 런치에 포함된다. 노드만 다시 띄울 때:
ros2 launch patrol_path patrol_path.launch.py world:=factory
```

설비 앞 최적 점검 위치(viewpoint)를 월드 SDF에서 계산 — 순찰 `waypoints_<world>.yaml` 형식으로 출력하고, 불가한 게이지는 사유를 주석으로 남기고 종료 코드 1:

```bash
ros2 run gauge_ocr make_viewpoints --world factory                       # --locomotion legged|walk, --dwell 5.0
```

#### [Module 3] Gas / Safety

```bash
ros2 launch plume_sim plume_sim.launch.py world:=factory                     # 가우시안 플룸 → /gas/concentration·/gas/wind
ros2 launch source_seeking source_seeking.launch.py world:=factory mode:=hybrid   # 바람 + 구배 (mode:=gradient 비교)
ros2 launch return_to_home return_to_home.launch.py world:=factory battery:=25.0  # 복귀 규칙 + 가상 배터리

# mpc_controller 없이 모듈 3이 직접 /cmd_vel로 주행하는 단독 시험 (mpc_controller와 같이 띄우면 /cmd_vel 발행자가 둘이 된다)
ros2 launch source_seeking source_seeking.launch.py world:=factory drive_mode:=cmd_vel
ros2 launch return_to_home return_to_home.launch.py world:=factory drive_mode:=cmd_vel
```

**Gazebo 없이 2D 오프라인 시뮬레이터**(플룸 + 탐색 + 배터리 + 복귀, 수 초 안에 끝남):

```bash
ros2 run source_seeking offline_sim --world factory --out /tmp/gas/hybrid                    # → .csv/.json/.png
ros2 run source_seeking offline_sim --world factory --mode gradient --out /tmp/gas/gradient  # 구배만: 가짜 봉우리에 갇힘
ros2 run source_seeking offline_sim --world factory --battery 25 --out /tmp/gas/low_battery  # 배터리 부족 복귀
ros2 launch source_seeking source_seeking.launch.py world:=factory log_file:=/tmp/gas_run    # 노드 실행 로그를 남겨
ros2 run source_seeking plot_run /tmp/gas_run --world factory                                #   그림으로
```

결과 그림을 호스트로 가져오기:

```bash
docker cp doosan-sim:/tmp/gas ./gas_results          # 호스트 터미널에서, 컨테이너 실행 중일 때
# 또는 처음부터 호스트 폴더를 마운트
docker compose run --rm -v "$PWD/gas_results:/out" sim bash -lc "ros2 run source_seeking offline_sim --world factory --out /out/hybrid"
```

## 4. 시뮬레이션 결과 확인

### 4.1 웹 관제 대시보드 (호스트 브라우저)

| 월드 | URL |
|------|-----|
| 복도 | `http://localhost:8080/?world=corridor` |
| 공장 | `http://localhost:8080/?world=factory` |
| Unity 발전소 | `http://localhost:8080/?world=unity` |

헤더 배지가 "rosbridge 연결"이면 실데이터, "rosbridge 대기 (목업)"이면 웨이포인트를 도는 목업 재생이다(3초마다 재접속). 주소는 `?ws=ws://<호스트>:9090`·`?video=http://<호스트>:8090`로 바꾼다.

- **3D 디지털 트윈 뷰**
  - 로봇 위치·yaw·속도 비례 보행 애니메이션과 이동 궤적(`/odom`)
  - 목표 핀: 초록 = 순찰(`/patrol/goal`), 빨강 = 가스 추적(`/source_seeking/goal`), 노랑 = 복귀(`/return_to_home/goal`)
  - 로봇 주변 가스 농도 링 색·크기(`/gas/concentration`), 과열 확정 시 로봇 몸체 빨강 발광(`/inspection/thermal_alert`)
  - 미션 상태(`/mission/status`, 점검 중이면 근처 게이지 강조), 게이지 판독값(`/inspection/gauge`), 전도 시 `낙상: fallen|recovering`(`/fall_recovery/status`)
- **로봇 카메라 패널** (`:8090` MJPEG): 전방 RGB `/camera/image`, 판독 오버레이 버튼 → `/inspection/gauge_debug`(검출 원판·바늘·값), 열화상 `/thermal/image`. 끊기면 "신호 없음" 후 재접속.

### 4.2 ROS 2 토픽으로 확인 (컨테이너 셸)

```bash
docker exec -it doosan-sim bash          # 3.1·3.3의 run 컨테이너 (compose up이면 docker compose exec sim bash)
```

| 영역 | 명령 |
|------|------|
| 보행·지형·전도 | `ros2 topic echo /odom --once` · `ros2 topic hz /elevation_map` · `ros2 topic echo /fall_recovery/status` (`idle`·`fallen`·`recovering`·`recovered`·`failed`) |
| 순찰·게이지·열화상 | `ros2 topic echo /mission/status` · `ros2 topic echo /inspection/gauge` · `ros2 topic echo /inspection/gauge_state` · `ros2 topic echo /inspection/thermal_alert` · `ros2 topic echo /inspection/thermal_state` |
| 가스·탐색·복귀 | `ros2 topic echo /gas/concentration` · `ros2 topic echo /source_seeking/state` · `ros2 topic echo /source_seeking/source` · `ros2 topic echo /return_to_home/status` · `ros2 topic echo /battery` |

`ros2 topic list`가 처음에 비어 나오면 `--no-daemon`을 붙인다.

**자율 복귀(RTH) 강제 트리거** — 통합 런치(`gas_safety:=true`)가 임무 중일 때:

```bash
ros2 topic echo /return_to_home/status --once     # 형식: <상태> | <이유> | battery <잔량>% / return at <기준>% | home <거리> m
ros2 param set /battery_sim percent 20.0          # 잔량을 강제로 낮춤
ros2 topic echo /return_to_home/status            # RETURNING | ... 로 바뀌고, 도착하면 HOME
```

- 복귀 기준 = `1.5 × 집까지 경로(m) × 소모율(%/m) + 10%`이라 위치마다 다르다. status의 `return at N%`보다 낮은 값을 넣어야 발동한다(집 근처면 10 이하).
- 대시보드에 **노랑 복귀 핀**이 뜨고, 로봇이 지나온 경로 그래프의 최단 경로로 돌아간다.

### 4.3 정량 지표 스크립트와 단위 테스트

측정 스크립트(컨테이너 `/workspace`에서, 런치를 띄운 상태로 다른 터미널):

```bash
# 순찰 한 바퀴: 완주 시간·평균 |w|·장애물 최소 거리·전도 횟수·최대 기울기 (full_system 실행 중)
python3 module1_locomotion/mpc_controller/scripts/patrol_metrics.py --world corridor

# 보행 (v, w) 추종·기울기·QP 시간·서보 끊김: walk.launch 로그를 파일로 남기고 같은 RTF로 측정
ros2 launch mpc_controller walk.launch.py gui:=false real_time_factor:=0.5 > /tmp/walk.log 2>&1 &
python3 module1_locomotion/mpc_controller/scripts/walk_metrics.py --world corridor --log /tmp/walk.log --rtf 0.5 --cmd 0.3 0 15
#   --slope 15 3 (경사), --course stairs 3 | pipes 5 | plate (험지 코스), --push 20 0.5 (보행 중 옆 밀기)
```

옵션 전체와 판정 기준은 [mpc_controller README](module1_locomotion/mpc_controller/README.md) "테스트·실험"·"G3 시험 코스".

단위 테스트(ROS·Gazebo 없이, 컨테이너 안에서 패키지 10개 일괄):

```bash
cd /workspace
for d in simulation module1_locomotion/{elevation_map,mpc_controller,fall_recovery} \
         module2_inspection/{inspection_common,gauge_ocr,thermal_fusion} \
         module3_gas_safety/{plume_sim,source_seeking,return_to_home}; do
  echo "== $d"; (cd $d && python3 -m pytest test/ -q -p no:launch_testing -p no:launch_ros)
done
```

패키지 하나만: 그 패키지 폴더에서 `python3 -m pytest test/ -q -p no:launch_testing -p no:launch_ros`.

모듈별 알고리즘 흐름도·정량 실험 표(보행 추종·험지 G3·전도 복구·게이지 판독 오차·가스 탐색 성공률)·관제 캡처는 **[REPORT.md](REPORT.md)** §2~§4에 있다.

## 5. 디렉터리

```
├── Dockerfile                # Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + 워크스페이스 빌드
├── compose.yaml              # sim 서비스 (Gazebo 미러 스택, 포트 127.0.0.1:8080·8090·9090)
├── .dockerignore
├── REPORT.md                 # 알고리즘·실험 결과·관제 캡처
├── docs/                     # 설계 메모(architecture.md), 발표 자료, captures/
├── simulation/               # Virtual Plant + Robot Twin
│   ├── worlds/               # corridor · factory · unity_plant SDF
│   ├── models/               # go2, obstacle, pipe_debris, rubble_slab, pump_skid, gauge, gas_tank
│   ├── urdf/                 # go2.urdf (robot_state_publisher)
│   ├── launch/               # full_system.launch.py, patrol.launch.py
│   ├── config/               # ros_gz_bridge.yaml
│   ├── scripts/              # unity_layout_to_sdf.py (unity_plant 생성기)
│   └── test/
├── module1_locomotion/       # 도훈
│   ├── elevation_map/        # LiDAR 높이 지도·통과 판정·발 디딤 지도
│   ├── mpc_controller/       # 내비 MPC, SRB 토크 MPC walk_node, joint_servo, rl_node, scripts/*_metrics.py
│   ├── fall_recovery/        # 전도 감지 → set_pose | 관절 기립
│   └── rl_training/          # Genesis PPO 학습 (보너스 #8, COLCON_IGNORE)
├── module2_inspection/       # 운학(게이지·열화상) + 태우(순찰)
│   ├── inspection_common/    # 상태 문자열·기하·월드 지도·점검 위치 공용 코드
│   ├── gauge_ocr/
│   ├── thermal_fusion/
│   ├── patrol_path/
│   └── docs/                 # 인터페이스·구현 계획
├── module3_gas_safety/       # 채현
│   ├── plume_sim/
│   ├── source_seeking/       # + offline_sim, plot_run
│   ├── return_to_home/       # + battery_sim
│   └── docs/                 # 오프라인 시뮬 결과 그림
├── monitoring/               # 수현 관제
│   └── web/                  # index.html, app.js, twin3d.js
└── unity/                    # Unity 6 연동 (과제 프로젝트 Assets/에 복사하는 묶음)
    ├── Scripts/ Editor/ Scenes/ DoosanReference/ object/
    ├── tools/                # start_gazebo_mirror.sh, gazebo_unity_bridge.py, 점검·순찰 노드
    ├── config/
    ├── compose.yaml          # Unity 단독 씬용 rosbridge·web_video_server(·inspection)
    ├── Dockerfile.rosbridge
    └── ROS2.md · INSPECTION.md · GAS_MAP.md
```
