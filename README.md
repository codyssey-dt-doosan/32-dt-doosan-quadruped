<div align="center">

<img src="docs/captures/unity-gas-map.jpg" alt="Unity 발전소 디지털 트윈" width="100%"/>

# 🐕 Doosan Quadruped Digital Twin

### 사족보행 로봇이 가상 발전소를 스스로 순찰하며<br/>계기판 · 열화상 · 가스 누출을 점검하는 디지털 트윈

<br/>

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58113?style=for-the-badge)
![Unity](https://img.shields.io/badge/Unity%206-HDRP-000000?style=for-the-badge&logo=unity&logoColor=white)
![Docker](https://img.shields.io/badge/Docker-Compose-2496ED?style=for-the-badge&logo=docker&logoColor=white)

![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=flat-square&logo=python&logoColor=white)
![C#](https://img.shields.io/badge/C%23-Unity-239120?style=flat-square&logo=csharp&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white)
![Three.js](https://img.shields.io/badge/Three.js-000000?style=flat-square&logo=threedotjs&logoColor=white)
![OSQP](https://img.shields.io/badge/MPC-OSQP-6E4C9F?style=flat-square)
![RL](https://img.shields.io/badge/RL-Genesis%20PPO-FF6F00?style=flat-square)

**코디세이(Codyssey) × 두산 디지털 트윈 팀 프로젝트** · 2026.09 ~ 2026.12

[📌 소개](#-프로젝트-소개) &nbsp;·&nbsp; [✨ 주요 기능](#-주요-기능) &nbsp;·&nbsp; [🛠 기술 스택](#-기술-스택) &nbsp;·&nbsp; [🚀 실행 방법](#-실행-방법) &nbsp;·&nbsp; [🖼 결과 화면](#-결과-화면) &nbsp;·&nbsp; [👥 팀원](#-팀원과-역할)

</div>

<br/>

## 📌 프로젝트 소개

> **"사람이 들어가기 위험한 발전소 점검을, 로봇에게 맡기기 전에 가상 공간에서 먼저 검증한다."**

발전소 설비 점검은 사람이 위험 구역을 직접 돌며 계기판을 읽고 가스 누출을 확인해야 하는 일입니다.
이 프로젝트는 그 순찰 업무를 **사족보행 로봇(Unitree Go2, 12 관절)** 에게 맡기는 전 과정을 **디지털 트윈**으로 구현했습니다.

<table>
<tr>
<td width="25%" align="center">🏭<br/><b>가상 플랜트</b><br/><sub>Gazebo에 복도·공장·발전소<br/>3가지 월드 구성</sub></td>
<td width="25%" align="center">🦿<br/><b>험지 보행</b><br/><sub>계단·배관·경사로를<br/>MPC와 RL로 극복</sub></td>
<td width="25%" align="center">🔍<br/><b>자율 점검</b><br/><sub>계기판 판독 · 과열 감지<br/>· 가스 누출원 탐색</sub></td>
<td width="25%" align="center">🖥️<br/><b>실시간 관제</b><br/><sub>Unity HDRP 미러 +<br/>웹 3D 대시보드</sub></td>
</tr>
</table>

### 🔄 한 번의 순찰 시나리오

```mermaid
flowchart LR
    A([🏠 홈 출발]) --> B[🦿 웨이포인트 순찰]
    B --> C[🔍 계기판 판독<br/>열화상 점검]
    C --> D{💨 가스 감지?}
    D -- 아니오 --> B
    D -- 예 --> E[🎯 누출원 추적]
    E --> F[⚠️ 누출원 판정]
    F --> G[🔋 배터리 계산 후<br/>자율 복귀]
    G --> A
```

### 🧩 시스템 구성

```mermaid
flowchart LR
  subgraph VP["🏭 가상 플랜트"]
    GZ["Gazebo Harmonic<br/>물리 · 센서"]
    UM["Unity 6 HDRP 미러<br/>렌더 · 점검 HUD"]
  end
  subgraph AI["🤖 ROS 2 AI 모듈"]
    M1["모듈 1 · 보행"]
    M2["모듈 2 · 점검"]
    M3["모듈 3 · 가스 안전"]
  end
  WEB["🖥️ 웹 관제<br/>Three.js 3D 트윈"]

  GZ -- "LiDAR · IMU · RGB · 열화상" --> AI
  AI -- "/cmd_vel · 관절 토크" --> GZ
  GZ -. "WebSocket 브리지" .-> UM
  AI -- "rosbridge · MJPEG" --> WEB
```

<sub>여러 모듈이 동시에 목표를 내면 **자율 복귀 → 누출원 추적 → 순찰** 순으로 우선순위를 정해 하나만 보행 모듈에 전달합니다.</sub>

<br/>

## ✨ 주요 기능

<table>
<tr>
<td width="50%" valign="top">

#### 🦿 모듈 1 · 험지 보행
- **LiDAR 높이 지도**로 지형과 통과 가능 여부 계산
- **SRB 힘·토크 MPC + 1 kHz 관절 서보**로 12관절 보행
- 지도 기반 **발 디딤 위치 선택**으로 계단·배관 통과
- 경사에서 **Trot ↔ Crawl 자동 전환**
- 넘어지면 **관절 토크로 스스로 기립**
- 보너스: **강화학습(PPO) 보행 정책**과 MPC 비교

</td>
<td width="50%" valign="top">

#### 🔍 모듈 2 · 설비 점검
- 월드 지도로 설비별 **최적 점검 위치 계산**
- 웨이포인트 **자율 순찰** 경로
- OpenCV로 **아날로그 게이지 바늘 → bar 값** 판독
- 계기판 정면 정렬 후 판독 시작
- **RGB·열화상 정합**으로 과열 지점 검출과 3D 위치 추정

</td>
</tr>
<tr>
<td width="50%" valign="top">

#### 💨 모듈 3 · 가스 안전
- **가우시안 플룸 모델**로 바람이 있는 가스 농도장 생성
- **바람 + 농도 구배 + 나선 탈출** 하이브리드 누출원 탐색
- 배터리 잔량과 귀환 거리로 **복귀 시점 계산**
- 지나온 경로의 **최단 경로로 자율 복귀**

</td>
<td width="50%" valign="top">

#### 🖥️ 디지털 트윈 미러 & 관제
- Gazebo 로봇을 **Unity 6 HDRP 발전소**에 실시간 반영
- Unity HUD로 **계기판·가스·열화상** 표시
- Unity Play만 누르면 시뮬레이터 **자동 초기화 후 순찰 시작**
- 브라우저 **Three.js 3D 대시보드**: 위치·궤적·목표·가스·경보·카메라

</td>
</tr>
</table>

<br/>

## 🛠 기술 스택

| 분류 | 기술 |
|:---:|------|
| **로봇 미들웨어** | ROS 2 Jazzy · ros_gz_bridge · CycloneDDS · rosbridge_suite · web_video_server |
| **시뮬레이션** | Gazebo Harmonic (물리·LiDAR·IMU·카메라·열화상) · Unity 6 (6000.6) HDRP |
| **보행 제어** | SRB MPC (OSQP) · 샘플링 MPC 내비게이션 · Elevation Map · Genesis PPO 강화학습 |
| **비전·인식** | OpenCV (게이지 판독, RGB·열화상 정합) · NumPy · SciPy |
| **관제** | Three.js · roslib.js · HTML / CSS / JavaScript |
| **언어** | Python 3.12 · C# · SDF / URDF / XML |
| **인프라·테스트** | Docker · Docker Compose · colcon · pytest |

<br/>

## 🚀 실행 방법

> [!TIP]
> 호스트에는 **Docker만** 있으면 됩니다. ROS 2와 Gazebo는 컨테이너 안에 모두 들어 있어 **macOS(Apple Silicon) · Windows(WSL2) · Linux** 에서 똑같이 실행됩니다.
> Docker에 **CPU 4코어 · 메모리 8 GB 이상**을 할당하는 것을 권장합니다. (이미지 약 6 GB)

### Step 1. 이미지 빌드

```bash
git clone https://github.com/codyssey-dt-doosan/32-dt-doosan-quadruped.git
cd 32-dt-doosan-quadruped
docker compose build        # 첫 빌드 약 4분 (MacBook Air M4 기준)
```

### Step 2. 통합 시뮬레이션 + 웹 관제 실행

```bash
docker compose run --rm --service-ports --name doosan-sim sim bash -lc "
  ros2 launch rosbridge_server rosbridge_websocket_launch.xml > /tmp/rosbridge.log 2>&1 &
  ros2 run web_video_server web_video_server --ros-args -p port:=8090 > /tmp/video.log 2>&1 &
  python3 -m http.server 8080 --bind 0.0.0.0 --directory /workspace/monitoring/web > /tmp/web.log 2>&1 &
  ros2 launch simulation full_system.launch.py gui:=false world:=factory"
```

### Step 3. 브라우저에서 확인

👉 **http://localhost:8080/?world=factory**

로봇이 순찰하며 계기판을 읽고, 가스 누출원을 찾아간 뒤 홈으로 돌아오는 과정을 볼 수 있습니다. 종료는 `Ctrl+C`.

<details>
<summary><b>🎮 (선택) Unity 디지털 트윈 미러로 보기</b></summary>
<br/>

```bash
docker compose up --build   # Gazebo(unity_plant 월드) + Unity 브리지 + 웹 관제
```

1. Unity 6 Editor에서 `Assets/Scenes/Plant_GazeboMirror.unity`를 엽니다.
2. **Play**를 누르면 Gazebo의 로봇이 Unity 발전소에 그대로 나타나 순찰을 시작합니다.
3. 웹 관제는 http://localhost:8080/?world=unity 에서 함께 볼 수 있습니다.

자세한 설정은 [unity/ROS2.md](unity/ROS2.md)를 참고하세요.

</details>

<details>
<summary><b>⚙️ 월드 · 보행 방식 바꾸기</b></summary>
<br/>

마지막 줄의 `ros2 launch ...`만 바꿉니다.

| 목적 | 명령 |
|------|------|
| 복도 월드 | `ros2 launch simulation full_system.launch.py gui:=false world:=corridor` |
| 12관절 다리 보행 | `... world:=factory locomotion:=legged` |
| SRB 토크 MPC 보행 | `... world:=corridor locomotion:=walk real_time_factor:=0.5` |
| 순찰만 | `ros2 launch simulation patrol.launch.py gui:=false world:=factory` |

</details>

📚 모든 실행 옵션, 모듈별 단독 실행, 테스트 방법은 **[상세 실행 가이드 (RUNNING.md)](RUNNING.md)** 에 있습니다.

<br/>

## 🖼 결과 화면

<p align="center">
  <img src="docs/captures/unity-mirror.png" width="100%"/>
</p>
<p align="center"><b>🎮 Unity HDRP 디지털 트윈 미러</b><br/><sub>Gazebo에서 걷는 로봇을 Unity 발전소에 실시간 반영 · 로봇 카메라 화면과 점검 HUD 표시</sub></p>

<br/>

<p align="center">
  <img src="docs/captures/dashboard.png" width="100%"/>
</p>
<p align="center"><b>🖥️ 웹 3D 관제 대시보드</b><br/><sub>로봇 속도·순찰 상태·전도 감시, 실시간 3D 트윈, 전방·열화상 카메라 LIVE</sub></p>

<br/>

<table>
<tr>
<td width="50%" align="center"><img src="docs/captures/unity-gas-map.jpg"/></td>
<td width="50%" align="center"><img src="docs/captures/unity-native-gauges.jpg"/></td>
</tr>
<tr>
<td align="center"><b>💨 가스탱크 누출 구역 탐지</b><br/><sub>경보 → 정지 → 지나온 경로로 복귀 → 홈 도킹 (오차 0.147 m)</sub></td>
<td align="center"><b>🔍 원본 설비 3연장 계기판 판독</b><br/><sub>3개 계기판 모두 신뢰도 0.94 ~ 0.98로 판독</sub></td>
</tr>
<tr>
<td width="50%" align="center"><img src="module3_gas_safety/docs/factory_hybrid.png"/></td>
<td width="50%" align="center"><img src="module3_gas_safety/docs/factory_gradient.png"/></td>
</tr>
<tr>
<td align="center"><b>✅ 하이브리드 누출원 탐색</b><br/><sub>바람 + 구배 + 나선 탈출 → <b>20 / 20 성공</b></sub></td>
<td align="center"><b>❌ 구배만 사용 (비교)</b><br/><sub>가짜 농도 봉우리에 갇힘 → 2 / 20 성공</sub></td>
</tr>
</table>

### 📊 주요 성과

<table>
<tr>
<td align="center"><h2>20/20</h2><sub>가스 누출원 탐색 성공<br/>(factory, 오차 0.3~0.6 m)</sub></td>
<td align="center"><h2>80/80</h2><sub>배터리 소진 전<br/>자율 복귀 성공</sub></td>
<td align="center"><h2>30/30</h2><sub>RL 관절 기립<br/>전도 회복 성공</sub></td>
<td align="center"><h2>&lt; 2%</h2><sub>게이지 판독 오차<br/>(풀스케일 대비)</sub></td>
</tr>
</table>

| 항목 | 결과 |
|------|------|
| 🦿 순찰 완주 | 복도 · 공장 월드 다리 보행 순찰 각 **3/3 완주** |
| 🔗 세 모듈 통합 | 가스 감지 → 누출원 판정(실제 위치와 **0.48 m**) → 복귀 → 순찰 재개 |
| 🧠 RL 험지 보행 | 험지 10조건 PASS **15/30** (MPC 6/30 대비 2.5배) |
| ⚡ 전도 회복 시간 | 관절 기립 평균 **3.2 ~ 3.8 s** (기존 자세 리셋 5.6 s) |

<sub>전체 실험 조건과 수치는 [REPORT.md](REPORT.md#3-결과)에 정리했습니다.</sub>

<br/>

## 👥 팀원과 역할

<table>
<tr>
<td align="center" width="20%">
<a href="https://github.com/hodoon"><img src="https://github.com/hodoon.png" width="90"/><br/><b>도훈</b></a><br/>
<sub>@hodoon</sub><br/><br/>
<code>모듈 1 보행</code><br/><code>시뮬레이션 · 통합</code>
</td>
<td align="center" width="20%">
<a href="https://github.com/kim3360"><img src="https://github.com/kim3360.png" width="90"/><br/><b>김태우</b></a><br/>
<sub>@kim3360</sub><br/><br/>
<code>모듈 2 순찰</code><br/><code>Unity 디지털 트윈</code>
</td>
<td align="center" width="20%">
<a href="https://github.com/dldnsgkr"><img src="https://github.com/dldnsgkr.png" width="90"/><br/><b>운학</b></a><br/>
<sub>@dldnsgkr</sub><br/><br/>
<code>모듈 2 점검 AI</code>
</td>
<td align="center" width="20%">
<a href="https://github.com/chmoon"><img src="https://github.com/chmoon.png" width="90"/><br/><b>채현</b></a><br/>
<sub>@chmoon</sub><br/><br/>
<code>모듈 3 가스 안전</code>
</td>
<td align="center" width="20%">
<a href="https://github.com/sooh329"><img src="https://github.com/sooh329.png" width="90"/><br/><b>수현</b></a><br/>
<sub>@sooh329</sub><br/><br/>
<code>웹 관제 시스템</code>
</td>
</tr>
</table>

| 팀원 | 주요 작업 |
|:---:|------|
| **도훈** | LiDAR 높이 지도, SRB 토크 MPC · 1 kHz 관절 서보, 발 디딤, Trot/Crawl 전환, 전도 회복, RL 보행 학습, Gazebo 월드와 Docker 통합, 실험 보고서 |
| **김태우** | 순찰 경로, Unity 6 HDRP 발전소 씬과 Gazebo 미러, Unity 점검 HUD(계기판·가스·열화상), Play 시 자동 초기화, 관제 대시보드 개선, 실행 가이드 |
| **운학** | 게이지 바늘 판독(`gauge_ocr`), RGB·열화상 융합(`thermal_fusion`), 점검 위치 계산 공용 패키지(`inspection_common`) |
| **채현** | 가우시안 플룸 모델, 누출원 탐색(바람·구배·나선 탈출), 배터리 기반 자율 복귀, 오프라인 2D 시뮬레이터 |
| **수현** | Three.js 3D 관제 대시보드, 로봇 카메라 MJPEG 패널, Docker 빌드 수정 |

<br/>

## 📁 디렉터리 구조

```
32-dt-doosan-quadruped/
├── 🏭 simulation/           Gazebo 월드(corridor · factory · unity_plant), Go2 모델, 통합 런치
├── 🦿 module1_locomotion/   elevation_map · mpc_controller · fall_recovery · rl_training
├── 🔍 module2_inspection/   gauge_ocr · thermal_fusion · patrol_path · inspection_common
├── 💨 module3_gas_safety/   plume_sim · source_seeking · return_to_home
├── 🖥️ monitoring/web/       Three.js 3D 관제 대시보드
├── 🎮 unity/                Unity 6 연동 스크립트 · 씬 · 브리지
├── 📄 docs/                 설계 메모 · 캡처 · 검증 기록
├── 🐳 Dockerfile · compose.yaml
├── 📘 RUNNING.md            상세 실행 가이드
└── 📊 REPORT.md             실험 보고서
```

## 📚 더 알아보기

| 문서 | 내용 |
|------|------|
| [RUNNING.md](RUNNING.md) | Docker 환경, 모든 런치 인자, 모듈별 실행, 토픽 확인, 테스트 |
| [REPORT.md](REPORT.md) | 알고리즘 흐름도, 정량 실험 결과, 트러블슈팅, 한계 |
| [unity/ROS2.md](unity/ROS2.md) · [unity/INSPECTION.md](unity/INSPECTION.md) | Unity 연동과 점검 씬 |
| [docs/architecture.md](docs/architecture.md) | 설계 메모 |

<div align="center">
<br/>
<sub>Made with 🤖 by Team Doosan Quadruped · Codyssey 2026</sub>
</div>
