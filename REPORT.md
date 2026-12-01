# 실험 보고서

디지털 트윈 순찰·점검·가스 안전 시나리오의 알고리즘, 정량 결과, 관제 화면을 정리한다.

## 1. 개요

| 항목 | 내용 |
|------|------|
| 플랜트 | 복도 `corridor` `45 × 3.5 × 4 m`, 공장 `factory` `25 × 18 × 7 m`, 제공 에셋 배치 기반 통합 발전소 `unity_plant`(복도 → 12° 경사로 → 위층 공장) |
| 로봇 트윈 | Unitree Go2 (12 DoF) — LiDAR·IMU·RGB 640×480·열화상 320×240·관절 상태, 가스 센서는 `plume_sim` 모델 |
| 미들웨어 | ROS 2 Jazzy + `ros_gz_bridge`, 관제는 `rosbridge_server`(9090)·`web_video_server`(8090) |
| 시뮬레이터 | Gazebo Harmonic (물리 1 ms 스텝), Unity 6 렌더 미러(옵트인) |
| 관제 | `monitoring/web` Three.js 3D 트윈 + 카메라·점검·가스 카드 |

플랜트 구성(`simulation/worlds/*.sdf` include 기준, 과제 최소 조건 = 복도 험지 3·공장 험지 5·공장기계 1):

| 월드 | 크기·구조 | 험지 방해물 | 설비 |
|------|-----------|-------------|------|
| `corridor` | 45 × 3.5 m, 벽 4 m | `obstacle` 박스(0.6 × 0.4 × 0.8 m) 2 + `pipe_debris`(지름 4 cm × 2.4 m 배관 3개 묶음) 1 = **3** | `gauge` 1 |
| `factory` | 25 × 18 m, 벽 7 m | 랙 `obstacle` 2 + `pipe_debris` 2 + `rubble_slab`(1.6 × 1.2 × 0.05 m 잔해판) 1 = **5** | 공장기계 `pump_skid`(펌프·모터 스키드, 최고 약 1.95 m) **1**, `gas_tank` 2, `gauge` 2 |
| `unity_plant` | Unity `Plant_GazeboMirror` 충돌 배치에서 생성(박스 1천여 개를 정적 링크 하나로). 경사로 판 11.8°, 둘레벽 복도 바닥 + 4 m·공장 바닥 + 7 m | `pipe_debris` 6 + `rubble_slab` 3 (`unity/DoosanReference/gazebo_extras.json`) | `pump_skid` 1. 게이지·가스탱크는 Unity 쪽 원본 설비(`fac_gastank_1`)로 본다 |

험지는 순찰 직선 경로 위에 진행 방향과 수직으로 두었고, 높이(배관 4 cm·잔해판 5 cm)는 §3 G3의 파이프 0.04·계단 0.05와 같은 크기다(발 디딤 A 기준 완주 파이프 1/3·계단 3/3). corridor 배관은 다리 보행(walk)으로 양방향 전도 없이 통과를 확인했고(`a41913d`), 잔해판·factory 배치는 아직 실측하지 않았다.

### 1.1 Digital Twin 구성과 데이터 흐름

과제의 4요소(Virtual Plant · Robot Twin · Inspection Data · Monitoring System)는 모두 ROS 2 토픽으로 이어진다. 시간은 Gazebo `/clock` 하나를 기준으로 하고 모든 노드가 `use_sim_time`을 쓴다.

```mermaid
flowchart LR
  subgraph VP["Virtual Plant"]
    GZ["Gazebo Harmonic<br/>corridor · factory · unity_plant"]
    UM["Unity 미러<br/>렌더 · 가스·열화상 HUD (옵트인)"]
  end
  subgraph RT["Robot Twin — Go2 12 DoF"]
    BR["ros_gz_bridge"]
    S["/points /scan /imu /odom /tf<br/>/camera/image /thermal/image /joint_states"]
    PL["plume_sim → /gas/concentration /gas/wind<br/>battery_sim → /battery"]
  end
  subgraph AI["AI Modules"]
    M1["Module 1 보행<br/>elevation_map · mpc_controller<br/>walk_node · joint_servo · fall_recovery"]
    M2["Module 2 점검<br/>gauge_ocr · thermal_fusion · patrol_path"]
    M3["Module 3 가스<br/>source_seeking · return_to_home"]
    MUX{{"goal 우선순위<br/>RTH > seeking > patrol"}}
  end
  subgraph MS["Monitoring System"]
    RB["rosbridge 9090<br/>JSON · throttle · queue 1"]
    WV["web_video_server 8090<br/>MJPEG"]
    WEB["monitoring/web<br/>Three.js 3D 트윈 + 카드"]
  end
  GZ --> BR --> S
  S -. "/odom /joint_states<br/>(gazebo_unity_bridge)" .-> UM
  S --> M1
  S --> M2
  S --> PL --> M3
  M2 -->|"/patrol/goal"| MUX
  M3 -->|"/source_seeking/goal<br/>/return_to_home/goal"| MUX
  MUX --> M1
  M1 -->|"/cmd_vel 또는 관절 토크"| BR
  M1 -->|"/fall_recovery/status"| RB
  S -->|"/odom"| RB
  PL -->|"/gas/concentration"| RB
  M2 -->|"/inspection/gauge /inspection/thermal_alert<br/>/mission/status /patrol/goal"| RB
  M3 -->|"/source_seeking/goal<br/>/return_to_home/goal"| RB
  S -->|"/camera/image /thermal/image"| WV
  M2 -->|"/inspection/gauge_debug"| WV
  RB --> WEB
  WV --> WEB
```

동기화·병목을 막으려고 둔 설계:

- **토크 루프 프로세스 분리**: `joint_servo`는 별도 프로세스로 `/joint_states`(물리 스텝마다, sim 1 kHz)를 받을 때마다 τ = kp(q* − q) − kd·q̇ + τ_ff를 낸다. 50 Hz QP(osqp)·추정을 하는 `walk_node`와 GIL을 나누지 않으려는 것이고, `/walk/joint_cmd`는 BEST_EFFORT·깊이 1로 늘 최신 명령만 쓴다. 명령이 50 ms 끊기면 기립 자세 PD로 버틴다.
- **goal 우선순위 mux**: 모듈마다 자기 goal 토픽만 내고, `mpc_controller`의 `goal_topics`(`/return_to_home/goal` > `/source_seeking/goal` > `/patrol/goal`)가 앞에서부터 **frame_id가 비어 있지 않고 1 s 안에 들어온** 첫 goal을 따른다. 빈 `frame_id`는 "이 발행자는 지금 비활성"이라는 계약이라 서비스·액션 없이도 모듈이 서로를 몰라도 된다. goal·odom·지도가 낡으면 0 Twist, `fall_recovery`가 `fallen|recovering|failed`면 정지한다.
- **영상과 상태 채널 분리**: 640×480 영상은 rosbridge JSON 대신 `web_video_server`가 JPEG로 압축한 MJPEG HTTP 스트림으로 보내고, rosbridge에는 작은 상태 메시지만 흐른다. 대시보드는 `/odom` 50 ms·`/gas/concentration` 100 ms throttle에 `queue_length 1`로 받아 늦은 메시지가 쌓이지 않는다. 판독·열화상 디버그 영상은 구독자가 있을 때만 만든다.
- **Unity 미러 실행**: 이때는 `unity/tools/gazebo_unity_bridge.py`가 ROS `/odom`·`/joint_states`를 받아 rosbridge 대신 9090(WebSocket)·8090(MJPEG)을 연다.
- **노출 범위**: rosbridge·영상 포트는 `127.0.0.1`에만 열고(`unity/compose.yaml`), DDS discovery도 로컬로 묶는다.

## 2. 알고리즘

### 2.1 모듈 1 — 보행 (`module1_locomotion`, 도훈)

요구사항 대응표·편차(지평 5 s, 지도 기반 발 디딤, 관절 기립, Crawl)·센서 노이즈 처리는 [module1_locomotion/README.md](module1_locomotion/README.md)에 있다.

```mermaid
flowchart LR
  L["LiDAR /points 10 Hz"] --> E[elevation_map<br/>40×40 격자 · 무효점·자기 반사 제거]
  I["/imu"] --> E
  E -->|"/elevation_map 높이 또는 막힘"| P[mpc_controller<br/>헤딩 스캔 + 운동학 MPC 2 s]
  G["/patrol/goal 등 goal 우선순위"] --> P
  I --> S[speed_schedule<br/>경사·회전·근접 감속]
  S --> P
  P -->|"/cmd_vel"| W[walk_node<br/>SRB MPC 0.3 s · Raibert 착지]
  E -.->|"/foothold_map 2.5 cm 누적 · 옵트인"| W
  W -->|"/walk/joint_cmd 200 Hz"| J[joint_servo 1 kHz<br/>τ = PD + τ_ff]
  J --> R[Gazebo go2]
  I --> F[fall_recovery<br/>기울기 60°·0.3 s]
  F -->|fallen 동안 정지| P
  F -->|set_pose 리셋| R
```

기본 통합 스택(`locomotion:=velocity`)은 `walk_node`·`joint_servo` 대신 `/cmd_vel`을 몸체 속도로 바로 넣고, `locomotion:=legged`는 개루프 trot(`gait_node`)을 쓴다. SRB MPC 보행은 `walk.launch.py`(옵트인)다.

- **Elevation map**: LiDAR 포인트를 로봇 중심 격자로 빈닝해 셀 최대 높이를 낸다. 옵트인 `traversability`는 `/imu`로 중력 보정한 뒤 턱·낙차·가파른 경사를 막힘으로 표시하고, 플래너가 그 셀을 지나는 경로를 버린다. 기본 착지점은 Raibert 휴리스틱과 착지 기억 지형 평면으로 정한다. 옵트인 `foothold_map`은 라이다를 odom 세계 고정 2.5 cm 격자에 누적한다(발밑은 0.9 m 사각이라 앞에서 본 셀을 기억).
- **지도 기반 발 디딤(옵트인 `walk.launch.py foothold:=true`)**: `/foothold_map`에서 Raibert 점 주변 후보 69개를 비용(기본점 거리·발 원판 높이차·장애물/앞쪽 오름 벽 근접·미관측 비율·필요 lift)으로 고른다. 착지점과 계획 스윙 꼭짓점의 무릎 도달(IK)을 검사하고, 착지 z·스윙 lift·몸체 높이를 지형에 맞춘다. 미관측(내림 그림자)은 장애물이 아닌 더 낮은 지면으로 본다. 원본 SDF calf −1.57에서는 hip 밑 발 높이 천장이 약 54 mm라 5 cm 단 여유가 mm 단위여서, 실기 범위 안 `calf_min:=-2.0`을 대조로 병기한다(module1 README 편차 2).
- **MPC**: 샘플링 기반 운동학 MPC. 헤딩 스캔(elevation map 전방 1.5 m 통로를 goal 방향 ±60° 후보로 검사)이 준 자유 헤딩 방향 1.5 m 지점을 참조 goal로 삼고, 유니사이클 모델로 지평 2 s(10×0.2 s)를 예측한다. (v, w) 입력을 앞·뒤 2구간으로 나눠 729개 시퀀스를 롤아웃하고, elevation map 점유 셀을 발자국 반경 0.35 m로 팽창해 닿는 시퀀스를 버린 뒤 지평 평균 goal 거리 + 0.5·|종단 heading 오차| + 0.1·Σ|w|dt 가 최소인 시퀀스의 첫 명령을 10 Hz로 실행한다(receding horizon). 전부 막히면 goal 쪽 제자리 선회. 헤딩 스캔 단독은 `planner:=heading_scan`으로 남겨 비교했다.
- **SRB MPC 보행(옵트인 `walk.launch.py`)**: Cheetah-3식 볼록 MPC가 13상태 단일 강체 모델로 지평 0.3 s(10×0.03 s, trot 한 주기)의 네 발 힘을 osqp로 50 Hz마다 푼다. 지지 발은 τ = −Jᵀf, 스윙 발은 IK + PD로 내고, 토크는 별도 프로세스 `joint_servo`가 1 kHz로 낸다. 모델에 `com_offset`·경사 `com_shift`를 넣었고, 기립 밀기 20 N·경사 15° 위 `pitch_offset` ±5°뿐 아니라 보행 중 +y 밀기 40 N(20 N·s)·제어기가 모르는 짐 +3 kg(+23%)·+2 kg 전방 0.1 m 오프셋까지 통과했다(mpc_controller README).
- **보행 모드 전환(옵트인 `gait_mode`)**: trot(대각 2발, duty 0.5·3 Hz)과 crawl(3발 지지 lateral-sequence, duty 0.75·1.5 Hz — 스윙 167 ms 같음)을 `walk_node`가 바꾼다. auto는 경사(지형 법선·몸체 기울기 6.0/3.5° 히스테리시스) OR 저속(원시 명령 0.15/0.22 m/s)이면 crawl, `gait_slope_dir:=down`은 진행 방향 내리막만 crawl로 오르막 속도를 지킨다. 보행 중 전환은 현재 걸음의 다음 착지 경계(모든 발 접지 순간)까지 미루고, 방금 착지한 발이 바로 들리지 않는 새 위상으로 들어가며, MPC 지평 접촉 스케줄에 미리 반영한다. crawl 중 선속도 상한 0.20 m/s.
- **Fall recovery**: IMU roll/pitch가 60°를 0.3 s 넘으면 `fallen`, 1.5 s 후 Gazebo `set_pose`로 제자리 기립(x·y·yaw 유지) → 자세 20° 이내 0.5 s 유지 시 `recovered`. 최대 3회 재시도. 회복 중엔 mpc_controller가 `/cmd_vel` 0. 다리 스택(옵트인 `fall_mode:=joint`)은 관절 기립: 45°에서 다리 힘을 빼고(감쇠) 눕힌 뒤 Genesis PPO 기립 정책(웅크림 → 엎드림 → 옆 → 뒤집힘 커리큘럼)이 뒤집고 일어서며, 보행 노드가 블렌드부터 재개한다.

- **RL 보행(보너스 #8, 옵트인 `controller:=rl`)**: Genesis에서 PPO(rsl-rl)로 학습한 평지 정책을 Gazebo에서 numpy로 돌린다. actor는 IMU·관절·명령·직전 행동의 blind 45차원 관측만 보고, critic은 참값 선속도·마찰·추가 질량을 더 보며, 마찰·질량·Kp/Kd·지연을 무작위화한다. Sim2Sim 값(관절 순서·게인·주기·관측·DR)은 `sim2sim.json` 한 파일에서 학습·추론이 함께 읽고 양쪽 테스트로 검증한다. Genesis가 관절 armature 0.1을 기본으로 더해 Gazebo에서 25 Hz 진동·전도하던 것을 `armature: 0`으로 고정해 해소했다.

### 2.2 모듈 2 — 점검 (`module2_inspection`, 운학 · 태우)

토픽·상태 문자열 계약은 [module2_inspection/README.md](module2_inspection/README.md), 설계는 [inspection_interface_design.md](module2_inspection/docs/inspection_interface_design.md)에 있다. `gauge_ocr`와 `thermal_fusion`이 같이 쓰는 월드 해석(SDF → 게이지·장애물·카메라 사양)과 기하 계산은 `inspection_common`에 모았다. `patrol_path`는 YAML 웨이포인트만 읽는다.

```mermaid
flowchart LR
  SDF["worlds/*.sdf + go2 카메라 사양"] --> WM[inspection_common<br/>world_map · viewpoint · geometry]
  WM -->|"점검 위치·원판 px 계산"| MV["gauge_ocr 시작 시 compute_viewpoints<br/>/inspection/gauge_viewpoints (latched)"]
  WP["waypoints_world.yaml"] --> PP[patrol_path<br/>PatrolRoute goto → dwell → 순환]
  O["/odom"] --> PP
  PP -->|"/patrol/goal"| MPC[mpc_controller goal_topics]
  PP -->|"/mission/status dwell:이름"| G
  C["/camera/image"] --> G[gauge_ocr<br/>정차 판정 → find_dial → rectify<br/>→ needle_phi → 15개 중앙값]
  O --> G
  G -->|"/inspection/gauge"| MON[관제 대시보드]
  G -.->|"gauge_state (ros2 topic echo)"| DBG[디버그·통합 확인]
  T["/thermal/image"] --> TF[thermal_fusion<br/>find_hot_blobs → locate → Tracker]
  C --> TF
  O --> TF
  TF -->|"/inspection/thermal_alert"| MON
  TF -.->|"thermal_state · /inspection/thermal_overlay<br/>H = S·K_rgb·K_th⁻¹ 정합 합성 영상"| DBG
```

**Gauge OCR (`gauge_ocr`, 운학)** — 바늘 각도를 읽어 값으로 바꾼다(숫자 OCR은 하지 않는다).

1. **원판 검출 `find_dial`**: 시뮬에서 원판 밝기(V≈100)가 조명 받은 벽(V≈120)보다 어두워, 화면 전체에 밝기 임계를 걸면 벽이 먼저 잡힌다. 그래서 먼저 HSV 색으로 남색 패널을 찾고(`inRange (90,20,20)~(130,255,90)` + 15×15 닫힘), **패널 ROI 안에서만** Otsu 이진화해 밝은 원판을 분리한다. 윤곽에 `fitEllipse`를 맞추고 채움률(윤곽 면적 / 타원 면적) ≥ 0.8인 가장 큰 타원을 고른다. 원판 분리는 ROI 안 Otsu(국소 자동 임계)라 원판 밝기가 바뀌어도(테스트: 0.42배까지) 문턱을 다시 맞출 필요가 없다. 다만 패널 검출의 HSV 문턱(V ≤ 90)은 고정값이다.
2. **정면화 `rectify`**: 비스듬히 본 원판은 타원이다. 타원 축 끝점 3개를 반지름 100 px 원 위로 보내는 `getAffineTransform` + `warpAffine`으로 200 × 200 정면 원판을 만든다.
3. **바늘 각도 `needle_phi`**: 빨강을 HSV 두 범위(H 0~10, 170~180)로 잡아 밝기와 무관하게 바늘만 남긴다. `warpPolar`(각도 720칸)로 원판을 펴서 반지름 0.25R~0.85R 띠의 각도별 합을 구하고, 11칸 원형 스무딩 뒤 최댓값 각도를 바늘 방향 φ(12시 기준 시계 방향)로 본다. 신뢰도 = 최댓값 / (255 × 띠 폭).
4. **값 변환·거부**: φ를 눈금(0 bar = 225°, 스윕 270°, 0~10 bar)으로 선형 환산한다. 원판이 없거나 신뢰도 < 0.05면 값을 내지 않고 NaN을 돌려준다. 잘못 읽은 값을 내느니 판독을 버리는 쪽을 택했다.
5. **흔들림 대응**: `/odom` 수평 속도가 0.05 m/s 미만일 때만 판독하고 움직이면 버퍼를 비운다. 최근 유효 판독(최대 15개)의 중앙값을 0.5 s마다 `/inspection/gauge`로 낸다. 이동 중 프레임의 블러·각도 변화와 튀는 값을 중앙값이 누른다.

Unity 제공 설비의 원본 3연장 계기판(검은 바늘, 0~100 bar 눈금)은 `unity/tools/native_gauge_reader.py`가 읽는다. 중앙 ROI의 Otsu → `fitEllipse` 후보 중 크기·높이·간격이 비슷한 3개 조합을 고르고, Otsu 반전으로 검은 바늘을 잡아 위와 같은 `rectify`·`phi_to_value`를 재사용한다. 신뢰도 < 0.30이거나 반대편 방향과의 점수 차가 0.12 미만이면 NaN이고, 바늘 각도는 최댓값 주변의 가중 원형 평균, 게이지별 7프레임 중앙값이다.

**Thermal Fusion (`thermal_fusion`, 운학)** — 두 카메라는 같은 방향이고 높이만 다르다(RGB z 0.05 m, 열화상 0.02 m → `baseline_z` 0.03 m, SDF에서 읽음).

- **정합 `thermal_to_rgb_h`**: 거리 d의 정면 평면을 가정하면 열화상 픽셀은 H = S·K_rgb·K_th⁻¹로 RGB에 옮겨진다. K는 각 카메라의 화각·해상도로 만든 내부 행렬(RGB fx ≈ 381.5 px, 열화상 ≈ 292.9 px)이고, S는 높이차가 만드는 세로 시차 dv = fy_rgb·baseline_z / d만큼의 이동이다. 시차가 거리에 반비례하므로 d를 고정하지 않고 이번 프레임에 위치 추정된 핫스팟의 광축 거리 최솟값(없으면 1.5 m, 하한 0.3 m)을 쓴다. d = 1.5 m면 dv ≈ 7.6 px, 0.3 m면 38 px다.
- **시각화 `warp_to_rgb`·`fuse`**: 온도 배열을 `warpPerspective`로 RGB 크기에 옮기고, 0~1로 정규화해 `COLORMAP_INFERNO`를 입힌 뒤 α = 0.45로 RGB와 반투명 합성한다. 열화상 화각 밖은 원본 RGB를 둔다. 핫스팟 블롭 박스(확정된 과열 지점이 하나라도 있으면 전부 빨강, 아니면 노랑)와 최고값을 그려 `/inspection/thermal_overlay`로 낸다.
- **핫스팟 검출**: 문턱 이상 이진화 → 3×3 열림(점 노이즈 제거) → 8-연결 성분 → 면적 20 px 미만 제거. Gazebo 열화상은 L8 밝기 카메라라 문턱이 밝기 240(0~255)이고, L16 온도 센서로 바꾸면 60 °C를 쓰도록 설정에 적어 두었다.
- **바닥 오탐 배제 `locate`**: L8 열화상에서는 햇빛 받은 바닥도 밝게(뜨겁게) 나온다. 블롭 중심 픽셀을 카메라 광선(방위각·올려본각)으로 바꾸고, 수평 2D raycast로 맵 장애물을 거리순으로 보며 그 거리에서 광선 높이가 장애물 높이 범위 안이면 그 설비에 맺힌 점으로 본다. 수평선 아래 광선이 장애물보다 먼저 바닥 평면(z = 0)에 닿으면(지면 거리 = 카메라 높이 / tan(−el)) `floor`로 판정해 버린다. 화면 아래쪽을 통째로 가리는 마스크보다 낮은 설비를 덜 놓친다.
- **추적 `Tracker`**: 1.0 m 안의 관측은 같은 지점으로 묶고, 3번 관측되면(`confirm_frames`) 처음 본 쪽으로 1.5 m 떨어진 점검 위치를 계산해(막히면 ±20°·±40°·±60°로 돌려 보고, 모두 막히면 UNREACHABLE) PENDING으로 둔다. 도착·정차 뒤 5 s 동안 다시 재서 문턱을 넘으면 CONFIRMED, 아니면 FALSE_ALARM이다. 같은 지점에 goal이 중복되지 않는다. 점검 goal은 `/inspection/thermal_goal`로 나오지만, 아직 `mpc_controller` `goal_topics`에 넣지 않아 로봇이 따라가지는 않는다(§6).

**점검 위치 계산(`inspection_common`, 운학)과 순찰 경로(`patrol_path`, 태우)**

- **점검 위치 `gauge_viewpoint`**: 게이지 정면 직선 위에서 "원판 윗끝이 화면 위 가장자리보다 margin만큼 안쪽에 드는 가장 가까운 거리"를 닫힌 식으로 구한다. 카메라 높이 cz = 몸통 높이(velocity 0.4·legged 0.295·walk 0.30 m) + 0.05 m, 세로 반화각 32.18°(SDF 화각·해상도에서 계산)에서 `margin_deg` 5°를 빼 limit = 27.18°로 두고, 카메라-원판 거리 = max(원판 중심 높이 + 반지름 − cz, 0) / tan(limit) + 도착 오차 0.4 m다. 가까울수록 원판이 크게 보이니 "가장 가까운 거리"가 인식에 가장 유리하고, 도착 오차만큼 미리 물러서 오차 범위 안 어디에 서도 원판이 잘리지 않게 한다. 방향은 게이지 정면(yaw + π)이라 원판이 타원으로 찌그러지는 것도 줄인다.
- **제약 검사**: 그 자리에 ① 로봇 반경 0.35 m 원이 장애물 바닥 모양과 겹치면 `no_space`, ② 카메라에서 원판까지 선분이 카메라 높이보다 높은 장애물에 막히면(`segment_blocked`, 원기둥 이차식·상자 slab) `blocked`, ③ 도착 오차만큼 멀리 섰을 때 원판 지름이 20 px 미만이면 `too_small`로 판정한다. 20 px는 합성 영상에서 지름 16 px 이상이면 오차 0.2 bar 미만, 12 px는 판독 실패였던 결과에 여유를 둔 값이다. 계산 결과(원판 앞면 → base_link, 카메라 오프셋 0.28 m 포함): factory 두 게이지 velocity 2.96 m·원판 32 → 28 px, 다리 보행 3.15~3.16 m·30 → 26 px, corridor(velocity) 2.76 m·34 → 30 px. corridor는 다리 보행 몸통 높이에서 카메라가 낮아 더 물러서야 해서 그 자리가 남쪽 벽에 닿아 `no_space`다.
- **경로 `PatrolRoute`**: `waypoints_<world>.yaml` 순서대로 goto → 0.4 m 안에 들면 dwell(도착 순간 위치를 목표로 고정해 MPC가 바로 서고, 정해진 초만큼 정차) → 다음 점, 마지막 다음은 0번으로 순환한다. `/odom`이 1 s 끊기면 진행 중이던 dwell을 취소하고(복구 뒤 처음부터 다시) 빈 goal과 `waiting:odom`을 낸다. 방문 순서는 YAML에 적은 순서로 고정이다. 정차점이 월드마다 3곳(factory 게이지 2·가스탱크 1, corridor 장애물·게이지·끝)뿐이라 손으로 정했고, TSP 같은 순서 최적화는 넣지 않았다(§6).
- **문제와 한계**: 순찰 YAML의 게이지 정차점은 손으로 정한 값(원판에서 약 1.1 m)이고, `make_viewpoints` 계산값(2.76~3.16 m)은 아직 반영하지 않았다. 손으로 정한 약 1.1 m 정차점에서는 원판이 세로 화각(반화각 32°) 위로 벗어나 화면에 들어오지 않는다. `unity_plant` 경로는 `unity_layout_to_sdf.py`가 `unity/config/inspection_route.json`에서 생성한다(16점, 게이지 앞 5 s 정차).

**시뮬레이션 한계**: Gazebo `simulation/models/gauge`는 패널과 원판 링크뿐이고 **바늘·눈금이 없다**. 그래서 Gazebo 카메라 영상으로는 게이지 값을 잴 수 없고, 판독 정확도는 합성 게이지·실제 눈금판 텍스처 단위 테스트와 Unity 에셋 게이지에서 검증했다(§3).

### 2.3 모듈 3 — 가스 안전 (`module3_gas_safety`, 채현)

- **Plume sim**: 시간 평균 2D 가우시안 플룸(바람 0.5 m/s 방향으로 퍼짐) + 가스가 고이는 정체 구역(가짜 봉우리)을 `/odom` 위치에서 샘플링해 가스 센서(`/gas/concentration`)·풍향계(`/gas/wind`)를 흉내 낸다. 공장은 gas_tank_1 밸브 (7.6, -6), 복도는 남쪽 벽 배관 (15, -1.6). 노이즈 비례 10% + 0.3 ppm.
- **Source seeking**: 상태 머신 SEARCH → TRACK → ESCAPE → SOURCE_FOUND. TRACK 방향 = 바람 반대 + 농도 구배(최근 6 s 평면 최소제곱, ±0.6 rad weave로 측면 구배 측정) + tabu 반발. **Local optimum 감지**: 30 s 동안 1.2 m 안에서 맴돎 / 40 s 개선 없음 / 강한 봉우리 지나쳐 농도 절반 이하. 감지하면 **Archimedean spiral**(`r = r0 + 2·θ/2π`, 최대 5 m)로 주변을 훑어, 기준(갇힌 지점 6 s 평균)보다 8% 높은 상태가 1.5 s 이어지면 탈출하고 멀리 있던 옛 봉우리는 tabu로 기록. 40 ppm 이상 봉우리 주변 2.5 m 나선에서 더 높은 곳이 없으면 누출원으로 판정. 출력은 `/source_seeking/goal`(mpc_controller용), 단독 시험은 `/cmd_vel`.
- **Return to home**: 배터리% ≤ 1.5 × 집까지 경로(m) × 소모율(%/m) + 10% 이면 복귀(예: 20 m → 25%). 경로는 지나온 지점(1 m 간격, 1.8 m 이내 연결) 그래프의 Dijkstra 최단 경로라 지도 없이도 걸어 본 길로만 돌아온다. 소모율은 사전값 0.5 %/m와 실측 중 큰 값. 그 밖에 최대 거리 50 m, 임무 1200 s, 누출원 발견 5 s 후, 탐색 영역 소진. 트윈에 배터리가 없어 `battery_sim`이 거리·시간 비례로 `/battery`를 낸다.
- 상세·그림: [module3_gas_safety/README.md](module3_gas_safety/README.md)

아래 그림은 모듈 3 2D 오프라인 시뮬레이터(`ros2 run source_seeking offline_sim`)의 탐색·복귀 궤적이다(Gazebo·Unity가 아닌 같은 노드 로직의 2D 재생).

| factory hybrid (바람 + 구배) | factory gradient (구배만, 비교) |
|---|---|
| ![factory hybrid 궤적](module3_gas_safety/docs/factory_hybrid.png) | ![factory gradient 궤적](module3_gas_safety/docs/factory_gradient.png) |
| 홈 (−10, 0)에서 TRACK → ESCAPE → 누출원 (7.6, −6) 판정(오차 0.40 m) → 복귀까지 약 195 s. | 구배만 따르면 랙 뒤 가짜 봉우리 (−4.5, −4.2) 주변을 나선 탈출·tabu로 맴돌다 누출원에 못 가고 배터리 기준으로 복귀한다. |
| **corridor hybrid** | **factory 배터리 25% 시작** |
| ![corridor hybrid 궤적](module3_gas_safety/docs/corridor_hybrid.png) | ![factory 배터리 부족 복귀](module3_gas_safety/docs/factory_low_battery.png) |
| 복도 누출원 (15, −1.6)을 한 번 지나쳤다가 되돌아와 확인(오차 0.48 m)한 뒤 복귀한다. | 배터리 25%로 시작해 약 46 s에 복귀 기준선에 닿아 누출원 도달 전 RETURN_HOME. |

### 2.4 시스템 통합 과정과 문제 해결

모듈 1의 다섯 기능을 한 실행에 올린 뒤(2026-11-30), 팀 브랜치(모듈 2 `unhak`, 모듈 3 `moonch`)를 main에 병합하고(2026-12-01, `b3681d8`·`4165863`) `full_system.launch.py` 하나로 세 모듈을 같이 띄우는 과정에서 나온 문제와 해결이다. 커밋 해시로 diff를 볼 수 있다.

**① 모듈 1 다섯 기능 동시 기동 충돌 5건** (`f0851d5`~`c738356`) — 지도 발 디딤·Trot/Crawl 전환·관절 기립 전도 복구·외란 대응을 각각 따로 검증한 뒤 같이 켜자 서로의 가정이 부딪혔다.

| 증상 | 원인 | 해결 |
|------|------|------|
| 15° 경사에서 발 디딤이 매 걸음 반응해 스윙 토크 포화 sat 85~125 | 균일 경사도 발 원판·탐침 높이차(1.6~3.2 cm)가 불감대 1 cm를 넘어 모서리·벽 비용이 매 걸음 반응한다고 추정(기하 계산, 분리 실험 없음) | 발밑이 연속 평면이면 발 디딤을 우회(`ff1f082`) |
| 옆 밀기 40 N 때 trot → crawl로 바뀜 | 롤 7.5°를 경사로 읽음 | 경사 판정에서 롤을 빼고 max(지형 법선, \|pitch\|)만 봄(`f0851d5`) |
| crawl 이탈·복귀가 10 ms 간격으로 깜빡임 | 지형 법선 3.49° 근처 문턱 떨림 | crawl 이탈에 0.3 s 디바운스(`0099e52`) |
| 밀기 40 N에서 발 디딤을 켜면 5/5 전도 | 착지점을 잠근 뒤엔 외란으로 몸이 밀려도 옆 방향 착지가 고정됨 | 잠금 뒤 측방 조건부 재조정 → 전도 0/3(`05c48a5`) |
| 관절 기립 뒤 재보행에서 재전도 | 누운 동안 쌓인 라이다 셀이 발밑 지도를 +1 m 근처로 오염(앵커 −1377 mm, IK 21틱 연속 실패) | 전도 > 45°면 지도 누적 정지·10° 미만에서 새로 시작(`663085a`), 앵커 잔차 > 0.15 m면 블라인드, 재개 때 지도 캐시 비움(`8824975`) |

결과(§3 "모듈1 5기능 통합"): 계단 0.05 PASS 1/3 → 3/6·완주 6/6, 밀기 40 N 전도 3/3 → 0/3, 전도 90° 재보행 0/3 → 3/3, 경사 15° 완주 0/3 → 3/3.

**② factory 순찰 중 전도 — 호스트 부하에 따른 서보 루프 스톨** (`d29d0da`, `cc4ca87`) — `full_system locomotion:=walk` factory 순찰은 3/3 완주했지만 회차마다 1~2회 넘어졌다. 덤프를 보면 ROS 서보 루프가 벽시계 74~193 ms 멈춘 동안 gz는 sim 19~33 ms 진행해, 그동안 토크가 고정되면서 스윙 다리가 발진했다. 스톨 비율(> 20 ms 창)은 설정이 아니라 호스트 부하를 따랐고(같은 설정 0.3~54%), 스톨 ≤ 1.5% 회차 5개는 전부 전도 0이었다. foothold 끔·v_max 0.4·calf 게인·카메라 제거·브리지 분리·그림자 끔은 효과가 없어 되돌렸다. 넘어지면 관절 기립이 4/4 일으켜 순찰을 이어 갔다. 같이 고친 버그: 기립 직후 IMU 나이 0.11 s로 걸린 센서 hold가 풀리지 않아 영구 정지하던 것(`d29d0da`, hold 자가 해제 조건을 `tilt`·`sensor`로 넓힘).

**③ 가스 탐색이 기동 직후 순찰을 가로챔** (`04ed750`) — `source_seeking`이 0 ppm SEARCH 나선 경유점을 frame_id `odom`으로 매 틱 냈다. goal 우선순위 계약(source_seeking > patrol, 빈 frame_id = 비활성)상 가스를 잡지도 않았는데 순찰이 멈췄다. TRACK 이후에만 goal을 내고 그 전엔 빈 PoseStamped를 내도록 바꿨다(테스트 `test_goal_claimed_only_after_gas_detected`).

**④ 런치 인자 전역 오염으로 탐색 모드가 바뀜** (`5082104`) — `full_system.launch.py`의 include는 인자 스코프가 없어, `fall_recovery`에 넘긴 `mode`(`set_pose|joint`)가 전역 런치 설정에 남았다. `source_seeking`도 `mode` 인자를 쓰므로 `hybrid`가 아닌 값으로 떴고, 바람을 쓰지 않는 구배 전용으로 돌았다(오프라인 factory 기준 20/20 → 2/20인 구성). `source_seeking` include에 `mode:=hybrid`를 명시하고 velocity·walk 두 구동에서 새지 않는지 테스트 2개를 더했다.

**⑤ 다리 보행과 점검 모듈의 기하 가정 불일치** (`35f7dca`, `977814f`, `c87d1a0`)
- `full_system locomotion:=walk`가 locomotion 값을 점검 노드에 그대로 넘기는데 `body_height_for`가 `walk`를 몰라 `gauge_ocr`·`thermal_fusion`이 기동 즉시 ValueError로 죽었다. walk 몸통 높이 0.30 m(`walk_node` height와 같음)를 추가했다.
- 바닥에 누운 배관 `pipe_debris`(지름 4 cm·길이 2.4 m)를 `world_map`이 키 2.4 m 세로 기둥으로 읽어 점검 위치·열화상 위치 추정의 가림 판정에 끼었다. roll·pitch ±90° 원기둥은 높이 z ± r로 해석하게 고쳐 바닥 문턱(5 cm) 아래로 빠지게 했다.
- 병합 직후 기본 `full_system`(inspection 켬)이 아예 뜨지 않았다. `gauge_ocr`·`thermal_fusion` 런치의 `PathJoinSubstitution` 안 중첩 리스트가 Jazzy launch에서 TypeError였다. 치환 리스트로 바꾸고 corridor·factory 기동을 확인했다.

## 3. 결과

> 정량 결과는 실제 실행 로그·단위 테스트·`docs/validation/*.json`에서 옮겼다. 표의 "목표" 칸에 조건별 결과, "실측" 칸에 판정을 적는다. 실행 환경(네이티브 macOS·Docker·Unity·오프라인)은 행마다 적었다.

| 시나리오 | 지표 | 목표 | 실측 |
|----------|------|------|------|
| 복도 순찰 | 경로 완주율 | 100% | 1/1 완주, 시뮬 162 s |
| 보행 제어 비교 | corridor 한 바퀴: 완주 s / 평균\|w\| rad/s / 최소 장애물 거리 m / 계산 ms | heading_scan 166.8 / 0.046 / 0.26 / 0.2 · **mpc 167.7 / 0.052 / 0.28 / 0.9** | 둘 다 완주 |
| 보행 제어 비교 | factory 한 바퀴: 완주 s / 평균\|w\| rad/s / 최소 장애물 거리 m / 계산 ms | heading_scan 167.3 / 0.071 / 0.71 / 0.2 · **mpc 173.2 / 0.090 / 0.35 / 0.7** | 둘 다 완주, 막힘 0 (2026-09-21 재측정 — 원판 팽창 이후 mpc가 장애물에 더 붙어 지남) |
| 다리 보행 비교 (옵트인) | 평지 (v,w) 추종 비율: (0.3,0) / (0,0.5) / (0.5,1.0) / (−0.2,0), 최대 기울기 | 개루프 gait_node 89% / 100% / 85%·87% / 100%, 2.2° · **지평 MPC 105% / 95% / 102%·96% / 101%, 2.4°** | MPC 전 조합 오차 <5%, 전도율 약 1/11(회전) |
| 다리 보행 비교 (옵트인) | 경사로 10° / 15° / 20° (v 0.3) | 개루프 gait_node 완주 / 완주·기울기 31° / 못 오름 · **지평 MPC(옵트인 walk.launch): 15° 완주 3/3(RTF 0.5), 입구 전도는 10-04 수정 후 재현 안 됨, 20°는 불안정(내리막 25~27°·횡 드리프트)** | 20° 불안정 → ⑤ |
| 다리 보행 토크 루프 분리 (⑤-3, 옵트인) | 평지 (0.3,0) 15 s, RTF 0.5, joint_servo 별도 프로세스 | 3회 전도 0, 속도 오차 3.1~3.2%, 서보 끊김 0, 서보 간격 p99 3.1~4.1 ms(목표 3 ms), QP p99 6.3~6.7 ms. 1회는 기울기 15.4°·포화 80 | 2/3 PASS(2026-11-27, GUI·Unity 없음). Unity HDRP 동시 실행 시 RTF 0.25 필요 |
| RL 보행 (보너스 #8, 옵트인) | 평지 (v,w) 4조합 × 3회, RTF 0.5, `controller:=rl` flat_v3와 기본 MPC(`walk_node`)를 같은 날 번갈아 — 3회 평균 | RL (0.3,0) 0.300 · (0,0.5) w 0.413 · (0.5,1.0) 0.505/0.985 · (−0.2,0) −0.192, 전도 0 / MPC 0.290 · 0.473 · 0.483/0.962 · −0.205, 전도 0 | RL GATE 12/12·정밀 9/12, MPC GATE 11/12·정밀 11/12 — RL은 직진·복합, MPC는 제자리 회전·후진이 더 정확(2026-11-27) |
| RL 험지 정책 (보너스 #8, 옵트인) | 지형 커리큘럼 학습 `rough_v1`(model_2800)의 평지 G2, (v,w) 4조합 × 3회, RTF 0.5 — 3회 평균 | (0.3,0) 0.293 · (0,0.5) w 0.475 · (0.5,1.0) 0.486/1.030 · (−0.2,0) −0.216, 전도 0. Genesis 시험값 난이도(계단 0.10·경사 20°·파이프 0.08)는 전도 0/40 | GATE 12/12·정밀 7/12 — 정밀 FAIL 5회는 기울기 3.1~3.45°(>3°), 추종 오차는 모두 <10%. 제자리 회전 오차 flat_v3 15~19% → 5%(2026-11-28) |
| RL 험지 비교 G3 (보너스 #8, 옵트인) | 경사 15·20°, 계단 0.05·0.08·0.10, 파이프 0.04·0.06·0.08, 저마찰 판 0.3·0.2 — 조건마다 MPC·RL 번갈아 3회, v 0.3, RTF 0.5 | MPC PASS 5/30·전도 13(계단·파이프 18회 중) / RL rough_v1 PASS 8/30·전도 0. RL 우세: 계단 0.08(1 대 0)·0.05(2 대 0). 동률: 판 3·2, 경사·계단 0.10·파이프 0 | 설계 "향상" 정의 충족(2026-11-28). 핵심 후보 "경사 20° RL ≥2/3"은 0/3 — RL은 경사·요철에서 헤딩이 돌아 횡 드리프트, 내리막 자세, 파이프 속도로 FAIL |
| RL 파인튜닝 정책 (보너스 #8, 옵트인) | rough_v1 model_2800에서 파인튜닝(좌우 대칭 학습·회전 추종·지형 법선 자세 보상·파이프 비중) `rough_v2`·`rough_v3`, 판정 `rough_v3`(model_1150)의 평지 G2 — 3회 평균 | (0.3,0) 0.328 · (0,0.5) w 0.469 · (0.5,1.0) 0.523/0.990 · (−0.2,0) −0.212, 전도 0, 기울기 ≤2.45°. Genesis 경사 관문(회전 ≤0.004 rad/s·내리막 피치 ±3°)은 v2·v3 22개 체크포인트 모두 FAIL(내리막 피치 −3.5~−6°) | GATE 12/12·**정밀 12/12**(rough_v1 7/12, 기울기 문제 해소). 체크포인트는 관문 폴백에서 결과를 본 뒤 피치 우선으로 고름(2026-11-28) |
| RL 험지 비교 G3 rough_v3 (보너스 #8, 옵트인) | 같은 10조건 × MPC·RL 번갈아 3회, v 0.3, RTF 0.5 | MPC PASS 6/30·전도 14 / **RL rough_v3 PASS 15/30**·완주 22·전도 2(계단). RL 우세: 계단 0.05(2:0)·파이프 0.08·0.06·0.04(1·2·3:0)·판 0.2(3:2). 파이프 완주 rough_v1 0/9 → 7/9 | "향상" 정의 충족(2026-11-28). 경사 20° RL ≥2/3은 0/3 — 내리막 자세(−4.0°)·완주는 해결, 횡 드리프트 0.53~1.13 m가 남음. 계단은 퇴행(0.08 1/3→0/3, 전도 0→2). 66회 중 30회 시작 부하 ≥5 |
| 지도 기반 발 디딤 (옵트인 `walk.launch foothold:=true`) | 네이티브 macOS, RTF 0.5, G3 코스 조건당 3회(시작 부하 < 5·Unity 끔), A = 원본 calf −1.57 · B = `calf_min:=-2.0` · 블라인드 B = `foothold:=false calf_min:=-2.0`. PASS / 완주 / 전도 | 계단 0.05: 블라인드 MPC 0/3·0/3·3 · 블라인드 B 0/3·0/3·3 → A 0/3·**3/3**·1, B **1/3·3/3**·1(RL rough_v3 2/3·3/3·0). 계단 0.08 B 0/3·**3/3**·0(rough_v3 0/3·0/3·1). 파이프 0.04 A **1/3**·1/3·1, B **2/3·3/3**·0 / 0.06 A 0/3·0/3·3, B 1/3·1/3·2 / 0.08 B 0/3·2/3·1(블라인드 MPC 세 크기 0/9 · rough_v3 3/3·2/3·1/3). 평지 A 3/3(sat 3~4). 경사 15° A 0/3·3/3·0(sat 85~125) | 완주는 지도 덕분(관절 한계만 푼 블라인드 B 0/3). 전도 없이 완주하고 FAIL인 12회 중 11회가 스윙 토크 포화 sat > 50(계단·파이프·경사). A는 무릎 천장 54 mm로 계단 0.05 오름 스침이 3회 중 1~2회 남고 0.08은 lift 상한 밖. 연속 경사엔 쓰지 않음(2026-11-30) |
| 모듈1 5기능 통합 (옵트인 `walk.launch gait_mode:=auto foothold:=true fall_recovery:=true fall_mode:=joint`) | 네이티브 macOS, RTF 0.5, calf −1.57, 조건당 3회(계단 6회). 발 디딤·Trot/Crawl 전환·관절 기립을 한 실행에서, 단독 기준선과 같은 코스로. PASS / 완주 / 전도 | 1차 → 최종: 계단 0.05 1/3·3/3·0 → **3/6·6/6**·1, 밀기 40 N 0/3·전도 3 → **1/3·전도 0**, 전도 90° 재보행 0/3 → **3/3**(재보행 구간 판정), 경사 15° 완주 0/3(40 s) → **3/3**(55 s, PASS 0/3·sat 52~70), 파이프 0.04 2/3 → 1/3, 평지 1/3 → 1/3, 짐 +3 kg 3/3 | 같이 켜며 드러난 충돌 5건을 고쳤다: 연속 경사면 발 디딤 우회, 경사 판정 롤 제외, crawl 이탈 0.3 s 디바운스, 착지점 잠금 뒤 측방 재조정(밀기 전도 원인), 기립 뒤 지도 오염 방어. 남은 FAIL은 sat > 50, 평지 지도 활성 과도 기울기 3.1~3.4°, 밀기 기울기 10.9·12.4°이고, 전도 2회는 코스 뒤 OS 지연 순간이다(2026-11-30) |
| 순찰 스택 다리 보행 (옵트인 `full_system locomotion:=walk`) | corridor 한 바퀴, 네이티브 RTF 0.5, inspection·gas 끔, 3회. 5기능 통합 구성 + 플래너(경사 감속 끔·회전·근접 v_slow 0.3) | 3/3 완주 sim 202.0·195.0·184.5 s, 전도 0, 장애물 최소 거리 0.15·0.17·0.37 m, 최대 기울기 2.7·2.6·7.1°, 경로 막힘 8·0·0, gait 전환 0 | 완주(2026-11-30). legged(운동학 trot) 195.0 s와 같은 수준. 모듈 2·3은 2026-12-01 main에 병합(`b3681d8`·`4165863`)했고, 세 모듈을 같이 켠 정량 실측은 남았다(§6) |
| 순찰 스택 다리 보행 — factory | 위와 같은 구성, factory 한 바퀴, 3회 | 3/3 완주 sim 189.0·188.0·192.5 s, 전도 1·1·2(관절 기립 4/4로 재보행), 장애물 최소 거리 0.60·0.60·0.78 m, 서보 스톨(> 20 ms 창) 7.4·4.8·6.5%(corridor 0.4~1.0%) | 완주, 전도는 남음(2026-12-01). 평지 trot v≈0.5에서 ROS 서보 루프가 gz보다 sim 19~33 ms 늦어 토크가 고정되면서 스윙 발진. 스톨은 설정이 아니라 호스트 부하를 따름(같은 설정 0.3~54%, 스톨 ≤ 1.5% 회차 5개는 전도 0). foothold 끔·v_max 0.4·calf 게인·카메라 제거·브리지 분리·그림자 끔은 효과 없음. gz 관절 감쇠(C++)는 예비만 |
| 공장 점검 — 게이지 판독 (모듈 2 `gauge_ocr`) | 판독 오차(정답 대비 절대 오차, % FS). 이 보고서가 정한 기준은 풀스케일(0~10 bar)의 5% = 0.5 bar 이내. 합성 게이지(남색 패널·흰 원판·빨간 바늘)와 실제 눈금판 텍스처 `dial_0_10bar.png`에 바늘을 그린 영상으로 단위 테스트 | 합성: 원판 지름 16·20·24·32 px × 값 5개 × 정면·10% 눌림 40조합 모두 오차 < 0.2 bar(< 2% FS), 지름 12 px는 3/3 오독 대신 NaN 거부. 0~10 bar 41값 최대 오차(STUDY.md §5.8, 정면~25% 눌림): 반지름 50 px 0.019~0.028 bar(0.3%)·20 px 0.065~0.083 bar(0.8%). 실제 눈금판: 지름 100 px 정면 7값·15% 눌림 2값 < 0.05 bar(0.5%), 지름 36 px·밝기 0.42배·밝은 벽 3값 < 0.15 bar(1.5%) | 자체 기준 충족(최악 < 2% FS), `gauge_ocr` 80 passed. Gazebo 게이지 모델에 바늘이 없어 Gazebo 영상 실측은 못 함(§2.2) |
| 점검 통합 — Unity 단일 게이지 (`docs/validation/unity-inspection*.json`) | Unity 렌더 + ROS 2 Docker(rosbridge), Gazebo 아님. 합성 게이지판 정답 6.2 bar, 합성 열원 95 °C(경보 80 °C), 합성 가스(경보 50 ppm 또는 200 ppm·s). 검사 9개 | 게이지 6.222 bar(오차 +0.022 bar), 열화상 95.0 °C 경보, 가스 첫 경보 52.61 ppm → 정지·복귀 → 홈 거리 0.019 m | 9/9 PASS(2026-10-20, 태우). 이 합성 게이지판은 이후 원본 설비 계기판으로 바뀌어 현재 씬에는 없다 |
| 점검 통합 — Unity 원본 3연장 계기판 (`unity-native-gauges*.json`) | 제공 에셋 `fac_gastank_1` 계기판 3개(검은 바늘, 0~100 bar), 정차·정면 확인 뒤 판독 | 3개 모두 판독: 실행별 G1 2.48~3.52 · G2 3.15~3.54 · G3 1.56~1.83 bar(신뢰도 0.94~0.98), 정차 yaw −1.489 rad(기준 −1.519 ± 0.08) | 검사 5/5 PASS. 원본 바늘의 정답값이 저장소에 없어 오차는 계산하지 못했다. 정답 비교는 합성 3연 영상 단위 테스트(0/50/100 bar ± 1.5, 4 passed)뿐 |
| 점검 통합 — Unity 가스탱크 누출 구역 (`unity-gas-map-integration.json`) | 게이지 점검 → 공장기계 → 누출 접근 → 경보 시 정지 → 지나온 경유점 역순 복귀 → 홈 도킹(0.15 m 안에서 2 s 정지) | 첫 경보 53.36 ppm(최대 58.07 ppm, 누적 355.3 ppm·s), 역순 복귀 9단계, 홈 정지 오차 0.147 m, 열화상 95.0 °C, 3연장 판독 3.46·3.54·1.83 bar | 9/9 PASS(2026-10-20). 센서 데이터 끊김 hold 4회 뒤 재개 |
| 열화상 퓨전 (모듈 2 `thermal_fusion`) | 정합 H·핫스팟 검출·위치 추정(바닥 배제)·출력 단위 테스트 | `thermal_fusion` 42 passed | Gazebo 열화상은 L8 밝기 카메라라 온도(°C) 정확도는 평가하지 못했다(문턱 밝기 240) |
| 순찰 점검 위치 (모듈 2 `inspection_common`) | `make_viewpoints`가 SDF에서 계산한 게이지 점검 위치 | factory gauge_line1·2 velocity 2.96 m·원판 32 → 28 px, 다리 보행(legged·walk) 3.15~3.16 m·30 → 26 px / corridor(velocity) 2.76 m·34 → 30 px / corridor 다리 보행 `no_space` | `inspection_common` 39 passed. 계산값은 순찰 YAML에 아직 반영하지 않았다(§6) |
| 가스 탐색 | 누출원 판정 성공률 / 시간 / 위치 오차 (오프라인 2D, seed 20개) | factory hybrid **20/20** / 평균 132 s / 0.30–0.58 m · corridor hybrid **19/20** / 평균 234 s / 0.32–0.83 m · 구배만(비교) factory 2/20, corridor 3/20 (가짜 봉우리에 갇힘) | ROS 노드 + 운동학 로봇: factory 0.41 m, corridor 0.41 m. `full_system` goal 우선순위 연동은 완료(`04ed750`·`5082104`), Gazebo 다리 보행 위 누출원 판정 실측은 남음(§6) |
| 세 모듈 통합 — Gazebo `full_system` factory (기본 velocity·mpc, 점검·가스 켬) | Docker(`doosan-quadruped:local`, 헤드리스) + rosbridge·web_video_server 연결, 1회(2026-12-01, §4 캡처와 같은 실행). 노드 로그 기준 | 기동 5 s에 6.7 ppm 감지 → TRACK(`/source_seeking/goal`이 순찰을 덮음) → 지나침 감지 ESCAPE(최고 81.0 ppm) → SOURCE_FOUND (7.28, −5.64), 실제 누출원 (7.6, −6.0)과 0.48 m → `return_to_home` 복귀 → 홈 도착 배터리 70.7% → `/patrol/goal` 순찰 재개. TRACK → SOURCE_FOUND 벽시계 119 s | 1/1 완주. goal 우선순위 전환(seeking → RTH → patrol)을 실제 스택에서 확인. 다리 보행(`locomotion:=walk`) 위 같은 시나리오는 남음. 같은 구성 직전 실행 1회는 gauge_line1 근처 끼임(§6) |
| 안전 복귀 | 배터리 소진 전 홈 복귀율 | 80/80 (오프라인, 모든 모드·월드). 배터리 25% 시작 → 18.5%에서 복귀 판단(집까지 9.6 m), 13.3% 남기고 도착 | — |
| 전도 회복 | 회복 성공률 | 5/5 (corridor, roll 100° 강제 전도, 평균 회복 2.8 s) | — |
| 경사 인지 (⑤-2, 옵트인 `traversability`) | unity_plant 1랩: 경사로 12° 오르막 → 위층 공장 → 내리막 → Home, legged + mpc | 3/3 완주(헤드리스 515.6·539.1 s 벽시계·Unity 미러 sim 370 s·RTF 0.25), 전도 0, 경사로 이탈 0(헤드리스 2회). 막힘 3·3·0 — 웨이포인트 너머 벽(헤딩 스캔 1.5 m) 도착 직전 1프레임·위층 적재물 직선 경로, 판정 오판 아님(기록 재생) | 완주(2026-11-27). 기존 높이 판정은 입구 x 7.59에서 막힘·재개 반복. velocity는 경사 뒤 몸체가 떠 1차 판정에서 제외 |
| 경사 인지 오프라인 | 실측 기록 재생(legged 1012스캔) — 플래너 막힘 / 계단 경계 | 접근·오르막·정상·내리막·바닥 0·0·0·0·0(기존 10·0·0·15·2), 내리막 들머리 0/57, 계단 경계 96% 막힘 | 합성 장면 18 + 적대 12 중 11(10 cm 둔덕은 막힘 — trot 발 들림 4 cm) |
| 경사 인지 회귀 | 기본 구동(velocity·mpc, traversability 끔) corridor·factory 한 바퀴 | corridor 177.0 s·막힘 1·min_obst 0.18 / factory 191.4 s·막힘 0·0.33 | 완주. corridor 막힘 0/1은 기존 편차, 기본값 코드 경로 불변 |
| 상황별 속도 상한 (옵트인 `speed_schedule`) | unity_plant 1랩(legged + mpc + traversability), `v_max` 0.8 · `v_slow` 0.5 — 경사(/imu 4.0/2.5°)·회전(\|h\| 15→45°)·전방 근접(0.75→0.55 m)에서 감속. 기준은 고정 `v_max` 0.5 · 0.65 · 0.8 | 헤드리스 3/3 lap_sim 278.0·277.0·275.5 s, Unity CLI 미러 3/3 272.5·273.0·272.5 s(RTF 0.24~0.29) — 전도 0·경사로 이탈 0, 막힘 1~3. 상한 비율 평지 57~61%·경사 8~9%·회전 13%·근접 18~22%. 고정: 0.5 369.0 s(1/1), 0.65 297.0·296.0·298.5 s(Unity 3/3), 0.8 0/3(경사로 이탈·전도·틈 끼임) | 고정 0.5 대비 lap_sim 약 25% 단축, 0.8 고정 실패 해소(2026-11-29). `v_slow` 0.65는 헤드리스 5회 중 무사고 3 — 경사로 입구(x 8)에서 전도 1·기울기 49° 1·회전 갇힘 1이라 기각 |
| 속도 상한 회귀 | 기본 구동(velocity·mpc, `speed_schedule` 끔) corridor 한 바퀴 — 위 경사 인지 회귀와 같은 조건 | 176.6 s·막힘 0·min_obst 0.30, 상한 비율 로그 0줄 | 완주, 기본값 코드 경로 불변 |
| 전도 회복 (경사·플랫폼) | unity_plant 플랫폼(바닥 0.875 m) 강제 전도 | 1/1 recovered, 몸체 z 1.216 m — 이전엔 z 0.4 고정이라 바닥 박스 안에 놓였음 | 평지 동작 불변(누운 몸체 ≤ 0.45 m면 stand_z) |
| 전도 후 RL 재개 (보너스 #8, 옵트인 `fall_recovery:=true`) | `walk.launch controller:=rl` corridor, RTF 0.5, `rough_v3` — 선 상태에서 옆으로 90° 강제 전도 3회 | 3/3 fallen → recovered → `rl_node` 재개(벽시계 6 s), 재개 뒤 (0.3, 0) v 0.327·전도 0·기울기 ≤1.59°·hold 0 | 이전엔 hold 래치라 기립해도 다시 걷지 않았음. 기본(끔) 회귀 v 0.329 GATE PASS(2026-11-29) |
| 보행 중 외란 (옵트인 `walk.launch`) | (0.3, 0) m/s 보행 5 s 시점 +y 밀기 0·20·30·40 N × 0.5 s (최대 20 N·s), RTF 0.5, 각 3회 | 0 N: 기울기 ≤0.64°·이탈 ≤0.01 m · 20 N: ≤4.33°·0.18~0.19 m · 30 N: 4.29~6.16°·0.27~0.28 m · 40 N: 5.27~7.09°·0.41~0.44 m. 전 조건 해제 2 s 뒤 속도 오차 3.0~3.3% 복귀 | **유효(`jgap` ≤10 ms) 16/17 PASS**(원시 17/21). 유효 FAIL 1건은 20 N의 QP p99 12 ms(자세 정상). 무효 FAIL 4건은 0 N 2건을 포함해 부하 스파이크 회차(2026-11-29) |
| 모르는 짐·CoM 변화 (옵트인 `walk.launch`) | (0.3, 0) m/s 보행 중 제어기 미지 하중(`mass` 13.2 kg 고정) 기준·+1·+2·+3 kg(+23%) 및 +2 kg 앞 0.1 m 오프셋, RTF 0.5 | 유효 회차: 기준 v 0.291(3.1%)·z 0.360 → +1 kg 0.285~0.286(4.7~4.9%)·0.358 → +2 kg 0.285(4.9~5.1%)·0.350 → +3 kg 0.285~0.286(4.5~4.9%)·0.341(기울기 모두 <1.03°, Σf_z 97→130 N). +2 kg 앞 0.1 m: v 0.303(0.9~1.1%)·기울기 2.64~2.83°·z 0.352 | **유효(`jgap` ≤10 ms) 15/16 PASS**(원시 15/22). 유효 FAIL 1건은 앞 0.1 m 오프셋의 서보 포화 `sat` 172(전도 없음). 무효 FAIL 6건은 `jgap` 21~227 ms 스파이크 회차(2026-11-29) |
| 관절 기립 전도 복구 (옵트인 `fall_mode:=joint`) | Docker 컨테이너(Linux VM, RTF 0.5) corridor, 옆 ±90°·뒤집힘 180° 강제 전도 × 10회, rl(`rough_v3`)·mpc 각각, 같은 컨테이너 set_pose 기준선과 비교 | 관절 기립 rl 30/30·mpc 29/30, 전도 → recovered 벽시계 3.2~3.8 s(set_pose 5.6 s), 서보 끊김 0(12배치), 재개 뒤 (0.3, 0) v rl 0.29~0.33·mpc 0.292, hold 0. Genesis 관문 ±60~180° 7조건 100% | 완료(2026-11-29). 기립이 헤딩을 약 45° 돌림(−90°). mpc 실패 1회는 107°에서 3회 시도 뒤 failed(영구 감쇠, 재기동 필요) |
| 보행 모드 전환 Trot·Crawl (옵트인 `walk.launch gait_mode`) | Docker 컨테이너(Linux VM, RTF 0.5) corridor, 경사 15·20°(`--cmd 0.3 0`)·평지 0.12·0.30·가감속 재생, trot·crawl·auto·auto down 각 3회, 같은 컨테이너 trot 기준선과 비교 | 15° 내리막 v_max trot 0.411(1/3) → crawl·auto 0.28(3/3). 20° trot 0.489 과속(0/3), crawl·auto는 오르막 0.12 < 0.15(0/3) → 오르막 trot·내리막 crawl(`down`) 오르막 0.30·내리막 0.366(2/3). 평지 가감속 전환 3/3·전환 4·전도 0, 평지 0.12에서 crawl 기울기 0.73° vs trot 0.43° | crawl 이득은 내리막 과속 억제, 기본값 trot 불변(머지 회귀 PASS). 20° down 1회 내리막 0.426 |

## 4. 관제 캡처

캡처 이미지는 `docs/captures/`에 있다. 4.1~4.3은 **실시간 연동 화면**이다. Docker 이미지(`doosan-quadruped:local`, 현재 main 기준)에서 기본 `full_system`(velocity·mpc, 점검·가스 켬, 헤드리스)과 `rosbridge_server`(9090)·`web_video_server`(8090)를 띄웠다(포트는 `127.0.0.1`에만). 그 상태에서 `monitoring/web`을 헤드리스 Chrome(WebGL)으로 열어 찍었다(2026-12-01). 위치·자세·속도·goal·가스 농도·복귀 상태는 rosbridge 토픽 값이고, 카메라 패널은 Gazebo `/camera/image`·`/thermal/image` MJPEG다. 바닥의 빨강~주황 농도장만 대시보드가 그린 정적 등방 가우시안 근사라 실제 `plume_sim` 분포와는 다르다. Gazebo 게이지에 바늘이 없어 게이지 값은 "—"(판독 NaN은 발행하지 않음)다. 4.4~4.5는 Unity 경로(ROS 2 연동) 실행 화면이다.

### 4.1 복도 월드

![복도 대시보드 3D 트윈](docs/captures/corridor.png)

복도 45 × 3.5 × 4 m, 기동 약 2분 뒤. 홈(−20, 0)에서 장애물 박스와 바닥 배관(`pipe_debris`)을 피해 동쪽 끝까지 간 뒤 `mid_obstacle`로 돌아오는 실제 궤적(파랑)과 순찰 목표(초록 핀)가 보인다. 오른쪽은 전방 카메라(복도 벽·끝 설비)와 열화상(L8 밝기) 실시간 영상이다.

### 4.2 공장 월드

![공장 대시보드 3D 트윈](docs/captures/factory.png)

공장 25 × 18 × 7 m, 기동 약 2분 뒤. 랙·잔해판·배관 험지, 남서쪽 공장기계 `pump_skid`, 북쪽 벽 게이지 2개, 남동쪽 가스탱크 2개가 보인다. 바람이 홈 쪽이라 출발점에서 이미 가스(5.6 ppm)를 감지해, 로봇은 순찰 대신 `source_seeking` goal을 따라 홈에서 가스탱크 밸브까지 농도를 거슬러 올라갔다(파란 궤적, 빨간 표시 = 누출원 추정). 그 뒤 `return_to_home`이 복귀 goal을 내는 중이다. 점선은 순찰 웨이포인트다.

### 4.3 웹 관제

![웹 관제 전체 화면](docs/captures/monitoring.png)

한 화면에 3D 트윈, 로봇 카메라(전방·판독 오버레이·열화상 — `web_video_server` MJPEG), 로봇 트윈(위치·자세·속도), 순찰(미션 상태·목표), 점검(게이지 값·열화상 알람), 가스 안전(농도·복귀 상태·막대), 모듈 노드 목록을 둔다. 캡처 시점은 4.2와 같은 factory 실행에서 누출원 근처 69.1 ppm, 복귀 상태 "복귀 → 6.8, −6.0"이다. goal 우선순위상 `/return_to_home/goal`이 순찰을 덮고 있어, 순찰 카드는 `patrol_path`가 계속 내는 `goto:gauge_line1`로 남아 있다. 이 실행에서 로봇은 누출원 근처 최고 77 ppm을 지나 홈으로 복귀를 마쳤다(15 s 간격 캡처 18장).

### 4.4 Unity 원본 계기판 판독

![Unity 원본 3연장 계기판 판독](docs/captures/unity-native-gauges.jpg)

로봇 ROS 카메라 프레임(640 × 480)에서 제공 설비의 원형 계기판 3개를 타원으로 검출(녹색 원)하고 바늘 각도로 읽은 값(G1 2.5 · G2 3.4 · G3 1.6 bar, 눈금 0~100 bar)을 오버레이한 디버그 화면이다. 값은 `unity-native-gauges-reader.json` 기록과 같다.

### 4.5 Unity 가스탱크 누출 구역

![Unity 가스 누출 구역](docs/captures/unity-gas-map.jpg)

공장 가스탱크 밸브에서 가스가 분출하는 장면. 바닥의 빨간 점선 원이 50 ppm, 주황 점선 원이 20 ppm 경계다. 로봇은 이 구역 접근 중 경보(53.36 ppm)를 받고 정지한 뒤 지나온 경유점을 거꾸로 밟아 홈으로 돌아왔다(§3).

## 5. 동료 평가 질문 대응

| 질문 | 답 요지 | 근거 |
|------|---------|------|
| [M1] 험지 노이즈 제거·Elevation Map·발 디딤 | 무효점·자기 반사를 빼고 셀 최대 높이로 격자화, 발 디딤 지도는 스캔별 최대의 평균·1.5 cm 넘는 차이는 높은 값 보존. 착지점은 Raibert 점 주변 후보 69개를 비용(높이차·벽 근접·미관측·lift)으로 고르고 무릎 도달을 검사 | §2.1, [module1 README](module1_locomotion/README.md) |
| [M1] 외란 감지와 다음 5초 토크 | 매 50 Hz 상태 추정(IMU·관절)으로 자세·속도 오차를 다시 넣고 0.3 s 지평 발 힘을 다시 푼다. 지지 발 토크 = −Jᵀf. 5 s가 아닌 이유(QP 크기·예산)는 편차 1 | §2.1, §3 보행 중 외란 |
| [M1] 넘어짐 판단과 기립 시퀀스 | 기울기 60°가 0.3 s 지속 → `fallen`. 관절 기립 모드는 45°에서 다리 힘을 빼 눕힌 뒤 PPO 기립 정책 하나가 뒤집기 → 일어서기 → 기본 자세 정지를 하고 보행 노드가 블렌드로 재개(정책은 웅크림 → 엎드림 → 옆 → 뒤집힘 시작 자세 커리큘럼으로 학습) | §2.1, §3 관절 기립 |
| [M1] 지평 설정·노이즈·Trot/Crawl 전환 | 지평은 trot 한 주기(0.3 s), 전환은 경사(6.0/3.5° 히스테리시스) OR 저속, 착지 경계에서만 | §2.1, module1 README 편차 |
| [M2] 흔들림·조명 전처리 | 정차(< 0.05 m/s) 때만 판독·15개 중앙값, 패널 ROI 국소 Otsu, 바늘은 색(H)으로 분리, 신뢰도 낮으면 NaN | §2.2 |
| [M2] 열화상-RGB 위치 오차 보정 | 높이차 0.03 m가 만드는 거리 의존 시차를 H = S·K_rgb·K_th⁻¹로 보정, 거리는 핫스팟 위치 추정값 사용 | §2.2 |
| [M2] 인식이 잘 되는 각도·거리 | 정면 yaw, 원판이 화면 위 margin 5° 안에 드는 가장 가까운 거리 + 도착 오차, 충돌·가림·20 px 제약. 순서는 고정(TSP 없음) | §2.2 |
| [M3] 농도 구배 방향 | 최근 6 s 샘플 평면 최소제곱 구배 + 바람 반대 방향 + tabu 반발, ±0.6 rad weave로 측면 구배 측정 | §2.3 |
| [M3] Local optima 회피 | 맴돎·개선 없음·지나침 감지 → Archimedean 나선 탐색 → 옛 봉우리 tabu | §2.3, 그림 factory gradient |
| [M3] 복귀 트리거·경로 | 배터리 ≤ 1.5 × 집까지 경로 × 소모율 + 10%(예: 20 m → 25%), 최대 거리·임무 시간·누출원 발견. 지나온 점 그래프 Dijkstra 최단 경로를 goal로 내고, 장애물 회피는 `mpc_controller`가 elevation map 점유 셀을 피하는 롤아웃으로, 3 s 막히면 재계획 | §2.3, §2.1 MPC |
| [DT] 4요소 역할·데이터 전달·동기화 | Gazebo(Plant) → 브리지(Twin 센서) → 모듈 → rosbridge·MJPEG → 웹. `/clock` 단일 시간, 최신값만(queue 1·throttle), 낡은 goal·odom은 무시 | §1.1 |
| [DT] Sim2Real | RL 정책은 마찰·질량·Kp/Kd·지연 무작위화, Sim2Sim 값(관절 순서·게인·주기)은 `sim2sim.json` 하나로 학습·추론 공유, Genesis 기본 armature 차이를 찾아 0으로 맞춤. 센서 노이즈(가스 10% + 0.3 ppm) 모델, 판독은 불확실하면 NaN | §2.1 RL, §2.3 |
| [통합] 병목·메모리 충돌 방지 | 토크 루프 프로세스 분리, 모듈 간 토픽만 사용(공유 상태 없음), goal 우선순위 계약, 영상 채널 분리, 디버그 영상은 구독자 있을 때만 | §1.1, §2.4 |
| [전체] 가장 어려웠던 문제 | 원본 calf 한계(−1.57)에서 hip 밑 발 높이 천장 약 54 mm라 5 cm 단 오름이 스침 → 꼭짓점 IK 검사·앞보기로 줄이고 `calf_min:=-2.0` 대조. 통합에서는 호스트 부하가 만든 서보 스톨(§2.4 ②) | §2.1, §2.4 |

## 6. 한계와 남은 일

- **세 모듈 동시 정량 실측**: 기본 velocity 스택에서 감지 → 탐색 → 누출원 판정 → 복귀 → 순찰 재개를 1회 확인했다(§3). 반복 실측과, 다리 보행(`locomotion:=walk`) 위에서 같은 시나리오를 잰 결과는 아직 없다. factory 플룸 바람이 홈 쪽이라 출발점에서 이미 감지 문턱(3 ppm)을 넘을 수 있어 가스 탐색이 순찰 goal을 바로 가져간다. 순찰 → 감지 → 탐색 순서를 보려면 누출 시작 지연이나 문턱 조정이 필요하다.
- **Gazebo 게이지 판독**: Gazebo 게이지 모델에 바늘이 없어 Gazebo 영상 판독은 불가하다. 판독 정확도는 단위 테스트와 Unity 경로에서만 검증했다(§3).
- **열화상 goal 미연동·온도 단위**: `/inspection/thermal_goal`은 `goal_topics`에 아직 없다. Gazebo 열화상은 밝기(L8)라 °C 판정은 Unity 합성 열원(95 °C)에서만 확인했다.
- **순찰 경로**: 게이지 정차점에 `make_viewpoints` 계산값을 반영하지 않았고, 방문 순서 최적화(TSP)는 없다.
- **자율 복귀 트리거**: 배터리·거리·시간 트리거는 구현했고, 위험 농도(`danger_conc`) 트리거는 있지만 기본으로 꺼져 있다. 과제의 "통신 음영 구역 진입 예상" 트리거는 없다.
- **5 s 예측 지평**: 발 힘 MPC 0.3 s·내비게이션 2 s로 줄인 편차가 있다(module1 README 편차 1).
- **기본 velocity 스택 factory 끼임**: 같은 Docker 구성의 첫 실행에서 로봇이 `gauge_line1`(10, 7.5)로 가다 북쪽 벽 근처 (9.1, 8.3)에서 자세 40.6°/50.1°로 기운 채 4분 넘게 멈췄다. `fall_recovery`는 60° 문턱 아래라 `idle`이었고, 플래너는 "경로 막힘 → 재탐색"을 반복했다. 원인은 조사하지 않았다(1회 관측).
