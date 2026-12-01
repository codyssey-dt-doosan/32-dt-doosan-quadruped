# module1_locomotion

담당: **도훈**

보행: elevation map, MPC, 전도 회복. 패키지별 상세·실측은 [elevation_map](elevation_map/README.md) · [mpc_controller](mpc_controller/README.md) · [fall_recovery](fall_recovery/README.md) · [rl_training](rl_training/README.md)(보너스 #8). 알고리즘 흐름도는 [REPORT.md §2.1](../REPORT.md).

## 과제 요구사항 대응

| 요구사항 (#5 Module 1) | 구현 | 근거·실측 | 상태 |
|---|---|---|---|
| 지형 인지: LiDAR로 Elevation Map 실시간 생성 | `elevation_map` — `/points`를 로봇 중심 40×40·0.1 m 격자로 빈닝(셀 최대 높이), 10 Hz. 옵트인 `traversability`는 `/imu`로 중력 보정 후 턱·경사·낙차를 막힘 표시로 바꾼다 | unity_plant 12° 경사로 1랩 3/3 완주·전도 0·이탈 0, 합성 라이다 장면 23개 테스트 | 완료 |
| 지도 기반 발 디딤 위치 | 옵트인 `walk.launch.py foothold:=true`. `elevation_map foothold_map:=true`가 라이다를 odom 세계 고정 2.5 cm 격자에 누적한 `/foothold_map`에서, Raibert 점 주변 후보 69개(반경 0.12 m) 중 비용이 가장 낮은 착지점을 고른다. 비용은 기본점 거리 + 발 원판 높이차(모서리·파이프 곡면) + 장애물·앞쪽 오름 벽 근접 + 미관측 비율 + 스윙 필요 lift다. 착지점과 계획 스윙 꼭짓점의 무릎 도달(IK)을 검사하고, 착지 z·스윙 lift·몸체 높이(hip 밑 지형, 오름 앞보기)를 지형에 맞춘다. 기본(`false`)은 `gait.raibert`(hip 반경 `step_max` 0.08 m 클램프)를 `body_estimate.FootMemory`(최근 착지 4점 지형 평면)에 투영 | 네이티브 RTF 0.5 G3 조건당 3회: 계단 0.05 완주 블라인드 0/3 → 발 디딤 3/3(PASS A 0/3·B 1/3), 관절 한계만 푼 블라인드 B 0/3. 파이프 0.04 PASS A 1/3·B 2/3(블라인드 MPC 세 크기 0/9). 평지 무회귀 3/3 — mpc_controller README "지도 기반 발 디딤" · 5기능 통합(auto·관절 기립 동시) 계단 0.05 PASS 3/6·완주 6/6, 밀기 40 N 전도 0/3 — mpc_controller README "모듈1 5기능 통합" | 완료(옵트인, 편차 2) |
| MPC: 발 힘·토크 예측 제어 | `walk.launch.py` SRB 볼록 MPC(Cheetah-3식, 13상태, 발 힘 12×N, osqp, 50 Hz 재계획), 지지 발 τ = −Jᵀf, `joint_servo` 1 kHz 토크 루프. 내비게이션은 운동학 샘플링 MPC(`mpc_controller_node`, 2 s 지평) | 평지 (v,w) 4조합 오차 <5%, 경사 15° 완주 3/3, 밀기 20 N 기울기 1.1° — mpc_controller README "지평 MPC 보행" | 완료(지평은 편차 1) |
| MPC: 외란·무게중심 변화 | SRB 모델 `com_offset`(0,0,−0.04)·경사 `com_shift`, 기립 `pitch_offset`, 50 Hz 재계획 피드백(온라인 질량·CoM 추정은 없음). 시험용 `walk.launch` `payload_kg`·`payload_xyz`, `walk_metrics --push` | 기립 밀기 +y 20 N×0.5 s·경사 15° `pitch_offset` ±5° PASS. 보행(v 0.3, RTF 0.5) 중 +y 밀기 20·30·40 N×0.5 s(최대 20 N·s, 기울기 ≤7.1°·2 s 뒤 속도 오차 3.0~3.3%)·모르는 짐 +1·+2·+3 kg(+23%, 오차 4.5~5.1%)·+2 kg 앞 0.1 m(오차 0.9~1.1%, 기울기 2.6~2.8°) 유효(`jgap` ≤10 ms) 31/33 PASS(원시 32/43, 유효 FAIL은 QP 지연 1·서보 포화 1, 전도 없음) | 완료 |
| 지형 적응형 보행 모드 전환 (Trot·Crawl) | `walk.launch.py gait_mode:=trot`(기본)·`crawl`·`auto`, `gait_slope_dir:=any`·`down`. crawl은 3발 지지 lateral-sequence(RL→FL→RR→FR, duty 0.75·1.5 Hz, 스윙 167 ms = trot), auto는 경사(지형 법선·몸체 기울기 6.0/3.5°) OR 저속(원시 명령 0.15/0.22 m/s)이면 crawl, `down`은 진행 방향 내리막만 crawl. 보행 중 전환은 현재 걸음의 다음 착지 경계까지 보류, crawl 중 선속도 상한 0.20 m/s | Docker(RTF 0.5) 각 3회: 15° 내리막 v_max trot 0.411(1/3) → auto 0.284(3/3), 20° trot 0.489(0/3) → `down` 0.366·오르막 0.30(2/3), 평지 가감속 전환 3/3 전도 0 — mpc_controller README "보행 모드 전환" | 완료(옵트인, 편차 4) |
| MPC 튜닝 코드 | `walk.launch.py` 인자(`q_weights`·`q_weights_walk`·`alpha`·`height`·`k_raibert`·`v_gain`·`lift`·`stride_hz`), 측정 스크립트 `scripts/walk_metrics.py`·`balance_metrics.py` | mpc_controller README "실측 확정 튜닝"에 바꾼 값마다 실측 근거 | 완료 |
| Fall Recovery | `fall_recovery` — 기울기 > 60°가 0.3 s 지속되면 `fallen`, 1.5 s 뒤 Gazebo `set_pose`로 세우고 20° 이내 0.5 s 유지면 `recovered`, 최대 3회. 경사·플랫폼은 누운 몸체 z로 세울 높이 보정. 다리 스택은 옵트인 `fall_mode:=joint`로 관절 기립(RL 기립 정책 `recovery_v1`) 뒤 `walk_node`·`rl_node` 재개 | corridor 강제 전도 5/5(평균 2.8 s), unity_plant 플랫폼 1/1. 관절 기립(Docker, RTF 0.5) ±90·180° rl 30/30·mpc 29/30, 벽시계 3.2~3.8 s(set_pose 5.6 s), 서보 끊김 0, 재개 뒤 v 0.29~0.33 | 완료(기본 velocity 스택은 set_pose — 편차 3) |
| 보너스 #8 RL 보행 | `rl_training`(Genesis PPO) → `walk.launch.py controller:=rl` | G3 험지 RL PASS 15/30·전도 2 vs MPC 6/30·전도 14 | 완료 |

## 편차와 이유

1. **MPC 예측 지평이 5초가 아니다.** 발 힘 MPC는 N 10 × dt 0.03 s = 0.3 s, 내비게이션 MPC는 10 × 0.2 s = 2 s다.
   - 0.3 s는 trot 한 주기(`stride_hz` 3.0 → 0.33 s)와 같다. 접촉 스케줄을 확실히 아는 범위이고, SRB 선형화(현재 yaw 기준 회전 근사)가 맞는 범위다.
   - 같은 dt로 5 s면 N이 167이 되어 QP 변수가 약 17배로 는다. 지금 N 10에서도 QP p99가 6.3~6.7 ms라 50 Hz 재계획 예산 20 ms를 넘을 것으로 본다(5 s는 재 보지 않았다).
   - 대신 두 층으로 나눴다. 위층 운동학 MPC가 2 s 앞 경로를 고르고, 순찰 경로가 그보다 먼 목표를 준다. 아래층 SRB MPC는 0.3 s 앞 발 힘을 푼다.
2. **지도 기반 발 디딤은 다리 스택 옵트인이고, 기본 통합 스택에는 없다. 원본 모델에서는 PASS가 낮다.**
   - 발 디딤은 `walk.launch.py`의 `walk_node`(`foothold:=true`)에 있다. 기본 통합 스택(`locomotion:=velocity`)은 다리가 없고, `locomotion:=legged`는 운동학 trot(`gait_node`)이라 착지점을 고르지 않는다. 기본 `foothold:=false`는 Raibert 착지점을 착지 4점 지형 평면에 투영한다. 지도는 경로 단계에서도 쓴다(`traversability` 막힘 셀을 지나는 경로를 버림).
   - **무릎 한계**: 원본 SDF의 calf 하한 −1.57 rad에서는 몸체 0.36 m일 때 hip 바로 밑 발 구 바닥이 오를 수 있는 높이가 약 54 mm다(발이 hip보다 0.06 m 앞이면 약 63 mm). 앞발이 단 앞면을 지나는 순간 발은 hip 바로 밑이라 5 cm 단과의 여유가 mm 단위다. 계획 꼭짓점 도달 검사·앞쪽 벽 탐침·몸체 앞보기를 넣어도 계단 0.05 오름에서 3회 중 1~2회 스치고, 8 cm 단은 lift 상한 밖이다. 대조용 `calf_min:=-2.0`(실기 Go2 URDF calf 하한 −2.72 rad 안)에서는 오름 sat 3~7·스침 0이었다. 기본값은 −1.57이다. 기존 G3 표(블라인드 MPC·RL 모두 −1.57)와 같은 조건을 지키려고 두 조건을 병기한다.
   - **완주해도 PASS가 낮다**: 전도 없이 완주하고도 FAIL인 12회 중 11회가 스윙 토크 포화(sat > 50)다. 계단 0.05 A의 오름, 계단 B의 내림, 파이프 넘기, 경사 15°에서 쌓인다. 라이다 첫 지면 링이 몸체 약 1.17 m 앞이라 내림 모서리 뒤 30~45 cm는 끝내 관측되지 않는다(그림자). 그래서 미관측 셀은 장애물이 아닌 더 낮은 지면으로 본다. 착지 z는 발 원판 관측 셀의 최댓값이고, 원판이 전부 미관측이면 반경 0.25 m 안 관측 최솟값을 쓴다.
   - **연속 경사에는 쓰지 않는다**: 경사 15°에서 완주 3/3·전도 0은 유지되지만 sat 85~125·횡 드리프트 0.21~1.04 m로 PASS 0/3이다. 균일 경사도 원판 안 높이차(발 원판 폭 6 cm ≈ 1.6 cm, 여유 원판 샘플 폭 12 cm ≈ 3.2 cm, 앞쪽 벽 탐침 발 원판 앞끝 +3 cm → +10.5 cm ≈ 2.0 cm)가 불감대 1 cm를 넘어, 모서리·벽 비용이 매 걸음 반응하는 것으로 본다(기하 계산, 분리 실험은 안 함). 연속 경사는 지형 평면 투영과 `gait_mode:=auto`가 맡고, `foothold`는 불연속 단차·장애물용이다. 둘을 같이 켜면 auto가 지도 평면성으로 연속 경사면을 판정해 발 디딤을 자동으로 우회한다(5기능 통합, mpc_controller README).
   - 밟은 자리 높이를 기록해 착지에 쓰는 `step_anchor`는 구현했지만, 실측에서 이득 근거가 없어 기본 꺼짐이다(mpc_controller README `step_anchor`).
3. **기본 스택의 전도 회복은 자세 리셋이다.** 기본 통합 스택(`locomotion:=velocity`)은 몸체 속도를 직접 넣는 모델이라 다리 관절 구동이 없다. 그래서 `set_pose` 리셋이 회복 수단이다. 다리 스택(`walk.launch.py`)은 옵트인 `fall_recovery:=true fall_mode:=joint`로 관절 토크 기립(RL 기립 정책)을 한다(fall_recovery README).
4. **보행 모드 전환은 다리 스택 옵트인이고, 기본 통합 스택에는 아직 없다.**
   - 전환은 `walk.launch.py`의 `walk_node`(`gait_mode`)에 있다. 기본 통합 스택(`locomotion:=velocity`)은 다리가 없고, `locomotion:=legged`는 운동학 trot(`gait_node`)이라 crawl이 없다. `walk.launch.py`에서 발 디딤·전환·관절 기립을 함께 켜는 통합(1단계)은 끝났다(mpc_controller README "모듈1 5기능 통합"). 2단계로 `full_system locomotion:=walk`가 이 구성을 순찰 스택에 붙인다(corridor 순찰 3/3 완주·전도 0, factory 3/3 완주·전도 1~2회는 관절 기립으로 복구 — 원인은 호스트 부하에 따른 서보 스톨, mpc_controller README). 기본값은 여전히 `velocity`다.
   - 평지 저속(0.12 m/s)에서 crawl은 trot보다 안정적이지 않았다(기울기 0.73 vs 0.43°, 둘 다 토크 포화 ≈ 0) — MPC가 trot 2발 지지를 충분히 잡는다. crawl이 이득인 곳은 경사 내리막 과속 억제다. 평지 순찰 감속은 그대로 위층 `speed_schedule`이 맡는다.
   - `gait_slope_dir:=down`도 20° 내리막 v_max 기준(0.4)을 3회 중 1회(0.426) 넘는다 — 꼭대기에서 trot 0.3 m/s로 들어가 crawl 상한까지 줄이는 0.3 s 램프 동안 가속한 것으로 본다(위치별 속도는 미측정). crawl 상한을 0.25·0.30으로 올리면 6/6 전도(내리막 → 평지 전이)라 상한은 0.20이다.
   - 실측은 Docker(Linux VM, RTF 0.5)라 macOS 네이티브 표와 직접 비교하지 않는다. 같은 컨테이너의 trot 기준선과만 비교했다.
5. **C++ 없이 Python이다.** 1 kHz 토크 루프가 MPC와 한 스레드에 있을 때 끊기던 문제를 언어를 바꾸지 않고 프로세스 분리(`joint_servo`)로 풀었다.

## 센서 노이즈 처리

- **LiDAR → 지도**: NaN 포인트를 건너뛰고 inf(미검출)를 버린다. 반경 `min_range` 0.5 m 안의 자기 몸체·다리 반사를 버리고, 격자 밖 점도 버린다. 빈 셀은 NaN(미관측)으로 남기고 지면 0과 구분한다. 시간 누적 필터는 없다 — 매 스캔(10 Hz) 새로 만든다.
- **발 디딤 지도(`/foothold_map`, 옵트인)**: 스캔마다 셀 최대 높이를 내고, 기존 값과 차이가 `jump` 1.5 cm 이내면 평균하고(관측 수를 10에서 멈춘 누적 평균 — 10회 뒤로는 가중 1/10 지수 이동 평균), 넘으면 높은 값을 보존한다. 평지 셀 잡음 σ 3~5 mm를 줄이면서, 2.5 cm 셀에 파이프 꼭대기와 바닥이 번갈아 찍혀도 봉우리가 깎이지 않게 하려는 것이다. 공간으로는 흐리지 않아 모서리를 보존하고, 미관측 구멍은 관측 이웃 3개 이상·이웃 높이차 1.5 cm 이하인 평탄한 곳만 메운다(단차·그림자 경계 옆은 미관측 유지). 발 디딤 비용은 높이차 1 cm 미만을 0으로 보고(불감대 — 잡음에 착지점이 좌우로 흔들려 yaw가 쌓이던 것), 스윙 필요 lift는 초과분에서 4 mm를 빼고 sin 하한 0.4로 나눈다(끝점 잡음이 1/sin으로 6.4배 불던 것).
- **경사 판정(`traversability`)**: 포인트를 `/imu` roll·pitch로 중력 수평 프레임에 돌린다. 같은 방위의 연속 반사점만 비교하고, 높이차 여유 `trav_step_tol` 0.03 m와 허용 기울기 13°를 둔다. 둘레 연장 높이의 25·75 % 분위가 같은 쪽이면 몸체가 뜨거나 묻힌 것으로 보고 발밑 기준을 옮긴다. `/imu`가 0.5 s 넘게 낡으면 발행을 보류한다.
- **보행 추정**: 지형 법선은 0.3 s 저역통과, 수직 속도는 정지 시 저역통과한다. 접촉은 발 접촉 센서로 판정한다 — 운동학 판정은 발 높이 추정이 10 ms에 4 cm 튀는 데 속아 공중 발에 힘을 줬다.
- **판정 떨림 방지**: 경사 감속은 4.0°/2.5° 히스테리시스, 전도 판정은 0.3 s 지속 조건이다. 보행 모드 auto는 경사 6.0°/3.5°·저속 0.15/0.22 m/s 히스테리시스이고, 경사 입력(지형 법선·몸체 기울기·pitch)은 0.3 s 저역통과, 저속은 램프 전 원시 명령으로 판정해 출발·정지 램프에서 떨지 않는다.
- **RL**: 학습 때 각속도 잡음 σ 0.05, 마찰 0.2~1.2·추가 질량 −1~+2 kg·게인 ±20%·지연 0~4 스텝·밀기를 무작위화한다(`mpc_controller/config/sim2sim.json`).
