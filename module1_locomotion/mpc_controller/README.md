# mpc_controller

담당: **도훈**

goal(PoseStamped)을 향해 elevation map 위에서 장애물을 피하는 `/cmd_vel`을 10 Hz로 낸다. `/cmd_vel` 발행자는 이 노드뿐이다.

## goal 계약 (순찰·가스·복귀 공통)

`goal_topics` 우선순위 순: `/return_to_home/goal` > `/source_seeking/goal` > `/patrol/goal`. 매 틱 위에서부터 첫 **활성** goal을 따른다.

- 활성 = `header.frame_id`가 비어 있지 않고(`"map"`) 최근 `timeout`(1 s) 안에 수신
- **비활성은 `frame_id=""`인 `PoseStamped()`를 계속 발행**하거나 발행을 멈추면 된다. 발행자가 죽어도 1 s 뒤 자동으로 다음 순위로 내려간다
- 활성 goal이 하나도 없으면 정지. 소스가 바뀔 때 로그 1줄

```bash
ros2 launch mpc_controller mpc_controller.launch.py planner:=mpc          # 기본
ros2 launch mpc_controller mpc_controller.launch.py planner:=heading_scan # 폴백·비교용
```

## 플래너

| `planner` | 방식 |
|-----------|------|
| `mpc` (기본) | 헤딩 스캔이 준 자유 헤딩 방향 `min(dist, lookahead)` 지점을 참조 goal로 삼는 샘플링 MPC. 유니사이클 지평 `horizon`×`dt`(10×0.2 s), 입력 (v,w)를 앞·뒤 2구간으로 나눠 (3×`n_w`)² = 729 시퀀스 롤아웃. 원본 장애물 셀에 닿거나 발자국 반경(`half_width`) **원판** 팽창 셀에 **새로 진입**하는 시퀀스와 정지 시퀀스 제외(시작이 이미 팽창 안이면 나가는 건 허용 — 정사각 팽창·전면 금지였을 때 0.9 m 통로가 닫혀 제자리 회전에 갇혔음, 2026-09-21). 비용 = 지평 goal 거리 평균 + `w_head`·\|종단 heading 오차\| + `w_turn`·Σ\|w\|dt. 최소 비용 시퀀스의 첫 (v,w) 실행, 매 틱 재계획 |
| `heading_scan` | goal 방향 ±`scan_max_deg` 후보를 `scan_step_deg` 간격으로, 전방 `lookahead`×±`half_width` 통로가 비는 첫 헤딩 선택. 지평 1스텝 |

둘 다 전부 막히면 goal 쪽으로 제자리 선회(`blocked_cmd`). `dist < stop_dist`면 정지.

## 안전 정지

goal·odom·elevation_map 중 하나라도 `timeout`(1 s) 미수신 → 0. `/fall_recovery/status`가 fallen·recovering·failed(최근 `fall_timeout` 2 s 안 수신) → 0.

## 파라미터

공통: `v_max` 0.5 · `w_max` 1.0 · `stop_dist` 0.3 · `half_width` 0.35 · `obstacle_h` 0.15 · `resolution` 0.1 · `size` 4.0 · `timeout` 1.0 · `fall_timeout` 2.0

`resolution`/`size`는 elevation_map과 같아야 한다. 런치 인자 `map_resolution`/`map_size`(full_system 포함)가 두 노드에 같이 넘기므로 노드 파라미터를 따로 바꾸지 말 것. 셀 수가 안 맞으면 error 로그 후 그리드를 버려 timeout 정지.
mpc: `horizon` 10 · `dt` 0.2 · `n_w` 9 · `w_turn` 0.1 · `w_head` 0.5 · `v_min` 0.0(<0이면 후진 후보 추가, 예 -0.25. 포켓 갇힘 재발 시)
heading_scan(참조 헤딩으로 mpc도 사용): `lookahead` 1.5 · `scan_max_deg` 60 · `scan_step_deg` 10 · `hysteresis_deg` 15(직전 헤딩이 자유이고 goal 오차가 최적 후보보다 이만큼 이상 나쁘지 않으면 유지, 좌/우 채터링 방지) · `k_ang` 1.5(heading_scan 전용)

## 상황별 속도 상한 (`speed_schedule`, 옵트인)

평지 직진은 `v_max`로, 경사·회전·장애물 근처는 `v_slow`로 걷는다. 고정 `v_max` 0.8이 경사로 이탈·틈 끼임으로 0/3이었고, 실패는 경사와 장애물 근처에서만 났다.

```
v_cap = min( v_max,
             v_slow                               if 경사,
             선형(|h| turn_lo → turn_hi,          v_max → v_slow),
             선형(전방 최근접 near_hi → near_lo,  v_max → v_slow) )
```

- 경사: `/imu` 쿼터니언의 max(|roll|, |pitch|)가 `slope_enter_deg`를 넘으면 켜고, `slope_exit_deg` 밑이면 끈다(평지 gait 흔들림 최대 2.2°). `/odom`은 2D라 roll·pitch가 없다. `/imu`가 `timeout` 넘게 끊기면 경사로 본다.
- 회전: 출력 `w`가 아니라 참조 헤딩 오차 `|h|` — `w`를 쓰면 v_cap ↔ w가 서로 흔든다.
- 근접: 로봇 프레임 전방 반평면(x ≥ 0)의 점유 셀까지 유클리드 최근접 거리. 참조 헤딩 통로 안에서 재면 `pick_heading`이 빈 통로만 골라 감속이 안 걸린다.
- `v_cap`은 `plan_mpc`·`goal_to_cmd`의 `v_max` 자리로 들어간다. 막힘(`h is None`)이면 지금 경로 그대로. `v_slow > v_max`는 `v_max`로 자른다.
- 파라미터(기본): `speed_schedule` false · `v_slow` 0.5 · `slope_enter_deg` 4.0 · `slope_exit_deg` 2.5 · `turn_lo_deg` 15 · `turn_hi_deg` 45 · `near_lo` 0.55 · `near_hi` 0.75. 매 틱 읽으므로 `ros2 param set`이 바로 먹는다.
- 런치 인자: `v_max`(0.5)·`speed_schedule`(false) — `mpc_controller.launch.py`·`full_system.launch.py` 둘 다.
- 로그: 10 s 계산 시간 줄 끝에 `속도 상한 비율 평지 a% 경사 b% 회전 c% 근접 d%`(꺼져 있으면 안 붙는다).

```bash
ros2 launch simulation full_system.launch.py gui:=false inspection:=false gas_safety:=false world:=unity_plant locomotion:=legged traversability:=true v_max:=0.8 speed_schedule:=true
```

실측(unity_plant 1랩, legged + mpc + traversability, 2026-11-29):

| 조건 | 결과 (lap_sim — 시뮬 시간) |
|---|---|
| 고정 `v_max` 0.5 | 1/1, 369.0 s, 전도 0 (헤드리스) |
| 고정 `v_max` 0.65 | 3/3, 297.0·296.0·298.5 s, 전도 0·이탈 0 (Unity CLI, RTF 약 0.21) |
| 고정 `v_max` 0.8 | 0/3 — 경사로 북쪽 가장자리 이탈·전도, 위층 기계 0.2 m 틈 끼임 (헤드리스) |
| **schedule 0.8 / `v_slow` 0.5** | **헤드리스 3/3 278.0·277.0·275.5 s, Unity CLI 3/3 272.5·273.0·272.5 s**, 전도 0·이탈 0, 막힘 1~3. 상한 비율 평지 57~61%·경사 8~9%·회전 13%·근접 18~22% |
| schedule 0.8 / `v_slow` 0.65 | 헤드리스 5회 중 무사고 3(262.0~267.5 s). 나머지는 경사로 입구 x 8에서 전도 1회(뒤집힘 뒤 회복), 같은 곳에서 회전 갇힘으로 timeout 1회. 무사고 3회 중 1회도 최대 기울기 49° — 기각 |

`v_slow`가 경사 감속값이기도 하다. 추정 원인: 감속은 기울기가 4°를 넘은 뒤에 걸리므로(경사로 선행 감속은 범위 밖), 입구에서 0.8 → 0.65로는 덜 줄어 불안정하다. 갇힘 1회는 궤적 기록이 없어 원인 미확인. 회귀: 기본(schedule 끔) corridor 176.6 s·막힘 0, 비율 로그 없음.

## 다리 애니메이션 (`leg_animation_node`)

시각 효과 전용. 몸체 이동은 VelocityControl이 하고 다리는 추진에 기여하지 않는다. `/cmd_vel` 속도(`|v| + turn_weight·|w|`)에 비례한 트롯 사인파를 50 Hz로 발행 → `model.sdf`의 `JointPositionController` 4개(대각 쌍 A=FL·RR, B=FR·RL × thigh/calf)가 추종. hip 관절은 스프링에 둠. 토픽 `/leg_animation/{thigh,calf}_{a,b}`(Float64). 끄기: 런치 인자 `leg_animation:=false`.

파라미터: `amp_thigh` 0.3 · `amp_calf` 0.5 · `stride_hz_per_mps` 4.0 · `stride_hz_max` 2.5 · `speed_full` 0.15 · `turn_weight` 0.3 · `cmd_timeout` 0.5

## 다리 구동 go2 — trot 보행 (`legged.launch.py`, 옵트인)

CoM·접지력 MPC(C안)로 가는 첫 단계. **기본 구동과 별개**: `full_system.launch.py`는 그대로 VelocityControl + mpc이고, 이 런치는 다리로 서는 go2만 띄우고 `/cmd_vel` (v, w)를 다리로 따라간다. 전체 스택과 같이 띄우려면 `full_system.launch.py locomotion:=legged` — 월드·모델만 변환본으로 바뀌고 elevation_map·mpc·patrol·fall_recovery는 수정 없이 그대로 돈다(corridor 195.0 s·factory 197.6 s 완주·막힘 0, 기본 구동 대비 약 +15%. 강제 전도 회복 2.4 s). 기본값 `velocity`는 현행 그대로.

```bash
ros2 launch mpc_controller legged.launch.py                        # 기립, /cmd_vel (v, w)를 trot으로 추종
ros2 launch mpc_controller legged.launch.py gui:=false trot:=true  # 헤드리스, /cmd_vel 없이도 제자리 trot
ros2 launch simulation full_system.launch.py locomotion:=legged    # 전체 스택을 다리 구동으로(순찰)
```

- 모델은 복사본이 아니라 **런치 시 `simulation/models/go2/model.sdf`를 변환**(`legged_model.py`): VelocityControl 제거, 관절별 `JointPositionController` 12개, 다리 마찰 `mu`, 관절 스프링 제거. 원본 구조가 바뀌면 `legged 변환 실패[…]`로 런치가 멈춘다 → 메시지의 단계를 보고 `legged_model.py`를 맞출 것.
- 다중 `<joint_name>` 컨트롤러는 첫 관절만 피드백한다(묶으면 전도) → 관절마다 하나.
- `gait_node`: 곧은 다리 → 명목 자세(`d_nominal` 0.25) 2 s 램프 후 대각 쌍(FL·RR / FR·RL) trot. `/cmd_vel` (v, w)를 0.3 s로 평활해, 지지 발을 뒤로 쓸어 전진하고 좌우 보폭 차이로 회전한다. **개루프**(균형·속도 피드백 없음) — 남는 추종 오차는 위층이 odom으로 닫는다. 토픽 `/legged/<joint>`(Float64) × 12.
- 보정 손잡이: `turn_arm` 0.38(회전 — 기하 0.14로는 앞뒤 발 횡마찰에 42%만 돈다. 2 Hz에선 0.33, 3 Hz에선 0.38이 맞았다), `v_gain` 1.0(전진), `x_max` 0.10(반보폭 한계). `mu`·`p_gain`·`stride_hz`가 바뀌면 다시 맞출 것.
- 런치 인자: `world` · `gui` · `trot` · `mu` 0.8 · `p_gain` 120 · `d_gain` 2.0. 노드 파라미터: `d_nominal` · `lift` · `stride_hz` 3.0 · `duty` 0.5 · `standup_s` 2.0 · `cmd_timeout` 0.5 · `force_trot` · `turn_arm` · `v_gain` · `x_max`.
- 실측(corridor 헤드리스 10 s, `stride_hz` 3.0·`turn_arm` 0.38): (v 0.3, w 0) → 0.267 m/s · (0, 0.5) → 0.502 rad/s · (0.5, 1.0) → 0.426 m/s·0.866 rad/s · 후진 (−0.2, 0) → −0.199 m/s, 기울기 최대 2.0°. 제자리 trot 기울기 0.8°·발 이격 3.4~3.6 cm. `/cmd_vel` 없으면 기립, 발행이 끊기면 기립으로 복귀.
- **맥 GUI는 일시정지로 시작한다**(로봇이 z 0.4 공중에 멈춰 있고 `trot_metrics.py`가 lift 0으로 FAIL) → 창 좌하단 ▶를 누르거나 `gz service -s /world/<world>/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 3000 --req 'pause: false'`. 헤드리스는 해당 없음. `gait_node`는 sim time 기준이라 ▶ 누른 시점부터 기립 램프가 시작된다. corridor는 벽이 로봇을 가리므로 Entity Tree에서 벽 우클릭 → View → Transparent.

## 힘 제어 기립 (`balance.launch.py`, 옵트인)

CoM·접지력 QP(C안 ①~③: 상태 입력·다리 기구학·힘 제어 기립)로 서는 것. `legged.launch.py`(위치 PD·개루프 trot)와는 별개 런치이고, 지평 MPC(SRB, trot·경사 대응, ④)는 아래 `walk.launch.py`. `full_system` 통합 안 함.

```bash
ros2 launch mpc_controller balance.launch.py                       # 평지 QP 주도 기립
ros2 launch mpc_controller balance.launch.py gui:=false             # 헤드리스
ros2 launch mpc_controller balance.launch.py ramp_deg:=15           # 15° 경사판 위 기립
ros2 launch mpc_controller balance.launch.py qp:=false               # QP 끄고 관절 PD만(기동 게인 고정, 스파이크 기준선)
ros2 launch mpc_controller balance.launch.py pitch_offset:=0.0873    # 자세 목표 오프셋(rad)
```

- 의존성 `osqp`는 `package.xml`에 선언하지 않음(옵트인) — `conda install -n ros_env -c conda-forge osqp`. 없으면 import 시 설치법을 담은 오류로 종료.
- 프레임 규약(전부 스펙 §3.0과 동일):

| 기호 | 프레임 | 의미 |
|---|---|---|
| q, q̇ | 관절 | `/joint_states` 12개 |
| `foot_pos(leg, q)` | B | 발 **구 중심**(calf 원점 기준), 몸체 원점 기준 |
| J | B | 구 중심 속도 = J·q̇ |
| R = R_GB | B→G | Rz(−ψ)·R_WB(IMU 자세, yaw 제거) |
| n, t₁, t₂ | G | 지형 법선·마찰콘 접선 기저 |
| 접촉점 p_i | G | R·`foot_pos` − r·n (구 중심 − 반지름×법선) |
| f_i | G | 지면이 발에 주는 힘 |
| τ | 관절 | −Jᵀ(Rᵀf) + PD |

- 파라미터(보정 손잡이): `mass` 13.2 · `inertia` diag(0.22, 0.48, 0.58) · `com_offset` (0, 0, −0.04) · `height` **0.295**(법선 방향 목표 CoM 높이 = `Q_NOM` (0, 0.407, −1.2) 자세값) · `com_shift` 1.0 · `kp_pos` (50,50,100)·`kd_pos` (5,5,10) · `kp_rot` (100,100,50)·`kd_rot` (5,5,5) · `mu` 0.5 · `f_min` 2 N·`f_max` 120 N · 가중치 diag(1,1,2, 10,10,5) · `alpha` 1e-3·`beta` 1e-2 · `start_delay` 3 s.
- 기동 순서(첫 `/joint_states` 이후 sim 시간 기준): 0~2 s 관절 PD 램프(Kp 120·Kd 2, q를 곧은 다리→`q_nom`으로 선형 램프) → 2~3 s smoothstep 블렌딩(Kp 120→0·Kd 2→1로, QP는 t≥2부터 계산) → t≥3 QP 주도(Kp 0·Kd 1, 감쇠만 — 관절 배치는 접지 발·몸체 자세가 결정).
- hold(안전) 후퇴: QP 실패가 50 ms 넘게 지속, 기울기 > 45°, 또는 IMU·관절 콜백이 0.1 s 이상 끊기면 `hold` 모드로 전환 — Kp 120 PD로 `q_nom` 고정(래치, 불연속 허용). 추정→QP→τ_ff 경로는 통째로 try/except로 감싸 예외 시 `f=None`으로 처리(경고 로그, throttle 1 s) — nan·솔버 예외가 executor를 죽이지 않고 기존 supervisor 경로로 hold에 들어간다.
- 실측 명령: `log/balance_one.sh <태그> <metrics 인자...> -- [launch 인자...]`(로컬 스크립트, gitignore 대상 — 레포에 없음; `-- ramp_deg:=15` 등 런치 인자 전달). 내부에서 `scripts/balance_metrics.py --world <w> --log log/balance_<태그>.log`를 호출하며, 지원 플래그는 `--duration`(기본 15) · `--push N S`(2 s 시점에 +y N을 S s 인가 후 clear) · `--expect-pitch D`(경사 판정, 법선/접선 힘 합 밴드 포함). 노드가 1 Hz로 남기는 status 로그는 `mode`·`qp_ms`(평균/p99)·`fail`·`sat`·`sum_fz`·`sum_fn`·`sum_ft`·`calf_min`(가장 굽은 calf 관절 각, rad — 하드스톱은 −1.57)·`tilt`를 담는다.

실측(corridor 헤드리스):

| 기준 | 시험 | 결과 | 판정 |
|---|---|---|---|
| 1 | 평지 기립 | z_mean 0.337·z_std 0.00 mm·기울기 0.10°·Σf_z 126.7 N(mg 129.4, −2%)·QP 0.08 ms 평균/0.11 ms p99·fail 0·sat 0·calf_min −1.18(한계 여유 0.39 rad) | PASS |
| 2 | +y 20 N × 0.5 s 밀기 | 최대 기울기 2.22°·xy 이탈 3.4 cm·클리어 후 복귀 <1 s·발 미끄러짐 0.3 cm | PASS |
| 3 | 경사 15° 기립 | pitch −15.48°(오차 0.5°)·미끄러짐 0 cm·Σnᵀf 121.4 N(필요 124.9, −2.8%)·\|Σtᵀf\| 34.5 N(필요 33.5, +3%)·calf_min −1.05 | PASS |
| 4 | 경사 위 `pitch_offset` ±5° | +5°(코 내림) → −10.30°(목표 −10)·sat 0·calf_min −1.18; −5° → −20.53°(목표 −20)·sat 0 | PASS |
| 5 | QP·토크 시간 | 평균 0.08 ms·p99 0.1 ms | PASS |
| 6 | 회귀 | pytest 107 전부 통과, `walk_one.sh 0.3 0` → 0.268 m/s(HEAD와 동률), `legged_model` 기본 출력 HEAD와 문자열 동일 | PASS |

**미해결 이슈(백로그):** 없음(기준 1~6 전부 PASS). 함정만 둘 — ① `gz topic -p`는 부하 중 간헐적으로 미전달(rc 0)이라 `--push` 반응이 0이면 재실행; **persistent 렌치는 발행마다 누적**되니 2회 발행하면 안 됨(40 N이면 전도). ② IMU는 초기 자세 기준이라 스폰이 수평이어야 함.

**해결 이력(2026-09-22):** ① "토크→힘 14% 손실"·무릎 하드스톱의 원인은 SDF 관절 `<damping>1.0` — gz-sim 8.6/DART가 정지 상태에도 calf에 ≈1.05 N·m를 먹어 τ=−Jᵀf가 30% 부족했다(접촉 센서로 발 반력 31.2 N = mg/4 정상 확인) → `balance.launch.py`는 변환본 관절 damping 0(`make_legged_model(damping=0.0)`, 감쇠는 노드 Kd_j). `legged.launch.py`·trot(gz 위치 PD)는 원본 1.0 유지 → [[DT-작업노트-2026-09-22-C안-무릎-하드스톱-스파이크]]. ② 접촉 자코비안에 −r·n 항(`leg_kinematics.contact_jacobian`) — 경사 접선력 명령 40.0 → 34.5 N. ③ 기립 자세 `Q_NOM` calf −1.35 → −1.2(thigh 0.407, CoM 높이 0.295) — pitch +5° 명령의 포화 해소.

**맥 노트:** `gz sim -s -r`가 아니라 일시정지로 시작하고, 노드가 `start_delay`(3 s) 뒤 `gz service`로 재개한다. GUI는 `legged.launch.py`와 같이 서버·창 분리 기동. IMU orientation은 **초기 자세 기준**(월드 기준 아님) — 스폰이 수평(roll=pitch=0)이어야 하며 현재 corridor의 go2 스폰은 이를 만족한다.

## 지평 MPC 보행 (`walk.launch.py`, 옵트인)

C안 ④: `/cmd_vel` (v, w)를 **SRB 지평 MPC**(Cheetah-3 볼록 MPC, 13상태·condensed, 발 힘 12×N, N 10·dt 0.03 s, osqp) + trot으로 실현하는 `walk_node`. `balance.launch.py`와 같은 변환본(힘 제어·구형 발·damping 0)을 쓰고, `balance_node`·`gait_node`·공용 런치는 불변. `full_system` 통합·경사 보행은 ⑤.

```bash
ros2 launch mpc_controller walk.launch.py                    # 기립(지평 MPC) → /cmd_vel 오면 trot
ros2 launch mpc_controller walk.launch.py gui:=false          # 헤드리스
ros2 launch mpc_controller walk.launch.py slope_deg:=15       # 스폰 앞 2 m 오르막·평지·내리막(15° 완주, 20°는 불안정 — 아래 미해결 1)
ros2 launch mpc_controller legged.launch.py slope_deg:=15     # 대조군: 개루프 gait_node 같은 경사
```

- 구조: `srb_mpc.py`(SRB 동역학·이산화·condensing·QP) · `gait.py`(위상·스케줄·Raibert 착지·스윙 궤적) · `body_estimate.FootMemory`(trot 2발 접촉에서도 최근 착지점 4개로 지형 평면) · `walk_node.py`(200 Hz 추정·50 Hz MPC·200 Hz 관절 명령). 지지 발 τ = −Jᵀf(접촉 자코비안), 스윙 발은 IK + 관절 PD.
- 토크 루프 분리: 토크는 별도 프로세스 `joint_servo`(1 kHz, τ = kp(q_des−q) − kd·q̇ + τ_ff, 명령 50 ms 끊기면 기립 PD)가 낸다. `walk_node`는 `/walk/joint_cmd`(49개: t, q_des·kp·kd·τ_ff ×12)를 200 Hz로 보낸다(⑤-3). 서보 없이는 토크가 없다.
- 모드: `standup`(0~2 s PD 램프) → `blend` → `stand`(MPC, 4발) → `walk`(명령 있을 때 gait 활성, 끊기면 정지 전이) → `hold`(QP 실패 50 ms·기울기 45°·IMU/관절 0.1 s·IK 실패 20틱, 래치).
- 런치 인자: `world` · `gui` · `mu` 0.8 · `slope_deg`·`slope_len` 3.0 · `ramp_deg` · `payload_kg` 0.0·`payload_xyz` `0,0,0`(Gazebo `base_link`에 점질량 짐 합성, 제어기 모델은 13.2 kg 그대로 두는 미지 하중·CoM 변화 실측용) · 튜닝용 `stride_hz` 3.0 · `lift` 0.025 · `k_raibert` 0.03 · `v_gain` 1.12 · `q_weights`·`q_weights_walk`(13개 쉼표) · `alpha` · `height`·`height_walk` · `contact_source` sensor(기본)|kinematic · `contact_sensors`(kinematic 판정에서 센서만 붙여 계측) · `touch_h` 0.008(kinematic 판정 높이) · `swing_knee_min` 0.7(스윙 목표 무릎 최소 굽힘 rad) · `real_time_factor` 1.0(<1이면 시뮬을 느리게 — 실측용, `walk_metrics --rtf`를 같은 값으로). · `step_anchor` false(밟은 자리 기록 착지 보정·경사 추종 발 기억 — 옵트인 실험, 이득 근거 없음)
- walk status 진단 필드: `servo_gap_ms`(서보 루프 간격 p50/p99/최대, 벽시계) · `servo_stale`(명령 끊김 횟수) · `servo_reject` · `servo_lat_ms`(명령 지연 p99, sim) — `sat`은 서보 값 · `late`(지지 시작 30 ms 후 센서 미접촉 횟수) · `anchor_hit`(기록 높이 사용 비율, step_anchor 켰을 때) · `land_err_mm`(센서 착지 순간 실제−목표 높이 med/p10/p90/n). `walk_metrics --slope` 출력의 `y_drift`는 코스 안 진입 y 대비 최대 횡 이탈(기준 3·5), `y_max`는 정보용(캡처 전체 절대 y).
- 실측 확정 튜닝(스펙 기본값에서 바뀐 것): `height`·`height_walk` 0.30(0.32는 서 있으면 다리 도달 93%라 좌굴하고, 보행 중엔 몸체가 7 mm 더 떠 착지가 17 ms 늦음) · `lift` 0.025 · `step_max` 0.08 · `v_gain` 1.12(MPC 추종이 89%로 일관) · Q 정지 p_xy 20·v_xy 0.5(밀기 반응), 보행 v_xy 8·p_z 50 · 속도 추정 = `/odom` twist(v_z는 정지 시 다리 오도메트리 저역통과, 보행 시 0) · 지형 법선 저역통과 0.3 s · 스윙은 s 0.85에 착지 후 1 cm 밀기 · 조기 착지만 판정(기본은 발 contact 센서 — 운동학 판정은 발 높이 추정이 10 ms에 4 cm 튀는 것에 속아 공중 발에 힘을 줌) · MPC k=0 접촉 = 실제, 접촉 변화 시 즉시 MPC.

실측(corridor 헤드리스, `log/walk_run.sh <태그> walk_metrics.py <인자> -- [런치 인자]`, 로컬 스크립트):

| 기준 | 시험 | 결과 | 판정 |
|---|---|---|---|
| 1 | 평지 (v,w) 15 s | (0.3,0) → 0.314 m/s · (0,0.5) → 0.476 rad/s · (0.5,1.0) → 0.508/0.963 · (−0.2,0) → −0.201(후진은 8 s — 15 s면 서쪽 벽에 닿아 −0.14), 기울기 ≤2.4°, z_std <1 cm. 2026-10-04 기본값(센서·높이 0.30·무릎 여유 0.7): 0.291 · 0.476 · 0.484/0.964 · −0.206, 기울기 ≤0.9°, 포화 ≤31 | PASS(오차 <5%) |
| — | 기립 40 s · 밀기 +y 20 N×0.5 s | z_std 0.00 mm·기울기 0.05° · 밀기 기울기 1.1°·이탈 2.7 cm(balance 2.2°/3.4 cm) | PASS |
| 2 | 위층 `/cmd_vel` 재생 | 60 s 전체는 개루프 재생이 corridor 장애물에 부딪힘 → 20 s 창(`--replay-window 40 20`, 직진→회전→복합, 녹화 v×0.8). 센서 판정·높이 0.30에서 10회 전도 0, rms_v 0.013·rms_w 0.006·종점 오차 4%, 포화 ≤50은 7/10. 무릎 여유 0.7 추가 후 5회 중 4회 PASS(rms_v 0.008·종점 1.7%·포화 ≤32), 1회 전도(미해결 6) | PASS 4/5 |
| 3·4·5 | 경사 15°·20° (RTF 0.5) | 15°: 완주 3/3(유효 3회), 내리막 최대 기울기 17.6·20.2·17.2°, 횡 드리프트 0.30·1.00·0.11 m. 20°: 완주 1/2(완주한 1회도 완주 후 hold), 오르막 0.29 m/s, 내리막 26.8°. 입구 전도는 10-04 평지 수정 후 재현 안 됨 | 15° 4·5 대체로 PASS, 20° 3 FAIL |
| 6 | 계산 | MPC 평균 1.6~2.1 ms·p99 ≈2 ms(GUI 부하 7 ms) | PASS |
| 7 | 회귀 | pytest 162, balance 기립 동률(z_std 0.01 mm·drift 0.1 cm), `legged.launch.py` 불변 | PASS |
| 1 (⑤-3 후) | 평지 (0.3,0) 15 s, RTF 0.5, `joint_servo` 분리, GUI·Unity 없음(load 2~3), 3회(2026-11-27) | 3/3 전도 0, v 0.291(오차 3.1~3.2%), 서보 끊김 0, 서보 간격 p99 최대 3.1·4.1·3.5 ms, QP p99 6.3~6.7 ms. 1회는 기울기 15.4°·포화 80(나머지 0.55·0.66°·포화 0). Unity HDRP Play를 같이 돌리면(load 14) RTF 0.5 기동 중 전도, RTF 0.25에선 서서 v 0.3으로 2.5 m | 2/3 PASS |

- **기준 2 지표(2026-09-28 재정의)**: `walk_metrics --replay`는 보폭 창(1/stride_hz = 0.33 s) 평균 속도로 RMS를 잰다. 명령이 바뀐 뒤 0.5 s 안에 걸친 창은 가속 구간이라 제외(`n_win` = 채점 창 수). 틱별 포즈 미분은 trot 흔들림이 그대로 들어가 v 0.3 일정 명령에서도 rms_v 0.071이 나와 0.05 기준에 원리적으로 못 미쳤다.

**걷는 중 외란·모르는 짐 실측**(2026-11-29, corridor 헤드리스, RTF 0.5, `--cmd 0.3 0 15`, 배치 `log/walk_disturb.sh` 25회 + FAIL 조건 재실측 `log/walk_disturb_rerun.sh` 18회):
- `--push N S [T]` 판정: 공통 판정 ∧ 전체 최대 기울기 `tilt_all < 10°` ∧ 해제 2 s 뒤 속도 오차 `err_v_after < 10%`(밀기 기본 `T` 5 s, `S` 0.5 s).
- 환경 무효 기준: 스윙 발 튐 진단(`hjump`)의 `walk_node` `/joint_states` 벽시계 간격 `jgap > 10 ms`는 머신 부하(타 세션 Docker·빌드 병행)에 따른 콜백 정체로 분리 표시한다(유효 PASS 회차는 `0~5.4 ms`).

| +y 밀기 (충격량) | 유효 PASS (원시) | 최대 기울기 `tilt_all` | 횡 이탈 `y_exc` | 밀기 2 s 뒤 속도 오차 | 비고 (`jgap > 10 ms` 환경 무효) |
|---|---|---|---|---|---|
| 0 N (기준선) | **4/4** (4/6) | 0.53~0.64° | 0.004~0.012 m | 3.0~3.2% | 1차 #2·#3 `jgap` 14.3·14.9 ms — 밀지 않았는데 기울기 16.2°·전도 |
| 20 N (10 N·s) | **4/5** (5/6) | 3.80~4.33° | 0.18~0.19 m | 3.0~3.2% | 유효 FAIL 1차 #1: `jgap` 4.9 ms인데 QP p99 12.0 ms(자세는 기울기 3.7°·오차 3.2%로 정상). 재실측 #1 `jgap` 15.4 ms(무효, 판정은 PASS) |
| 30 N (15 N·s) | **3/3** (3/3) | 4.29~6.16° | 0.27~0.28 m | 3.0~3.2% | — |
| 40 N (20 N·s) | **5/5** (5/6) | 5.27~7.09° | 0.41~0.44 m | 3.1~3.3% | 1차 #3 `jgap` 29.6 ms(기울기 35.6°, 전도 없음) |

| 제어기가 모르는 짐 (`mass` 13.2 kg 고정) | 유효 PASS (원시) | 속도 `v_meas` (오차) | 최대 기울기 | 높이 `z_mean` (`Σf_z`) | 비고 (`jgap > 10 ms` 환경 무효) |
|---|---|---|---|---|---|
| 없음 (기준) | **1/1** (1/1) | 0.291 m/s (3.1%) | 0.64° | 0.360 m (97.4 N) | — |
| +1 kg (+7.6%) | **3/3** (3/6) | 0.285~0.286 m/s (4.7~4.9%) | 0.82~0.89° | 0.358 m (96~99 N) | 1차 #2·#3 `jgap` 227·62 ms(기울기 11.7°, `servo_stale`), 재실측 #1 50.3 ms(기울기 9.26°) |
| +2 kg (+15.2%) | **3/3** (3/3) | 0.285 m/s (4.9~5.1%) | 0.99~1.03° | 0.349~0.350 m (109~117 N) | — |
| +3 kg (+22.7%) | **4/4** (4/6) | 0.285~0.286 m/s (4.5~4.9%) | 0.93~0.98° | 0.341~0.342 m (126~130 N) | 1차 #3 `jgap` 203 ms → 전도, 재실측 #2 57.2 ms·QP p99 22.0 ms(전도 0) |
| +2 kg, 앞 0.1 m (`0.1,0,0`) | **4/5** (4/6) | 0.303 m/s (0.9~1.1%) | 2.64~2.83° | 0.352 m (111~112 N) | 유효 FAIL 1차 #1: `jgap` 0인데 `sat` 172(기준 50, 기울기 2.74°·전도 없음). 재실측 #3 `jgap` 21.0 ms·QP p99 21.6 ms → hold·전도 |

- **유효 31/33 PASS**(원시 32/43: 밀기 17/21, 짐 15/22). 1차 25회 + FAIL 조건 재실측 18회를 모두 센 값이다. 무효 FAIL 9건은 `jgap` 14~227 ms 스파이크와 같이 났다(1차 실측 중 다른 세션 Docker 기동, 재실측은 Docker 0개·부하 3.2~8.0). 유효 FAIL 2건은 부하로 설명되지 않는다: 20 N의 QP 지연, 앞쪽 오프셋의 서보 포화.
- **물리 경향**: 밀기는 40 N(20 N·s)까지 전도 없이 버티며 해제 2 s 뒤 전진 속도 오차가 힘과 무관하게 3.0~3.3%로 복귀한다(헤딩 루프 없는 `--cmd`라 횡 위치는 복원하지 않음). 모르는 중앙 짐은 kg당 약 6 mm 가라앉고(`0.360 → 0.341 m`) 속도 오차가 3% → 5%로 는다. status 마지막 줄 `Σf_z`는 `97 → 130 N`. 앞쪽 0.1 m 오프셋(+2 kg, 합성 CoM +2.5 cm)은 기울기가 약 2.7°로 커지고 전진 속도가 0.285 → 0.303 m/s(오차 0.9~1.1%)로 올라간다.

**미해결(백로그):**
1. **경사 20°·실측 신뢰도**: 입구 전도는 10-04 수정(센서 접지·높이 0.30·무릎 여유·큐 깊이 1)으로 재현 안 됨. 20°는 완주해도 내리막 기울기 25~27°·횡 드리프트 0.4~0.8 m, 전도도 남음. 실측이 저부하에서도 IMU 끊김(0.7~2.8 s)·QP p99 수십~수백 ms로 흔들려 원인 분리 불가 → 토크 루프 분리(⑤-3) 후 재평가. ⑤-1 `step_anchor`(밟은 자리 기록)는 옵트인, 이득 근거 없음 — vault `DT-작업노트-2026-10-12-C안-경사-보행-구현`.
2. **보행 전도율**: 2026-10-01 원인 규명 — 보행 높이 0.32에서 착지가 스케줄보다 17 ms 늦고(발 contact 센서 실측, status `td_ms`), 운동학 조기 착지 판정이 공중 발(0~8 mm)이나 발 높이 추정 튐을 착지로 받아 힘을 배정. 높이 0.30 + 센서 판정으로 재생 10/10 무전도(이전 기본 구성 3/7·1/5 전도). 머신 부하(MPC p99 >5 ms)에선 여전히 전도 가능.
3. **기동 레이스**: 드물게 기동 직후 `qp 0·active 0`으로 hold(재기동하면 정상).
5. (해소, 2026-10-04) **센서 판정의 펴진 다리 고착** — 늦은 발이 '1 cm 누르기' 목표를 도달 한계까지 따라가 다리가 펴진 채 착지, 몸체가 3.6 cm 높게 고착되고 MPC Σf_z ≈ mg/2였음. 스윙 목표 무릎 최소 굽힘 `swing_knee_min` 0.7 rad(정상 높이에선 스윙 목표가 −0.90까지라 무영향)로 몸체 0.378 → 0.360, Σf_z 65 → 96 N, 착지 지연 16 → 3 ms. 아직 목표보다 1.8 cm 높고 Σf_z < mg — 남은 받침 하중은 미해결.
6. **스윙 발 튐**(2026-10-04 원인 규명): 목표 변화 없이 스윙 발이 5 ms에 7~9 mm 오르내림 = 스윙 관절 PD 진동(PD 요구 토크 100+ N·m). ① `/joint_states` 구독 깊이 10이라 MPC 풀이 동안 쌓인 메시지를 하나씩 처리해 낡은 상태(4~6 ms)로 PD → 깊이 1로 해소(관절 지연 p99 3 → 1 ms). ② 부하 시 MPC와 1 kHz 토크 루프가 Python 한 스레드에서 같이 굶어 토크 갱신이 수십 ms 끊김(바쁜 루프 3개: 콜백 간격 p90 17.6 ms·최대 41 ms, 재생 3/3 전도). **실측은 `real_time_factor:=0.5`로**: 같은 부하에서 3/3 무전도·튐 0~5회. 무부하에서도 가끔 노드가 수십 ms 멈춰(콜백 간격 최대 82 ms 벽시계) 비틀거림(재생 1/3). 근본 대응은 토크 루프 분리(별도 스레드·프로세스) — ⑤/실기 이식 때.
4. (해소) "후진 회귀"는 측정 조건 탓 — 15 s 후진은 스폰에서 서쪽 벽(약 2.2 m)에 닿는다. 8 s로 재면 −0.206·−0.208(2026-10-01, 센서 판정·높이 0.30).

**함정:** 맥이 잠들면 IMU가 끊겨 hold → 배치는 깨어 있을 때만. GUI 카메라는 `gz service -s /gui/move_to --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --req 'data: "go2"'` 반복만 로봇을 잡는다(follow는 벽).

## 보행 모드 전환 — Trot·Crawl (`walk.launch.py gait_mode`, 옵트인)

```bash
ros2 launch mpc_controller walk.launch.py gait_mode:=crawl                          # 고정 crawl
ros2 launch mpc_controller walk.launch.py gait_mode:=auto slope_deg:=15             # 경사 OR 저속이면 crawl
ros2 launch mpc_controller walk.launch.py gait_mode:=auto gait_slope_dir:=down slope_deg:=20   # 내리막만 crawl, 오르막 trot
MODE=walk WALK_ARGS="gait_mode:=auto gait_slope_dir:=down" bash unity/tools/start_gazebo_mirror.sh   # Unity 미러
```

- **crawl**: 3발 지지 lateral-sequence walk — 스윙 순서 RL → FL → RR → FR(위상 오프셋 FL 0.5·FR 0.0·RL 0.75·RR 0.25), duty 0.75. 주파수 `crawl_hz` 1.5는 스윙 시간을 trot(3 Hz·duty 0.5)과 같은 167 ms로 맞춘 값이다 — 3 Hz면 83 ms라 관절 PD가 못 따라간다. MPC 접촉 스케줄·Raibert 착지·스윙은 현재 모드의 위상·duty를 그대로 쓴다.
- **전환 방식**: 정지 중 요청은 바로, 보행 중 요청은 현재 모드의 다음 착지 경계(trot 0·0.5, crawl 1/4)까지 보류한다. 경계에서는 방금 착지한 발이 다시 들리기까지 남은 지지가 가장 긴 새 모드 경계 위상으로 들어간다(`gait.enter_phase`: trot 0 → crawl 0.75, trot 0.5 → crawl 0.25). 보류 중인 전환은 `Gait.schedule`이 지평 안에서 미리 반영한다. crawl이 켜졌거나 보류 중이면 목표 선속도를 `crawl_v_max`로 자른다.
- **auto 판정**(`gait.auto_flags`·`slope_signal`, 순수 함수): 경사 플래그 = 경사 신호 > 6.0°에서 켜고 < 3.5°에서 끈다. 경사 신호는 `any`면 max(저역통과 지형 법선 각, 몸체 기울기), `down`이면 진행 방향 내리막 각(법선 atan2(n_x, n_z)·몸체 pitch × 진행 부호)이라 오르막은 trot이다. 저속 플래그 = max(|v|, 0.4|w|) < 0.15에서 켜고 > 0.22에서 끈다 — 입력은 명령 신선도·기동 검사 뒤, 상한·0.3 s 램프 전의 원시 명령이고 명령 0이면 플래그를 유지한다(출발·정지 램프마다 저속을 스치지 않게). crawl = 경사 OR 저속.
- 런치 인자: `gait_mode` trot · `gait_slope_dir` any · `duty` 0.5 · `crawl_hz` 1.5 · `crawl_duty` 0.75([0.75, 1)만) · `crawl_v_max` 0.20 · `gait_slope_enter_deg` 6.0 · `gait_slope_exit_deg` 3.5 · `gait_slow_enter` 0.15 · `gait_slow_exit` 0.22. status 줄 끝에 `gait=<모드> gait_sw=<전환 수>`, 전환마다 `gait trot→crawl …` info 1줄. 전도 재개(`_resume`)도 같은 설정으로 Gait를 다시 만든다.

**실측**(2026-11-29, Docker `doosan-quadruped:local` Linux arm64·8 CPU, RTF 0.5, corridor, 조건마다 3회, 로컬 스크립트 `log/crawl/`). macOS 네이티브 표와 조건이 달라 같은 컨테이너의 trot 기준선과만 비교한다. 다른 Gazebo 컨테이너 실측과 시간이 겹친 10회는 단독 재실측으로 바꿨다(겹친 경사 회차 전도 3/4, 단독 0/9). 경사 명령 `--cmd 0.3 0 S --slope deg 3.0`(S: trot 40·auto 55·crawl 70·down 48 s — crawl 실속도가 상한의 84~87 %라 완주선까지 시간이 다르다).

| 경사 | 모드 | 전도 | 오르막 v (20° 기준 ≥ 0.15) | 내리막 v_max (≤ 0.4) | 내리막 기울기 | slope 판정 통과 |
|---|---|---|---|---|---|---|
| 15° | trot | 0/3 | 0.301 | **0.411** (0.400~0.425) | 18.0° | 1/3 |
| 15° | crawl | 0/3 | 0.171 | 0.278 | 15.6° | 3/3 |
| 15° | auto (any, 전환 4) | 0/3 | 0.171 | 0.284 | 15.5° | 3/3 |
| 15° | auto down (전환 2) | 0/3 | 0.299 | 0.284 | 15.6° | 3/3 |
| 20° | trot | 0/3 | 0.301 | **0.489** (0.466~0.515) | 24.6° | 0/3 |
| 20° | crawl | 0/3 | **0.123** | 0.348 | 23.4° | 0/3 |
| 20° | auto (any) | 0/3 | **0.121** | 0.344 | 23.2° | 0/3 |
| 20° | **auto down** | 0/3 | 0.302 | 0.366 (0.334~**0.426**) | 23.7° | **2/3** |
| 20° | auto, `crawl_v_max` 0.25 / 0.30 | **3/3 / 3/3** | 0.146 / 0.118 | 0.417 / 0.650 | — | 0/3 / 0/3 |

| 평지 | 모드 | 전도 | v | 최대 기울기 | z_std | 토크 포화 |
|---|---|---|---|---|---|---|
| `--cmd 0.12 0 15` | trot | 0/3 | 0.107 | 0.43° | 2 mm | 0 |
| `--cmd 0.12 0 15` | crawl | 0/3 | 0.101 (84 %) | 0.73° | 1 mm | 3 |
| `--cmd 0.30 0 15` | trot | 0/3 | 0.290 | 0.62° | 1 mm | 91 |
| `--cmd 0.30 0 15` | crawl (0.20 상한) | 0/3 | 0.173 | 1.05° | 1 mm | 30 |
| `--replay` 0.10 ↔ 0.30 8 s씩 ×2 | auto | 0/3 | rms_v 0.014 · 종점 0.30 m / 6.4 m | — | — | 3, 전환 정확히 4 |

- 결론: crawl의 이득은 경사 내리막 과속 억제다(15° 0.41 → 0.28). 대신 crawl은 20° 오르막 0.12 m/s로 기준 3 하한(0.15)에 못 미쳐, 오르막 trot·내리막 crawl(`down`)이 20°에서 처음 오르막·내리막 기준을 같이 맞췄다(2/3). 평지 저속에선 crawl이 trot보다 안정적이지 않다. crawl 상한을 올리면 내리막 → 평지 전이에서 발 메모리 평면이 리셋되며 넘어진다.
- 머지 회귀(로드맵 3·5 main 위로 rebase 뒤): 기본 trot 평지 (0.3,0) PASS·GATE PASS(v 0.291·포화 0), down 20° PASS(오르막 0.293·내리막 0.330·전환 2). Unity 미러(`unity_plant` 12° 경사로 왕복, RTF 0.25): 오르막 trot·내리막 crawl 전환 2회, 전도 0.
- **함정**: Docker 실측 정리는 `joint_servo`까지 끈다(`_node --ros-args` 패턴에 안 걸려 회차마다 서보가 남으면 토크가 겹쳐 무효). 같은 Docker VM에서 다른 Gazebo 실측과 겹치면 경사 회차가 QP 지연으로 넘어진다 — 회차 시작·끝에 다른 컨테이너 CPU를 기록한다. Unity와 같은 맥에서 띄우면 walk 기동 중 기울기 hold로 넘어질 때가 있다(재기동하면 정상).

## 지도 기반 발 디딤 (`walk.launch.py foothold:=true`, 옵트인)

```bash
ros2 launch mpc_controller walk.launch.py foothold:=true stairs_h:=0.05 stairs_n:=3                  # 라이다 지도(기본 foothold_map:=lidar)
ros2 launch mpc_controller walk.launch.py foothold:=true calf_min:=-2.0 pipes_d:=0.06 pipes_n:=5     # 무릎 한계 대조(실기 범위 안)
ros2 launch mpc_controller walk.launch.py foothold:=true foothold_map:=oracle stairs_h:=0.05         # 코스 기하 정답 지도(비교용)
```

- **흐름**: `elevation_map foothold_map:=true`가 `/foothold_map`(odom 2.5 cm 누적 격자, elevation_map README)을 내고, `walk_node`가 이를 `foothold.CellMap`으로 받는다. 지도 높이는 발 기억 평균에 앵커해 상대 높이로만 쓴다(절대 odom z는 발 기억과 1~5 cm 어긋남). 지도가 0.5 s보다 낡으면 블라인드로 돌아간다. 스윙 s < `fh_lock_s` 0.35 동안 착지점·lift를 고르고, 이후 고정한다(직전 선택 히스테리시스).
- **착지점**(`foothold.select_foothold`): Raibert 점 주변 반경 0.12 m·2.5 cm 격자 후보 69개를 비용 순으로 도달 검사한다. 비용 항은 다음과 같다.
  - 기본점 앞뒤·좌우 거리. 좌우는 2배 — 좌우 비대칭 보폭은 yaw로 쌓인다.
  - 발 원판(반경 3 cm) 높이차: 모서리·파이프 곡면.
  - 여유 원판(6.5 cm) 높이차: 장애물 밀착.
  - **앞쪽 오름 벽 근접**: 탐침 `WALL`(앞 3~10.5 cm, 발보다 1 cm 넘게 높은 관측점, `1 − 거리/0.105` 가중). 무릎 −1.57에서 단 앞 3~6 cm에서 이륙하면 다음 스윙에 단을 넘는 후보가 없다.
  - 미관측 비율, 스윙 필요 lift, `fh_lift_cap` 초과 벌점.
  - 높이차는 관측 셀로만 계산하고 1 cm 미만은 0으로 본다. 원판 전부가 미관측이면 반경 0.25 m 안 관측 최솟값을 착지 z로 쓴다(내림 그림자).
- **도달 검사**:
  - 착지점: `reach_excess` ≤ `fh_reach_tol` 1 cm이고 IK가 풀려야 한다.
  - **계획 스윙 꼭짓점**(`fh_apex_check`): u 0.3~0.7의 5점(이미 지난 점 제외)이 그 시각 예측 몸체에서 도달 범위 [R_MIN, R_MAX] 밖으로 `fh_apex_tol` 8 mm 넘게 나가지 않는지 본다. 실제로 걸리는 쪽은 무릎 쪽 R_MIN이다. 경로 검사는 후보 `fh_apex_n` 8개까지만 한다. 경로까지 되는 후보가 없으면 착지점만 되는 첫 후보를 쓴다.
  - 후보 전원 탈락: 도달 초과가 가장 작은 후보를 쓴다(벽 제외). 그것도 없으면 기본점을 쓰고, z는 관측 높이를 [평면 외삽, 이륙 + `fh_lift_cap`]으로 자른다. 내림 tilt 30°에서 기본점이 +0.6 m 앞, 땅속 −53 mm로 잡혀 lift 110·토크 108 N·m가 나던 것이다.
- **스윙 lift**(`swing_lift`): `gait.swing_foot` 경로(현 + lift·sin πu)가 발 둘레 5점 지형을 넘는 데 필요한 lift + `fh_margin` 2 cm를 [`lift` 0.025, `fh_lift_max` 0.07]로 자른다. 미관측 경로 점은 장애물로 보지 않는다(그림자는 내림 모서리 뒤에만 생긴다). 이륙점이 미관측이면 발 기억 높이를 쓴다.
- **몸체 높이**: 4 hip 밑 지형 평균 − 발 밑 평균을 `fh_dz_max` 0.05로 자르고 τ 0.3 s로 따라간다. 미관측 hip은 반경 0.25 m 안 관측 최솟값으로 채운다. 오름 앞보기 `fh_dz_ahead` 12 mm는 hip 앞 `v·0.3 s` 지형이 더 높을 때 미리 더한다. 무릎 천장은 몸체 높이와 1:1로 움직이고, 15 mm면 같은 높이 착지 후퇴 후보의 도달 클램프가 허용치에 붙는다.
- `calf_min`을 넓히면 R_MIN 감소분만큼 `fh_lift_cap`·`fh_lift_max`가 자동으로 늘어난다. 전도 재개(`_resume`)는 고른 착지점·몸체 보정을 버린다. status 줄 끝에 `fh=이동/lift/몸체 보정 mm fh_z=앵커/hip 지형/발 기억 fh_d=… apex_miss=…`.

**실측**(2026-11-29 23:41 ~ 11-30 01:01, 네이티브 macOS, RTF 0.5, corridor 헤드리스, 조건당 3회). 회차마다 시작 1분 부하 < 5이고 다른 gz가 없을 때만 돌렸고, Unity는 껐다. 판정은 G3와 같은 `walk_metrics`다. A = 원본 calf −1.57, B = `calf_min:=-2.0`, 블라인드 B = `foothold:=false calf_min:=-2.0`. 블라인드 MPC·RL 열은 아래 G3 rough_v3 비교 회차(2026-11-28, Unity Editor 켜짐, 66회 중 30회 시작 부하 ≥ 5)다. PASS / 완주 / 전도:

| 조건 | 블라인드 MPC | 블라인드 B | 발 디딤 A | 발 디딤 B | RL rough_v3 (rough_v1) | 비고 |
|---|---|---|---|---|---|---|
| 계단 0.05 | 0/3 · 0/3 · 3 | 0/3 · 0/3 · 3 | 0/3 · **3/3** · 1 | **1/3 · 3/3** · 1 | 2/3 · 3/3 · 0 (2/3 · 3/3 · 0) | A sat 86/175/209, B 183/40/55. 전도 각 1은 완주 뒤 |
| 계단 0.08 | 0/3 · 0/3 · 3 | – | – | 0/3 · **3/3** · 0 | 0/3 · 0/3 · 1 (1/3 · 1/3 · 0) | B sat 62/130/50 — r3는 sat 50 안, 횡 드리프트 0.35 m로 FAIL. A는 lift 상한 밖 |
| 파이프 0.04 | 0/3 · 0/3 · 0 | – | **1/3** · 1/3 · 1 | **2/3 · 3/3** · 0 | 3/3 · 3/3 · 0 (0/3 · 0/3 · 0) | B FAIL 1회 sat 62·드리프트 0.40 m |
| 파이프 0.06 | 0/3 · 0/3 · 3 | – | 0/3 · 0/3 · 3 | **1/3** · 1/3 · 2 | 2/3 · 3/3 · 0 (0/3) | |
| 파이프 0.08 | 0/3 · 0/3 · 3 | – | – | 0/3 · **2/3** · 1 | 1/3 · 1/3 · 0 (0/3) | B sat 386/101/134 |
| 경사 15° | 1/3 · 3/3 · 0 | – | 0/3 · 3/3 · 0 | – | 1/3 · 3/3 · 0 | A sat 85/90/125, 드리프트 0.21/1.04/0.40 m |
| 평지 (0.3,0) 15 s | 3/3 | – | **3/3** | – | – | A v 0.290~0.291·sat 3~4, 블라인드 기본 1/1(sat 0) |

- **지도 덕분이다**: 관절 한계만 푼 블라인드 B는 계단 0.05 완주 0/3이고, 같은 한계의 발 디딤 B는 3/3이다. 원본 모델(A)만으로도 계단 0.05 완주가 블라인드 0/3에서 3/3이 되고, 파이프 0.04 PASS가 0에서 1/3이 된다.
- **RL rough_v3보다 낮은 곳**: 계단 0.05 PASS(1/3 vs 2/3), 파이프 0.04·0.06(2/3·1/3 vs 3/3·2/3). 높은 곳은 계단 0.08 완주(3/3 vs 0/3)와 파이프 0.08 완주(2/3 vs 1/3)다.
- **PASS를 막는 것**: 전도 없이 완주하고도 FAIL인 12회 중 11회가 sat > 50이다(나머지 1회는 계단 0.08 드리프트). 쌓이는 곳은 계단 0.05 A의 오름(53·183), 계단 B의 내림(오름 10 이하, 내림 32~116), 파이프 넘기, 경사 15°(85~125)다. 완주한 뒤 넘어진 2회(A·B 각 1)는 내림 sat가 170·175였다.
- **원본 무릎 한계(A)의 오름**: 몸체 0.36 m에서 hip 밑 발 구 바닥 천장이 약 54 mm다(dx 0.06이면 약 63, 0.10이면 약 80 mm). 앞발이 단 앞면을 지날 때 발은 hip 바로 밑이라, IK가 계획 꼭짓점을 잘라 실제 발이 계획보다 낮게 지나고 앞면을 스친다. lift를 37 → 67 mm로 올려도 접촉 높이는 46 → 52 mm로 거의 그대로였다. 같은 기구로 오라클 지도도 스친다. 꼭짓점 도달 검사·앞쪽 벽 탐침·몸체 앞보기로 줄였지만 계단 0.05 오름에서 3회 중 1~2회는 남는다. B는 오름 sat 3~7이다.
- **경사 15°**: 연속 경사에서는 발 원판(폭 6 cm ≈ 1.6 cm)·여유 원판(샘플 폭 12 cm ≈ 3.2 cm)·앞쪽 탐침(발 원판 앞끝 +3 cm → +10.5 cm ≈ 2.0 cm) 높이차가 불감대 1 cm를 넘는다. 그래서 모서리·벽 비용이 매 걸음 반응하는 것으로 본다(기하 계산, 분리 실험은 안 함). `foothold`는 불연속 단차·장애물용이다. 연속 경사는 지형 평면 투영과 `gait_mode:=auto`가 맡는다. 내리막 v_max는 배치 출력을 700자에서 자르는 바람에 이 회차에서 남지 않았다.
- **기각한 것**(같은 조건 3회):
  - 비용 불감대 1.5 cm: 0/3 완주.
  - 목표에서 3.5 cm 넘게 떨어진 접촉의 조기 착지 유예: 0/3. 스침은 s 0.40~0.48, 유예 전에 시작했고, 스윙을 계속하면 PD가 앞면에 발을 밀어 몸체가 밀렸다.
  - `fh_lift_max` 0.10 → 0.07은 유지했다. 못 드는 높이를 쫓던 포화만 줄고, 스침에는 효과가 없다.
- 설계(오라클 단계)·Docker 스모크는 [docs/superpowers/specs/2026-11-29-foothold-oracle-design.md](../../docs/superpowers/specs/2026-11-29-foothold-oracle-design.md).

## 모듈1 5기능 통합 (`walk.launch.py`, 1단계)

```bash
ros2 launch mpc_controller walk.launch.py gait_mode:=auto foothold:=true fall_recovery:=true fall_mode:=joint   # 발 디딤·Trot/Crawl·관절 기립 RL 동시
```

발 디딤(라이다 지도), Trot·Crawl 자동 전환, 관절 기립 전도 복구를 한 실행에서 같이 켠다. 보행 중 외란과 무게중심 변화는 같은 SRB MPC가 맡는다. 같이 켜면서 드러난 충돌 다섯 가지는 아래처럼 고쳤다. 모두 기본(각 기능 끔)에서는 동작이 그대로다.

- **연속 경사면에서 발 디딤 우회**(`foothold.slope_bypass`, auto일 때만): 몸체 창(x −0.30~+0.50·y ±0.20 m) 관측 셀에 평면을 맞춰 판정한다.
  - 켜는 조건: 평면 경사 ≥ 5°, RMS ≤ 7.5 mm, 관측 ≥ 150셀, x 폭 ≥ 0.45 m. 끄는 조건: 경사 < 3.5° 또는 RMS > 11.5 mm.
  - 우회하면 블라인드(지형 평면 투영 + crawl)로 걷는다. 게이트는 `gait_slope_dir`과 무관한 any 경사 판정이라 `down`에서도 오르막 연속 경사면에서 켜진다.
  - 계단 0.05/0.30의 이론 RMS는 1.44 cm(창 위상별 1.34~1.48 cm)라 우회하지 않는다. 라이다 계단 캡처 60스냅샷에서 0/60이었다.
- **경사 판정에서 롤 제외**(`gait.slope_signal`): any 신호를 `max(법선, |pitch_f|)`로 바꿨다. 옆 밀기 40 N의 롤 7.5°를 경사로 읽어 외란 중 crawl로 바뀌던 문제다(그때 법선 ≈ 0°, pitch 0.2~0.8°).
- **crawl 이탈 0.3 s 디바운스**(`gait_slope_exit_hold_s`): 롤을 빼자 계단 crawl 중 법선이 ~10 ms 동안 3.49°로 떨어지며 crawl→trot→crawl이 생겼다. 그래서 끌 때만 0.3 s 지연한다.
- **착지점 잠금 뒤 측방 조건부 재조정**(`walk_node._fh_lateral`):
  - 문제: 스윙 s ≥ 0.35부터 착지점을 odom 월드에 고정한다. 밀기에서는 블라인드 Raibert보다 5~14 cm 안쪽에 착지해, 발 디딤을 켠 5/5가 전도했다(블라인드 trot은 3/3 생존).
  - 발화 조건: 착지 시각 측방 오차 예측(`foothold.lateral_error`)이 2 cm를 넘거나 |vy|가 0.25 m/s를 넘을 때. 정상 보행의 최대는 1.6 cm·0.24 m/s다.
  - 동작: y만 Raibert 쪽으로 틱당 ±5 mm 옮긴다. x·z·lift는 잠근 값을 유지해 계단 단 앞 후퇴와 lift를 지킨다.
  - 가드: 관측 지형이 잠근 z와 1 cm 넘게 다르거나 착지 시각 몸체에서 닿지 못하면 그 틱은 월드 점을 유지한다.
- **기립 뒤 지도 오염 방어**: 관절 기립 재개 직후 발밑 셀이 +1 m 근처로 오염돼, 앵커 −1377 mm에서 IK가 21틱 연속 실패하고 다시 넘어졌다. 방어는 세 겹이다.
  - elevation_map이 전도 자세(> 45°)면 누적을 멈추고, 10° 미만으로 다시 서면 지도를 새로 만든다.
  - `walk_node`는 `|mean(p_mem_z − h_feet) + odom_z|`가 0.15 m를 넘으면 블라인드로 간다(`fh_anchor_tol`). 이 잔차는 고도와 무관하게 정상 ≈ 0이다.
  - `_resume`에서 지도 캐시를 비운다.
- **판정**: 전도 시험은 `walk_metrics --since-cmd`로 판정한다. cmd 시작 뒤 sat·stale·fail·ik_fail 증가분과 창 안 hold·resume만 본다. 로그 전체로 보면 기립 비용 sat ≈ 72와 전도 hold가 들어가 걸음과 무관하게 FAIL이었다.

네이티브 macOS, RTF 0.5, calf −1.57, 조건당 3회(수정 2 계단은 6회). 표는 PASS / 완주 / 전도다. 코스 회차는 crawl 상한 0.2 m/s 때문에 40 s(경사는 55 s)이고, 단독 기준선은 25 s다.

| 조건 | 1차 통합 | 수정 후(롤 제외·지도 방어·판정 창) | 수정 2(+측방 재조정·디바운스·지도 이동 0.5 m) | 단독 기준선 |
|---|---|---|---|---|
| 평지 (0.3, 0) 15 s | 1/3 · — · 0 | 0/3 · — · 0 | 1/3 · — · 0 | foothold 3/3 |
| 계단 0.05 | 1/3 · 3/3 · 0 | 1/3 · 1/3 · 2 | **3/6 · 6/6** · 1 | foothold 0/3 · 3/3 · 0 |
| 파이프 0.04 | 2/3 · 3/3 · 1 | 1/3 · 3/3 · 0 | 1/3 · 3/3 · 1 | foothold 1/3 · 1/3 · 1 |
| 경사 15° | 0/3 · 0/3(40 s) · 0 | 0/3 · **3/3**(55 s) · 0, sat 52~70 / `down` 1/3 · 2/3 · 1 | — | auto 단독 55 s 1/3 · 3/3 · 0 |
| 밀기 40 N × 0.5 s | 0/3 · — · 3 | 0/3 · — · 3 | 1/3 · — · **0** | 블라인드 trot 1/3 · — · 0(밀기 전도), foothold 0/3 · — · 3 |
| 짐 +3 kg | 3/3 · — · 0 | — | — | MPC 2/3 |
| 전도 90° → 재보행 | 0/3(로그 전체 판정) | **3/3**(재보행 sat 5/4/2, 지도 경보 0) | — | — |

- 밀기 수정 2의 FAIL 2회는 둘 다 밀기 기준 기울기 `tilt_all` < 10°를 넘은 것이다(10.93·12.35°). 전도는 없었다. r3는 서보가 36.9 ms 끊긴 순간 sat가 36에서 77로 뛰었다.
- 수정 2의 전도 2회(계단 r1, 파이프 r3)는 둘 다 코스를 지난 평지에서 QP p99 23~28 ms·서보 끊김 20~52 ms와 겹쳤다. 계단 r1의 코스 구간 sat는 37이었다. OS 스케줄링 지연은 이번 범위 밖이다.
- 측방 재조정 발화는 밀기 회차 23/24/44회, 평지·파이프 0회다. 계단 정상 회차 6회 중 2회에서 1번씩 켜졌는데 |vy| 0.26으로 문턱을 살짝 넘었다. 실측으로 검증한 0.25를 유지한다.
- 평지 FAIL은 평지 기준 기울기 < 3°를 3.1~3.4°로 넘은 것이다. 발 디딤 지도가 처음 켜지는 x ≈ 1.15 m의 과도 응답으로, 발 디딤을 켠 모든 회차에 공통이다. 평탄면 전체 우회는 조건 5개 대비 실익이 작고 내림 모서리 여유가 5 cm뿐이라 보류했다.
- 설계·분석: [docs/superpowers/specs/2026-11-30-module1-integration-design.md](../../docs/superpowers/specs/2026-11-30-module1-integration-design.md). 원본 로그는 `log/integ/`(개인)에 있다.

### full_system 통합 (2단계, `locomotion:=walk`)

```bash
ros2 launch simulation full_system.launch.py locomotion:=walk real_time_factor:=0.5 inspection:=false gas_safety:=false   # 순찰 스택을 실제 다리 보행으로
```

- **구성**: 다리 스택은 위 통합 구성 그대로 `walk.launch.py`를 포함한다. 변환 모델, 일시정지 기동 gz(walk_node가 재개), 브리지 2개, walk_node, joint_servo가 여기서 뜬다. full_system은 자체 gz·브리지를 띄우지 않고 robot_state_publisher와 모듈만 띄운다.
- **역할 분담**:
  - 경사는 walk_node auto가 맡는다(crawl 전환과 crawl 상한 0.2 m/s).
  - 플래너 `speed_schedule`은 walk 모드에서 켜짐으로 고정한다. `slope_cap:=false`로 경사 감속만 끄고, 회전·근접 감속은 v_slow 0.3 m/s로 둔다(v_max 0.5).
  - 플래너의 v=0 제자리 회전 후보가 평지 저속 crawl을 켜지 않게 `gait_slow_enter:=0.0`으로 저속 판정을 끈다. 평지 저속 crawl은 이득이 없었다(편차 4).
  - elevation_map 노드 하나가 내비 `/elevation_map`과 `/foothold_map`을 같이 낸다(`foothold_map:=true`, walk.launch `fh_node:=false`).
  - fall_recovery는 `mode:=joint`다.
- **실측**: corridor 순찰 한 바퀴, 네이티브 RTF 0.5, 3회 모두 완주했다.

  | 회차 | 완주(sim) | 전도 | 장애물 최소 거리 | 최대 기울기 | 경로 막힘 |
  |---|---|---|---|---|---|
  | r1 | 202.0 s | 0 | 0.15 m | 2.7° | 8 |
  | r2 | 195.0 s | 0 | 0.17 m | 2.6° | 0 |
  | r3 | 184.5 s | 0 | 0.37 m | 7.1° | 0 |

  - 비교 기준: velocity 162~177 s, legged(운동학 trot) 195.0 s.
  - gait 전환 0, 오류 0. 측방 재조정은 r3 회전 중 2회(|vy| 0.25).
  - 플래너 속도 상한은 회전·근접에서만 걸렸다(경사 0%).
- **factory 실측**: 같은 조건으로 한 바퀴 3회 모두 완주했다. 다만 corridor와 달리 회마다 넘어졌고, 관절 기립으로 4/4 다시 일어나 순찰을 이었다.

  | 회차 | 완주(sim) | 전도 | 장애물 최소 거리 | 서보 스톨(> 20 ms 창 비율) |
  |---|---|---|---|---|
  | r1 | 189.0 s | 1 | 0.60 m | 7.4% |
  | r2 | 188.0 s | 1 | 0.60 m | 4.8% |
  | r3 | 192.5 s | 2 | 0.78 m | 6.5% |

  - 같은 지표가 corridor에서는 0.4~1.0%였다. 서보 스톨은 joint_servo의 `/joint_states` 콜백 간격(벽시계)이 2 s 창 안에서 20 ms를 넘은 비율이다.
  - **전도 경위**: 4회 모두 평지에서 trot, v ≈ 0.5로 걷던 중이었고, 직전 기울기는 1.5° 미만이었다. 스윙 PD 토크가 갑자기 튀면서 넘어졌다(첫 틱 `tau_sw` 30 초과, 평소 p95는 7~9).
  - **원인**: ROS 서보 루프가 gz보다 늦어지는 것이다.
    - 덤프의 연속 틱을 보면, 벽시계로 74~193 ms 멈춘 동안 gz는 sim 19~33 ms를 진행했다. 그동안 joint_servo 토크는 마지막 값으로 고정되고, 그 사이 스윙 다리가 발진한다.
    - `/clock`도 같이 늦게 오기 때문에 `jlat`(sim 기준 관절 상태 나이)에는 잡히지 않는다(늘 1 ms 이하).
  - **대조 실측**(factory 한 바퀴, 회차별 전도): 스톨 비율은 설정이 아니라 측정 때의 호스트 부하를 따랐다. 같은 설정에서도 0.3~54%가 나왔고, 스톨 1.5% 이하인 회차 5개는 모두 전도 0이었다.

    | 바꾼 것 | 전도 | 스톨 |
    |---|---|---|
    | `foothold:=false` | 3·5·2 (r2는 1500 s 시간 초과) | 5.9~8.1% |
    | `v_max:=0.4` | r1 5 (감소 없음, 중단) | — |
    | calf 스윙 게인만 kp 45·kd 0.6 | 6·0·3 | 1.5~8.4% |
    | camera·thermal 센서 제거 | 2·3·0 | 0.3~8.8% |
    | `/clock`·`/joint_states`·`/imu` 전용 브리지 | 2·6·7 | 8.3~16.6% |
    | 조명 그림자 끔 | r1 10 (중단) | 7.7% |

  - **부수 수정**: `foothold:=false` r2가 시간 초과한 것은 기립 직후 선 채로 걸린 sensor hold가 풀리지 않아서였다(`d29d0da`에서 수정).
  - **남은 후보 — gz 관절 감쇠**: gz `JointPositionController`(p 0, d 1.0)가 C++ 안에서 지연 없이 감쇠하고, joint_servo는 kd에서 그만큼 뺀다.
    - 예비 3회는 스톨 18~23%로 부하가 높았는데도 전도가 1·3·3이었다. 감쇠 없이 스톨 8~17%일 때는 2~7이었다. 스윙 토크 첫 스파이크도 30~38로 작아졌다(감쇠 없을 때 70~840).
    - 조용한 조건 재측정이 남아 있어 코드는 들이지 않았다(`log/integ/gz_kd_damping.patch`, 개인 로그).
- **주의**:
  - unity_plant 경사로는 `traversability:=true`가 있어야 지나간다. 기본 높이 지도로는 플래너가 경사로를 막힘으로 읽는다(velocity도 같다).
  - walk 모드에서는 `speed_schedule:=false`가 무시된다(켜짐 고정).
  - `real_time_factor`는 walk 모드에서만 적용된다.
  - `foothold:=false`(기본 true)로 walk_node 발 디딤과 elevation_map `/foothold_map`을 같이 끌 수 있다(블라인드 대조용).
  - 전도 빈도는 호스트 부하(서보 스톨)에 크게 좌우된다. 순찰 실측은 다른 무거운 작업(영상 재생, 다른 시뮬·빌드)이 없을 때 하고, 회차별 서보 스톨 비율을 같이 남긴다.
  - 모듈 2·3을 켠 전체 통합(로드맵 8)은 팀원 브랜치 병합 뒤다.

## RL 보행 (보너스 #8, `walk.launch.py controller:=rl`, 옵트인)

Genesis에서 PPO로 학습한 평지 정책(`policies/flat_v3.npz`)을 `walk_node` 대신 `rl_node`가 돌린다. 기본 `controller:=mpc`는 불변이고, 자산 변환·브리지·`joint_servo`는 MPC 보행과 공유한다.

```bash
ros2 launch mpc_controller walk.launch.py controller:=rl                                   # 기본 policy:=flat_v3.npz(share/policies 안)
ros2 launch mpc_controller walk.launch.py controller:=rl policy:=<파일 이름|npz 경로> real_time_factor:=0.5
```

- 구조: Genesis 학습(`module1_locomotion/rl_training`, 학습·평가는 그 README) → `export.py`가 npz로 변환 → `rl_node`(numpy 추론, IMU 4틱 = 50 Hz) → `/walk/joint_cmd` → `joint_servo`. 추론 0.22~0.28 ms(p99 ≤0.39).
- Sim2Sim 단일 출처: 관절 순서·부호, q_nom, Kp 20/Kd 0.5, 액션 스케일, 50 Hz, 관측 구성, DR 범위, armature, 중력은 `config/sim2sim.json` 한 파일이다. `rl_node`는 정책에 박힌 설정과 설치된 JSON을 비교해, 관측·행동 변환에 쓰는 **배포 계약 키**(`sim2sim.CONTRACT`: 관절 이름·q_nom·kp·kd·액션 스케일·클립·정책/IMU 주기·기울기 한계·관측·명령 범위)가 다르거나 정책이 학습된 제어 주기(sim_dt × decimation)가 설치된 `policy_hz`와 다르면 다른 키 이름을 찍고 시작하지 않는다. 학습 전용 키(armature·sim_dt·DR·중력 등)나 `rl_node`만 쓰는 값(`commands.timeout_s`)만 다르면 경고하고 돈다(예: 중력 키가 생기기 전에 학습한 `flat_v3`). JSON을 바꾼 뒤엔 `mpc_controller`를 다시 빌드한다.
- 안전: 설정 불일치·NaN·명령 끊김은 거부·hold·정지.
- 전도 재개(`fall_recovery:=true`, 기본 false): `fall_recovery` 노드를 같이 띄운다. hold 뒤 `/fall_recovery/status`가 fallen·recovering을 거쳐 recovered가 되면 `rl_node`가 블렌드 1 s(hold 게인 → 정책 게인)부터 다시 정책 주도로 돌아간다. fall_recovery가 전도로 보지 않은 hold(45~60°에서 버팀·센서 끊김)는 그대로 래치다. 실측(corridor, RTF 0.5, `rough_v3`, 옆으로 90° 강제 전도, `log/rl_fall.sh`): 3/3 재개, 전도 → `resume:` 벽시계 6 s, 재개 뒤 (0.3, 0) v 0.327·전도 0·기울기 ≤1.59°·hold 0(2026-11-29). 기본 경로 회귀 (0.3, 0) v 0.329 GATE PASS. MPC 보행(`walk_node`)도 같은 규칙(`fall_link.py`)으로 hold 원인과 무관하게 fallen → recovered에서 재개하며, 이때 지면 추정·gait·명령·실패 카운터를 초기화한다.
- 관절 기립(`fall_mode:=joint`, 기본 `set_pose`): `fall_recovery:=true fall_mode:=joint`면 전도 중(fallen·recovering·failed) `walk_node`·`rl_node`가 `/walk/joint_cmd` 발행을 멈추고 fall_recovery의 기립 정책 `policies/recovery_v1.npz`(kp 45·kd 1.5·action_scale 0.5만 보행 계약과 다름)에 넘긴다. 0.3 s 안에 스스로 돌아온 기울기 hold도 20° 안 0.5 s면 푼다. 실측은 fall_recovery README.
- 정책 출처: `flat_v3` = Genesis run `flat_v3`의 `model_599`(600 반복, 4096 env, Apple M4 Metal 31분), 학습 코드는 커밋 f0c33ea(`fix : 추종 보상 tracking_sigma 0.25→0.0625`). G1(Genesis 평지·DR 없음) 오차: (0.3,0) 2.4% · (0,0.5) w 7.0% · (0.5,1.0) 1.5/1.3% · (−0.2,0) 3.6%, 전도 0. npz의 `meta`(run·ckpt·iteration·내보낸 커밋, 이후 내보낸 정책은 학습 커밋 `train_git`·`train_dirty`도)는 `rl_node` 기동 로그 `walk started (rl)` 줄에 찍힌다.

실측(2026-11-27, corridor 헤드리스, RTF 0.5, Unity 끔, 부하 2.9~7.5, `walk_metrics --cmd`): 조합마다 RL(`flat_v3.npz`)과 기본 MPC(`walk_node`)를 번갈아 각 3회. GATE = 전도 없음 + 공통 검사 + 0 아닌 명령 성분마다 50% 이상. 정밀 = 오차 <10%·기울기 <3°·z_std <1 cm.

| (v,w) s | RL flat_v3 (3회) | RL 정밀 · GATE | MPC walk_node (3회) | MPC 정밀 · GATE |
|---|---|---|---|---|
| (0.3,0) 15 | 0.299 / 0.300 / 0.300 m/s, 기울기 ≤1.14° | 3/3 · 3/3 | 0.288 / 0.291 / 0.290, 1회째 기울기 9.0°·서보 포화 62 | 2/3 · 2/3 |
| (0,0.5) 15 | w 0.413 / 0.403 / 0.423(오차 15.4~19.3%), 기울기 4.2~5.8° | 0/3 · 3/3 | w 0.473 ×3(오차 5.3%) | 3/3 · 3/3 |
| (0.5,1.0) 15 | 0.505 / 0.985 ×3(오차 1.1 / 1.5%), 기울기 ≤1.37° | 3/3 · 3/3 | 0.483 / 0.962 ×3(오차 3.4 / 3.8%) | 3/3 · 3/3 |
| (−0.2,0) 8 | −0.188 / −0.195 / −0.192(오차 2.7~6.1%), 기울기 2.8 / 1.4 / 1.9° | 3/3 · 3/3 | −0.206 / −0.205 / −0.205(오차 2.5~2.8%) | 3/3 · 3/3 |

- RL: **정밀 9/12, GATE 12/12**, 전도 0·서보 포화 0, 추론 0.22~0.26 ms. MPC: **정밀 11/12, GATE 11/12**, 전도 0, QP ≈2.5 ms.
- 평균으로 RL은 직진(0.300 vs 0.290)·복합(0.505/0.985 vs 0.483/0.962)이 더 정확하고, MPC는 제자리 회전(w 0.473 vs 0.413 — RL은 Genesis G1에선 7%)·후진(−0.205 vs −0.192)이 더 정확하다. 둘 다 전도 0.
- 같은 날 앞선 RL 단독 배치(18:10~18:35)도 GATE 12/12·정밀 8/12로 같은 그림이다.

험지 정책 `rough_v1.npz`(지형 커리큘럼 run `rough_v1`의 `model_2800`, 학습 코드 7ce73ca, 고른 근거는 `rl_training` README)의 G2 배포 평지(2026-11-28, 같은 조건, Unity Editor는 켜져 있으나 Play 아님, 부하 2.3~3.6, 정책은 npz 경로로 지정):

| (v,w) s | RL rough_v1 (3회) | 정밀 · GATE |
|---|---|---|
| (0.3,0) 15 | 0.293 / 0.294 / 0.293 m/s(오차 2.1~2.4%), 기울기 ≤2.67° | 3/3 · 3/3 |
| (0,0.5) 15 | w 0.477 / 0.474 / 0.474(오차 4.6~5.2%), 기울기 2.93~3.30° | 1/3 · 3/3 |
| (0.5,1.0) 15 | 0.486~0.487 / 1.028~1.033(오차 2.6~2.9 / 2.8~3.3%), 기울기 3.28~3.45° | 0/3 · 3/3 |
| (−0.2,0) 8 | −0.216 / −0.216 / −0.217(오차 8.1~8.4%), 기울기 ≤2.31° | 3/3 · 3/3 |

- **GATE 12/12**(G3로 가는 조건 충족)·정밀 7/12, 전도 0·hold 0·서보 포화 0, 추론 0.18~0.27 ms. 정밀 FAIL 5회는 모두 추종이 아니라 기울기 최대(3.10~3.45° > 3°)다.
- flat_v3 대비: 제자리 회전 추종이 좋아졌다(w 오차 15~19% → 4.6~5.2%). 복합 명령에서 몸체가 더 기울고(≤1.37° → 3.3~3.5°), 후진은 느림(−0.19)에서 빠름(−0.216)으로 바뀌었다.

파인튜닝 정책 `rough_v3.npz`(run `rough_v3`의 `model_1150`, rough_v2 model_1050에서 가중치만 이어 받음, 고른 근거는 `rl_training` README)의 G2(2026-11-28 21:01~21:10, 같은 조건, Unity Editor는 켜져 있으나 Play 아님, 시작 부하 2.4, 배치 `log/g2_policy.sh`):

| (v,w) s | RL rough_v3 (3회) | 정밀 · GATE |
|---|---|---|
| (0.3,0) 15 | 0.328 / 0.328 / 0.327 m/s(오차 8.9~9.3%), 기울기 ≤1.73° | 3/3 · 3/3 |
| (0,0.5) 15 | w 0.468 / 0.471 / 0.469(오차 5.9~6.4%), 기울기 1.87~2.45° | 3/3 · 3/3 |
| (0.5,1.0) 15 | 0.522~0.524 / 0.990~0.991(오차 4.5~4.7 / 0.9~1.0%), 기울기 2.24~2.34° | 3/3 · 3/3 |
| (−0.2,0) 8 | −0.210 / −0.213 / −0.214(오차 5.2~7.1%), 기울기 ≤2.14° | 3/3 · 3/3 |

- **GATE 12/12·정밀 12/12**, 전도 0·hold 0·서보 포화 0, 추론 약 0.21 ms. rough_v1에서 정밀 FAIL 5회의 원인이던 기울기(3.10~3.45°)가 0.92~2.45°로 내려갔다(지형 법선 자세 보상이 평지에서는 수평 유지로 작동). 대신 (0.3,0) 속도가 0.293 → 0.328로 명령보다 9% 빠르다(G2 문턱 10% 안)
- 첫 배치(20:58)는 무효다. 실측 셸에서 `conda activate ros_env`가 PATH에 반영되지 않아 `walk_metrics`가 Homebrew python3.14로 돌았고, rclpy를 못 불러 명령을 내지 못했다. `g2_policy.sh`·`g3_policy.sh`가 `CONDA_*`를 비우고 시작하게 고친 뒤 다시 쟀다

Sim2Sim 교훈:
- **armature**: Genesis 1.5 `gs.morphs.URDF`는 관절 armature 0.1 kg·m²를 기본으로 더한다. Gazebo/DART엔 없어 학습 쪽 유효 관절 관성이 hip/thigh/calf 4.8/8.4/34배였고, Gazebo에서 25 Hz로 진동하다 26° 기울어 전도했다(첫 학습 체크포인트 400). `sim2sim.json`의 `"armature": 0.0`을 env가 읽어 해소(양쪽 테스트). armature 0 Genesis가 Gazebo 실패를 수치로 재현했고, Gazebo 목표 개루프 재생이 armature 0 Genesis와 일치했다.
- **tracking_sigma**: 0.25(~1 m/s 로봇용)로는 이 느린 로봇이 과소 추종(후진 13~19% 느림, 학습을 늘려도 동일) → 0.0625(= 0.25 × 0.5²).

## G3 시험 코스 (보너스 #8 험지 비교, 옵트인)

MPC와 RL을 같은 코스·같은 판정·RTF 0.5로 잰다. 코스는 corridor 스폰 x −20 + 2 m(x −18)에서 시작해 첫 장애물(x −6) 전에 끝나고, 폭 3.4 m다. 지형 인자는 하나만 켤 수 있다(둘 이상이면 런치 오류). 기본 0이면 월드가 바뀌지 않는다.

| 코스 | 런치 인자 | 시험값 | 코스 길이 | `walk_metrics` |
|---|---|---|---|---|
| 계단 | `stairs_h:=H stairs_n:=3` | 단 높이 0.05·0.08·0.10 m, 디딤면 0.30 m, 오름 3단 → 평지 2 m → 내림 3단 | 3.2 m | `--cmd 0.3 0 25 --course stairs 3` |
| 파이프 | `pipes_d:=D pipes_n:=5` | 지름 0.04·0.06·0.08 m, 바닥에 가로로 누운 원기둥(축 y), 간격 0.6 m | 3.4 m | `--cmd 0.3 0 25 --course pipes 5` |
| 저마찰 판 | `plate_mu:=M` | mu 0.3·0.2, 길이 3 m·두께 1 cm | 3.0 m | `--cmd 0.3 0 24 --course plate` |
| 경사 | `slope_deg:=A` | 15·20° | 7.8·7.6 m | `--cmd 0.3 0 40 --slope A 3` |

- `--course` PASS: 완주(코스 끝 + 0.3 m) ∧ 횡 드리프트 < 0.3 m ∧ 공통 판정(mode run, hold 0, fail ≤ 3, sat ≤ 50, QP/추론 평균 < 5 ms·p99 < 10 ms, 전도 0, servo_stale 0). 기울기·코스 통과 시간·속도는 정보용
- `--slope` 내리막 최대 기울기 문턱은 **지형각 + 5°**(15°는 20° 그대로). 20° 내리막은 지형과 평행해도 기울기가 ≈20°라 예전 고정 20°로는 구조적으로 FAIL이었다
- 판 마찰: Gazebo(DART)는 두 면 중 **작은** 마찰을 쓴다(15° 판 위 mu 0.8 박스 실험: 판 mu 0.3은 정지, 곱이면 0.24 < tan 15°라 미끄러졌어야 함. 0.2는 미끄러짐). 그래서 판 SDF mu = 실효 마찰 = 시험값이고, Genesis 마찰 DR 0.2~1.2 안이다
- MPC는 기본값 그대로 잰다(`lift` 0.025 포함, 지형별 튜닝 없음)

MPC 스모크 1회(2026-11-27, 코스 배치·지속시간 확인용, Unity 끔, 부하 2.6~4.0 — 공식 비교는 RL과 번갈아 3회):

| 코스 | 결과 |
|---|---|
| 계단 0.05 / 0.08 / 0.10 | 전도 / 첫 단 근처 정체(포화 1313) / 전도 — 3회 모두 미완주 |
| 파이프 0.04 / 0.06 / 0.08 | 3회 모두 전도 |
| 판 0.3 / 0.2 | PASS, v 0.289·0.288, 기울기 ≤ 2.0°, 코스 10.4 s |
| 경사 15° / 20° | 완주·hold 0, 내리막 기울기 16.9° / 24.4°(문턱 안), 내리막 v_max 0.404 / 0.483 > 0.4로 FAIL |

**G3 공식 비교**(2026-11-28 11:45~13:06): 조건마다 MPC(기본값) → RL `rough_v1.npz`(model_2800)를 번갈아 3회 돌렸다. corridor 헤드리스, RTF 0.5, Unity Editor는 켜져 있었지만 Play는 아니었다. 배치는 `log/g3_rough.sh`, 기동 실패 0. PASS / 완주 / 전도:

| 조건 | MPC | RL rough_v1 | 갈린 이유 |
|---|---|---|---|
| 경사 20° | 0/3 · 3/3 · 0 | 0/3 · 0/3 · 0 | MPC 내리막 v_max 0.48~0.52 > 0.4 · RL 미완주(40 s), 횡 드리프트 1.33~1.66 m, 내리막 pitch −7.2~−7.4° |
| 경사 15° | 0/3 · 3/3 · 0 | 0/3 · 3/3 · 0 | MPC 내리막 v_max 0.402~0.404, 1회 포화 89 · RL 횡 드리프트 0.28~1.14 m, 내리막 pitch −5.1~−5.5° |
| 계단 0.10 | 0/3 · 0/3 · 0 | 0/3 · 0/3 · 0 | MPC 첫 단 앞 정체(포화 551~1920) · RL 계단 진입 후 정체 |
| 계단 0.08 | 0/3 · 0/3 · 2 | **1/3** · 1/3 · 0 | RL FAIL 2회는 횡 드리프트 0.62·0.72 m(PASS 회차 0.15 m, 코스 13.4 s) |
| 계단 0.05 | 0/3 · 0/3 · 3 | **2/3** · 3/3 · 0 | RL FAIL 1회는 횡 드리프트 0.354 m. PASS 코스 12.5·12.9 s |
| 파이프 0.08 / 0.06 / 0.04 | 0/9 · 0/9 · 8 | 0/9 · 0/9 · 0 | RL은 넘는 동안 0.11~0.22 m/s라 25 s 안에 미완주, 일부는 횡 드리프트 0.73~1.39 m |
| 판 mu 0.3 | 3/3 · 3/3 · 0 | 3/3 · 3/3 · 0 | 코스 MPC 10.4 s(0.289) · RL 9.8 s(0.307) |
| 판 mu 0.2 | 2/3 · 3/3 · 0 | 2/3 · 3/3 · 0 | MPC 1회 포화 72 · RL 1회 횡 드리프트 0.52 m |
| **합계 30회** | **PASS 5 · 완주 12 · 전도 13** | **PASS 8 · 완주 13 · 전도 0** | |

- **"향상" 판정(설계 §7) 충족**:
  - G3 지형 하나 이상에서 RL의 PASS가 더 많다. 계단 0.08 m는 1 대 0, 0.05 m는 2 대 0이다.
  - 평지(G2 RL 전도 0/12)와 경사 15°(양쪽 전도 0)에서 RL의 전도가 늘지 않았다.
- **핵심 주장 후보는 성립하지 않는다**: "경사 20° RL PASS ≥ 2/3"의 실측은 0/3이다.
- **RL의 실패 양상** 세 가지(원인 분석은 `rl_training` README):
  - 경사·요철에서 헤딩이 0.03~0.06 rad/s로 돈다. 헤딩 보정이 없는 `--cmd`라 이 회전이 횡 드리프트로 쌓이고, 경사에서는 벽(±1.75 m)에 닿는다. 그래서 y_drift는 실제 드리프트의 하한이다.
  - 내리막에서 몸이 지형보다 덜 숙인다.
  - 파이프를 넘는 동안 느려진다.
  - RL은 회차마다 헤딩 회전이 달라 같은 조건의 PASS가 1/3·2/3처럼 흔들린다(3회 표본의 한계).
- **MPC의 실패 양상**: 경사 내리막 과속 6/6, 계단·파이프 전도 13/18.
- **고부하 11회**: 12:14~12:31(계단 0.10 RL 3회차 ~ 파이프 0.08 RL 2회차) 시작 부하가 4.6~6.0이었다(기준 5 미만). 그 회차의 RL 추론 p99는 0.34~0.41 ms, servo_stale 0이었다. MPC 계단 0.08 2회차만 QP p99 11.3 ms(> 10)였고, 그 회차는 정체로 FAIL이었다.
- **회귀**(같은 배치 끝, MPC 평지 (0.3,0) 15 s × 3): 0.290 / 0.291 / 0.291 m/s로 3/3 PASS다. 11-27의 0.288 / 0.291 / 0.290과 같다. pytest `mpc_controller` 221·`rl_training` 33 통과.
- unity_plant 계단 한계 시험은 아직이다. `walk.launch.py`에 계단 앞 스폰 인자가 없다.

**G3 rough_v3 비교**(2026-11-28 21:12~22:33): 같은 10조건 × MPC(기본값) → RL `rough_v3.npz`(model_1150) 번갈아 3회, 같은 `walk_metrics` 판정·RTF 0.5, 배치 `log/g3_policy.sh`, 기동 실패 0. 판정 정책은 rough_v3다(관문 폴백으로 고른 사정은 `rl_training` README). rough_v1 열은 같은 날 오전(11:45~13:06)의 다른 측정 회차다. PASS / 완주 / 전도:

| 조건 | MPC | **RL rough_v3** | RL rough_v1 (오전) | 갈린 이유 |
|---|---|---|---|---|
| 경사 20° | 0/3 · 3/3 · 0 | 0/3 · 3/3 · 0 | 0/3 · 0/3 · 0 | MPC 내리막 v_max 0.48~0.57·기울기 23.9~25.7° · RL 횡 드리프트 0.53~1.13 m(내리막 pitch −3.97~−4.02°, 내리막 v_max 0.35~0.36은 통과) |
| 경사 15° | 1/3 · 3/3 · 0 | 1/3 · 3/3 · 0 | 0/3 · 3/3 · 0 | RL FAIL 2회는 횡 드리프트 0.48·0.32 m(PASS 회차 0.09 m, 내리막 pitch −3.5°) |
| 계단 0.10 | 0/3 · 0/3 · 2 | 0/3 · 0/3 · **1** | 0/3 · 0/3 · 0 | RL 첫 단 이후 정체(0.06~0.13 m/s)·회전 0.05 rad/s, 1회 전도 |
| 계단 0.08 | 0/3 · 0/3 · 3 | 0/3 · 0/3 · **1** | 1/3 · 1/3 · 0 | RL 정체·횡 드리프트 0.92~1.47 m, 1회 전도 |
| 계단 0.05 | 0/3 · 0/3 · 3 | **2/3** · 3/3 · 0 | 2/3 · 3/3 · 0 | |
| 파이프 0.08 | 0/3 · 0/3 · 3 | **1/3** · 1/3 · 0 | 0/3 · 0/3 · 0 | RL 완주 코스 15.8 s(0.215 m/s), 미완주 2회 0.18~0.22 m/s |
| 파이프 0.06 | 0/3 · 0/3 · 3 | **2/3** · 3/3 · 0 | 0/3 · 0/3 · 0 | RL 코스 12.2~15.9 s(0.21~0.28 m/s), FAIL 1회는 횡 드리프트 0.83 m |
| 파이프 0.04 | 0/3 · 0/3 · 0 | **3/3** · 3/3 · 0 | 0/3 · 0/3 · 0 | RL 코스 11.6~12.1 s(0.28~0.29 m/s) |
| 판 mu 0.3 | 3/3 · 3/3 · 0 | 3/3 · 3/3 · 0 | 3/3 · 3/3 · 0 | |
| 판 mu 0.2 | 2/3 · 3/3 · 0 | **3/3** · 3/3 · 0 | 2/3 · 3/3 · 0 | |
| **합계 30회** | **PASS 6 · 완주 12 · 전도 14** | **PASS 15 · 완주 22 · 전도 2** | PASS 8 · 완주 13 · 전도 0 | |

- **"향상" 판정 충족**: RL PASS가 더 많은 지형이 5개(계단 0.05 2 대 0, 파이프 0.08·0.06·0.04 1·2·3 대 0, 판 0.2 3 대 2)다. 평지(G2 RL 전도 0/12)와 경사 15°(양쪽 전도 0)에서 RL 전도는 늘지 않았다
- **핵심 주장 "경사 20° RL PASS ≥ 2/3"은 여전히 0/3이다.** rough_v1 실패 이유 중 내리막 자세(pitch −7.2~−7.4° → −4.0°)와 미완주(0/3 → 3/3)는 고쳐졌고, 남은 원인은 횡 드리프트 하나다. Genesis 관문에서 평균 ω는 작았지만 7.6 m 코스에서는 0.5 m 이상으로 쌓인다
- **파이프(③)는 거의 해결**: 완주 0/9 → 7/9, 넘는 속도 0.11~0.22 → 0.21~0.29 m/s
- **계단은 퇴행**: 0.08 m PASS 1/3 → 0/3, RL 전도 0 → 2. Gazebo 전 Genesis `eval_terrain`에서도 rough_v3 model_1150은 계단 전도 2/40·3단 35/40으로 계단이 약했다(경사 자세를 고른 대가)
- **고부하 30회**: 66회 가운데 30회가 시작 1분 부하 5 이상(최대 약 7, 대부분 이 배치의 sim 자체)이었다(오전 rough_v1 배치는 시작 부하 4.6~6.0이 11회). MPC 결과(PASS 6·전도 14)는 오전(5·13)과 거의 같다
- **회귀**(배치 끝, MPC 평지 (0.3,0) 15 s × 3): 0.291 / 0.291 / 0.291 m/s, 3/3 PASS로 오전과 같다

## 테스트·실험

```bash
python -m pytest test/ -q -p no:launch_testing -p no:launch_ros
python3 scripts/patrol_metrics.py --world corridor   # full_system 떠 있는 상태에서 한 바퀴 측정
python3 scripts/patrol_metrics.py --world unity_plant --timeout 3600   # 경사로 순찰(traversability:=true) — falls·off_ramp(경사로 폭 밖 /odom 샘플)·lap_sim_s(시뮬 시간, RTF 무관)·max_tilt_deg(/imu)도 출력
python3 scripts/trot_metrics.py --world corridor --expect-v 0.3 --expect-w 0   # legged.launch.py에 /cmd_vel 걸린 상태에서 추종 측정(인자 없으면 제자리 trot 기준)
python3 scripts/walk_metrics.py --world corridor --log log/walk_<태그>.log --cmd 0.3 0 15   # walk.launch.py 떠 있는 상태에서 (v,w) 추종(--replay F.csv [--replay-window S D], --slope DEG LEN, --course stairs|pipes|plate [N], --push N S [T])
```
