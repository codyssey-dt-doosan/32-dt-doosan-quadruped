# fall_recovery

담당: **도훈**

`/imu`로 전도를 감지하고 제자리 기립시킨다. 모드 두 가지:

- `mode:=set_pose`(기본): Gazebo `set_pose`로 포즈 리셋(텔레포트). 기본 통합 스택(`locomotion:=velocity`)은 다리 관절이 없어 이것이 회복 수단이다
- `mode:=joint`(옵트인, `walk.launch.py fall_recovery:=true fall_mode:=joint`): 관절 토크로 뒤집고 일어선다. Genesis PPO로 학습한 기립 정책 `mpc_controller/policies/recovery_v1.npz`를 numpy로 돌린다(학습은 `rl_training --task recovery`)

```bash
ros2 launch fall_recovery fall_recovery.launch.py world:=corridor
```

## 토픽

| 토픽 | 방향 | 타입 | 내용 |
|------|------|------|------|
| `/imu` | 구독 | sensor_msgs/Imu | 자세 |
| `/odom` | 구독 | nav_msgs/Odometry | 리셋 위치(x, y, yaw 유지) |
| `/fall_recovery/status` | 발행 | std_msgs/String | 2 Hz + 전이 즉시. `idle` · `fallen` · `recovering` · `recovered` · `failed` |

관제: `fallen`이면 `spot_fall` 재생, `recovered`면 `spot_move` 복귀. `mpc_controller`는 `fallen`·`recovering`·`failed` 동안 `/cmd_vel` 0.

## mode:=joint 동작

`/imu` 콜백(200 Hz)이 상태 기계와 `/walk/joint_cmd`를 맡는다. 0.1 s 타이머로는 서보 끊김(`servo_stale`)이 반드시 난다.

| 상태 | `/walk/joint_cmd` 발행 |
|------|------|
| idle | 보행 노드(`walk_node`·`rl_node`) — fall_recovery는 아무것도 안 낸다 |
| fallen(기울기 `acos(R[2,2])` > 45°가 0.3 s, 0.5 s 대기) | fall_recovery 순수 감쇠 kp 0·kd 2 — 보행 노드는 상태를 받자마자 양보 |
| recovering(최대 6 s × 3회) | 기립 정책 50 Hz(kp 45·kd 1.5·action_scale 0.5, npz에 박힌 값) |
| recovered(기울기 < 20°이고 관절이 Q_NOM ±0.45 rad 안이 0.5 s) | 보행 노드 첫 명령(kp 120)이 보일 때까지(상한 0.2 s) 마지막 기립 명령 → 보행 노드가 블렌드 1 s부터 재개 |
| failed | 감쇠 유지(보행 노드는 계속 양보, 재기동 필요) |

보행 노드는 hold 원인과 상관없이 fallen·recovering·failed 뒤 recovered에서 재개한다(`mpc_controller/fall_link.py`, set_pose에서도). joint에서는 0.3 s 안에 스스로 돌아온 기울기 hold(> 45°)도 20° 안 0.5 s면 푼다.

## 파라미터

`mode` set_pose · `policy` recovery_v1.npz · `pose_tol` 0.45 · `handover_cap` 0.2 · `reset_timeout` 5.0(joint 6.0) — launch `mode:=joint`는 `fall_deg` 45 · `recover_delay` 0.5로 띄운다. 공통:

`fall_deg` 60 · `upright_deg` 20 · `debounce` 0.3 s · `recover_delay` 1.5 s(애니메이션 시간) · `max_retries` 3 · `stand_z` 0.4 · `world`

기립 높이: `/odom`·`/tf`가 2D라 리셋 때 `gz model -m go2 -p`로 누운 몸체 z를 읽는다(약 2.6 s). 몸체가 `stand_z`+0.05보다 높으면 바닥이 올라온 곳(경사로·플랫폼)으로 보고 `몸체 z − 0.1 + stand_z`로, 아니면 기존처럼 `stand_z`로 세운다. `unity_plant` 플랫폼(바닥 0.875 m) 강제 전도에서 recovered, 몸체 z 1.216 m(2026-11-27, 1회). `fall_trial.py`는 z 0.5로 눕혀 평지 월드 전용이다.

## 관절 기립 실측 (Docker 컨테이너: Linux VM·소프트웨어 렌더링·RTF 0.5, corridor, 2026-11-29)

옆 ±90°·뒤집힘 180°로 강제 전도(`fall_trial.py --roll R --trials 10 --timeout 45 --gap 8`) 설정마다 10회, 같은 컨테이너의 set_pose 기준선과 비교. 소요는 전도 → recovered 벽시계(시뮬 = × 0.5).

| 설정 | +90° | −90° | 180° | 재개 뒤 (0.3, 0) v |
|------|------|------|------|------|
| rl(`rough_v3`) + joint | 10/10 · 3.2 s | 10/10 · 3.6 s | 10/10 · 3.8 s | 0.326 · 0.288 · 0.327 |
| mpc(`walk_node`) + joint | 9/10 · 3.2 s | 10/10 · 3.5 s | 10/10 · 3.8 s | 측정 없음(10회째 failed로 끝나 양보 상태) · 0.292 · 0.292 |
| rl + set_pose(기준선) | 10/10 · 5.6 s | 10/10 · 5.6 s | 10/10 · 5.6 s | 0.328 · 0.326 · 0.327 |
| mpc + set_pose(기준선) | 10/10 · 5.6 s | 10/10 · 5.6 s | 10/10 · 5.6 s | 0.292 · 0.292 · 0.291 |

- 12배치 모두 `servo_stale` 0 — 전도·재개 핸드오버에서 서보 명령 공백 없음. 재개 뒤 hold 0
- mpc +90° 실패 1회: 3회 시도 뒤 107°에서 failed
- 기립이 헤딩을 약 45° 돌리고(−90°, 회당 옆으로 약 0.11 m) 10회 누적 1.1 m 밀려 −90° 10회 배치 뒤 보행은 북벽에 막힘 — −90° 재개 보행은 처음 자리 1회·6 s로 다시 잼(표 값)
- Genesis 관문(`eval_recovery.py`, 64 env, 5 s 안에 recovered 조건): ±60·±90·±120·180° 모두 100%

## 테스트

```bash
python -m pytest test/ -q -p no:launch_testing -p no:launch_ros
python3 scripts/fall_trial.py --trials 5   # 헤드리스 full_system 떠 있는 상태에서
```
