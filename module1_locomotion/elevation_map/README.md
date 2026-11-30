# elevation_map

담당: **도훈**

`/points`(LiDAR PointCloud2, 센서 프레임)를 로봇 중심 XY 그리드로 빈닝해 셀별 최대 높이를 낸다.

```bash
ros2 launch elevation_map elevation_map.launch.py
```

## 출력 `/elevation_map` (std_msgs/Float32MultiArray)

- `layout.dim[0]`=y(행), `layout.dim[1]`=x(열). 기본 40×40, 셀 0.1 m, 로봇이 (20,20), 전방 = 열 증가 방향
- 값 = 셀 내 최대 높이(m), **0 = 지면**. 빈 셀 = NaN
- 셀 (r, c) 의 로봇 기준 좌표: x = (c − 20)·0.1, y = (r − 20)·0.1
- 라이다 하향 빔 한계로 바닥은 전방 약 1.0 m부터 채워짐. 그 안쪽은 NaN(자기 몸체 제외 `min_range` 0.5 m)

## 파라미터

| 이름 | 기본 | 뜻 |
|---|---|---|
| `resolution` | 0.1 | 셀 크기(m) |
| `size` | 4.0 | 그리드 한 변(m) |
| `sensor_height` | 0.56 | 라이다 지상고(m). 몸체 정착 z 0.36 + `model.sdf` 라이다 z 0.20 |
| `min_range` | 0.5 | 이 반경 안 포인트 무시(자기 몸체) |

몸체 roll/pitch 보정 없음. 다리 마찰 0으로 주행 중 몸체는 수평 유지됨.

## 통과 가능 판정 모드 `traversability:=true` (⑤-2, 옵트인)

```bash
ros2 launch simulation full_system.launch.py world:=unity_plant locomotion:=legged traversability:=true
```

**켜면 `/elevation_map` 값의 의미가 바뀐다 — 높이가 아니라 막힘 표시다.** `1.0` = 막힘, `0.0` = 통과 가능 지면, NaN = 미관측. 구독자는 mpc_controller 하나이고, 그대로 '값 > 0.15 = 막힘'으로 읽으므로 플래너는 고치지 않는다. 기본 `false`는 위 높이 출력 그대로다.

`/imu` 자세(roll·pitch)로 포인트를 중력 수평 프레임에 돌린 뒤 같은 방위 빔의 연속 반사점을 비교한다(`elevation_map/traversability.py`).
- 연속 두 점의 높이차가 `trav_step_tol + 거리·tan(trav_max_slope_deg)`를 넘으면 그 광선 구간을 막는다(턱 앞면, 낙차 그늘).
- 방위 첫 점은 발밑과 비교한다. 지면선을 발밑까지 연장한 높이와 몸체 기준 높이 중 덜 극단인 쪽이 ±`trav_max_step`을 넘으면 막는다. 그래서 경사로 들머리·위·끝 전이는 통과하고, 박스·턱·낙차는 막힌다.
- 가장 낮은 빔이 돌아오지 않은 방위(하강 계단·구멍)는 바닥이 있어야 할 곳부터 막는다.
- `/imu`가 없거나 0.5 s 넘게 낡으면 발행을 보류한다(mpc는 1 s 무수신에 정지). **`factory` 월드에는 IMU 시스템 플러그인이 없어 켜면 로봇이 서 있기만 한다** — corridor·unity_plant에서만 쓴다.

| 이름 | 기본 | 뜻 |
|---|---|---|
| `traversability` | false | 켜면 값 = 막힘 표시 |
| `trav_max_step` | 0.15 | 발밑과 첫 지면 사이 허용 턱·낙차(m) |
| `trav_max_slope_deg` | 13.0 | 연속 반사점 사이 허용 기울기 — 12° 경사로 통과, 25°는 막힘 |
| `trav_step_tol` | 0.03 | 연속 반사점 높이차 여유(m). 연속 구간 턱 한계는 사실상 높이 모드(0.15)보다 엄격 — 10 cm 둔덕도 막힌다(trot 발 들림 4 cm) |

- velocity 모드는 경사에서 몸체 pitch가 굳어(VelocityControl이 매 스텝 회전 속도를 덮어씀) 경사 뒤 평지에서 몸체가 뜬다 — 경사로 판정은 legged 기준으로 맞췄다.
- 실측(2026-11-27): unity_plant legged + mpc 1랩 3/3 완주(헤드리스 515.6·539.1 s, Unity Play 동시 sim 370 s·RTF 0.25·막힘 0), 전도 0, 경사로 이탈 0(헤드리스). 막힘은 웨이포인트 너머 벽 앞 도착 직전 1프레임(플래너 헤딩 스캔 1.5 m) — 기록 재생으로 판정 오판 아님 확인. 기본(끔) corridor·factory 회귀 없음 — REPORT §3.
- 검증: 합성 라이다 장면 23개(`test/test_traversability.py` — 직진 통과/막힘 16개는 기존 높이 규칙이 5개 실패, 그 밖에 옆 계단 경계·0.9 m 통로·중력 보정(pitch·roll)·사각 안 낙차·몸체 높이 어긋남). 회전·roll·첫 점 규칙·부유 보정을 하나씩 지운 변이를 모두 잡는다 + unity_plant 실측 기록 오프라인 재생(vault `DT-작업노트-2026-11-27-C안-경사-인지-구현`).

## 발 디딤 지도 `foothold_map:=true` (로드맵 6, 옵트인)

`walk.launch.py foothold:=true`(기본 `foothold_map:=lidar`)가 켠다. 단독으로는 `ros2 run elevation_map elevation_map_node --ros-args -p foothold_map:=true`. 기본 `/elevation_map` 출력은 그대로다.

라이다 최저 빔(−0.5 rad)의 첫 지면 링이 몸체 약 1.17 m 앞(라이다 높이 0.56 m / tan 0.5 + 장착 x 0.15)이라, 로봇 중심 격자로는 발밑이 스캔마다 비어 있다. 그래서 1~2 m 앞에서 본 셀을 세계 좌표로 기억했다가, 발이 그 자리에 닿을 때 쓴다(`elevation_map/foothold_map.py`).

- **출력 `/foothold_map`**(sensor_msgs/PointCloud2, `frame_id` odom): 관측 셀 중심 x·y와 높이 z(odom 절대 높이). 몸체 반경 1.4 m 안만 보낸다. 셀 인덱스는 floor(x / 0.025) — `walk_node`의 `CellMap`과 같은 규약이다.
- **좌표 변환**: 점마다 그 스캔을 받았을 때의 최신 몸체 위치(`/odom` x·y·z), yaw(`/odom`), roll·pitch(`/imu`), 라이다 장착 위치(0.15, 0, 0.20)를 반영한다. 스캔 시각으로 보간하지 않아 0.3 m/s에서 최대 약 6 mm 어긋난다. `/odom` z가 있어야 계단을 오르내리며 쌓은 셀이 맞으므로, 다리 스택 변환 모델의 `odom_3d`(OdometryPublisher `dimensions` 3)가 필요하다. `walk.launch`가 라이다 지도일 때 자동으로 켠다. `/odom`이 아직 없거나 `/imu` 자세가 없거나 0.5 s 넘게 낡으면 누적을 보류한다.
- **누적**: 4 m 창이 로봇을 따라 셀 단위로 옮겨 다닌다(보간 없음). 창 중심에서 0.5 m 벗어나면 옮긴다. 1.0 m였을 땐 옮기기 직전 창 앞끝(1.0 m)이 첫 지면 링보다 가까워 1 m마다 12~18 cm 띠가 영영 미관측이었다. 스폰 + 1.0 m 띠는 계단 첫 단 앞면에 떨어졌다. 셀은 스캔마다 그 셀 최대 높이를 받는다. 기존 값과 차이가 `jump` 1.5 cm 이내면 평균하고(관측 수를 10에서 멈춘 누적 평균 — 10회 뒤로는 가중 1/10 지수 이동 평균), 넘으면 높은 값을 보존한다. 공간으로는 흐리지 않는다. 미관측 구멍은 관측 이웃 3개 이상이고 이웃 높이차가 1.5 cm 이하일 때만 이웃 평균으로 메운다.
- **알려진 한계**:
  - 내림 모서리 바로 뒤 30~45 cm는 끝내 관측되지 않는다. 멀리서는 모서리에 가리고, 가까이에선 약 1.17 m 사각 안이다. `walk_node`는 미관측을 장애물이 아닌 더 낮은 지면으로 본다.
  - 내림 모서리 뒤 2.5~5 cm 셀에 윗단 높이가 번진다. 높은 값 보존 규칙과 모서리 반사 탓으로 본다.
  - 계단 캡처 지도(네이티브)에서 오름 단 모서리 위치는 1셀(2.5 cm) 이내로 맞고, 단 윗면 셀 간 높이 차는 ±7 mm다.

| 이름 | 기본 | 뜻 |
|---|---|---|
| `foothold_map` | false | 켜면 `/foothold_map`도 발행 |
| `foothold_res` | 0.025 | 셀 크기(m) — `walk_node` `fh_map_res`와 같게 |
| `foothold_size` | 4.0 | 누적 창 한 변(m) |
| `foothold_radius` | 1.4 | 발행 반경(m) |
| `foothold_tilt_max_deg` | 45.0 | 몸체가 이보다 기울면(전도) 누적·발행 중단 |
| `foothold_tilt_ok_deg` | 10.0 | 이보다 다시 서야 지도를 새로 시작 — 기립 중 스캔도 버림 |

- **전도 중 누적 중단**: |roll|·|pitch|가 45°를 넘으면 스캔을 버리고, 10° 미만으로 다시 서면 지도를 새로 만든다(`foothold_map.tipped`). 관절 기립 재개 직후 발밑 셀이 +1 m 근처로 오염돼 다시 넘어졌기 때문이다. 높은 값 보존 규칙 탓에 오염이 지워지지 않았다. `walk_node`의 앵커 잔차 검사와 `_resume` 지도 비움이 뒤를 받친다(mpc_controller README "모듈1 5기능 통합").
- 검증(`test/test_foothold_map.py`, 14개 — 함수 11개, roll·pitch·yaw 매개변수화 4조합 포함):
  - 자세별 지면점이 세계 높이 0에 놓인다. 라이다 장착 위치를 반영한다. 몸체 높이 두 곳에서 본 단 높이가 일치한다.
  - 지나간 셀이 유지되고 스캔 평균으로 잡음이 줄어든다. 파이프 봉우리가 바닥 반사와 평균되지 않는다.
  - 창이 이동해도 겹친 셀이 남는다. 평탄한 이웃만 구멍을 메운다. `min_range` 안 자기 반사를 버린다.
