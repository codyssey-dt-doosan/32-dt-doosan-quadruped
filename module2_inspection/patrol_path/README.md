# patrol_path

담당: **태우**

복도/공장 웨이포인트와 점검 정차점을 순회한다.

```bash
ros2 launch patrol_path patrol_path.launch.py
```

`patrol_repeat:=false`이면 마지막 경유점에서 재출발하지 않고 정지한다. 최종 도착 반경(0.4 m) 안에서 속도 0.05 m/s 미만을 시뮬레이션 시간 2초간 관측하면 `complete:<마지막 경유점>` 상태가 된다. `/tmp/patrol-timing.json`은 실제 경과 시간과 `target_wall_seconds`(기본 180초) 비교 결과를 기록한다. 목표 시간은 시뮬레이션 시간을 배속하거나 물리를 생략하는 제어값이 아니다.
