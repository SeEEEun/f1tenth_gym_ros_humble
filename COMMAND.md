# COMMAND.md — 검증에 사용한 커맨드 모음

PROGRESS.md 2026-07-04 / 2026-07-05 세션에서 실제로 실행하고 확인한 명령어 정리.
전부 levine 맵(`maps/levine.png`) 기준. 컨테이너 `f1tenth_gui2` (GUI/RViz 포함) 안에서 실행.

---

## 1. 빌드

```bash
colcon build --packages-select localization planning control safety f1tenth_bringup
```

- 확인: 에러 없이 종료되는지만 체크. 개별 패키지만 고칠 땐 `--packages-select`에 해당 패키지만 지정.

---

## 2. 시뮬레이터 기동

```bash
# 기본 (localization: passthrough)
ros2 launch f1tenth_bringup autonomy.launch.py drive_mode:=sim

# particle filter 로컬라이제이션
ros2 launch f1tenth_bringup autonomy.launch.py drive_mode:=sim localization_mode:=particle_filter

# SLAM (시뮬에선 /slam_map 으로 분리 발행, /map과 충돌 안 함)
ros2 launch f1tenth_bringup autonomy.launch.py drive_mode:=sim localization_mode:=slam

# 저장된 맵으로 AMCL/particle_filter 실행
ros2 launch f1tenth_bringup autonomy.launch.py drive_mode:=sim localization_mode:=amcl \
  map_yaml:=/sim_ws/src/localization/maps/levine_slam.yaml

# localization 패키지만 단독 실행할 때도 같은 인자 사용 가능
ros2 launch localization localization.launch.py localization_mode:=particle_filter \
  map_yaml:=/sim_ws/src/localization/maps/levine_slam.yaml
```

기동 후 기본 헬스체크:

```bash
ros2 node list                       # 28개 노드 등재 확인
ros2 topic list | grep -E "planning|pure_pursuit|drive|localization"
ros2 topic echo /localization/odom --once
ros2 topic echo /planning/path --once
ros2 topic echo /pure_pursuit/drive --once
ros2 topic echo /drive --once
```

---

## 3. 웨이포인트 속도 파이프라인 확인 (7/4)

`Path.pose.position.z`에 speed가 실려서 pure_pursuit까지 전달되는지 확인:

```bash
ros2 topic echo /planning/path --once | grep -A1 "position:"
ros2 topic echo /planning/smooth_path --once | grep -A1 "position:"
ros2 param get /pure_pursuit_node use_path_speed   # True 확인
```

---

## 4. SLAM 저장 / AMCL 상태 확인 (7/4)

```bash
# slam 모드로 주행 후 지도 저장
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
  "{name: {data: '/sim_ws/src/localization/maps/levine_slam'}}"

# amcl lifecycle 상태 확인
ros2 lifecycle get /amcl
```

---

## 5. centerline_extractor_node — waypoint 자동 생성 (7/5)

```bash
ros2 run planning centerline_extractor_node
# 또는 autonomy.launch.py에 등록된 상태로 launch 후
ros2 service call /centerline_extractor_node/extract std_srvs/srv/Trigger {}
```

SLAM으로 저장한 맵에서 바로 waypoint를 만들려면:

```bash
ros2 launch f1tenth_bringup autonomy.launch.py drive_mode:=sim \
  map_yaml:=/sim_ws/src/localization/maps/levine_slam.yaml \
  centerline_auto_extract:=true
```

다른 SLAM 맵에서 seed나 threshold 조정이 필요하면:

```bash
ros2 launch f1tenth_bringup autonomy.launch.py drive_mode:=sim \
  map_yaml:=/sim_ws/src/localization/maps/my_track.yaml \
  centerline_auto_extract:=true \
  centerline_seed_x:=0.0 centerline_seed_y:=0.0 centerline_seed_yaw:=0.0 \
  centerline_ridge_eps_px:=1.5 centerline_min_clearance_px:=2.0
```

`waypoint_planner_node`는 CSV 변경을 자동 감지한다. 수동 반영이 필요하면:

```bash
ros2 service call /waypoint_planner_node/reload std_srvs/srv/Trigger {}
```

확인:

```bash
ros2 topic echo /planning/centerline --once     # RViz에서 라인 형태 확인용
cat /sim_ws/src/planning/waypoints/waypoints.csv | wc -l   # 279개 생성 확인
```

- seed 좌표(`seed_x/seed_y/seed_yaw`)는 levine 맵 스폰 지점(0,0,0) 기준 하드코딩됨. 다른 맵 쓰려면 재조정 필요.

---

## 6. 주행 검증 (waypoints.csv 교체 전/후 비교, 7/5)

컨테이너 안 `/tmp/watch_drive.py` (odom + scan 구독, 이동거리·고착·벽근접 판정 스크립트, repo에는 없음)로
42초간 관찰:

```bash
python3 /tmp/watch_drive.py
```

- **가짜 5m 사각형 CSV** (교체 전): 벽을 반복적으로 스치며 safety_brake 계속 개입 — FAIL
- **centerline_extractor로 생성한 279 waypoint CSV** (교체 후): 총 이동거리 38.3m, 고착 0회,
  벽 근접(<0.2m) 0회, 벽 거리 0.7~1.0m 유지 — **PASS**

수동으로 같은 걸 보려면:

```bash
ros2 topic echo /ego_racecar/odom
ros2 topic echo /scan --once
ros2 topic echo /safety_brake_node/status   # 있다면
```

---

## 7. gap_follow_node 버그 확인 (7/5)

동률 구간에서 벽 쪽으로 쏠리던 문제 수정 후:

```bash
ros2 launch f1tenth_bringup autonomy.launch.py drive_mode:=sim
# behavior_selector가 /scan 기반으로 gap_follow로 전환되는 상황 유도 후
ros2 topic echo /gap_follow/drive
```

---

## 미검증 / 다음에 확인할 것

- `lap_timer_node`로 실제 랩타임 측정 아직 안 함
- `velocity_profile_node` / `race_line_optimizer_node`로 곡률 기반 속도 입힌 뒤 재검증 필요
  (현재 waypoints.csv는 전 구간 speed=1.0 고정)
