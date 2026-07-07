# PROGRESS.md — 작업 진행 기록 (map + waypoint 담당)

이 파일은 세션 간 인수인계용 작업 로그다. **다음 작업 시작 전 CLAUDE.md와 함께 반드시 확인.**
새 작업 세션마다 맨 위에 새 항목을 추가한다 (최신이 위).

---

## 2026-07-05

### 한 일
1. **`centerline_extractor_node` 신규 구현** (`algorithms/planning/planning/centerline_extractor_node.py`)
   - 입력: 점유격자 지도(`map.yaml`+이미지) + 트랙 회랑 위의 seed 좌표(차량 스폰 위치)
   - 알고리즘: 벽 성분을 hole-fill해 지도 테두리에 안 닿는 최대 solid를 "안쪽 섬"으로 식별 →
     안쪽 섬까지 거리(EDT)와 바깥벽까지 거리(EDT)가 같아지는 **등거리 능선**을 트랙 중심선으로 추출 →
     최근접 이웃 그리디로 루프 순서화 → 0.25m 간격 균일 재샘플링 → **스폰 heading(`seed_yaw`)과
     진행 방향이 반대면 전체 뒤집기** (안 하면 pure_pursuit이 역방향 라인에 낚여 벽에 붙음 — 실측으로 발견)
   - 서비스 `~/extract`(Trigger), 토픽 `/planning/centerline`(Path, RViz 확인용)
   - `setup.py` entry_point, `algorithms/planning/config/params.yaml`,
     `algorithms/f1tenth_bringup/launch/autonomy.launch.py` 등록 완료
2. **levine 트랙 실제 waypoint 생성** — 기존 `waypoints.csv`는 지도와 무관한 가짜 5m 사각형 데모 데이터였음.
   centerline_extractor로 279개 waypoint(64.4m 루프) 생성해 교체.
3. **gap_follow_node 버그 수정** (`algorithms/control/control/gap_follow_node.py`)
   — `_best_point_in_gap`이 `max_range`로 클리핑된 동률 구간에서 항상 첫 인덱스(한쪽 벽 방향)를
     선택해 벽 쪽으로 쏠리던 문제. 동률 구간의 중앙 인덱스를 선택하도록 수정.

### 검증 결과 (컨테이너 `f1tenth_gui2`, GUI/RViz 포함)
- `colcon build` 전체 패키지 에러 없음
- centerline_extractor 단독 실행 → `/sim_ws/src/planning/waypoints/waypoints.csv`에 279 waypoint 저장 확인
- **주행 검증 스크립트**(`/tmp/watch_drive.py`, odom+scan 구독해 이동거리/고착/벽근접 판정)로 42초 관찰:
  총 이동거리 38.3m, 고착 0회, 벽 근접(<0.2m) 0회, 벽 거리 0.7~1.0m 유지하며 트랙 중앙 주행 — **PASS**
- (수정 전 데모 CSV로는 벽을 반복적으로 스치며 safety_brake가 계속 개입 — FAIL 확인 후 원인 진단)

### 커밋
- `2e807f5` centerline_extractor_node 구현 — 지도에서 waypoint 자동 추출
- `aefa29e` README 업데이트 로그에 7/5 작업 내역 추가
- 둘 다 `origin/main`에 push 완료

### 남은 이슈 / 다음에 할 일
- **속도**: 지금 waypoints.csv는 전 구간 `speed=1.0` 고정. `velocity_profile_node` 또는
  `race_line_optimizer_node`를 돌려 곡률 기반 속도/레이싱 라인 입혀야 함 — **다음 세션 최우선 후보**
- `centerline_extractor_node`의 `seed_x/seed_y/seed_yaw`는 levine 맵 기준(0,0,0)으로 하드코딩됨.
  다른 지도(SLAM으로 새로 딴 지도 등) 적용 시 스폰 좌표에 맞게 재조정 필요
- 등거리 능선 추출 파라미터(`ridge_eps_px`, `min_clearance_px`)는 levine 맵에서만 검증됨.
  폭이 크게 변하는 트랙이나 노이즈 있는 실제 SLAM 지도에서는 재튜닝 필요할 수 있음
- lap_timer_node로 실제 랩타임 아직 측정 안 해봄

---

## 2026-07-04

### 한 일 — map 쪽
- 세션 시작 시점에 이미 미커밋 상태로 존재하던 SLAM/AMCL 로컬라이제이션 확장
  (`amcl_bridge_node.py`, `amcl_params.yaml`, `slam_toolbox_params.yaml`, `localization_mode` 4단계
  분기)을 이어받아 빌드·검증하고 버그 3건 수정:
  1. nav2_amcl이 lifecycle 노드인데 관리자가 없어 영원히 unconfigured → `nav2_lifecycle_manager`
     (autostart) 두 launch 파일에 추가
  2. 시뮬에서 slam_toolbox가 스캔 전량 드롭 (odom/base_link TF가 시뮬엔 없음) →
     sim/real 분기로 프레임 오버라이드(`odom_frame: map`, `base_frame: ego_racecar/base_link`,
     지도 토픽 `/slam_map`으로 분리)
  3. `gym_bridge.py`의 LaserScan `angle_max` 계산이 실제 빔 개수와 안 맞아 슬램이 "1080 vs
     expected 1081"로 스캔 거부 → 마지막 빔 각도 기준으로 재계산
- levine 지도를 `localization/maps/map.yaml`+`map.png`로 연결 — `map_server_node`가 참조하는
  경로에 지도 파일이 아예 없었음

### 한 일 — waypoint 쪽
- `race_line_optimizer_node` 버그 수정: 트랙 폭 제약이 반복당 이동량만 클립하고 누적 이탈은
  무제한이라 최적화 라인이 벽을 뚫을 수 있었음 → 원본 중심선 기준 누적 이탈을 클립하도록 수정
- `velocity_profile_node` / `race_line_optimizer_node` 로드 시 루프클로저 중복 끝점(첫=끝) 제거
  안 하면 순환 곡률 계산이 오염돼 출발선 곡률이 0으로 나와 거기서 최고속도 나던 문제
- **속도 파이프라인 연결(가장 중요한 구조적 수정)**: `velocity_profile`/`race_line_optimizer`가
  계산한 CSV speed가 `pure_pursuit_node`에 전혀 반영 안 되고 있었음(자체 target_speed만 사용).
  `Path.pose.position.z`에 speed 인코딩하는 관례 도입 →
  `waypoint_planner_node`/`waypoint_manager_node`(발행) → `path_smoother_node`(스플라인 재샘플링 시
  z 선형보간 유지) → `pure_pursuit_node`의 신규 파라미터 `use_path_speed`(기본 true, z≈0이면
  기존 target_speed 방식 자동 폴백)로 소비

### 검증 결과
- 컨테이너에서 전체 스택(28개 노드) 기동, `/localization/odom → /planning/path →
  /pure_pursuit/drive → /drive` 전 구간 흐름 확인
- `/planning/path`, `/planning/smooth_path` 모두 z에 speed 실림, pure_pursuit
  `use_path_speed: True` 반영 확인
- slam 모드: 차량 주행 → 실시간 매핑 → `/slam_map` 발행 → `save_map` 서비스로 저장까지 전 과정 동작
- amcl 모드: lifecycle `active [3]` 도달까지 확인 (완전 동작은 odom TF 있는 실차 전용)

### 발견한 것 (당시엔 못 고침, 7/5에 해결)
- 실제 GUI로 돌려보니 `waypoints.csv`가 levine 지도와 무관한 가짜 사각형이라 pure_pursuit이
  벽을 박으며 주행 — **이게 7/5 centerline_extractor_node 작업의 계기가 됨**

### 커밋
- `c39e2b2` 로컬라이제이션 백엔드 확장(SLAM/AMCL) + 웨이포인트 속도 파이프라인 연결 — 버그 3건 수정
- `74b0abb` README 업데이트 로그에 7/4 작업 내역 추가

### 팀 공유 필요 사항
- `pure_pursuit_node`(control 패키지, control 담당 팀원 영역) 수정함 — `use_path_speed` 파라미터
  추가 + lookahead 반환값 4개로 변경. 담당 팀원에게 공유 필요
- SLAM/AMCL 로컬라이제이션 확장이 map 담당 범위인지 팀 내 역할 분담 재확인 필요
  (map_server_node는 명확히 map 담당이지만 particle_filter/slam/amcl 백엔드 선택은 애매함)

---

## 미해결 잡음 (다음 세션에서 정리)
- `algorithms/planning/logs/`, `algorithms/planning/waypoints/lap_times.txt`,
  `algorithms/planning/waypoints/sectors.csv` — 컨테이너 안에서 root로 생성된 테스트 실행
  아티팩트. git에는 미포함이지만 워킹 디렉토리에 계속 남아 `git status`에 잡힘.
  `.gitignore`에 추가하는 게 나을지 검토
