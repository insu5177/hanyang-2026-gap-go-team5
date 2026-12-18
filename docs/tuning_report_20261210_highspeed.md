# F1TENTH 2026-12-10 주행 튜닝 & 고속 테스트 분석 리포트 (`고속 충돌 조금`)

- **작성 시각**: 2026-12-10 23:37 KST
- **브랜치 / 워크스페이스**: `integrated/track-live` (`/home/hyu/f1tenth_final_ws/f1tenth_final_ws-1`)
- **기준 체크포인트**:
  - **저속 완료 기준**: 커밋 `0da3f98` / 태그 `low-speed-complete-20261210` / 제어 설정 백업 `/home/hyu/control_verified.yaml.low_speed_complete_20261210`
  - **현재 고속 기준 (`고속 충돌 조금`)**: 태그 `high-speed-minor-collision-20261210` / 제어 설정 백업 `/home/hyu/control_verified.yaml.high_speed_minor_collision_20261210`
- **최신 주행 기록 (ros2 bag)**: `/home/hyu/f1tenth_final_ws/f1tenth_final_ws-1/runs/integrated_telemetry_20261210_232954` (`159.8초`, `69.9 MiB`, `48,474` 메시지)

---

## 1. 오늘(2026-12-10) 전체 파라미터 & 코드 수정 내역

### 1-1. 저속 완료 단계 (`e8e4ef6 → 0da3f98`, 태그 `low-speed-complete-20261210`)
1. **카메라 지연·CPU 스로틀링 해소**
   - `bev_node.py`: 퍼블리셔 큐 깊이 `10 → 1` (프레임 적체 제거)
   - `tools/start_track_20261210.sh`: `OPENBLAS/OMP/MKL/NUMEXPR_NUM_THREADS=1` 적용 → `sac_hybrid` CPU `340% → 43.3%`, 카메라 실효 주기 `12.9 → 20.9 Hz`, 종단간 지연 p50 `157.8 → 127.5 ms`
2. **카메라 직선 와리가리·코너 조기 이탈·저조도 차선 인식 개선**
   - `switch_track.yaml`: `lane_detection` `kp: 2.8 → 1.6`, `target_y: 385.0`
   - `stamped_lane_node.py`: 근거리 헤딩 감쇠(`near_pts y ≥ 375`, 가중치 `0.55`) 추가, 중복 1차 EMA 제거, `ESTIMATED` 코너 게인 `1.65배` 분리
   - `core.py`: 불연속 `10°` 필터 → 연속 soft-knee(`deadzone 0.015`, `scale 0.65~1.0`, `alpha 0.70`)로 교체; `camera → lidar` 전환 시 `walls == 1 & ESTIMATED`에서 급코너 중(`|steer| ≥ 0.12`) 조기 전환 차단
   - `lane_detection.py`: 저조도(`L 중앙값 < 100`) 적응형 노란 차선 임계값 (`b_floor 140 → 133`, `b_off +12 → +7`, `S ≥ 25, V ≥ 15`)
3. **라이다 장애물 충돌 및 과전류 컷(`CONTROLLER_STOP`) 해소**
   - `/home/hyu/control_verified.yaml`: `motor_current_hard_limit: 18.0 → 38.0 A`
   - `switch_track.yaml`: `sac_hybrid.car_half_width: 0.13 → 0.19 m` (실차 반폭 `0.175 m` + 여유)
   - `v14/gap_controller.py`: `bubble_radius: 0.18 → 0.28 m`, `clearance_limit: max(0.75, max_clearance - 0.15)`, 여유 거리 가중치 `0.8 → 1.6`, 직진 편향 페널티 `0.25 → 0.10`

### 1-2. 고속 랩타임 단축 단계 (`0da3f98 → 현재`, 태그 `high-speed-minor-collision-20261210`)

#### A. 모터 제어기 (`/home/hyu/control_verified.yaml`)
| 파라미터 | 저속 완료 기준 | 현재 고속 기준 | 변경 이유 |
| --- | ---: | ---: | --- |
| `speed_max` | `4.0` | **`4.8`** | 고속 직선 상한 확보 |
| `speed_hard_limit` | `4.3` | **`5.1`** | 고속 안전 상한 |
| `accel_max` | `0.8` | **`6.3`** | 저속→고속 탈출 가속 펀치 대폭 상향 |
| `drive_max` | `5.0 A` | **`25.0 A`** | 강한 가속 전류 허용 (`hard_limit 38 A` 내) |
| `brake_max` | `12.0 A` | **`20.0 A`** | 고속 코너·장애물 앞 짧은 제동 |
| `ff_accel` | `0.0` | **`3.5`** | 가속 피드포워드 전류 추가 |
| `kp` | `12.0` | **`16.0`** | 속도 추종 응답 강화 |
| `current_slew` | `50.0` | **`100.0`** | 전류 명령 상승 속도 상향 |
| `corner_min` | `1.0` | **`2.10`** | 고속 코너링 속도(1.5배) 병목 해제 |
| `steering_rate` | `1.5` | **`2.8`** | 고속 장애물 회피 조향 응답 단축 |
| `servo_offset` | `0.4554` | `0.4554` | 유지 (다음 테스트에서 미세 보정 예정) |

#### B. 섹션 스위치 & 런치 (`switch_track.yaml`, `start_track_20261210.sh`, `launch`, `node.py`, `camera_node.py`, `sac_node.py`, `v14_path_gate_logic_v03.py`)
| 항목 | 저속 완료 기준 | 현재 고속 기준 | 변경 이유 |
| --- | ---: | ---: | --- |
| `camera_track_speed` / `speed_max` | `3.0` | **`4.5`** | 직선 최고속도 상향 (`5.0`까지 검증 한도 확장) |
| `steering_rate_deg_s` / `controller_steer_rate` | `150.0` / `1.50` | **`250.0` / `2.80`** | `control_verified.yaml`과 동기화 |
| `lidar_speed_recovery_accel` | `1.8` | **`7.3`** | 감속 후 즉각 재가속 |
| `transition_s` / `transition_factor` | `0.05` / `1.0` | **`0.35` / `0.85`** | 모드 전환 직후 급발진 방지 및 정렬 |
| `brake_decel` / `brake_latency` | `4.0` / `0.20` | **`6.5` / `0.10`** | 고속에서 가드 정지거리 과다 계산으로 인한 `0°` 잠김 해소 |
| `steer_bias_rad` | `0.0` | **`+0.105`** | 카메라 우측 쏠림 좌측 보정 |
| `sac_node.py` `gap_steer` 클립 | `±0.45 rad` | **`±0.418 rad`** | **`invalid command` 오작동 급정지 버그 완전 제거** |

#### C. 카메라 & 라이다 제어 로직 (`stamped_lane_node.py`, `core.py`, `v14/gap_controller.py`)
- **`stamped_lane_node.py`**:
  - 직선 `cam_scale: 0.72 (2.16 m/s) → 0.92 (4.14 m/s)`
  - 코너 진입 첫 감속: 순수 곡률 `bend_diff = |far_x - near_x| / center > 0.16` 감지 시 `0.35초` 동안 `cam_scale = 0.18 (0.81 m/s)` 래치
  - 코너 회전 중 속도: `0.28 → 0.47` (`~2.12 m/s`, `ESTIMATED: 0.50`)
  - 우회전(`raw_norm > 0`) 게인 `0.90배` 완화
- **`core.py`**:
  - 오도메트리 정상 속도 한도 `4.3 → 5.5 m/s`
  - `COLLISION_GUARD` 시 반대 방향 `+20°` 반사 잠금(`hold_collision_steer`) 해제 → 현재 안전 조향(`steer`) 유지
  - `lidar → camera` 전환 시 `walls == 0 & BOTH_LANES`이면 가드 잠금 즉시 해제
  - `camera → lidar` 급코너 출구 `NO_LANE` 시 `walls < 2 & |steer| ≥ 0.24`이면 최대 `0.30초` 회전 유지 후 정렬 전환
  - 카메라 코너 속도 캡: `0.75 → 2.15 m/s` (`ESTIMATED: 0.95 → 2.25 m/s`)
  - 라이다 전방 감속: `front_min < 1.90 m`부터 최저 `1.85 m/s` (조향 감속 `2.30 m/s`)
- **`v14/gap_controller.py`**:
  - `lookahead: 2.4 → 2.8 m`, `bubble_distance: 2.8 → 3.2 m`, `bubble_radius: 0.28 → 0.29 m`
  - 버블 팽창 시 `[::2]` 건너뛰기 제거(전 빔 사용), 직진 편향 페널티 `0.08 → 0.03`
  - **비대칭 히스테리시스**: 직진(`|prev| < 0.10`)→회피 시작 `0.06`, 회피 중 반대 부호 뒤집기 `0.35`
  - `max_speed: 2.35 → 4.35 m/s`, `max_speed_rise_per_scan: 0.22 → 1.00`, 스캔당 조향 `±0.20 → ±0.30 rad`
  - 거리별 속도: `[0.45, 0.90, 1.40, 1.95, 2.55] → [1.50, 1.85, 2.35, 3.15, 4.35]`

---

## 2. 최신 주행(`232954`) 데이터 분석 결과 & 확인된 성과

### 확인된 개선 성과
- **`invalid_command` 급정지 (`sac_node.py` 버그)**: 기존 수십 회 → **`0회`**로 완전 해소
- **`COLLISION_GUARD` `+20°` 벽 돌진**: **`0회`**로 완전 해소
- **장시간 연속 고속 주행**: `Seg 5` **`41.4초`** 연속 자율 주행, 최고 실속도 **`2.97 m/s`**

### 남은 4가지 문제점의 데이터 원인 및 다음 테스트 해결 방향

#### ① 처음 두 바퀴: 왼쪽 카메라 코너 감속 부족 → 라이다 전환 시 이탈 (`t=21.9~22.5s`, `t=80.0~80.8s`)
- **데이터 원인**:
  - `t=21.94` (`od=2.87 m/s`) 및 `t=80.05` (`od=2.83 m/s`)에서 `sc=0.18 (cmd=0.81 m/s)` 첫 감속은 정상 발동했으나, **고정 시간 `0.35초` 래치가 `t=22.35` (`od=1.88 m/s`) / `t=80.44` (`od=2.34 m/s`)에 너무 빨리 종료**되며 `cmd=2.12 m/s`로 재가속됨 → 고속 관성으로 `NO_LANE / RECOVERY` 이탈.
- **해결 방향 (다음 테스트)**:
  - 첫 감속을 `0.35초` 고정 타이머로 끊지 말고, **최소 `0.55~0.65초` 유지 또는 실제 차속(`/vesc/odom`)이 목표 진입 속도(`~1.4 m/s`) 이하로 떨어질 때까지 유지**한 뒤 코너 회전 속도(`2.1~2.5 m/s`)로 가속하도록 변경.
  - 상단 1개 점 대신 상단 3~5개 웨이포인트 평균 곡률로 `0.15~0.20초` 더 일찍 첫 브레이크 시작.

#### ② 수동 복귀 후 자율 재개 시 장애물 충돌 (`Seg 3 t=61.0~62.3s`)
- **데이터 원인**:
  - `t=61.27` (`fm=1.13 m`)에서 `gap=[+20.0°]`로 왼쪽 회피를 잘 시작했으나, `t=61.45` (`fm=0.97 m`)에서 `gap=[+6.8°]`로 잠시 줄어든 직후 `t=61.64` (`fm=0.70 m`)에서 **`gap=[-4.0°]`로 반대 방향 전환**하며 장애물 정면(`fm=0.30 → 0.20 m`) 충돌.
  - 비대칭 히스테리시스 경계(`0.10 rad = 5.7°`) 근처로 각도가 잠깐 줄어들며 방향 고정이 풀림.
- **해결 방향 (다음 테스트)**:
  - `gap_controller.py`에서 `front_m < 1.3 m` 구간에 들어오면 **회피 방향 부호(`+` 또는 `-`)를 `0.4~0.5초`간 명시적으로 고정(sign lock)**하고, 히스테리시스 임계각을 `0.10 → 0.05 rad`로 축소.

#### ③ 다른 방향 카메라 구간에서 약간 튀려고 함 (`Seg 5 t=116.5~117.5s`)
- **데이터 원인**:
  - 코너 탈출 직후 `t=116.49` (`od=1.82 m/s`, `str=-7.0°`) → `t=116.71` (`cmd=4.14 m/s`)로 **단 1프레임 만에 목표 속도가 `2.12 → 4.14 m/s`로 급점프**(`accel_max: 6.3`)하면서 차체가 `str=+13.7° → -3.7°`로 살짝 출렁임.
- **해결 방향 (다음 테스트)**:
  - 카메라 모드에서 코너 탈출 시 `|str| > 5°`인 동안은 직선 최고속도(`4.14 m/s`)로 즉시 점프하지 않도록 **출구 속도 상승 램프** 추가 + 고속(`> 2.0 m/s`) `BOTH_LANES` 조향 EMA `alpha: 0.70 → 0.55`로 미세 안정화.

#### ④ 오른쪽 돌 때 안쪽 라인 / 왼쪽 돌 때 바깥 라인 지속
- **데이터 원인**:
  - `steer_bias_rad: +0.105`는 `core.py`의 soft-knee 데드존·`0.65` 스케일링 앞에서 적용되어 상당 부분 감쇠되며, 근본적인 **기계적 서보 중립(`servo_offset: 0.4554`)이 우측으로 소폭 틀어져 있음** (이전 `0.435`는 `-0.020`으로 과보정).
- **해결 방향 (다음 테스트)**:
  - `steer_bias_rad`를 `0.060`으로 낮추고, `control_verified.yaml`의 `servo_offset`만 **`0.4554 → 0.448`** (`-0.007`, 아까의 1/3 수준)으로 미세 조정해 직선·좌/우 코너 중앙 정렬.
