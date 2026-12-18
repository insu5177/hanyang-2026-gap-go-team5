# F1TENTH 5조 카메라·LiDAR 구간 전환 v0.3

v0.2를 기반으로 한 ROS 2 Humble 패키지다. 카메라와 Gap Follow의 주행 후보를 안전 감시를 거쳐 선택한다. 기본 출력은 `/switch/drive_preview`다.

## 실행

```bash
cd ~/f1tenth_final_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to f1tenth_section_switch
source install/setup.bash
ros2 launch f1tenth_section_switch section_switch_bringup.launch.py
```

기본 통합 launch는 Gap Follow, 카메라 명령 어댑터와 전환 노드를 실행한다. 스캔, odometry와 카메라 입력은 외부에서 공급한다. 외부에서 `/gap_cmd`를 발행할 때는 `start_gap:=false`를 사용한다. `section_switch.launch.py`는 어댑터와 전환 노드만 실행한다.

## 실측 차체와 LiDAR 설정

기본 통합 launch는 `config/switch.yaml`을 Gap Follow와 전환 노드에 함께 전달한다. 두 노드는 공통 블록 `/**`에서 뒤차축 중심을 기준으로 한 실측 치수를 사용한다.

| 항목 | 적용값 |
|---|---|
| 차체 폭 × 길이 | 35 × 60 cm |
| 뒤차축 중심에서 앞끝·뒤끝까지 | 앞 36 cm, 뒤 24 cm |
| 뒤차축 중심에서 LiDAR 스캔 중심까지 | 전방 20 cm |
| LiDAR 스캔 중심에서 차체 앞끝·뒤끝까지 | 앞 16 cm, 뒤 44 cm |
| Gap Follow 갭 탐색 반경 | 10 cm |
| 전환 노드 충돌 여유 | 가장자리마다 2 cm, 검사 직사각형 39 × 64 cm |

별도 YAML을 사용할 때는 두 노드에 적용할 차체 치수, 휠베이스, LiDAR yaw, 조향 상한·속도와 스캔 타임아웃을 공통 블록에 두고, 갭 탐색 반경은 `reactive_node.ros__parameters.bubble_radius`에 둔다. 설정을 바꾸려면 YAML을 편집하고 두 노드를 재시작한다. 팀 Gap Follow의 설정 없는 단독 실행은 종전 기본값을 사용한다. 외부 `/gap_cmd`를 사용하는 경우에도 발행 노드에 동일한 차체 설정을 적용해야 한다.

LiDAR 스캔 중심이 차체 좌우 중심선에 있고 차량 정면을 향한다는 기존 가정과 휠베이스 33.02 cm를 유지했다. 갭 탐색 반경을 줄이면 후보 각도는 넓어지며 전환 노드의 39 cm 검사 폭은 그대로 적용된다. 실제 틈의 폭과 센서 장착값은 별도 확인이 필요하다.

## USB 1차 실험을 반영한 LiDAR 입력과 조향

`scan_clock:=ros`가 기본이며 스캔의 ROS 헤더 시각을 그대로 검증한다. 1차 기록과 같이 센서 상대 시각을 사용하는 TEA 입력은 `scan_clock:=sensor_relative`를 명시한다. 카메라 없이 LiDAR를 점검할 때는 미리보기 전용 프로필을 사용한다. 이 프로필에서도 스캔, odometry, 벽 판단과 안전한 LiDAR 후보가 필요하다.

```bash
ros2 launch f1tenth_section_switch section_switch_bringup.launch.py scan_clock:=sensor_relative lidar_only_preview:=true
ros2 topic echo /switch/status
ros2 topic echo /switch/gap_status
```

- 전환 노드는 원본 `/scan`을 구독하고 통합 Gap Follow에만 `/switch/scan_conditioned`를 발행한다. 거리와 강도를 복사하고 검증한 헤더 시각을 붙인다. 거리 배율은 1.0이다. 상대 시각 모드는 수신 기준으로 시각을 추정하며, 센서 시각과 실제 수신 시간 모두에서 0.3초 분량의 새 샘플을 확인한다. 통신이 끊겼다가 이어져도 센서 시각이 계속 진행됐다면 묵은 프레임을 새 기준으로 삼지 않는다. 공백 뒤 센서 시각이 역행하면 다시 관측을 확인한다. 이 방식의 시각은 센서와 카메라의 하드웨어 동기화 시각과 구분한다.
- 통합 Gap Follow는 거리 0m, NaN, 무한대와 범위 밖 빔을 갭 탐색에서 끊긴 구간으로 처리한다. 유효한 가까운 반사점은 즉시 검사하며, 뒤쪽을 포함해 실제로 측정된 점을 가능한 조향의 궤적 검사에 쓴다. 후보는 조향 변화율 범위 안에서 그 각도의 궤적을 직접 검사한다. `/gap_cmd`는 해당 스캔의 검증된 시각을 사용한다. 내부 스캔으로부터 발행된 후보만 연결되며, 전환 노드가 최종 판단을 맡는다.
- 구역 전체의 유효 거리 비율이 65%에 미달하면 벽의 부재나 전환 판단에 쓰지 않는다. 이미 정상 주행 중인 모드에서 새로 지나는 영역 전체가 관측되고 후보가 신선할 때만 제한적으로 계속 주행한다. 이때 가속하지 않으며 상한은 기존 복구 속도와 같은 0.5 m/s다. 이 분기는 출발, 모드 전환, 복구 주행에는 적용하지 않는다.
- 정상 LiDAR 주행에서 새 조향의 궤적에 미관측 영역이 있고 기존 조향의 궤적이 확인되면 기존 조향과 최대 0.5 m/s를 유지한다. 기존 조향에도 미관측 영역이나 충돌 위험이 있으면 정지한다. 비상정지에는 기존 래치가 적용된다.
- `/switch/status`에서 원본·정렬 스캔 시각, 시각 검증 결과, 구역별 유효 비율과 0m 빔 수를 확인할 수 있다. `/switch/gap_status`는 후보 각도·속도, 측정된 전방 빔 수, 예상 여유거리와 후보 계산 이유를 기록한다.

## 카메라 입력과 트랙 프로필

| 카메라 설정 | 입력과 실행 경로 |
|---|---|
| `camera_source:=external` | 외부에서 원본 이미지 stamp와 단일 프레임의 결과를 `/switch/camera_frame`에 발행한다. |
| `camera_source:=bev` | 외부 `/camera/bev/image_raw`를 받는다. 새 래퍼가 기존 차선 검출기의 한 콜백에서 중심점과 인식 상태를 얻는다. |
| `camera_source:=flir` | 기존 FLIR 보정 launch와 `image_proc`, 기존 BEV 노드에 동일한 래퍼를 연결한다. `spinnaker_camera_driver`와 `image_proc`가 필요하며 `serial`과 `camera_info_url`을 지정할 수 있다. |
| `camera_input_mode:=legacy` | 기존 헤더 없는 토픽은 개별 진단에 사용할 수 있다. 어댑터는 `LEGACY_UNVERIFIED`와 0속도를 보고한다. |

노란색 테이프만 사용하는 트랙에서는 BEV 또는 FLIR과 `track_profile:=course`를 함께 지정한다. 노란색 필터가 항상 삽입되며 `course`와 `external`의 조합은 거부한다. 기존 HSV 범위에 포함되는 노란색만 남기고 원본 헤더를 보존한다. 래퍼는 remap 후 실제 BEV 구독 토픽을 확인한다.

```bash
ros2 launch f1tenth_section_switch section_switch_bringup.launch.py camera_source:=bev track_profile:=course
ros2 topic echo /switch/status
ros2 topic echo /switch/drive_preview
```

## 카메라 데이터 계약

`/switch/camera_frame`은 `std_msgs/msg/String`으로 한 프레임에 해당하는 JSON을 전송한다. 필드는 `stamp_ns`, `frame_id`, `lane`, `path`, `normalized`다. `stamp_ns`와 `frame_id`에는 원본 BEV 영상의 값을 넣는다. `lane`은 `BOTH_LANES`, `ESTIMATED`, `NO_LANE` 중 하나다. `VALID_PATH`에는 유한한 `normalized` 값 −1~1이 필요하다. 정상 `NO_LANE`은 `INVALID_PATH`와 `null` 조향을 보낸다. 명시적 정지에는 `SAFETY_STOP`을 사용한다.

새 래퍼는 원본 검출기의 동일 콜백에서 받은 중심점으로 기존 차선 추종과 같은 정규화 조향식을 계산한다. 기존 헤더 없는 세 토픽에는 프레임 식별에 필요한 정보가 없다. 외부 팀 카메라의 직접 연결에는 담당자가 프레임 계약을 발행하거나 원본 stamp가 유지된 BEV를 제공해야 한다. 외부 발행자가 넣은 원본 시각의 정확성은 발행 측에서 보장해야 한다.

어댑터는 `/switch/camera_observation`에서 명령, 차선 상태, 정지 원인, 원본 stamp와 발행 시각을 한 메시지로 전달한다. `/camera_cmd`는 `AckermannDriveStamped` 진단 출력이고 전환기는 원자적 관측을 구독한다. 중복되거나 역순인 stamp는 새 관측으로 인정하지 않는다. 양의 명령은 원본 stamp와 수신 시각 모두 0.20초 이내여야 한다. 차선과 LiDAR 벽의 0.3초 확인은 새 샘플의 원본과 수신 시간 범위를 함께 검증한다.

카메라의 오른쪽 양수 정규화 값은 부호를 반전해 Ackermann 조향각으로 변환한다. **0.30 m/s와 0.35 rad는 미리보기용 임시값**이다. `ESTIMATED`는 카메라 모드 유지에 사용하며 기본 설정에서 새 진입을 허용하지 않는다.

## 복구와 조향

- 최초 출발은 LiDAR다. 한쪽 벽과 건강한 `NO_LANE`을 받아 출발할 수 있다. 카메라 미연결은 기본적으로 정지한다. `allow_lidar_without_camera`는 선택 정책이며 유효 벽과 안전한 경로가 있는 LiDAR 운행으로 제한한다.
- 차선 성공·벽 0개는 카메라, `NO_LANE`·벽 2개는 LiDAR를 선택한다. 벽 1개 또는 양쪽 벽과 차선이 함께 보이면 현재 모드를 유지한다.
- 정상 프레임의 `NO_LANE`일 때 카메라 모드에서도 독립적인 복구 명령을 계산한다. 이전 정상 주행, 양의 최신 LiDAR 명령, 유효 스캔·odometry, 충돌 여유와 정지 요청의 부재가 필요하다. 통신 중단, 무효 경로, NaN·범위 초과 조향과 안전 정지는 별도 상태다.
- 복구는 0.5 m/s와 직전 속도 중 낮은 상한을 사용하고 가속하지 않는다. 조향은 직전 기준 ±10° 이내다. 0.6 m부터 추가 감속하며 제동거리를 포함해 1 m 이내 정지를 목표로 한다. 거리 예산을 소진하거나 안전 정보가 끊기면 정상 관측이 확인될 때까지 정지한다.
- 벽 검출은 좌우 ±30~90°, 거리 1 m, 전후 길이 0.4 m 이상을 유지한다. 65% 측정 비율과 별개로 제동거리까지 예상 차체가 새로 지나가는 앞·측면·뒤 영역의 각도, 측정거리와 첫 반사 뒤의 가림을 검사한다. 현재 차체가 점유한 영역은 새 주행 영역에서 제외한다. NaN, 범위 밖 값, 누락 각도는 `PATH_UNOBSERVED` 등의 정지 원인이 된다. +inf는 기본적으로 불능이며 TEA의 실제 의미를 확인한 뒤에만 opt-in 한다. 전체가 +inf인 스캔은 opt-in 상태에서도 불량이다.
- 전환 후 0.3초 동안 20% 감속을 한 번 적용한다. 20 Hz에서 명령 조향 변화량은 매 0.05초당 최대 5°다. `/control/status`의 `steering`은 전류 제어기가 0.8 rad/s로 제한한 명령값이다. VESC의 `sensors/servo_position_command`도 잘린 명령값이다. 현재 소스에서 직접 측정한 바퀴 조향각은 확인되지 않았다.
- 제어기 명령값이 있으면 지연 시간에 해당하는 각도 범위를 추가한다. 제어기를 띄우지 않은 미리보기는 0.8 rad/s 모델을 사용한다. 추정치, 중간 각도와 새 목표에서 위험하면 정지한다. 정지에 가깝고 현재 차체가 안전한 경우 조향을 조금씩 바꿔 다시 검사할 수 있다. 90° 좌회전에서 뒤쪽 시야 누락이나 조향 응답 지연이 있으면 계속 정지할 수 있다.

## /drive 인터록과 기존 제어기

기본 미리보기에서 전환 노드는 실제 비상정지나 모터·서보 토픽에 발행하지 않는다. 통합 launch는 기존 Decision을 실행하지 않는다. 기존 전류 제어기를 선택적으로 띄우면 하드웨어 출력이 꺼진 상태에서 실행한다. 제어기가 정상 활성화되었을 때만 양의 주행 참조를 발행한다. 정상 인식 실패로 멈춘 동안에는 신선한 0속도 참조를 유지한다.

격리된 소프트웨어 벤치에서만 `output_topic:=/drive allow_drive:=true start_current_controller:=true`로 중복 검사를 실행한다. 이 구성은 `/drive` 발행자 존재를 등록해 감시하며 공개 `/drive`로는 주행 메시지를 보내지 않는다. 기존 전류 제어기는 참조 입력을 `/switch/safety/reference`, 비상정지 입력을 `/switch/safety/estop`에 연결하고 `output_enabled`를 false로 고정해 실행한다. 공개 `/control/estop`은 전환기의 입력이다. ROS 그래프에서 참조와 비상정지의 구독자 및 상태 발행자가 같은 제어기인지 점검한다.

중복 발행을 발견하면 0속도를 내리고 격리된 비상정지에 래치된 true를 전달한다. 공개 `/control/estop`의 false는 래치를 해제하지 않는다. 기존 전류 제어기의 EnableGate, fault braking과 입력 watchdog을 사용하며 신규 코드는 enable 신호를 생성하지 않는다. 중복이 없어져도 자동 재출발하지 않는다. 비상정지, 하드웨어·심각한 odometry 고장이나 제어기 활성 이후 안전 오류가 발생하면 원인 해결과 노드 재시작이 필요하다.

다른 launch에서 공개 `/drive`를 받는 제어기, 별도 모터 명령 발행자, 격리 토픽을 직접 위조하는 발행자는 이 인터록의 관할 밖이다. DDS 탐색 자체도 안전 인증 하드웨어 차단 경로가 아니다. 기본 벤치 모드는 하드웨어 출력을 끈다. 실차 출력 모드의 조건은 아래 SAC 주행 절차에 정리했다.

## v0.2에서 변경된 사항

| 검수 문제 | v0.3 변경 |
|---|---|
| 정상 카메라 미검출 | 원자적 정지 원인과 독립 복구 명령, 안전 정보 상실 또는 거리 한도에서 재확인까지 정지 |
| LiDAR 측정 불능 | 각도와 거리·유효성 보존, 새 차체 궤적의 미측정 및 가림 검사 |
| /drive 중복 | 공개 명령과 제어기 참조 분리, 비상정지 래치, 벤치 하드웨어 출력 고정 차단 |
| 조향 지연 | 전류 제어기 제한에 맞춘 추정 및 중간·목표 각도 검사 |
| 프레임 신선도 | 원본 BEV 헤더와 단일 프레임 결과, 중복·역순·만료 검사 |
| 재출발 | 정상 인식 확인과 제어기 활성 상태 반영, 제어기 안전 오류 래치 |
| 수업 트랙 | 노란색 필터가 강제되는 course 실행 설정 및 최종 구독 토픽 검사 |
| 시작 조건 | 최초 LiDAR, 건강한 NO_LANE과 카메라 불통 구분 |

v0.2의 헤더 없는 경로·조향 짝짓기 테스트는 새 인터페이스에서 동일 프레임, 지연, 역순, NaN과 정지 원인을 검증하도록 교체했다. 기존 전환·감속·출발·래치 사례는 보존했다. 추가 회귀 테스트는 예상 경로의 측정 불능과 가림, 기존 전류 제어기에서 공개 /drive와 격리 비상정지의 분리도 검사한다.

## 테스트 및 실차 적용 전 확인

```bash
source install/setup.bash
python3 -m pytest -q src/f1tenth_section_switch/test
```

합성 입력으로 프레임 전환, 노란색 인식, 기존 EnableGate 연결과 격리 상태를 시험한다. 실제 VESC, 서보, FLIR 네트워크는 별도 확인이 필요하다. LiDAR 장착 yaw·offset·가림·+inf의 의미, 실제 odometry 프레임과 속도·거리 축척, 조향 방향과 실측 응답, 90° 구간의 시야 및 처리 주기를 확인한다. 0.8 m/s² 제동 모델, 반응 지연 0.20초와 여유 0.10 m는 가정값이다. 1 m는 정지 목표이며 실제 정지 거리를 실측해야 한다.

## SAC를 포함한 구간 전환 주행과 기록

워크스페이스에서 `colcon build --symlink-install --packages-up-to f1tenth_section_switch` 후 각 터미널에서 `source install/setup.bash`를 실행한다. TEA LiDAR, VESC 드라이버·odometry, 조이스틱 LB enable 노드는 차량에서 검증한 설정으로 별도 실행한다. 수동 구동 프로세스는 종료한다. `/joy`만 발행 중이라면 별도 터미널에서 `ros2 run f1tenth_current_control joy_reference --ros-args -p manual:=false`로 LB 활성 신호를 공급할 수 있다.

```bash
# 터미널 1. 전체 주행 bag. Ctrl+C로 저장을 마무리한다.
python3 tools/record_run.py --autonomous --asset src/f1tenth_section_switch/config/switch.yaml --asset src/f1tenth_section_switch/models/robust.npz

# 터미널 2. 실제 센서로 판단을 기록하는 미리보기
ros2 launch f1tenth_section_switch section_switch_bringup.launch.py sac_model:=robust camera_source:=flir track_profile:=generic scan_clock:=sensor_relative

# 터미널 3. 하이브리드 선택 사유와 최종 구간·조향·속도
ros2 topic echo /switch/hybrid_status --once
ros2 topic echo /switch/status --once
```

가은 님의 BEV 예비 보정과 청록 테이프 검출에는 `track_profile:=generic`을 사용한다. `course`의 노란색 필터는 청록색 픽셀을 제거한다. 원본 헤더가 ROS 시간을 쓰는 LiDAR에는 `scan_clock:=ros`를 사용한다. 카메라 serial과 보정 파일이 기본 FLIR과 다르면 `serial`과 `camera_info_url`을 지정한다. BEV에서 좌우 차선과 차량 중심 및 조향 방향을 확인한다. 다른 정책은 `sac_model:=stage11`로 선택하고 기록할 모델 파일도 바꾼다. LiDAR 구간에서 V14가 SAC·내부 Gap·정지 중 선택하며, 카메라 구간과 차체 충돌 검사는 기존 전환기가 담당한다. 하이브리드 후보 상한은 0.30 m/s다. 모델은 원본 체크포인트의 결정론적 Actor 가중치로 NumPy에서 추론한다.

Jetson의 통합 트랙 설정은 `drive_profile:=camera_track`으로 선택한다. 카메라 명령, SAC 후보와 전류 제어기의 기본 속도 상한은 1.0 m/s이며 `camera_track_speed`로 지정할 수 있다. 통합 트랙의 전류 제어기는 LiDAR 전용 `joystick` 자율주행과 같은 출발·유지 전류 설정을 사용한다. 양쪽 벽이 확인된 LiDAR 구간에서 최신 SAC 후보가 비면 같은 스캔에서 계산된 Gap 후보를 검사한다. 유효한 SAC 정지 명령은 그대로 적용하며 Gap 후보에도 제동 거리와 차체 경로 검사를 수행한다.

실차 출력은 새 선택 인자 `hardware_output:=true`로 요청한다. 현재 장착 상태의 카메라·조향 보정, 바퀴를 띄운 상태에서 전진 방향·LB 해제·비상정지를 확인한 후 미리보기 런치를 종료한다. 위 런치에 `output_topic:=/drive allow_drive:=true start_current_controller:=true hardware_output:=true controller_config:=/실차에서/검증한/제어.yaml`을 추가한다. 제어기는 해당 YAML의 `calibration_confirmed`와 제한값을 검증한다. 예제 YAML은 보정 미확인 상태다. 기록 시 같은 제어 YAML과 카메라 YAML도 각각 `--asset`으로 지정한다. 전체 bag에는 센서, 하이브리드 후보와 사유, 최종 판단, 제어기 상태, 전류·서보 명령이 포함된다. 전용 인터록 토픽은 단일 제어기 구독 검사를 위해 기록에서 제외한다. 종료 후 `ros2 bag info`에서 필요한 토픽의 메시지 수를 확인한다.

`--autonomous` 기록은 `runs/<실험 ID>/bag/`에 원본 LiDAR 스캔, odometry, 원본 카메라·CameraInfo와 BEV·차선 영상, SAC 후보, 최종 판단, VESC 피드백과 액추에이터 명령을 저장한다. 모터·제동 전류 지령과 실제 모터·배터리 전류는 별도 토픽으로 남는다. VESC가 발행하는 전압, ERPM, 듀티, 온도, 충·방전량, 고장 코드, IMU, 서보 지령도 함께 기록한다. 센서 토픽이 기본값과 다르면 기록 명령의 `--scan-topic`, `--odom-topic`, `--image-topic`, `--camera-info-topic`에 실제 이름을 지정한다. `--profile`에는 LiDAR 실측 거리·표적 배치, 카메라 장착 상태·조명, 주행 시나리오를 적은 실험용 YAML을 넘긴다. 라이다 설정, 카메라 보정, 제어 설정, 모델은 각각 `--asset`으로 보관한다.

Ctrl+C로 기록을 마치면 `capture_report.json`에 토픽별 메시지 수와 메시지가 없었던 확인 대상이 저장된다. 미리보기에서는 모터·서보 토픽이 비는 것이 정상이다. `python3 tools/export_track_run.py runs/<실험 ID>`로 스캔·odometry·카메라 판단·SAC 선택·구동 데이터를 토픽별 CSV로 추출한다. CSV의 `bag_time_ns`는 공통 기록 시각이고, 원본 스캔·odom의 헤더와 SAC·전환 진단의 시각은 별도 열에 남는다. 카메라 원본과 BEV 영상은 bag에 보존한다.

### 카메라 없이 Robust SAC 실차 실행

`camera_source:=external lidar_only:=true`로 카메라 입력을 제외한다. 양의 주행 명령에는 유효한 벽 관측과 충돌 검사 통과가 필요하다. 미리보기는 `output_topic`, `allow_drive`, `start_current_controller`, `hardware_output`, `controller_config` 없이 실행한다. 실차 모드에서는 이전 미리보기와 수동 구동 노드를 종료하고, 검증된 제어 YAML과 기존 LB 활성 신호를 사용한다.

```bash
ros2 launch f1tenth_section_switch section_switch_bringup.launch.py \
  sac_model:=robust camera_source:=external lidar_only:=true scan_clock:=sensor_relative \
  drive_profile:=joystick \
  output_topic:=/drive allow_drive:=true start_current_controller:=true \
  hardware_output:=true controller_config:="$HOME/control_jetson.yaml"
```

`drive_profile:=joystick`은 11월 30일 수동 주행의 전진 14–16 A 구간에서 측정한 속도 중앙값 1.22 m/s와 하위 10% 지점 0.91 m/s를 참고해 상한을 기본 1.0 m/s로 설정한다. 양의 저속 후보는 후보 속도와 실측 속도 중 큰 값에서 제동 경로를 검사한다. 커브의 경로가 관측되지 않은 채 정차 중이면 더 낮은 속도의 직진 경로도 검사한다. 센서나 명시적 정지 조건으로 출력이 0이면 정지한다. SAC 속도는 장애물 제한을 적용하기 전에 스케일하며 V14는 실제 발행 후보 속도로 경로 위험을 검사한다. 전류 제어기는 출발 32 A, 유지 보조 최대 14 A, 유지 상한 16 A, 코너 상한 14 A, 실측 과전류 차단 38 A를 사용한다. 기존 출발 전류의 상승률은 160 A/s, 회전 확인 후 유지 전류로 내려가는 비율은 64 A/s다. 전압·온도·조향·LB 설정은 실차 제어 YAML과 인터록을 따른다. [수동 주행 기록](../../results/vesc_2026-11-30/README.md)

`lidar_target_speed:=2.0`으로 SAC 상한을 2.0 m/s로 시험할 수 있다. 목표 속도를 지정해도 SAC로 전환하기 전 경로를 연속 확인하는 시간은 2.5초다. 요청 속도의 제동 경로가 막히면 75%, 50%, 25% 속도 후보도 검사한다. 정지 대기 중 확인된 경로가 있으면 대기 시간이 지난 후 재출발할 수 있다. 경로가 회복되면 0.6 m/s² 한도로 목표 속도를 높인다. 현재 실측 속도의 제동 경로도 막혔다면 정지한다. 실차에서는 제어 YAML의 검증된 `speed_hard_limit`보다 낮은 속도만 실행할 수 있다.

미출발을 기록할 때는 `/switch/status`의 `state`와 `speed`, `/control/status`의 `enable_requested`, `input_error`, `target_speed`, `drive_current`, `motor_current`, `erpm`을 확인한다. `input_error`에는 LB가 해제된 동안에도 제어기에 들어온 오류가 표시된다. 출발 전류를 판단할 때 수동 조이스틱 시험에서는 지면에서 7–8 A로 출발하지 못했다는 점과 주행 중에 측정한 실제 전류를 함께 확인한다.

LiDAR 전용 실험에서 `lidar_policy:=sac_direct manual_button:=5`를 추가하면 SAC 후보가 조향과 목표 속도를 정한다. 이 모드는 기본 1.0 m/s 이하에서 사용하며 벽 검출과 SAC·Gap 전환 대기를 거치지 않는다. 실제 측정된 장애물이 제동 경로에 들어오면 같은 조향에서 저속 후보를 확인하고 모두 막히면 정지한다. 정면 중앙이나 전방 섹터의 유효 측정이 절반에 못 미쳐도 정지한다. 바퀴 회전이 확인된 첫 샘플에서 출발 전류를 제한된 유지 전류로 전환한다. 연속된 양의 속도 후보는 상승률을 제한하고 정지 명령은 바로 적용한다. LB, 비상정지, 센서 수신 시간, VESC의 전류·속도 제한은 기존과 같다. `/switch/status`의 `RUN_SAC_DIRECT` 또는 `RUN_SAC_DIRECT_LIMITED`와 `/control/status`의 목표 속도 및 전류를 함께 확인한다.

### 자율주행 중 조이스틱 수동 전환

bringup에 `manual_button:=5`를 추가하면 버튼 인덱스 5를 수동 전환에 사용한다. 조이스틱의 RB가 해당 인덱스인지 `/joy`에서 확인한다. 기본값 `-1`에서는 전환 기능이 꺼져 있다.

기존 LB 활성 노드를 유지한다. LB를 누른 상태에서 스로틀을 중립에 놓고 수동 버튼을 누른다. 두 버튼을 누른 동안 조향 스틱 또는 십자키와 전진 스로틀을 사용한다. 스로틀 데드존을 넘으면 0.60 m/s에서 시작해 수동 및 프로필 속도 상한까지 증가한다. 수동 버튼을 놓으면 정지한다. 자율로 돌아가려면 두 버튼을 놓은 뒤 LB만 다시 누른다. 조이스틱 메시지가 0.25초 동안 수신되지 않으면 정지하고, 재연결 후에도 버튼을 먼저 놓아야 한다. 수동 명령에도 LiDAR 충돌 검사와 기존 구동 인터록이 적용된다.

`lidar_policy:=sac_direct manual_only:=true manual_button:=5`에서는 SAC와 LiDAR를 기록에 사용하고, 운전자가 LB와 RB를 누를 때만 수동으로 전진한다. 조향에 스틱 축 0·3과 십자키 축 6을 사용하고, 조향 중심은 0.4554다. 스로틀이 중립일 때도 두 버튼을 누르면 조향을 확인할 수 있다. 전진 목표는 데드존을 넘으면 0.60 m/s부터 시작한다. `manual_max_speed:=1.0`이 기본이며, 실차에서는 제어 YAML의 `speed_hard_limit`보다 낮아야 한다. 수동 전용에서는 운전자가 장애물을 피하고, 전류 제어기가 odometry와 VESC 데이터 및 속도·전류 제한을 검사한다.
