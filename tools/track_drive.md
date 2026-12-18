# 실차 주행과 데이터 기록

처음 연결한 차량에서 VESC, LiDAR, 조이스틱, FLIR을 확인한 뒤 실제 모터 출력으로 주행하는 순서다. 각 ROS 프로세스는 별도 터미널에서 실행한다. 기존 수동 구동이나 Ackermann-to-VESC 변환기, 다른 전류 제어기가 실행 중이면 종료한다. 수동과 자율은 마지막 단계의 하나의 주행 launch에서 전환한다.

## 1. 환경과 기록 폴더

작업공간이 이미 설치되어 있으면 첫 터미널에서 아래 패키지만 빌드한다. 새 작업공간이면 마지막 줄 대신 `colcon build --symlink-install`로 전체 의존성을 빌드한다. VESC 드라이버는 `serial_driver`가 설치된 ROS 환경에서 빌드한다.

```bash
cd ~/f1tenth_final_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --symlink-install --base-paths src \
  --packages-select camera_perception f1tenth_current_control f1tenth_section_switch
```

이후 각 터미널에서 아래 세 줄을 실행한다. 같은 주행의 모든 터미널에 동일한 `RUN_DIR`를 사용한다. 다음 주행에서는 폴더 이름 끝의 번호를 바꾼다.

```bash
cd ~/f1tenth_final_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

```bash
export RUN_DIR="$PWD/runs/track/session-01"
mkdir -p "$RUN_DIR/ros-log"
export ROS_LOG_DIR="$RUN_DIR/ros-log"
```

첫 터미널에서 주행 프로필을 복사해 가능한 실측값과 시나리오를 적는다.

```bash
cp -n tools/run_profile.yaml "$RUN_DIR/profile.yaml"
df -h "$RUN_DIR"
```

## 2. VESC와 odometry

VESC에 전원을 연결하고 USB를 꽂은 뒤 장치를 찾는다. `by-id`의 실제 경로를 쓴다. 해당 경로가 없으면 USB를 연결할 때 생긴 `/dev/ttyACM*` 또는 `/dev/ttyUSB*`를 확인한다.

```bash
ls -l /dev/serial/by-id/ /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
id -nG
```

계정이 `dialout` 그룹에 없고 장치 권한 오류가 발생하면 `sudo usermod -aG dialout "$USER"` 실행 후 세션에서 나갔다 다시 로그인한다.

**VESC 터미널.** 아래 예시의 장치만 실제 포트로 바꾼다. 차량에서 검증한 VESC YAML이 있으면 `VESC_CONFIG`에 그 경로를 지정한다.

```bash
VESC_PORT=/dev/ttyACM0
VESC_CONFIG="$(ros2 pkg prefix --share vesc_driver)/params/vesc_config.yaml"
test -c "$VESC_PORT" && ros2 run vesc_driver vesc_driver_node --ros-args \
  --params-file "$VESC_CONFIG" -p "port:=$VESC_PORT"
```

다른 터미널에서 `timeout 8s ros2 topic echo /sensors/core --once`로 전압, ERPM, 전류와 고장 코드를 확인한다.

**Odometry 터미널.** `3334.0`과 `0.0`은 저장소의 런치 값이다. 실제 주행 전 이 차량에서 측정한 ERPM/m/s와 오프셋을 사용한다. 바퀴를 손으로 앞으로 돌렸을 때 속도가 양수인지 확인한다. 서보 기반 yaw를 끄면 첫 서보 명령을 기다리지 않고 속도 odometry가 바로 시작된다. 이 구성의 odom은 속도 검증에 사용하고, 선회 경로나 학습용 실제 위치에는 별도 위치 기준을 기록한다.

```bash
ERPM_GAIN=3334.0
ERPM_OFFSET=0.0
ros2 run vesc_ackermann vesc_to_odom_node --ros-args \
  -r odom:=/vesc/odom \
  -p "speed_to_erpm_gain:=$ERPM_GAIN" -p "speed_to_erpm_offset:=$ERPM_OFFSET" \
  -p use_servo_cmd_to_calc_angular_velocity:=false
```

다른 터미널에서 `timeout 8s ros2 topic echo /vesc/odom --once --field twist.twist.linear.x`로 확인한다.

## 3. LiDAR와 조이스틱

아래 세 줄을 각각 다른 터미널에서 실행한다.

```bash
bash tools/tea_scan.sh
ros2 run joy joy_node
ros2 run f1tenth_current_control joy_reference --ros-args -p manual:=false
```

`timeout 8s ros2 topic echo /scan --once --field header --qos-profile sensor_data`로 LiDAR 메시지를 확인한다. `ros2 topic echo /joy --field buttons`에서 버튼을 하나씩 눌러 LB가 인덱스 4, RB가 인덱스 5인지 확인한다.

## 4. FLIR 입력 확인과 모드 선택

**카메라 터미널.** 이전 카메라 프로세스가 없다면 FLIR만 시작한다. 시리얼과 보정 파일이 차량과 다르면 해당 값을 지정한다. 기본 보정은 저장소의 `flir_camera.yaml`이다.

```bash
ros2 launch camera_perception flir_calibrated.launch.py serial:=25320909 frame_rate:=15.0
```

**확인 터미널.** 아래 두 명령에서 실제 메시지를 받았으면 주행 터미널에서 `CAMERA_MODE=flir`를 선택한다. 별도로 실행한 카메라 터미널은 Ctrl+C로 종료한다. 6번 런치가 FLIR을 시작한다. 한쪽이라도 수신되지 않으면 카메라 연결을 확인하거나 `CAMERA_MODE=lidar`를 선택한다.

```bash
timeout 10s ros2 topic echo /flir_camera/image_raw --once --field header --qos-profile sensor_data
timeout 10s ros2 topic echo /flir_camera/camera_info --once --qos-profile sensor_data
```

FLIR 모드에서는 주행 launch가 영상 보정, BEV와 차선 인식을 이어서 시작한다. LB를 누르기 전에 `ros2 topic hz /camera/bev/image_raw`와 `ros2 topic echo /switch/status --once`로 처리 결과를 확인한다. 데스크톱에 `ros-humble-rqt-image-view`가 설치되어 있으면 `ros2 run rqt_image_view rqt_image_view`에서 `/camera/bev/image_raw`를 볼 수 있다. 영상은 보이지만 보정이나 조향 방향을 확인하지 못했다면 이번 주행은 LiDAR 모드를 선택한다.

## 5. 기록 시작

**기록 터미널.** `CONTROL_YAML`에는 이번에 실제로 사용할 파일을 넣고, `CAMERA_MODE`는 다음 단계와 같은 값으로 설정한다. VESC 포트와 ERPM 환산값은 실행 중인 노드에서 덤프한다. 별도 카메라 보정 파일을 썼으면 `--asset` 경로도 바꾼다.

```bash
CONTROL_YAML="$HOME/control_verified.yaml"
CAMERA_MODE=flir
source build/tea-ros-install/setup.bash
TEA_CONFIG="$(ros2 pkg prefix --share ydlidar_ros2_driver)/params/TEA.yaml"
ros2 param dump /vesc_driver_node > "$RUN_DIR/vesc_runtime.yaml"
ros2 param dump /vesc_to_odom_node > "$RUN_DIR/odom_runtime.yaml"
SWITCH_SHARE="$(ros2 pkg prefix --share f1tenth_section_switch)"
CAMERA_ARGS=(--lidar-only)
if [[ "$CAMERA_MODE" == flir ]]; then
  CAMERA_SHARE="$(ros2 pkg prefix --share camera_perception)"
  CAMERA_ARGS=(--asset "$CAMERA_SHARE/config/flir_camera.yaml")
fi

python3 tools/record_run.py --autonomous --export "${CAMERA_ARGS[@]}" \
  --output "$RUN_DIR" --profile "$RUN_DIR/profile.yaml" \
  --asset "$CONTROL_YAML" --asset "$TEA_CONFIG" \
  --asset "$RUN_DIR/vesc_runtime.yaml" --asset "$RUN_DIR/odom_runtime.yaml" \
  --asset "$SWITCH_SHARE/config/switch_track.yaml" --asset "$SWITCH_SHARE/models/robust.npz"
```

## 6. 실제 주행

**주행 터미널.** `~/control_jetson.yaml`은 현재 보정 확인이 꺼져 있는 예제다. 실차에서 확인한 YAML을 지정한다. 직접 보정하는 경우 포트, 전진 ERPM과 전류 부호, 조향 방향·중립·끝점, 속도·전류·전압 제한, LB 해제와 비상정지를 확인한 후 사용하는 파일에 `calibration_confirmed: true`를 기록한다. 차량이 움직일 수 있는 출력은 이 단계에서 요청한다.

보정용 파일을 새로 작성한다면 `cp -n ~/control_jetson.yaml ~/control_verified.yaml`로 복사한 뒤 실측값을 반영한다. 이 준비는 기록을 시작하기 전에 한다.

두 모드는 저장된 `switch_track.yaml`과 보호형 LiDAR 설정을 사용한다. 이 명령의 `track_zero_as_clear:=true`는 실차 주행에서 사용한 TEA LiDAR의 0 반환 해석을 재현한다. 실제 거리 반환이 하나도 없는 스캔은 주행에 사용하지 않는다. 다른 LiDAR를 사용할 때는 해당 장치의 0 반환 의미를 확인한다.

FLIR 입력은 다음 시험용으로 6 Hz를 지정한다. 10 Hz에서 차선 처리 간격이 300 ms를 넘으며 `CAMERA_STALE`이 반복됐다. 6 Hz에서 끊김이 해소되는지는 시작 로그의 `AcquisitionFrameRate to: 6`과 `/switch/camera_observation`으로 확인한다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
RUN_DIR="${RUN_DIR:-$PWD/runs/track/session-01}"
mkdir -p "$RUN_DIR"
CONTROL_YAML="$HOME/control_verified.yaml"
CAMERA_MODE=flir
case "$CAMERA_MODE" in
  flir) CAMERA_ARGS=(camera_source:=flir track_profile:=generic start_flir_driver:=true camera_frame_rate:=6.0
                     drive_profile:=camera_track camera_track_speed:=1.0) ;;
  lidar) CAMERA_ARGS=(camera_source:=external lidar_only:=true drive_profile:=joystick) ;;
esac

SAC_MODEL=robust  # 실측 결측 패턴으로 추가 학습한 후보를 시험하려면 manual10
SWITCH_CONFIG="$(ros2 pkg prefix --share f1tenth_section_switch)/config/switch_track.yaml"
set -o pipefail
ros2 launch f1tenth_section_switch section_switch_bringup.launch.py \
  "sac_model:=$SAC_MODEL" scan_clock:=sensor_relative manual_button:=5 \
  "${CAMERA_ARGS[@]}" \
  "config:=$SWITCH_CONFIG" lidar_policy:=guarded track_zero_as_clear:=true \
  output_topic:=/drive allow_drive:=true start_current_controller:=true \
  hardware_output:=true "controller_config:=$CONTROL_YAML" \
  2>&1 | tee "$RUN_DIR/drive.log"
```

바퀴를 띄우고 `ros2 topic echo /control/status --once`에서 `output_enabled`와 오류를 확인하고, LB 해제 시 멈추는지 확인한다. 다른 터미널에서 `ros2 param dump /current_controller > "$RUN_DIR/controller_runtime.yaml"`로 launch가 적용한 설정도 남긴다. 두 모드의 기본 속도 상한은 1.0 m/s이며 카메라 통합 주행은 LiDAR 전용 `joystick` 프로필과 같은 출발·유지 전류 설정을 사용한다. 자율은 버튼을 모두 놓은 다음 LB만 누른다. 수동은 LB를 누른 채 스로틀을 중립에 놓고 RB를 누른다. 수동 전진 목표는 스로틀 데드존을 넘으면 0.60 m/s에서 시작해 설정된 수동 속도 상한까지 증가한다. RB를 놓으면 정지한다. 자율로 돌아가려면 LB도 놓았다가 LB만 다시 누른다.

12월 6일 마지막 진단에서는 원본 `/scan`이 들어왔지만 `SENSOR_CLOCK_OUT_OF_WINDOW`로 주행에 전달되지 않았고, `vesc_telemetry_timeout`으로 `ESTOP_LATCHED`도 걸렸다. 다음 실행에서 먼저 `/scan`, `/sensors/core`, `/vesc/odom` 수신을 확인한다. `ros2 topic echo /switch/status --once`의 `scan_input_reason`이 `ACCEPTED`이고 `hardware_fault`가 비어 있는지 확인한다. `NO_LANE`은 영상에서 차선을 찾지 못한 상태이고, `CAMERA_STALE`은 최신 카메라 판단이 제한 시간 안에 들어오지 않은 상태다.

## 7. 저장 결과

먼저 LB를 놓고 주행 launch를 종료한 뒤, 기록 터미널에서 Ctrl+C를 눌러 bag을 플러시한다. 자동 CSV 내보내기가 끝날 때까지 기다린다. 기록 중 센서 가림, 수동 개입, 접촉 등 분석할 일이 생기면 운전과 별도로 관찰자가 시각과 상황을 남긴다.

```bash
printf '%s\t%s\n' "$(date +%s%N)" '수동 개입: 진입부에서 RB 전환' >> "$RUN_DIR/events.tsv"
```

- **강화학습·정책 분석**은 하위 기록 폴더의 `bag/`과 `policy_steps.csv`를 사용한다. 원본 센서와 조건 처리된 스캔, SAC 관측 49개, actor 출력 2개, SAC·Gap 후보, 경로 여유와 선택 사유가 남는다. 실제 제어·안전 차단의 결과는 같은 `bag_time_ns` 기준으로 `csv/switch__status.csv`, `csv/control__status.csv`, 전류·서보 토픽과 맞춘다. 정책 표의 actor 행동은 후보이며 수동·Gap·제동 중 실제 적용 행동과 다를 수 있다. 보상, 종료 조건, 실제 진행 거리 라벨은 트랙 기준과 이벤트에 맞춰 후처리한다.
- **오류 분석**은 `csv/`, `capture_report.json`, 상위의 `drive.log`와 `ros-log/`를 사용한다. 입력 유효성, 조이스틱 활성, 카메라 판정, VESC 실측 전류와 고장 코드, 목표속도, 제동과 서보, 상태 전환을 확인할 수 있다.
- **재현**에는 `manifest.json`, `profile.yaml`, `assets/`의 Git 커밋과 설정 및 모델 사본을 사용한다. 추적 중인 소스에 로컬 수정이 있으면 `source.patch`도 남는다. LiDAR 전용에서는 카메라 토픽을 제외한다. 제어기 전용 인터록 토픽은 구독자 검사에 영향을 주므로 기록에서 제외하고, 결과는 공개 상태·구동 토픽에 남긴다.

## 조이스틱 주행 기록과 CSV 추출

이전에 잘 달렸던 `joy_bidir_test.sh`를 재현해 전류와 속도 응답을 모을 때는 `--joystick direct`를 사용한다. Jetson에서 위 2·3절의 VESC, odometry, LiDAR, `joy_node`를 실행한다. 직접 전류 주행에서는 기존에 사용한 조향 보정과 구동 설정을 사용한다.

```bash
cd ~/f1tenth_final_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

RUN_DIR="$PWD/runs/joystick/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$RUN_DIR"
ros2 param dump /vesc_driver_node > "$RUN_DIR/vesc_runtime.yaml"
ros2 param dump /vesc_to_odom_node > "$RUN_DIR/odom_runtime.yaml"
python3 tools/record_run.py --joystick direct --output "$RUN_DIR" \
  --asset "$RUN_DIR/vesc_runtime.yaml" --asset "$RUN_DIR/odom_runtime.yaml"
```

기록기가 스캔과 조이스틱 토픽을 구독한 뒤 별도 SSH 터미널에서 평소 쓰던 조이스틱 실행을 시작한다. `joy_bidir_test.sh`에 위에서 생성한 `RUN_DIR`의 실제 경로를 첫 번째 인자로 주면 자체 로그도 같은 폴더에 모인다. 정지 상태에서의 직선 출발, 유지, 조이스틱을 놓은 뒤 정지가 한 기록에 들어가게 한다. 주행을 멈춘 뒤 기록기에서 Ctrl+C를 한 번 누르고 CSV 추출이 끝날 때까지 SSH 세션을 유지한다.

사람이 조작한 목표 속도·조향각을 SAC 관측과 맞춰 추출하려면 기록 옵션을 `--joystick guarded`로 바꾼다. 위 6절의 **LiDAR 전용** launch에 `lidar_policy:=sac_direct track_zero_as_clear:=false manual_only:=true`를 사용한다. 이 구성에서는 `joy_bidir_test.sh`를 종료하고 위 3절의 `joy_reference`를 사용한다. 기록 명령에 실제 `controller_config` YAML과 사용한 SAC 모델 파일도 `--asset`으로 전달한다.

별도 SSH 터미널에서 같은 ROS 환경을 불러온 뒤 주회 시작·종료와 손으로 차를 미는 구간을 표시한다. 각 주회의 번호를 바꿔 기록한다.

```bash
mark() { ros2 topic pub --once /track/annotation std_msgs/msg/String "{data: '$1'}"; }
mark 'lap_start 1'
# 주행 중 손으로 미는 경우에만 push_start, push_end를 각각 실행
# mark push_start
# mark push_end
mark 'lap_end 1'
```

기록기가 출력한 개별 주행 폴더 안에 결과가 저장된다.

- `joystick_telemetry.csv`는 VESC 샘플마다 최근 조이스틱, 구동·제동 명령, 서보 명령, odometry와 제어 상태를 붙인다. `*_age_s`는 bag 수신 시각 차이다. 오래된 명령이나 입력은 분석에서 제외한다.
- `bag/`에는 원본 ROS 메시지가, `csv/`에는 토픽별 CSV가 들어간다. `capture_report.json`에서 메시지가 없는 확인 대상 토픽을 확인한다.
- `policy_steps.csv`는 SAC가 실행됐을 때 생성된다. `manual_demonstrations.csv`에는 `guarded` 구성에서 주회 표식 사이의 유효한 수동 전진 샘플이 들어간다. 손으로 민 구간과 정지 샘플은 시연 CSV에서 제외되며 전류 응답은 `joystick_telemetry.csv`에서 확인할 수 있다.
