# 한양대학교 2026 자동차공학실험 5조 — Gap&go

F1TENTH 자율주행 프로젝트 저장소입니다. 소스 기준 커밋은 원본 저장소 `insu5177/f1tenth_final_ws`의 Fast 브랜치 `9bb9003e0e0e67253ed061bb075d40b397219497`입니다.

## 팀 및 팀원

- 소속: 한양대학교 2026 자동차공학실험 5조
- 공식 팀명: **Gap&go**
- 팀원과 발표자료의 담당 분야:
  - 서인수 — 팀장, 프로젝트 총괄 및 강화학습
  - 김현 — 모터 전류제어
  - 이가은 — 카메라 인지
  - 김성훈 — LiDAR 인지 및 주행 모드 전환
  - 김도윤 — 하드웨어 제작 및 주행 설정

## 프로젝트 소개

카메라 차선 인지와 LiDAR 장애물 회피를 통합한 F1TENTH 자율주행 시스템입니다. 카메라/LiDAR 주행 후보를 주행 모드 전환과 안전 제어에 연결하고, VESC 모터 전류제어와 조향 명령을 생성합니다. 프로젝트 목표는 발표자료에 기재된 5분 내 세 바퀴 완주와 랩타임 단축입니다.

## 시스템 구조

```text
FLIR 카메라 -> camera_perception (보정, BEV, 차선 인지) --+
                                                        +-> f1tenth_section_switch -> 미리보기 또는 /drive
LiDAR scan -> gap_follow / 선택적 SAC 후보 + path selector -+                  |
                                                                            v
                                                              f1tenth_current_control
                                                                            |
                                                                            v
                                                              VESC driver / 모터·서보
```

VESC, LiDAR 및 조이스틱 하드웨어 드라이버는 ROS 2 환경에서 별도로 실행합니다. 주행 통합 launch는 `f1tenth_section_switch/launch/section_switch_bringup.launch.py`입니다.

## 구현 알고리즘

- **카메라 차선 인지:** `camera_perception`에서 FLIR 영상을 보정·BEV 변환하고 테이프/차선 상태와 경로를 생성합니다. 코너 경로와 노란 테이프 복구 로직이 포함됩니다.
- **LiDAR Gap Following:** `gap_follow` 및 `f1tenth_section_switch`의 V14 Gap controller가 LiDAR 스캔에서 주행 방향 후보를 계산합니다. 안전 가드는 차량 형상, 충돌 여유, 스캔·오도메트리·명령의 유효성을 확인합니다.
- **주행 모드 전환:** `f1tenth_section_switch`가 카메라/LiDAR 후보와 수동 입력을 연결하며, `f1tenth_decision`에는 별도의 주행 후보 선택 노드가 있습니다.
- **SAC 경로 후보:** `sac_node.py`가 `robust`, `stage11`, `manual10` 정책 가중치를 읽어 SAC 후보를 계산합니다. V14 path selector는 Gap 후보와 SAC 후보의 안전 여유를 비교해 경로를 선택합니다.
- **VESC 모터 및 안전 제어:** `f1tenth_current_control`은 `/drive` 참조를 바탕으로 전류·브레이크와 조향 명령을 생성하며 enable, e-stop, 센서 및 telemetry timeout 조건을 처리합니다. `vesc_stack`은 VESC 메시지, 드라이버, Ackermann 변환과 odometry 패키지를 제공합니다.

## 강화학습 및 연구 자료

`src/f1tenth_section_switch/models/*.npz`는 런타임에서 선택하는 모델 파일입니다. 상위 `models/`의 ZIP 파일은 강화학습 연구 산출물입니다. 모델 경로는 패키지 설정과 실행 코드가 사용하는 기존 위치를 유지합니다. 과거 튜닝 기록은 `docs/tuning_report_20261210_highspeed.md`에 있습니다.

## 개발 환경 및 의존성

- Ubuntu 22.04, ROS 2 Humble, Python 3
- ROS 패키지: `rclpy`, `launch`, `launch_ros`, `ament_index_python`, `sensor_msgs`, `nav_msgs`, `std_msgs`, `ackermann_msgs`, `vesc_msgs`
- 인지/수치 처리: NumPy, OpenCV, `cv_bridge`, `image_proc`
- 장치/제어: FLIR `spinnaker_camera_driver`, VESC `serial_driver`, 선택적 수동조작용 `joy`
- `camera_perception/package.xml`은 FLIR launch에서 사용하는 `image_proc` 및 `spinnaker_camera_driver` 의존성을 포함합니다. VESC 드라이버의 `serial_driver` 의존성은 `vesc_stack/vesc_driver/package.xml`에 있습니다.

## 설치 및 빌드

```bash
sudo apt update
sudo apt install build-essential python3-colcon-common-extensions python3-rosdep
sudo rosdep init   # 이미 초기화된 환경이면 생략
rosdep update

source /opt/ros/humble/setup.bash
cd ~/hanyang-2026-gap-go-team5
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install --base-paths src
source install/setup.bash
```

선택한 Ubuntu/Jetson 환경에 `serial_driver`, `spinnaker_camera_driver`, `image_proc`와 FLIR Spinnaker SDK를 설치합니다. 패키지 테스트는 다음 명령으로 실행합니다.

```bash
colcon test --packages-select camera_perception f1tenth_current_control f1tenth_section_switch
colcon test-result --verbose
```

## 실행

### 센서 입력 미리보기

센서 드라이버를 별도로 실행한 다음, 모터 출력이 비활성화된 미리보기로 카메라/LiDAR 통합 명령을 확인합니다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch f1tenth_section_switch section_switch_bringup.launch.py \
  camera_source:=flir \
  config:="$(ros2 pkg prefix --share f1tenth_section_switch)/config/switch_track.yaml" \
  output_topic:=/switch/drive_preview \
  hardware_output:=false sac_model:=off
```

미리보기 명령은 `/switch/drive_preview`에서 확인합니다. 카메라 일련번호와 보정, LiDAR·odometry 토픽은 장비 구성에 맞춥니다. 실차 주행은 차량 보정 YAML을 `controller_config`에 지정하고 VESC 포트, 속도/전류 극성, 조향 범위, enable 및 비상정지를 구성한 뒤 진행합니다. 상세 실행 절차는 [`tools/track_drive.md`](tools/track_drive.md)에 있습니다.

## 주요 디렉터리

| 경로 | 내용 |
|---|---|
| `src/camera_perception/` | FLIR 입력, BEV 변환 및 차선 인지 |
| `src/f1tenth_section_switch/` | 카메라/LiDAR 전환, Gap/SAC 후보, 안전 selector, YAML 및 런타임 모델 |
| `src/f1tenth_current_control/` | 전류 제어, 조향 및 controller 설정 |
| `src/f1tenth_decision/` | 주행 후보 선택 노드 |
| `src/gap_follow/`, `src/lidar_ftg/`, `src/wall_follow/` | LiDAR 주행 노드 |
| `src/vesc_stack/` | VESC 드라이버, 메시지, Ackermann 및 odometry 연결 |
| `config_snapshots/` | 날짜별 제어 YAML |
| `models/` | 강화학습 연구 ZIP 산출물 |
| `docs/` | 튜닝 기록 |
| `tools/` | 실행, 기록, 분석 및 재생 도구 |

## 발표자료

- [2026_자동차공학실험-Gap&go.pptx](2026_%EC%9E%90%EB%8F%99%EC%B0%A8%EA%B3%B5%ED%95%99%EC%8B%A4%ED%97%98-Gap%26go.pptx)
- [2026_자동차공학실험-Gap&go.pdf](2026_%EC%9E%90%EB%8F%99%EC%B0%A8%EA%B3%B5%ED%95%99%EC%8B%A4%ED%97%98-Gap%26go.pdf)

## 제출

팀장이 이 저장소 링크를 Google Form에 제출합니다.
