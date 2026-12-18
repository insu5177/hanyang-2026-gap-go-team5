# 한양대학교 2026 자동차공학실험 5조 — Gap&go

F1TENTH 자율주행 프로젝트 제출용 저장소입니다. 소스 스냅샷 기준은 원본 저장소 `insu5177/f1tenth_final_ws`의 `origin/fast` 커밋 `9bb9003e0e0e67253ed061bb075d40b397219497`입니다. 이 공개 저장소는 원본 저장소 및 그 브랜치를 수정하지 않고 별도로 구성했습니다.

> **최종 시연 버전 미확정:** Fast 커밋 제목에는 2026-12-15 안정 3랩 통합 주행이라고 되어 있지만, 저장소에 당시 주행 로그와 실제 사용한 외부 제어 YAML이 없어 실제 시연 커밋·설정은 확인되지 않았습니다. 본 저장소의 코드와 수치가 최종 시연에서 모두 사용됐다고 단정하지 않습니다. 원본의 후속 `fast-1`, `fast-stable`, `fast-bright`, `furious`, `slow`, `slow-2.0` 변형도 별도로 존재합니다.

## 팀 및 팀원

- 소속: 한양대학교 2026 자동차공학실험 5조
- 공식 팀명: **Gap&go**
- 팀원/발표자료에 적힌 역할:
  - 서인수 — 팀장, 프로젝트 총괄 및 강화학습
  - 김현 — 모터 전류제어
  - 이가은 — 카메라 인지
  - 김성훈 — LiDAR 인지 및 주행 모드 전환
  - 김도윤 — 하드웨어 제작 및 주행 설정

이름과 역할은 첨부된 `GapGo_Team5_v9.pptx`의 1·3쪽 텍스트를 확인해 옮겼습니다. 발표자료에는 “5분 안에 세 바퀴 완주”가 **목표**로 적혀 있으며, 이 저장소만으로 해당 목표 달성이나 랩타임을 검증할 수 없습니다.

## 발표자료

- [PowerPoint](2026_%EC%9E%90%EB%8F%99%EC%B0%A8%EA%B3%B5%ED%95%99%EC%8B%A4%ED%97%98-Gap%26go.pptx)
- [PDF](2026_%EC%9E%90%EB%8F%99%EC%B0%A8%EA%B3%B5%ED%95%99%EC%8B%A4%ED%97%98-Gap%26go.pdf)

PDF는 제공된 PPTX를 로컬 Microsoft PowerPoint로 변환한 사본입니다.

## 프로젝트 소개 및 시스템 구조

카메라의 차선 인지와 LiDAR의 Gap Following을 ROS 2에서 연결하고, 카메라/LiDAR 주행 후보를 안전 검사와 주행 모드 전환을 거쳐 VESC 제어기로 전달하는 F1TENTH 프로젝트입니다. 차량·센서 드라이버 전체를 자동 기동하는 단일 bringup은 포함하지 않습니다.

```text
FLIR 카메라 -> camera_perception (보정/BEV/차선 상태) --+
                                                        +-> f1tenth_section_switch -> 미리보기 또는 /drive
LiDAR scan -> gap_follow / (선택) SAC 후보 + path selector -+                  |
                                                                            v
                                                              f1tenth_current_control
                                                                            |
                                                                            v
                                                              VESC driver / 모터·서보
```

토픽·구성에 따라 실제 노드 구성은 달라집니다. VESC, LiDAR 및 조이스틱 하드웨어 드라이버는 작업 환경에서 별도로 준비해야 합니다.

## 구현 알고리즘 및 동작

- **카메라 차선 인지:** `camera_perception`의 FLIR 입력, BEV 변환, 테이프/차선 검출 및 차선 상태 출력을 사용합니다. 코너 경로/노란 테이프 복구 코드가 포함됩니다. `image_proc`와 FLIR의 `spinnaker_camera_driver`는 외부 ROS 패키지입니다.
- **LiDAR Gap Following:** `gap_follow` 및 `f1tenth_section_switch`의 V14 Gap controller가 스캔에서 주행 방향 후보를 계산합니다. 안전 가드는 스캔/오도메트리 신선도, 차량 형상, 충돌 여유와 정지 조건을 검사합니다.
- **주행 모드 전환:** `section_switch_bringup`은 카메라/LiDAR 후보와 수동 입력을 통합합니다. 오래되거나 유효하지 않은 센서·명령은 정지 경로로 처리하도록 구현되어 있습니다.
- **강화학습(SAC):** `sac_node.py`는 `robust`, `stage11`, `manual10` 정책 가중치를 읽고 SAC 후보를 Gap 후보와 path selector에 제공합니다. selector는 Gap을 기본/대체 경로로 두고 SAC 경로의 위험·여유와 지속 조건을 확인합니다. 원본 Fast 런처가 `robust`를 지정한 사실은 확인했지만, 실제 최종 시연에서 SAC 경로가 선택됐는지는 기록으로 확인되지 않았습니다. 따라서 SAC를 최종 실차 채택 알고리즘이라고 단정하지 않습니다.
- **VESC 및 안전 제어:** `f1tenth_current_control`은 `/drive` 참조를 바탕으로 전류/브레이크 및 조향 명령을 생성하고 enable, e-stop, 센서/telemetry timeout 조건을 검사합니다. `vesc_stack`에는 VESC 메시지·드라이버·Ackermann 변환/odometry 패키지가 포함됩니다.

## 최종 주행 후보와 연구용 산출물 구분

이 저장소는 `fast`를 **임시 기준 스냅샷**으로 삼았습니다. 후속 Fast 계열에는 LiDAR 속도/제동(`fast-1`), 장애물 여유(`fast-stable`), FLIR 노출(`fast-bright`), 속도 저감(`furious`)이 있으며, 별도 `slow`/`slow-2.0` 계열은 장애물 회피 및 USB 카메라 설정을 바꿉니다. 어떤 후속 버전이 실제 최종 시연에 쓰였는지는 아직 입증되지 않았습니다. 기존 원격 브랜치의 파라미터를 이 스냅샷에 합치지 않았습니다.

`src/f1tenth_section_switch/models/*.npz`는 런타임에서 선택할 수 있는 정책 가중치입니다. 상위 `models/`의 ZIP은 학습/연구 산출물이며, 기본 런처가 직접 읽는 위치와 다릅니다. SAC 및 수록 모델은 연구 결과물로 보존했고, 최종 실차 채택/주행 결과를 증명하는 자료로 사용하지 않습니다. 2026-12-10 튜닝 보고서는 과거 기록이며 최종 시연 보고서가 아닙니다. 대용량 원시 bag·복구 사본은 제출용 스냅샷에서 제외했으며 원본 저장소에 남아 있습니다.

## 개발 환경 및 의존성

기준 환경은 **Ubuntu 22.04 + ROS 2 Humble**입니다. 카메라 확장에는 C++ 빌드 도구가 필요합니다.

주요 ROS/시스템 의존성:

- `rclpy`, `launch`, `launch_ros`, `ament_index_python`
- `numpy`, `python3-opencv`, `cv_bridge`, `image_proc`
- `sensor_msgs`, `nav_msgs`, `std_msgs`, `ackermann_msgs`, `vesc_msgs`
- FLIR용 `spinnaker_camera_driver`; VESC용 `serial_driver`
- 수동 조작을 사용하는 경우 ROS 2 `joy`

`camera_perception/package.xml`에 launch에서 실제 사용하는 `image_proc` 및 `spinnaker_camera_driver` 실행 의존성을 추가했습니다. VESC 패키지는 `serial_driver`를 선언합니다. ROS 배포판/Jetson에 따라 Spinnaker SDK와 카메라 드라이버 설치 방법은 달라질 수 있습니다.

## 설치 및 빌드

```bash
# ROS 2 Humble 설치 후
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

선택한 환경에 `serial_driver`, `spinnaker_camera_driver`, `image_proc`가 설치되어 있는지 확인하세요. 테스트 명령은 다음과 같습니다.

```bash
colcon test --packages-select camera_perception f1tenth_current_control f1tenth_section_switch
colcon test-result --verbose
```

이 저장소를 구성한 Windows 환경에는 `ros2`와 `colcon`이 없어 위 빌드·테스트와 실차 실행은 검증되지 않았습니다.

## 코드 실행

### 모터 출력을 끈 카메라/LiDAR 미리보기

센서 드라이버를 별도로 올린 뒤, 먼저 하드웨어 출력이 꺼진 상태에서 미리보기 명령을 확인하세요.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch f1tenth_section_switch section_switch_bringup.launch.py \
  camera_source:=flir \
  config:="$(ros2 pkg prefix --share f1tenth_section_switch)/config/switch_track.yaml" \
  output_topic:=/switch/drive_preview \
  hardware_output:=false sac_model:=off
```

미리보기 명령은 `/switch/drive_preview`에서 확인할 수 있습니다. 카메라 일련번호/보정값, LiDAR 및 오도메트리 토픽은 실제 장비에 맞춰 확인해야 합니다.

### 실차 실행 전 주의

실차 주행에는 올바른 VESC 포트·속도 환산·전류 극성·조향 보정, LiDAR 장착값/토픽, enable 및 비상정지를 검증한 별도 제어 YAML이 필요합니다. 이 파일은 저장소에 포함하지 않았습니다. 체크인된 `config_snapshots/control_verified_*.yaml`은 하드웨어에 바로 적용할 실차 설정으로 간주하지 마세요. 검증된 YAML과 드라이버 준비 전에는 `hardware_output:=true`를 사용하지 마세요. 상세 수동 점검 문서는 [`tools/track_drive.md`](tools/track_drive.md)입니다.

원본 `tools/start_track_20261209.sh` 및 `tools/start_track_20261210.sh`는 머신별 경로에 의존하고 이름으로 ROS 프로세스를 강제 종료하므로 이 제출용 저장소에는 포함하지 않았습니다. Fast 브랜치에서 확인한 런처 수치와 동봉 가이드 값이 서로 다르며 실제 시연 설정도 미확정이므로, 해당 수치를 최종 시연 파라미터로 재사용하지 마세요.

## 주요 디렉터리

| 경로 | 내용 |
|---|---|
| `src/camera_perception/` | FLIR 입력, BEV 및 차선 인지 |
| `src/f1tenth_section_switch/` | 카메라/LiDAR 전환, Gap/SAC 후보, 안전 selector, YAML, 런타임 `.npz` 모델 |
| `src/f1tenth_current_control/` | 전류 제어 및 조향, 제어 설정 |
| `src/f1tenth_decision/` | 구형/독립 주행 후보 선택 노드 |
| `src/gap_follow/`, `src/lidar_ftg/`, `src/wall_follow/` | LiDAR 기반 주행 노드 |
| `src/vesc_stack/` | VESC 드라이버, 메시지, Ackermann/odometry 연결 |
| `config_snapshots/` | 날짜별 제어 YAML 기록; 실차 검증 설정으로 단정 금지 |
| `models/` | 비채택 포함 강화학습 연구 ZIP |
| `docs/` | 과거 튜닝 보고서 |
| `tools/` | 로그/분석/수동 점검 및 재생 도구 |

## 제출

팀장이 이 저장소 링크를 Google Form에 제출하는 절차로 안내받았습니다. 양식 URL과 마감 정보는 전달되지 않아 기재하지 않았습니다.

## 라이선스

프로젝트 전체 라이선스는 원본에서 확인되지 않아 새로 지정하지 않았습니다. src/vesc_stack/LICENSE는 VESC 구성요소의 라이선스 파일입니다.
