# 바이오뱅크 검체 이송 관리 자동화 시스템 (bio_transport)

바이오뱅크 워크셀에서 RACK 기반 이송과 튜브(절대좌표) 이송을 ROS 2 Action으로 제어하는 프로젝트입니다.
UI → 메인 오케스트레이터 → 로봇 제어 서버 순서로 명령이 흐르는 구조로 만들었습니다.

---

## 시스템 구조

노드는 세 개로 나눠져 있습니다.

**bio_ui** (`bio_transport.ui_integrated`)는 PySide6로 만든 데스크탑 UI입니다. 사용자가 버튼을 누르면 `/bio_main_control` 또는 `/tube_main_control` 액션으로 명령을 보냅니다.

**bio_main** (`bio_transport.main_integrated`)은 UI에서 받은 명령을 파싱하고 검증한 다음, 락을 걸어서 동작 순서를 제어합니다. 하위 노드인 `/robot_action`, `/tube_transport`를 순서대로 호출하고, 긴급정지 신호는 `/bio_emergency` 토픽으로 브로드캐스트합니다.

**bio_sub** (`bio_transport.rack_transport_action`)는 실제로 두산 로봇(DSR_ROBOT2)을 움직이는 노드입니다. SAFE 상태 감지와 HOME 복구 로직도 여기서 처리합니다. `/robot_action`으로 RACK/HOME 동작을, `/tube_transport`로 튜브 절대좌표 이송을 담당합니다.

전체 흐름은 Flow_chart.png를 참고하세요.

---

## 명령 포맷

명령은 콤마로 구분된 문자열 형식을 씁니다.

RACK 이송은 `RACK,<CMD>,<SRC>,<DST>` 형식이고, 예를 들면 `RACK,IN,NONE,A-2` 이런 식입니다.

튜브 이송은 `TUBE,<MODE>,<SRC>,<DST>` 형식이며 `TUBE,IN,NONE,A-2-1` 처럼 씁니다.

긴급정지와 홈 복귀는 각각 `EMERGENCY,STOP,NONE,NONE`, `HOME,NONE,NONE,NONE` 입니다.

좌표나 스테이션 정의는 `bio_transport/rack_stations.py`랑 메인 오케스트레이터 안의 맵핑 테이블에서 관리합니다.

---

## 개발 환경

- OS: Ubuntu 22.04 LTS
- ROS 2: Humble Hawksbill
- Python: 3.10.x
- 로봇 드라이버: `dsr_bringup2`, `DSR_ROBOT2`

---

## 사용 장비

로봇은 Doosan M0609을 씁니다 (코드 기본값: `ROBOT_MODEL="m0609"`). 로봇 컨트롤러는 이더넷으로 연결하고, 그리퍼는 DO 기반으로 `bio_transport/gripper_io.py`에 구현되어 있습니다 (기본 DO 채널 1/2). 워크셀은 랙(A-1~B-3 등)과 워크벤치/튜브 포인트로 구성됩니다.

---

## 의존성

ROS 2 패키지는 apt로 설치합니다. `rclpy`, `std_msgs`, `launch`, `launch_ros`, `ament_index_python`이 필요하고, 두산 드라이버 관련 패키지도 별도로 설치해야 합니다.

Python 패키지는 `requirements.txt`로 설치합니다.

```txt
PySide6>=6.5
```

---

## 실행 방법

### 워크스페이스 빌드

```bash
source /opt/ros/humble/setup.bash

mkdir -p ~/bio_transport_ws/src
cd ~/bio_transport_ws/src
# 이 저장소 src/ 내용을 복사하거나 클론한 상태에서

cd ~/bio_transport_ws
colcon build --symlink-install
source install/setup.bash
```

### 통합 런치로 실행 (권장)

```bash
ros2 launch bio_transport bio_integrated.launch.py mode:=real host:=192.168.1.100 dry_run:=false skip_probe:=false
```

- `mode`: `real` / `virtual` 중에 환경에 맞게 선택
- `host`: 로봇 컨트롤러 IP 또는 시뮬레이터 호스트
- `dry_run`: 실제로 로봇은 안 움직이고 흐름만 테스트할 때 사용

### 개별 실행 (디버깅할 때)

노드 실행 순서는 두산 bringup → bio_sub → bio_main → bio_ui 순서로 해야 합니다.

```bash
# 로봇 제어 서버
ros2 run bio_transport bio_sub --ros-args -p dry_run:=true

# 메인 오케스트레이터
ros2 run bio_transport bio_main

# UI
ros2 run bio_transport bio_ui
```

---

## 인터페이스 패키지 관련

액션 타입은 `BioCommand`, `RobotMove`, `TubeTransport` 세 가지입니다. Python 노드에서는 `biobank_interfaces.action`을 import합니다. 환경에 따라 인터페이스 패키지명이 달라질 수 있으니, 폴더명/package.xml/CMake 프로젝트명을 하나로 맞춰서 쓰는 걸 권장합니다.

---

## 라이선스

`bio_transport/LICENSE` 참고
