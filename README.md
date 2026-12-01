# ROS 2 기반 초음파 레이더

Arduino UNO Q의 마이크로컨트롤러(Microcontroller Unit, MCU)가 SG90 서보를 움직이며 HC-SR04의 초음파 반사 시간을 측정합니다. UNO Q Linux의 ROS 2(Robot Operating System 2, 로봇 운영체제 2) Jazzy C++ 노드가 Arduino Bridge를 통해 스캔을 받아 `/scan`을 발행합니다. 외부 PC는 Wi-Fi에서 DDS(Data Distribution Service, 데이터 배포 서비스)로 수신하고, 거리 위험도와 접근 여부를 RViz2(ROS Visualization 2, ROS 시각화 도구)에서 보여 줍니다. 원본 표본과 분석 결과를 각각 CSV(Comma-Separated Values, 쉼표로 구분한 값)로 저장할 수 있습니다.

기본 스캔은 **−75°부터 +75°까지 15° 간격**으로 정면(0°)을 포함한 **11개 표본**을 측정합니다. 유효 거리 범위는 **0.02~2.00 m**입니다.

[프로젝트 보고서](docs/PROJECT_REPORT.md)에서 토픽, 파라미터, CSV 형식과 검증 내역을 확인할 수 있습니다.

## 1. 배선

UNO Q와 서보 전원을 끈 상태에서 MCU 디지털 헤더에 연결합니다.

| 장치 | UNO Q 연결 |
| --- | --- |
| HC-SR04 TRIG | D7 (PB2) |
| HC-SR04 ECHO | ECHO → 2.2 kΩ → D8 (PB4), D8 → 3.3 kΩ → GND. 5 V ECHO 기준 D8에서 약 3.0 V |
| HC-SR04 전원 | UNO Q 5 V와 GND |
| SG90 신호 | D9 (PB8, 50 Hz 하드웨어 PWM(Pulse Width Modulation, 펄스 폭 변조)) |
| SG90 전원 | 별도 안정화 5 V 전원. UNO Q·HC-SR04와 GND 공통 |

전원을 켜기 전에 서보 축과 센서 장착물의 이동 경로를 확인합니다. [UNO Q 공식 핀맵](https://docs.arduino.cc/resources/pinouts/ABX00162-full-pinout.pdf)

## 2. Arduino App Lab에서 펌웨어 실행

저장소 루트에서 ZIP을 생성합니다.

**Windows PowerShell**

```powershell
.\scripts\package_app.cmd
```

**Linux**

```bash
mkdir -p build
(cd firmware/radar_app && zip -r ../../build/radar-app.zip app.yaml sketch python)
```

App Lab에서 UNO Q를 선택하고 **Apps → Create new App (+) → Import or install App**으로 들어가 `build/radar-app.zip`을 가져옵니다. ZIP을 열었을 때 최상위에 `app.yaml`이 있어야 합니다. **Run**을 누르면 스케치가 시작되고 서보에 시작 위치가 명령됩니다. 연속 스캔은 다음 단계에서 ROS 2 노드를 실행하면 시작됩니다. [Arduino App 가져오기 안내](https://docs.arduino.cc/software/app-lab/apps/manage-apps)

## 3. UNO Q에서 측정과 CSV 기록

Arduino App Lab의 Wi-Fi 설정에서 UNO Q를 PC와 같은 Wi-Fi에 연결합니다. 두 장치가 같은 서브넷에서 서로 통신할 수 있어야 합니다. 보드에서 `ip -br addr`, Ubuntu PC에서 `ip route`로 주소와 경로를 확인합니다. 게스트 Wi-Fi의 장치 간 격리가 켜져 있으면 서로 통신할 수 있는 네트워크를 사용합니다. [UNO Q 네트워크 설정](https://docs.arduino.cc/software/app-lab/configure/network-configuration)

Docker Compose가 설치된 **UNO Q Debian**에 저장소를 복제하거나 복사하고, App Lab에서 앱을 실행한 상태로 저장소 루트에서 다음을 실행합니다. [UNO Q Docker 설치 안내](https://docs.arduino.cc/tutorials/uno-q/ros2-setup/)

```bash
bash scripts/ros2.sh check-config --quiet
bash scripts/ros2.sh build
bash scripts/ros2.sh check-router
bash scripts/ros2.sh check-firmware
bash scripts/ros2.sh run --ros-args -p csv_path:=/data/radar.csv
```

`check-firmware`의 성공 출력은 `150 deg / 15 deg / 11 samples`입니다. 스캔 중 다른 보드 터미널에서 `tail -f data/radar.csv`로 기록을 확인합니다. `angle_deg`는 명령 각도(°), `distance_mm`는 측정 거리(mm), `valid=1`은 유효 표본입니다. CSV 저장은 `-p csv_path`를 지정했을 때 활성화됩니다.

Compose의 `network_mode: host`는 UNO Q Linux의 Wi-Fi 인터페이스를 DDS 검색에 사용합니다. `radar` 서비스는 호스트의 `/var/run/arduino-router.sock`을 컨테이너의 `/run/arduino-router.sock`에 읽기 전용으로 연결하고, 스크립트가 소켓의 그룹을 지정합니다. Arduino Bridge의 MessagePack RPC(Remote Procedure Call, 원격 프로시저 호출)는 이 유닉스 소켓을 사용합니다. `radar-mock`에는 소켓이 필요 없습니다. [Docker 호스트 네트워크](https://docs.docker.com/engine/network/drivers/host/)

## 4. Ubuntu 24.04 외부 PC에서 수신과 시각화

[ROS 2 Jazzy 공식 설치 안내](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)에 따라 Ubuntu 24.04에 ROS 패키지 저장소를 추가합니다. 이후 필요한 패키지를 설치하고 저장소 루트에서 작업 공간을 빌드합니다.

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-rmw-fastrtps-cpp ros-jazzy-diagnostic-msgs \
  ros-jazzy-visualization-msgs ros-jazzy-laser-geometry python3-colcon-common-extensions \
  build-essential cmake libmsgpack-cxx-dev
bash scripts/radar_pc.sh build
```

UNO Q에서 `run`을 실행한 상태로 PC의 저장소 루트에서 다음 세 명령을 실행합니다. 분석과 RViz2는 각각 별도 터미널에서 계속 실행합니다.

```bash
bash scripts/radar_pc.sh check    # /scan 한 건 확인 후 종료
bash scripts/radar_pc.sh monitor  # 분석과 data/obstacle_assessments.csv
bash scripts/radar_pc.sh rviz     # config/radar_pc.rviz 로드
```

실측 연결의 성공 기준은 PC가 `radar_link` 프레임의 `/scan`에서 11개 슬롯을 받고, RViz2에 센서 원점과 측정점, 최근접 점, 상태 글자가 갱신되는 것입니다. 그리드는 0.25 m 간격이며 빨간 X축 방향이 0°입니다. 밝은 점은 현재 스캔, 옅은 파란색 점은 이전 스캔입니다. `Raw scan (optional)`을 켜면 `/scan`을 직접 Best Effort QoS(Quality of Service, 서비스 품질)로 확인할 수 있습니다. 기존 `config/radar.rviz`는 `/scan`만 보는 설정입니다.

### 두 장치의 DDS 환경

Compose와 PC 스크립트의 기본값은 `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`(ROS Middleware Interface, ROS 미들웨어 인터페이스), `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`입니다. `ROS_STATIC_PEERS`는 기본적으로 비어 있습니다. Compose에서 `ROS_LOCALHOST_ONLY`를 전달하지 않으며 PC 스크립트는 기존 셸 값을 해제합니다. 다른 도메인을 사용할 때는 보드와 PC의 각 실행 셸에 같은 값을 `export` 합니다. 아래는 스크립트 없이 토픽과 TF(Transform, 좌표 변환)를 확인하는 방법입니다. [Jazzy DDS 검색 설정](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Advanced/Improved-Dynamic-Discovery.rst)

```bash
source /opt/ros/jazzy/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=''
ros2 daemon stop
ros2 topic info /scan -v
ros2 topic echo /obstacle_alert diagnostic_msgs/msg/DiagnosticArray --once
ros2 run tf2_ros tf2_echo radar_base radar_link
```

서로의 주소에 도달하지만 멀티캐스트 검색이 차단된 경우, `SUBNET`을 유지한 상태로 UNO Q 셸의 `ROS_STATIC_PEERS`에 PC 주소를, PC 셸에는 UNO Q 주소를 지정한 뒤 노드를 재시작합니다. `ROS_STATIC_PEERS`에 주소를 여러 개 지정할 때는 세미콜론으로 구분합니다. 정적 피어도 차단된 유니캐스트를 통과시킬 수 없으므로 Wi-Fi 격리와 방화벽 정책을 확인합니다. [Jazzy 정적 피어 동작](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Advanced/Improved-Dynamic-Discovery.rst)

### Windows + WSL2

WSL2(Windows Subsystem for Linux 2, Windows용 Linux 하위 시스템 2)의 Ubuntu 24.04에서 위 Linux 명령을 실행합니다. Windows 11 22H2 이상은 미러 네트워크 모드에서 멀티캐스트를 지원합니다. Windows 프로필의 `.wslconfig`를 편집해 기존 `[wsl2]` 섹션에 아래 항목을 추가합니다. [Microsoft WSL 네트워크 안내](https://learn.microsoft.com/en-us/windows/wsl/networking#mirrored-mode-networking)

```ini
[wsl2]
networkingMode=mirrored
```

실행 중인 WSL 작업을 저장한 뒤 PowerShell에서 아래 명령으로 설정을 반영합니다. 다음 명령의 배포판 이름은 `wsl.exe -l -v` 출력에 맞춥니다.

```powershell
wsl.exe --shutdown
wsl.exe -d Ubuntu-24.04
```

WSL 기본 NAT(Network Address Translation, 네트워크 주소 변환) 환경에서는 외부 장치가 WSL의 주소로 직접 통신하기 어렵습니다. 미러 모드에서도 Windows 및 Hyper-V 방화벽, 가상 사설망, Wi-Fi 격리가 DDS 통신에 영향을 줍니다. Ubuntu 셸에서 `bash scripts/radar_pc.sh check`로 수신 여부를 확인하고, RViz2 창은 WSLg(Windows Subsystem for Linux GUI, WSL 그래픽 인터페이스)에서 엽니다. [Microsoft WSL 네트워크 안내](https://learn.microsoft.com/en-us/windows/wsl/networking) · [WSL GUI 설치 안내](https://learn.microsoft.com/en-us/windows/wsl/tutorials/gui-apps)

## 5. 보드 없이 시연 및 자동 테스트

PC에서 작업 공간을 빌드한 후 `bash scripts/radar_pc.sh mock`, `bash scripts/radar_pc.sh monitor`, `bash scripts/radar_pc.sh rviz`를 각각 실행합니다. 같은 도메인에서는 실제 발행기와 Mock 발행기를 번갈아 사용합니다. 기존 Mock은 120° 범위의 13개 슬롯을 사용하고, 정면 0.50 m와 무효 슬롯 2개를 포함합니다. 기본값에서는 `DANGER`가 표시되고, 같은 거리가 반복되면 접근은 `NOT_APPROACHING`으로 표시됩니다.

```bash
bash scripts/radar_pc.sh test  # Ubuntu/WSL의 Jazzy 환경에서 빌드 및 CTest
bash scripts/ros2.sh test      # Linux Docker 이미지 빌드 중 같은 테스트 실행
```

Windows PowerShell에서 ROS 2 없이 CMake와 Visual Studio C++ 도구로 핵심 로직을 확인할 수 있습니다.

```powershell
cmake -S tests -B build/windows-radar-tests -G 'Visual Studio 17 2022' -A x64
cmake --build build/windows-radar-tests --config Release
ctest --test-dir build/windows-radar-tests -C Release --output-on-failure
```

## 6. 위험도, 접근 및 기록

- **위험도**는 스캔의 최소 유효 거리로 결정합니다. 기본 기준은 `DANGER` ≤ 0.50 m, `WARNING` (0.50, 1.00] m, `SAFE` > 1.00 m입니다. 유효 표본이 없으면 `UNKNOWN`입니다. 위험도가 낮아질 때는 해당 경계보다 0.05 m 더 멀어져야 합니다. 임계값은 시연용이며 `bash scripts/radar_pc.sh monitor -p danger_m:=0.4 -p warning_m:=0.9`처럼 시작할 때 변경합니다.
- **접근**은 같은 방향에서 기준 이상의 거리 감소가 연속 확인될 때 표시합니다. 표본 간 시각 차이를 반영하며, 비교가 불가능하거나 한 번만 감소하면 `UNKNOWN`입니다. 방향은 실제 축 위치 대신 서보 명령 각도를 사용합니다. 접근 경고는 방향별 초음파 관측의 변화이며 물체 식별이나 실제 이동 속도를 제공하지 않습니다.
- **최근 10사이클**에는 유효한 점만 사용합니다. 과거 주기는 순서가 오래될수록 옅어지고, 11번째 수신 시 가장 오래된 주기가 빠집니다. 약 4초 동안 스캔을 받지 못하면 점과 이전 판단을 지웁니다. 고정 센서에서 관측을 비교하는 분석·시연용 표시입니다.
- **CSV**는 UNO Q의 `data/radar.csv`에 표본 단위로, PC의 `data/obstacle_assessments.csv`에 스캔 단위로 쌓입니다. PC 파일은 순번, 측정 시각, 유효 표본 수, 최소 거리, 위험도, 접근 여부와 확인된 접근의 근거를 기록합니다. 유효 거리가 없으면 최소 거리 칸은 비어 있습니다. [전체 형식](docs/PROJECT_REPORT.md#csv-기록)

2026-12-01 UNO Q에서 Jazzy 통합 테스트 4개가 모두 통과했고, 보드 내 실측 경로의 토픽과 CSV를 대조했습니다. 당시 센서 표본 110개가 모두 무효여서 유효 거리 확인은 실패했습니다. 외부 PC Wi-Fi/DDS, RViz2 화면, 실제 표적을 움직였을 때의 접근 경고는 **미검증**입니다. [실제 장비 검증 절차](docs/PROJECT_REPORT.md#실제-장비-검증)
