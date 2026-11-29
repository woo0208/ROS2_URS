# ROS 2 기반 초음파 레이더

Arduino UNO Q의 STM32가 SG90 서보를 움직이며 HC-SR04의 초음파 반사 시간을 측정합니다. UNO Q의 Linux에서 실행되는 ROS 2 Jazzy C++ 노드가 Arduino Bridge를 통해 스캔을 받아 `/scan`으로 발행합니다. RViz2 설정과 표본별 CSV 저장 기능을 포함합니다.

기본 스캔은 **−75°부터 +75°까지 15° 간격**으로 정면(0°)을 포함한 **11개 표본**을 측정합니다. 유효 거리 범위는 **0.02~2.00 m**입니다.

[기말과제 구현 보고서](docs/PROJECT_REPORT.md)에서 데이터 흐름, 검증 결과, 해결한 문제와 남은 한계를 확인할 수 있습니다.

## 1. 배선

UNO Q와 서보 전원을 끈 상태에서 MCU 디지털 헤더에 연결합니다.

| 장치 | UNO Q 연결 |
| --- | --- |
| HC-SR04 TRIG | D7 (PB2) |
| HC-SR04 ECHO | ECHO → 2.2 kΩ → D8 (PB4), D8 → 3.3 kΩ → GND. 5 V ECHO 기준 D8에서 약 3.0 V |
| HC-SR04 전원 | UNO Q 5 V와 GND |
| SG90 신호 | D9 (PB8, 50 Hz 하드웨어 PWM) |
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

Docker Compose가 설치된 **UNO Q Debian**에서 이 저장소를 복제하거나 복사합니다. 보드에서 저장소 루트로 이동해 실행합니다.

```bash
bash scripts/ros2.sh build
bash scripts/ros2.sh check-router
bash scripts/ros2.sh check-firmware
bash scripts/ros2.sh run --ros-args -p csv_path:=/data/radar.csv
```

기본 펌웨어가 연결되면 `check-firmware`가 `150 deg / 15 deg / 11 samples`를 출력합니다. 스캔 중 다른 보드 터미널에서 `tail -f data/radar.csv`로 확인합니다. `angle_deg`는 명령 각도(°), `distance_mm`는 측정 거리(mm), `valid=1`은 유효 표본입니다. CSV 저장 없이 실행하려면 `bash scripts/ros2.sh run`을 사용합니다. [UNO Q Docker 설치 안내](https://docs.arduino.cc/tutorials/uno-q/ros2-setup/)

## 4. 외부 PC에서 RViz2 열기

UNO Q와 PC를 같은 네트워크에 두고 ROS 2 Jazzy와 RViz2가 설치된 PC의 저장소 루트에서 실행합니다. 보드의 기본 `ROS_DOMAIN_ID`는 `0`입니다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 topic echo /scan sensor_msgs/msg/LaserScan --qos-reliability best_effort --once
rviz2 -d config/radar.rviz
```

## 보드 없이 시연

Linux Docker에서 `bash scripts/ros2.sh build` 후 `bash scripts/ros2.sh mock`을 실행하면 가상 표본으로 같은 `/scan` 출력을 확인할 수 있습니다. Mock은 120° 범위의 13개 슬롯을 사용하고, 정면 0.50 m와 무효 슬롯 2개를 포함합니다.
