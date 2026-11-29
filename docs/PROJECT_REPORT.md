# 기말과제 구현 보고서 · ROS 2 기반 초음파 레이더

Arduino UNO Q에 HC-SR04 초음파 센서와 SG90 서보를 연결해 방향별 거리를 측정하고 ROS 2로 전달했습니다. 실제 보드에서 초음파 측정, Arduino Bridge 통신, CSV 저장, 보드 내 `/scan` 수신까지 검증했습니다. [배선·실행 안내](../README.md)

## 구현 구조

```mermaid
flowchart LR
    A["UNO Q STM32 · SG90 제어와 HC-SR04 측정"]
    B["Arduino Bridge · Router Unix 소켓"]
    C["UNO Q Linux · ROS 2 Jazzy C++ 노드"]
    D["외부 PC · RViz2"]
    E["각도별 CSV"]
    C -->|"스캔 ID로 측정 요청"| B
    B -->|"요청 전달"| A
    A -->|"각도·거리·유효성·시간"| B
    B -->|"MessagePack 응답"| C
    C -->|"/scan · LaserScan"| D
    C -->|"선택 저장"| E
```

| 구성 | 소스 | 동작 |
| --- | --- | --- |
| 펌웨어 | [radar_firmware.cpp](../firmware/radar_app/sketch/radar_firmware.cpp) | 각도마다 PWM으로 서보를 이동시키고 정착을 기다린 뒤 초음파를 쏩니다. 왕복 시간을 343 m/s로 환산하여 mm 단위 거리와 유효성을 기록합니다. |
| 스캔 설정 | [radar_config.hpp](../firmware/radar_app/sketch/radar_config.hpp) | 핀, 명령 각도, 간격, 펄스폭과 대기 시간을 정의합니다. 기본 범위는 150°, 간격은 15°, 표본은 11개입니다. |
| Bridge | [radar_protocol.hpp](../firmware/radar_app/sketch/radar_protocol.hpp), [router_client.cpp](../ros2_ws/src/ultrasonic_radar/src/router_client.cpp) | 새 양수 ID로 측정을 시작하고 같은 ID로 상태를 확인합니다. 완료 후 한 번에 최대 4개 표본을 읽습니다. |
| ROS 2 | [scan_data.cpp](../ros2_ws/src/ultrasonic_radar/src/scan_data.cpp), [radar_node.cpp](../ros2_ws/src/ultrasonic_radar/src/radar_node.cpp) | ID·순번·각도·시간을 검증해 완성된 스캔을 `sensor_msgs/msg/LaserScan`으로 발행합니다. 거리는 m, 각도는 rad, 무효 거리는 `NaN`입니다. |
| 시각화와 기록 | [radar.rviz](../config/radar.rviz), [실행 스크립트](../scripts/ros2.sh) | RViz2는 `radar_link`를 고정 프레임으로 사용합니다. CSV는 스캔 ID, 각도(°), 거리(mm), 유효성, 표본 시각과 스캔 주기를 기록할 수 있습니다. |

기본 동작에서 서보 명령은 −75°에서 +75°까지 진행하고 시작 위치로 돌아갑니다. 펌웨어는 TRIG 간격을 최소 85 ms로 유지하고 ECHO를 최대 15 ms 기다립니다. 복귀 구간에서는 초음파를 쏘지 않습니다. 측정과 ROS 처리는 C++로 실행되며 [Python 진입점](../firmware/radar_app/python/main.py)은 App Lab에서 앱을 시작합니다.

## 진행 경과와 검증

| 시점·환경 | 검증 결과 |
| --- | --- |
| 2026-11-28 · WSL Ubuntu 24.04, ROS 2 Jazzy, amd64·ARM64 Docker | 초기 120° 설정으로 C++ 단위 및 Mock 통합 검사 통과. 거리 경계, 무효 표본, CSV, RPC 타임아웃 복구와 RViz2의 가상 유효 점 11개를 확인했습니다. |
| 2026-11-29 · Windows PowerShell 5.1, Arduino CLI 1.4.1, UNO Q 코어 1.0.0 | 150° 설정의 스케치 빌드 및 App Lab ZIP 구조 확인. 플래시 96,064 B, 전역 메모리 39,008 B입니다. |
| 2026-11-29 · 실제 UNO Q, App CLI 0.14.1, ARM64 ROS 2 Jazzy, Docker Compose 2.26.1 | 펌웨어 업로드와 MCU RPC 응답을 확인했습니다. `check-firmware`가 150° / 15° / 11개를 반환했습니다. |
| 같은 보드 · HC-SR04 실측 | 연속 10회 스캔의 110개 중 108개가 유효했습니다. 정면 10개의 거리는 1,041~1,066 mm였으며 기록된 스캔 주기는 약 1.31~1.36초였습니다. 보드에서 수신한 `/scan` 한 건을 동일 스캔의 CSV 거리값 11개와 대조했습니다. |
| 2026-11-29 · 제출 소스만 포함한 작업본 | Windows에서 스케치와 App Lab ZIP을 다시 빌드했습니다. UNO Q에서 Docker Compose 설정과 ARM64 이미지 빌드를 확인했습니다. 이 이미지의 Mock `/scan`에서 13개 슬롯, 정면 0.50 m, 무효 슬롯 2개를 확인했습니다. |

## 해결한 문제

| 증상 | 원인과 해결 |
| --- | --- |
| App Lab ZIP 가져오기에 실패함 | 저장소 전체를 압축하면 `app.yaml`이 App Lab이 읽는 경로보다 깊습니다. 패키징 스크립트로 `app.yaml`, `sketch/`, `python/`을 ZIP 최상위에 배치했습니다. |
| App Lab에서 Run을 눌러도 서보 스캔이 시작되지 않음 | 확인 당시 스케치는 실행 중이었고 측정 요청을 보내는 ROS 2 노드는 꺼져 있었습니다. UNO Q에서 `scripts/ros2.sh run`으로 노드를 실행하고 연속 측정을 확인했습니다. |
| 외부 PC에서 결과를 보려면 별도의 연결이 필요함 | ROS 2의 DDS 검색은 보드와 PC의 도메인 및 네트워크 설정에 영향을 받습니다. Compose와 실행 안내에 기본 도메인, 서브넷 검색 범위 및 Best Effort 구독 설정을 명시했습니다. |

## 한계와 남은 검증

- **서보 각도**는 PWM으로 명령하며 축 위치를 읽는 피드백은 구현하지 않았습니다. −75°와 +75°는 명령값입니다. 실제 가동 범위와 장착 오차는 각도계로 측정하고 SG90 펄스폭을 보정해야 합니다.
- **거리 정확도**는 기준 표적과 비교하지 않았습니다. 0.50 m와 1.00 m의 평판으로 오차와 반복성을 확인할 필요가 있습니다. 반사면 각도, 재질, 초음파 빔 폭은 유효 거리와 방향 표현에 영향을 줍니다.
- **스캔 주기**는 각도별 이동, 정착과 측정, 복귀에 좌우됩니다. 한 스캔의 표본들은 서로 다른 시각에 측정되므로 움직이는 물체의 위치가 하나의 화면에서 어긋날 수 있습니다.
- **외부 PC 연동**은 Mock RViz2와 보드 내부의 실측 `/scan`까지 확인했습니다. 실제 UNO Q에서 외부 PC로 이어지는 Wi-Fi DDS 수신과 RViz2 표시는 검증이 남아 있습니다.
- **운용 범위**는 2차원 각도별 거리 표시와 CSV 기록입니다. 물체 식별·추적과 지도 작성은 구현 범위에 포함되지 않았습니다. 스캔 구동 시 App Lab과 ROS 2 노드를 각각 실행합니다.
