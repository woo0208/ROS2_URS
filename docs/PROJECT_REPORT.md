
# 기말과제 구현 보고서 — ROS 2 기반 초음파 레이더

## 1. 프로젝트 개요

### 개발 목표

Arduino UNO Q에 초음파 센서(HC-SR04)와 서보모터(SG90)를 연결하여 **주변 물체의 방향과 거리를 측정하고, ROS 2를 통해 시각화하는 레이더 시스템**을 개발했습니다.

서보모터로 초음파 센서의 방향을 변경하고, 측정한 거리를 ROS 2의 `/scan` 토픽으로 발행합니다. 최종 목표는 외부 PC의 RViz2에서 장애물 위치를 표시하는 것입니다.

### 전체 시스템 구성

```mermaid
flowchart LR
    A["STM32 MCU<br/>서보·초음파 제어"]
    B["Arduino Bridge<br/>내부 통신"]
    C["Qualcomm Linux<br/>ROS 2 C++"]
    D["외부 PC<br/>RViz2"]
    E["CSV 저장"]

    A <-->|"측정 요청·결과"| B
    B <-->|"데이터 송수신"| C
    C -->|"/scan"| D
    C --> E
```

**구성 이유**

- **Arduino UNO Q:** 센서 제어용 MCU와 Linux 실행용 MPU가 하나의 보드에 있어 하드웨어 제어와 ROS 2 처리를 분리할 수 있습니다.
- **Arduino Bridge:** MCU와 MPU 사이의 통신을 직접 구현하는 대신 보드에서 제공하는 통신 기능을 활용합니다.
- **ROS 2:** 표준 메시지로 센서 데이터를 발행하면 다른 장치에서도 데이터를 활용할 수 있습니다.
- **RViz2:** 별도의 시각화 프로그램을 개발하지 않고 측정 결과를 화면에 표시할 수 있습니다.

---

## 2. 주요 구현 기능 및 소스코드

### 2.1. 서보모터 및 초음파 스캔

STM32에서 서보모터를 일정한 각도로 이동시키고, 각 위치에서 초음파 거리를 측정하도록 구현했습니다.

| 항목 | 현재 설정 | 선정 이유 |
|---|---|---|
| 스캔 범위 | 150° (-75°~+75°) | 초기 120°에서 탐지 범위를 확대 |
| 측정 간격 | 15° | 표본 수와 스캔 시간의 균형을 고려한 시험 설정 |
| 표본 수 | 11개 | 150° 범위를 15° 간격으로 측정 |
| 초음파 발사 간격 | 최소 85ms | 이전 측정 신호의 간섭 가능성 감소 |
| 측정 방향 | 편도 측정 | 복귀 중 중복 측정을 생략 |

15° 간격은 실험으로 검증된 최적값이 아니라, 이후 다른 설정과 비교하기 위한 현재 설정입니다.

```mermaid
flowchart LR
    A["스캔 시작<br/>-75°"]
    B["서보 이동<br/>안정화"]
    C["초음파<br/>거리 측정"]
    D["각도·거리<br/>기록"]
    E{"11개 완료?"}
    F["다음 각도<br/>+15°"]
    G["시작 위치<br/>복귀"]

    A --> B --> C --> D --> E
    E -->|"아니요"| F
    F --> B
    E -->|"예"| G
```

초음파의 왕복 시간을 거리로 환산하고, 측정 실패나 허용 범위 초과는 무효값으로 처리합니다.

### 2.2. Arduino Bridge 및 ROS 2 연동

UNO Q의 STM32는 센서와 서보모터를 제어하고, Qualcomm Linux는 측정 데이터를 처리합니다.

두 프로세서는 Arduino Bridge로 데이터를 주고받습니다.

```mermaid
flowchart LR
    A["ROS 2 C++<br/>스캔 요청"]
    B["Arduino Bridge<br/>명령 전달"]
    C["STM32<br/>11개 위치 측정"]
    D["Bridge<br/>결과 반환"]
    E["데이터 검증<br/>11개 표본 조립"]
    F["LaserScan<br/>메시지 생성"]
    G["/scan 발행"]
    H["RViz2"]
    I["CSV 저장"]

    A --> B --> C --> D --> E --> F --> G --> H
    E --> I
```

**데이터 처리 방식과 선정 이유**

- **스캔 ID:** 서로 다른 스캔의 측정값이 섞이지 않도록 구분합니다.
- **MessagePack-RPC:** Arduino Bridge에서 자료형을 유지하며 측정 데이터를 전달합니다.
- **LaserScan:** ROS 2에서 각도별 거리 데이터를 표현하는 표준 메시지이므로 사용했습니다.
- **CSV:** 측정 결과를 저장하여 이후 스캔 시간과 거리 오차를 분석할 수 있도록 했습니다.

측정값은 mm에서 m로 변환하고, 각도는 라디안(rad)으로 변환합니다. 측정에 실패한 각도는 `NaN`으로 처리하여 표본 위치를 유지합니다.

### 2.3. 주요 소스코드


```mermaid
flowchart TB
    subgraph ROW1[" "]
        direction LR

        subgraph A["① STM32 MCU · 서보·초음파 제어"]
            direction TB
            A1["radar_config.hpp<br/>스캔 범위·각도 설정"]
            A2["radar_protocol.hpp<br/>거리 계산·데이터 형식"]
            A3["radar_firmware.cpp<br/>서보 제어·초음파 측정"]
            A1 --> A3
            A2 --> A3
        end

        subgraph B["② Arduino Bridge · 내부 통신"]
            direction TB
            B1["scan_status()<br/>스캔 시작·상태 확인"]
            B2["read_samples()<br/>측정 결과 반환"]
            B3["RouterClient::call()<br/>RPC 요청·응답"]
            B1 --> B2
            B2 --> B3
        end
    end

    subgraph ROW2[" "]
        direction LR

        subgraph D["④ 외부 PC · RViz2"]
            D1["radar.rviz<br/>레이더 시각화"]
        end

        subgraph C["③ Qualcomm Linux · ROS 2 C++"]
            direction TB
            C1["scan_data.cpp<br/>측정값 검증·조립"]
            C2["radar_node.cpp<br/>LaserScan 생성·발행"]
            C1 --> C2
        end
    end

    E["CSV 파일<br/>측정 결과 저장"]

    A3 <-->|"측정 요청·결과"| B1
    B3 <-->|"RPC 통신"| C1
    C2 -->|"/scan"| D1
    C2 -->|"기록"| E

    style ROW1 fill:none,stroke:none
    style ROW2 fill:none,stroke:none
```

#### ① STM32 MCU — 서보모터 및 초음파 제어

| 파일 | 구현 기능 |
|---|---|
| [radar_config.hpp](../firmware/radar_app/sketch/radar_config.hpp) | 스캔 범위·각도 간격·핀 번호 설정 |
| [radar_protocol.hpp](../firmware/radar_app/sketch/radar_protocol.hpp) | 거리 계산 및 측정 데이터 구조 정의 |
| [radar_firmware.cpp](../firmware/radar_app/sketch/radar_firmware.cpp) | 서보모터 제어, 초음파 측정, 스캔 수행 |

#### ② Arduino Bridge — MCU·Linux 내부 통신

| 파일 및 함수 | 구현 기능 |
|---|---|
| [radar_firmware.cpp](../firmware/radar_app/sketch/radar_firmware.cpp) · `scan_status()` | 스캔 시작 및 진행 상태 반환 |
| [radar_firmware.cpp](../firmware/radar_app/sketch/radar_firmware.cpp) · `read_samples()` | 완료된 측정값을 최대 4개씩 반환 |
| [router_client.cpp](../ros2_ws/src/ultrasonic_radar/src/router_client.cpp) · `RouterClient::call()` | Linux에서 MCU로 RPC 요청을 보내고 결과 수신 |

Arduino Bridge는 UNO Q에서 제공하는 내부 통신 기능이며, 위 함수들은 이를 활용해 구현한 부분입니다.


#### ③ Qualcomm Linux — ROS 2 C++ 데이터 처리

| 파일 및 함수 | 구현 기능 |
|---|---|
| [scan_data.cpp](../ros2_ws/src/ultrasonic_radar/src/scan_data.cpp) · `Scan::append()` | 수신한 측정값의 스캔 ID·순서·각도 검증 및 11개 표본 조립 |
| [radar_node.cpp](../ros2_ws/src/ultrasonic_radar/src/radar_node.cpp) · `poll_scan()` | Arduino Bridge에 스캔을 요청하고 측정 완료 여부 확인 |
| [radar_node.cpp](../ros2_ws/src/ultrasonic_radar/src/radar_node.cpp) · `publish_scan()` | 완성된 측정 데이터를 `LaserScan`으로 변환하여 `/scan` 발행 |
| [radar_node.cpp](../ros2_ws/src/ultrasonic_radar/src/radar_node.cpp) | 각도별 측정 결과를 CSV 파일로 저장 |

#### ④ 외부 PC — RViz2 시각화

| 파일 | 구현 기능 |
|---|---|
| [radar.rviz](../config/radar.rviz) | `/scan` 토픽을 구독하여 장애물 방향과 거리를 표시하도록 설정 |

**참고:** ③은 C++로 구현된 ROS 2 처리 기능이며, ④의 `radar.rviz`는 C++ 소스코드가 아니라 시각화 설정 파일입니다. 실제 UNO Q에서 외부 PC로 데이터를 전달하는 최종 통합 검증은 아직 남아 있습니다.


---

## 3. 구현 결과 및 검증

### 3.1. 개발 진행 과정

| 단계 | 구현 및 검증 | 결과 |
|---|---|---|
| 1차 | 120°·10°·13개 표본 구현 및 가상 데이터 테스트 | 통과 |
| 2차 | 150°·15°·11개 표본으로 확장 및 펌웨어 빌드 | 통과 |
| 3차 | 실제 UNO Q에서 센서·서보 및 Bridge 통신 | 통과 |
| 4차 | 실제 거리 측정, CSV 저장, 보드 내부 `/scan` 수신 | 통과 |
| 5차 | 외부 PC에서 실제 데이터로 RViz2 표시 | 검증 예정 |

초기에는 실제 센서 없이 가상 데이터(Mock)로 프로그램을 검사한 뒤, 실제 하드웨어 테스트를 진행했습니다.

### 3.2. 실제 측정 결과

**시험 조건:** 150° 스캔, 15° 간격, 연속 10사이클

| 측정 항목 | 결과 |
|---|---:|
| 총 측정 횟수 | 110회 |
| 유효 측정 | 108회 |
| 측정 실패 | 2회 |
| **유효 측정률** | **98.2%** |
| 정면 측정 거리 | 1,041~1,066mm |
| **1사이클 소요 시간** | **1.31~1.36초** |

110회 중 108회에서 유효한 거리값을 얻었으며, 1사이클은 약 1.3초가 소요됐습니다.

다만 **98.2%는 측정 성공률이지 거리 정확도가 아닙니다.** 실제 거리와 비교하는 정확도 검증은 별도로 필요합니다.

보드 내부에서 발행한 `/scan` 메시지와 동일 스캔의 CSV 측정값 11개도 비교하여 일치 여부를 확인했습니다.

가상 데이터 시험에서는 RViz2에 13개 표본 중 11개의 유효한 측정점이 표시되는 것을 확인했습니다.




https://github.com/user-attachments/assets/8c9920a4-06e2-4037-9f3c-190da6df5285

---

## 4. 개발 중 발생한 문제와 해결

| 발생 문제 | 원인 | 해결 방법 |
|---|---|---|
| App Lab에서 ZIP 가져오기 실패 | `app.yaml` 파일 위치 오류 | 패키징 스크립트로 ZIP 구조 수정 |
| Run 이후 스캔 시작 안 됨 | 측정 요청을 보내는 ROS 2 노드가 실행되지 않음 | ROS 2 노드 실행 후 연속 측정 확인 |
| 외부 PC 통신 설정 필요 | ROS 2 DDS의 도메인·네트워크 설정 필요 | 통신 설정 및 실행 절차 문서화 |

### 문제 1. ZIP 파일 구조 오류

처음에는 저장소 전체를 압축하여 App Lab에 가져오려고 했으나 실패했습니다.

원인을 확인한 결과 `app.yaml`이 App Lab에서 요구하는 위치에 있지 않았습니다.

이를 해결하기 위해 `scripts/package_app.cmd`를 작성하여 필요한 파일만 올바른 구조로 압축하도록 변경했습니다.

### 문제 2. 스캔이 자동으로 시작되지 않음

App Lab에서 Run을 눌렀지만 서보모터가 움직이지 않았습니다.

확인 결과 펌웨어는 실행 중이었으나, 측정을 요청하는 ROS 2 노드가 실행되지 않았습니다.

`bash scripts/ros2.sh run`으로 ROS 2 노드를 실행한 후 정상적으로 연속 스캔이 이루어졌습니다.

### 문제 3. 외부 PC 연결

ROS 2는 DDS를 이용하므로 보드와 PC가 데이터를 주고받으려면 네트워크 설정이 일치해야 합니다.

도메인 번호, 네트워크 검색 범위 및 구독 설정을 문서에 반영했습니다. 실제 외부 PC 연동은 아직 검증하지 않았습니다.

---

## 5. 한계 및 향후 계획

### 5.1. 현재 한계

| 항목 | 한계 | 개선 계획 |
|---|---|---|
| 서보 각도 | 명령 각도와 실제 회전 각도 차이 미측정 | 각도 보정 |
| 거리 정확도 | 기준 거리와 비교하지 않음 | 50cm·100cm 오차 측정 |
| 스캔 범위 | 150°·15° 설정만 실측 | 범위·간격별 성능 비교 |
| 외부 PC | 실제 Wi-Fi RViz2 연동 미검증 | 통합 시험 |

HC-SR04는 초음파가 넓게 퍼지므로 물체의 정확한 방향을 구분하는 데 한계가 있습니다. 또한 각도별로 순차 측정하기 때문에 움직이는 물체의 위치가 실제와 다르게 표시될 수 있습니다.

### 5.2. 향후 계획

1. 실제 UNO Q와 외부 PC의 RViz2 연동 완료
2. 기준 거리 및 서보 회전 각도 보정
3. 120°·150°·180° 스캔 범위 비교
4. 5°·10°·15°·20° 간격별 스캔 시간과 탐지 성능 비교

### 5.3. 결론

Arduino UNO Q를 이용하여 **초음파 거리 측정, 서보모터 제어, Arduino Bridge 통신, ROS 2 데이터 발행 및 CSV 저장** 기능을 구현했습니다.

초기 120° 스캔에서 150°로 확장했으며, 실제 보드에서 110회 측정 중 108회 성공(98.2%), 스캔당 약 1.31~1.36초의 결과를 확인했습니다.

이를 통해 **센서 측정부터 보드 내부 ROS 2 처리까지의 동작**을 검증했습니다.

향후 외부 PC 시각화와 거리 정확도 검증을 완료하고, 스캔 범위 및 각도 간격에 따른 성능을 비교하여 시스템을 최적화할 계획입니다.
