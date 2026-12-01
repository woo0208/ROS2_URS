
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

## 6. PROJECT02 후속 확장

기말과제의 UNO Q 스캔과 `/scan` 발행에 외부 PC용 `obstacle_monitor`를 연결했습니다. 위험도와 접근을 판단하고 최근 10사이클을 RViz2에 표시하며 분석 결과를 별도 CSV로 기록합니다.

### 네트워크 및 토픽

UNO Q Debian의 Compose 컨테이너는 `network_mode: host`로 Wi-Fi 인터페이스를 사용합니다. Arduino Router는 실제 측정 서비스에만 읽기 전용 유닉스 소켓으로 연결됩니다. PC와 UNO Q에서 같은 Wi-Fi 서브넷, `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`와 `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`을 기본으로 사용합니다. RMW(ROS Middleware Interface, ROS 미들웨어 인터페이스)는 Fast DDS(Data Distribution Service, 데이터 배포 서비스)를 사용합니다. Wi-Fi 연결, 환경변수 변경, WSL2(Windows Subsystem for Linux 2, Windows용 Linux 하위 시스템 2)와 정적 피어 설정 절차는 [README](../README.md#4-ubuntu-2404-외부-pc에서-수신과-시각화)에 있습니다.

| 토픽 | 유형 | 발행 → 구독 | QoS(Quality of Service, 서비스 품질) |
| --- | --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | `radar_node` → `obstacle_monitor`, RViz2의 선택 표시 | Best Effort, Volatile |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | `radar_node` → RViz2 | Reliable, Transient Local |
| `/obstacle_markers` | `visualization_msgs/msg/MarkerArray` | `obstacle_monitor` → RViz2 | Reliable, Volatile, 깊이 5 |
| `/obstacle_alert` | `diagnostic_msgs/msg/DiagnosticArray` | `obstacle_monitor` → 경고 구독자 | Reliable, Volatile, 깊이 5 |

정적 TF(Transform, 좌표 변환) `radar_base → radar_link`는 병진과 회전이 없는 장착 관계입니다. 점은 `radar_link`의 XY 평면에 투영합니다. +X는 0°이며 +Z에서 내려다볼 때 양의 각도는 반시계 방향입니다. 분석 메시지와 마커의 헤더는 입력 스캔의 프레임과 첫 표본 시각을 복사합니다. 지연 또는 수신 중단을 표시할 때는 마지막 관측 시각을 유지합니다.

`/obstacle_alert`의 상태 값에는 `sequence`, `input`, `valid_count`, `min_distance_m`, `risk`, `approach`가 포함됩니다. 접근이 확인되면 `reduction_m`, `pair_interval_s`, `angle_rad`도 전달합니다. 진단 수준은 `DANGER`가 `ERROR`, `WARNING` 또는 `SAFE`에서의 `APPROACHING`이 `WARN`, `UNKNOWN`이 `STALE`입니다. 유효 거리만 있고 해당 경고가 없으면 `OK`입니다. 스캔 중단 시 `input=STALE`를 한 번 발행합니다.

### 분석 방식과 파라미터

위험도는 `range_min ≤ distance ≤ range_max`인 유한 거리만 사용합니다. 기본 입장 경계는 0.50 m 이하 `DANGER`, 그 초과부터 1.00 m 이하 `WARNING`, 1.00 m 초과 `SAFE`입니다. 유효 거리가 없을 때는 즉시 `UNKNOWN`으로 전환합니다. `DANGER`에서 벗어나려면 0.55 m, `WARNING` 또는 `DANGER`에서 `SAFE`로 가려면 1.05 m를 각각 넘어야 합니다. 이는 경계 부근의 반복 전환을 줄이기 위한 시연 정책입니다.

접근은 직전 수신 스캔에서 최대 0.0001 rad 오차 범위의 같은 방향을 찾습니다. 촘촘한 스캔에서는 비교 허용 오차를 각도 간격의 1/4 이하로 낮춥니다. 첫 표본 시각에 `표본 인덱스 × time_increment`를 더해 표본 간 시차를 추정합니다. 같은 방향에서 기본 0.05 m 이상 감소하고 시차로 나눈 감소율이 0.05 m/s 이상인 구간이 연속 두 번 관측되면 `APPROACHING`입니다. 한 번만 감소했거나 유효한 각도·시각 쌍이 없으면 `UNKNOWN`이며, 비교 가능한 쌍이 있지만 기준 이상의 감소가 없으면 `NOT_APPROACHING`입니다. 확인된 방향 중 감소율이 가장 높은 쌍을 진단과 CSV에 기록합니다. 다른 방향으로 바뀐 최소 거리, 초음파 반사점 변화, 서보 오차는 실제 동일 물체의 위치나 속도를 보장하지 않습니다.

파라미터는 노드 시작 시 `-p 이름:=값`으로 설정합니다.

| 파라미터 | 기본값 | 단위와 역할 |
| --- | --- | --- |
| `danger_m`, `warning_m` | 0.50, 1.00 | m. 양수이며 위험 경계가 경고 경계보다 작아야 함 |
| `hysteresis_m` | 0.05 | m. 위험 해제 여유이며 0 이상, 두 경계의 차이 미만 |
| `approach_delta_m`, `approach_rate_mps` | 0.05, 0.05 | m, m/s. 각 대응 표본 쌍의 최소 감소량과 감소율 |
| `approach_confirmations` | 2 | 같은 방향에서 필요한 연속 구간 수. 최소 2 |
| `max_pair_interval_s` | 4.0 | s. 두 표본 사이의 최대 허용 간격 |
| `scan_timeout_s` | 4.0 | s. 수신 중단과 마커 수명 기준. 0.1~60 |
| `csv_path` | 빈 문자열 | 분석 CSV 경로. PC 스크립트는 `data/obstacle_assessments.csv` 지정 |

RViz2는 현재 상태와 최소 거리, 접근 여부를 표시합니다. 최근접 표본과 상태 글자는 `SAFE` 녹색, `WARNING` 노란색, `DANGER` 빨간색, `UNKNOWN` 회색입니다. 0~9번 마커에는 최근 10사이클의 유효한 점을 표시합니다. 가장 최신 주기는 밝고 이전 주기는 오래될수록 옅은 파란색입니다. 전체 무효 스캔도 한 주기로 세되 점을 추가하지 않습니다. 이 누적 표시는 고정 센서의 최근 관측을 비교하는 용도입니다. 스캔 중단 시 마커를 삭제하고 `NO RECENT SCAN`을 표시합니다. 분석 노드가 중단되더라도 유한한 마커 수명으로 표시가 만료됩니다.

### CSV 기록

UNO Q의 원본 기록 `data/radar.csv`는 표본마다 다음 열을 유지합니다.

```text
source,scan_id,sample_index,angle_deg,distance_mm,valid,timestamp_mcu_ms,first_ros_ns,requested_width_deg,step_deg,sweep_ms,scan_period_ms
```

PC의 `data/obstacle_assessments.csv`는 분석 노드에서 수신한 스캔 한 건마다 다음 열을 추가합니다.

```text
sequence,stamp_ns,valid_count,min_distance_m,risk,approach,reduction_m,pair_interval_s,angle_rad
```

`sequence`는 프로세스에서 1부터 시작하고 `stamp_ns`는 첫 표본의 ROS 시각(ns)입니다. 파일은 이어 쓰므로 세션을 판별할 때 두 값을 함께 사용합니다. 무효 스캔의 최소 거리와 확인된 접근 근거가 없는 스캔의 마지막 세 열은 빈 칸입니다. 스캔 중단은 관측이 없어 CSV 행을 추가하지 않습니다. 기록은 분석 노드가 마커와 경고를 발행한 뒤 수행하고 UNO Q의 `/scan` 발행과 독립적입니다.

### 2026-11-30 Windows 검증 기록

2026-11-30 작업 환경은 Windows amd64, PowerShell, CMake 3.31.6, MSVC 19.44, Git Bash 및 Arduino CLI 1.4.1입니다.

| 명령 또는 검사 | 결과 |
| --- | --- |
| `cmake -S tests -B build/windows-radar-tests -G "Visual Studio 17 2022" -A x64`, `cmake --build build/windows-radar-tests --config Release`, `ctest --test-dir build/windows-radar-tests -C Release --output-on-failure` | **검증 완료**. 기존 스캔 조립 및 Mock 변환과 신규 장애물 분석 테스트 2/2 통과. 거리 경계와 무효 표본, 히스테리시스, 대응 각도·시차, 일시 노이즈, 접근 확인 및 해제, 11번째 스캔에서의 제거, 분석 CSV의 빈 값과 필드를 검사했습니다. |
| `arduino-cli compile --profile default --build-path build/unoq-extension-check firmware/radar_app/sketch` | **검증 완료**. UNO Q 코어 1.0.0에서 스케치 빌드 성공. 플래시 96,064 B, 전역 메모리 39,008 B. 로컬 `arduino-cli board list`에는 식별된 UNO Q가 없었습니다. |
| `docker-compose --profile mock config --format json`, Bash `-n`, CMake 및 메시지 의존성 검토, 패키지 XML·RViz2 YAML 파싱 | **설정 검증 완료**. 서비스 두 개의 호스트 네트워크와 검색 기본값·환경변수 덮어쓰기를 확인했습니다. 실제 서비스에만 Router 읽기 전용 소켓이 유지됩니다. `/scan` Best Effort, `/obstacle_markers` Reliable 및 `radar_link` 설정을 확인했습니다. |
| `colcon build --base-paths ros2_ws/src`, `bash scripts/radar_pc.sh test`, ROS 패키지 직접 CMake 설정 | **환경에서 실행 실패**. Windows에 `colcon`과 `ament_cmake`가 없고 `/opt/ros/jazzy`에 접근할 수 없습니다. WSL 진입은 `Wsl/E_ACCESSDENIED`를 반환했습니다. |
| `docker-compose build --build-arg BUILD_TESTING=ON radar`, `docker version` | **환경에서 실행 실패**. Compose의 자격 증명 조회에 실패했고, Windows Docker 엔진 파이프도 확인되지 않았습니다. |
| Jazzy 통합 테스트 및 장비 | 이 날짜의 Windows 환경에서는 Jazzy를 실행할 수 없었고 로컬에서 UNO Q가 감지되지 않았습니다. 후속 보드 검증은 아래에 기록했습니다. |

### 2026-12-01 UNO Q 검증 기록

Windows에서 USB의 ADB(Android Debug Bridge, 안드로이드 디버그 브리지)로 UNO Q Debian에 접속했습니다. 별도 디렉터리와 이미지 태그를 사용해 Compose 2.26.1 설정 및 Ubuntu 24.04 기반 ARM64 ROS 2 Jazzy 빌드를 검증했습니다.

| 명령 또는 검사 | 결과 |
| --- | --- |
| `docker compose --profile mock config --quiet` | 실제 UNO Q에서 Compose 설정을 해석했습니다. |
| `docker build --build-arg BUILD_TESTING=ON -t ros2-urs:verify-d333pn .` | `colcon build` 성공. `radar_unit`, `radar_mock_pipeline`, `obstacle_analysis_unit`, `obstacle_mock_pipeline` **4/4 통과**. 기존 Mock과 가상 Router의 RPC 재시도·CSV, `/scan` 투영, 분석 토픽·정적 TF, 마커 색·삭제·수명, 분석 CSV를 확인했습니다. |
| Arduino App CLI로 설치된 `radar-app` 실행 후 `bash scripts/ros2.sh check-firmware` | 실제 Router 소켓에서 `150 deg / 15 deg / 11 samples` 응답을 확인했습니다. |
| 새 이미지의 `radar_node`와 `obstacle_monitor`로 10개 실측 스캔 수집 | **보드 내 데이터 경로 검증 완료**. `/scan`, `/tf_static`, `/obstacle_alert`, `/obstacle_markers`와 두 CSV를 대조했습니다. 110개 슬롯을 수신했고 관측 스캔 주기는 1.397~1.400초였습니다. 무효 표본은 `/scan`의 `NaN`, 분석 CSV의 빈 최소 거리와 `UNKNOWN`, 현재 점의 삭제 마커에 일관되게 반영됐습니다. |
| 실측 유효 거리 | **실패**. 대조한 110개 표본 전체가 무효였습니다. 펌웨어가 ECHO 시간 초과와 범위 밖 측정을 모두 무효로 기록하므로 이번 출력만으로 물리 원인을 특정할 수 없습니다. 센서 배선·전원과 평판 표적을 현장에서 확인한 뒤 재측정해야 합니다. |
| 외부 PC Wi-Fi/DDS, RViz2 창, 움직이는 표적 | **미검증**. 검증의 구독자 프로세스는 UNO Q에서 실행했습니다. Windows의 WSL 접근은 여전히 거부됐고 ROS 2 실행 환경을 확인할 수 없었습니다. |

실측을 마친 후 검증 프로세스와 App Lab 앱을 종료했습니다. 검증 이미지는 별도 태그로 남겨 두었습니다.

### 실제 장비 검증

1. UNO Q에서 App Lab 앱을 실행하고 `bash scripts/ros2.sh check-router`, `bash scripts/ros2.sh check-firmware`를 실행합니다. 소켓 응답과 `150 deg / 15 deg / 11 samples`를 확인한 뒤 `bash scripts/ros2.sh run --ros-args -p csv_path:=/data/radar.csv`를 실행합니다.
2. 같은 Wi-Fi의 Ubuntu PC에서 `bash scripts/radar_pc.sh check`로 `radar_link` 프레임, 11개 슬롯, 약 −1.309~+1.309 rad 범위를 확인합니다. `ros2 topic info /scan -v`에서 Best Effort 발행기를, `ros2 run tf2_ros tf2_echo radar_base radar_link`에서 항등 변환을 확인합니다. 환경은 [README의 DDS 설정](../README.md#두-장치의-dds-환경)을 사용합니다.
3. `bash scripts/radar_pc.sh monitor`와 `bash scripts/radar_pc.sh rviz`를 각각 실행합니다. 원점과 +X 방향, 색과 최소 거리 표시, 접근 글자, 11번째 수신 후 첫 주기의 탈락을 확인합니다. 발행을 중지하면 4초 기준으로 표시가 `UNKNOWN | NO RECENT SCAN`으로 바뀌고 거리 점이 사라져야 합니다.
4. 같은 방향에서 평판을 사용해 1.10 m, 0.75 m, 0.45 m를 확인합니다. 위험도는 각각 `SAFE`, `WARNING`, `DANGER`여야 합니다. 한 방향으로 스캔 주기마다 약 0.15 m씩 두 번 접근한 뒤 정지시켜 `APPROACHING`과 `NOT_APPROACHING`이 갱신되는지 확인합니다. `/obstacle_alert`와 두 CSV의 거리·시각을 대조합니다.
5. WSL2를 사용하는 경우 동일 검사를 미러 모드에서 반복하고 Wi-Fi 수신과 WSLg 시각화를 각각 기록합니다.
