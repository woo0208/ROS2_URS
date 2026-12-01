# PROJECT02 · 외부 PC 연동과 장애물 경고

2026년 11월 30일부터 12월 1일까지 Arduino UNO Q 초음파 레이더를 확장했다. 보드가 발행하는 ROS 2(Robot Operating System 2, 로봇 운영체제 2) Jazzy `/scan`을 외부 PC에서 받아 위험도와 접근 여부를 분석하고, 최근 10사이클을 RViz2(ROS Visualization 2, ROS 시각화 도구)에 표시하도록 구성했다.

**검증 결과** · UNO Q에서 Jazzy 빌드와 자동 테스트 4개가 모두 통과했다. 실제 보드에서 토픽과 두 로그 파일을 대조했으나, 12월 1일에 확인한 거리 표본 110개는 모두 무효였다. 외부 PC의 Wi-Fi 수신과 RViz2 화면은 미검증이다.

## 1. 데이터 흐름

```mermaid
flowchart LR
    MCU["UNO Q STM32 · HC-SR04와 SG90"] --> BR["Arduino Bridge · 유닉스 소켓"]
    BR --> PUB["UNO Q Linux / Docker · radar_node"]
    PUB -->|"표본별 CSV"| RAW["radar.csv"]
    PUB -->|"Wi-Fi / DDS · /scan"| MON["외부 PC · obstacle_monitor"]
    PUB -->|"/tf_static"| RV["외부 PC · RViz2"]
    MON -->|"/obstacle_markers"| RV
    MON -->|"/obstacle_alert"| ALERT["진단 구독자"]
    MON -->|"스캔별 CSV"| RESULT["obstacle_assessments.csv"]
```

- 실제 스캔은 −75°~+75° 범위에서 15° 간격으로 11개 표본을 발행한다. 유효 거리 범위는 0.02~2.00 m다. 기존 Mock(모의 입력)은 13개 슬롯에 정면 0.50 m와 무효값 두 개를 제공한다.
- DDS(Data Distribution Service, 데이터 배포 서비스)는 Linux Docker의 호스트 네트워크를 사용한다. 기본 설정은 도메인 `0`, `rmw_fastrtps_cpp`, `SUBNET`이다. Arduino Bridge의 읽기 전용 소켓 마운트와 MessagePack RPC(Remote Procedure Call, 원격 프로시저 호출)를 유지했다.
- `/scan`은 `sensor_msgs/msg/LaserScan`을 Best Effort QoS(Quality of Service, 서비스 품질)로 전달한다. 새 분석 노드는 `visualization_msgs/msg/MarkerArray`와 `diagnostic_msgs/msg/DiagnosticArray`를 발행한다. RViz2의 고정 프레임은 `radar_link`이며 +X가 센서 정면이다. [토픽과 좌표 변환](docs/PROJECT_REPORT.md#네트워크-및-토픽)

## 2. 구현 내용

| 항목 | 동작 |
| --- | --- |
| 거리별 위험도 | 최소 유효 거리 0.50 m 이하는 `DANGER`, 0.50 m 초과부터 1.00 m 이하는 `WARNING`, 1.00 m 초과는 `SAFE`. 유효 표본이 없으면 `UNKNOWN`. 위험도 해제 시 기본 0.05 m의 여유를 더하며, 임계값은 시작 파라미터로 변경할 수 있다. |
| 접근 감지 | 같은 방향의 유효 표본을 비교한다. 거리 감소가 기본 0.05 m 이상이고 표본 간 감소율이 0.05 m/s 이상인 구간을 연속 두 번 관측하면 `APPROACHING`을 표시한다. 비교할 데이터가 부족하면 `UNKNOWN`이다. |
| RViz2 표시 | 최근접 점과 상태 글자를 녹색·노란색·빨간색·회색으로 구분한다. 최근 10사이클의 유효 점만 저장하며 오래된 점일수록 옅게 표시한다. 수신이 약 4초 동안 끊기면 거리 점을 지운다. |
| CSV 기록 | CSV(Comma-Separated Values, 쉼표로 구분한 값)는 기존 표본별 `data/radar.csv`와 신규 스캔별 `data/obstacle_assessments.csv`에 각각 저장한다. 분석에는 순번, 시각, 유효 표본 수, 최소 거리, 위험도, 접근 여부와 확인된 접근 근거를 기록한다. 유효 거리가 없으면 최소 거리 칸은 비워 둔다. |

접근 판정은 서보 명령 각도와 관측 거리 변화에 근거한다. 초음파 반사점과 실제 서보 각도의 오차가 결과에 영향을 주며, 누적 점은 고정 센서에서 최근 관측을 비교하는 시연용이다. [분석 파라미터와 CSV 형식](docs/PROJECT_REPORT.md#분석-방식과-파라미터)

## 3. 검증 기록

| 날짜와 환경 | 결과 |
| --- | --- |
| 11월 30일 · Windows / MSVC | 기존 스캔 조립과 신규 분석 단위 테스트 2/2 통과. Arduino CLI로 UNO Q 스케치 재빌드 성공. 플래시 96,064 B, 전역 메모리 39,008 B. Compose, RViz2 YAML, ROS 패키지 XML의 설정 검사 통과. |
| 12월 1일 · UNO Q / ARM64 Docker / Jazzy | `colcon build` 성공. `radar_unit`, `radar_mock_pipeline`, `obstacle_analysis_unit`, `obstacle_mock_pipeline` 4/4 통과. 모의 Router 재시도, 원본 CSV, 위험도 변화, 마커 삭제, 정적 좌표 변환 및 분석 CSV를 확인했다. |
| 12월 1일 · 실제 UNO Q | `check-firmware`에서 `150 deg / 15 deg / 11 samples`를 확인했다. 보드 내부에서 10개 스캔과 마커·경고·두 CSV를 대조했다. 스캔 주기는 1.397~1.400초였고 110개 표본은 모두 무효였다. 분석 결과는 `UNKNOWN`, 최소 거리는 빈 칸이었다. **보드 내부 데이터 경로는 검증 완료, 유효 거리 실측은 실패.** |
| 12월 1일 · 원격 `main` (`585b846`) 통합본 | Windows/MSVC 단위 테스트 2/2와 Arduino CLI 펌웨어 빌드 통과. 실제 UNO Q에서 Compose 설정, Jazzy `colcon build`, CTest 4/4를 다시 검증했다. |
| 외부 PC | **미검증.** 보드와 별도 PC 사이의 Wi-Fi/DDS, RViz2 창, 움직이는 표적의 접근 경고를 확인해야 한다. |

원격의 기말과제 보고서 본문을 보존하고 PROJECT02 세부 내용을 뒤에 추가했다. 통합 과정에서 발견한 `radar_node`의 Mock 타임스탬프 누적 변수 오타를 `mock_period_ms`로 수정했다.

11월 29일 확장 전에는 110개 중 108개 유효 표본을 기록했다. 12월 1일 로그는 센서의 응답 시간 초과와 범위 밖 측정을 같은 무효값으로 저장하므로, 유효 거리가 없어진 물리적 원인을 특정할 수 없다. [환경과 테스트 명령](docs/PROJECT_REPORT.md#2026-12-01-uno-q-검증-기록)

## 4. 실행과 다음 확인

| 목적 | 저장소 루트에서 실행할 명령 |
| --- | --- |
| Jazzy 자동 테스트 | Ubuntu 24.04에서 `bash scripts/radar_pc.sh test`, Linux Docker에서 `bash scripts/ros2.sh test` |
| 실제 센서 | UNO Q에서 App Lab 앱을 시작하고 `bash scripts/ros2.sh check-firmware`로 확인한 뒤 `bash scripts/ros2.sh run --ros-args -p csv_path:=/data/radar.csv` 실행 |
| 외부 PC 수신 | `bash scripts/radar_pc.sh check`로 `/scan`의 `radar_link` 프레임과 11개 슬롯 확인 |
| 분석과 시각화 | PC의 별도 터미널에서 `bash scripts/radar_pc.sh monitor`와 `bash scripts/radar_pc.sh rviz` 실행 |

1. 전원을 끈 상태에서 HC-SR04의 전원과 TRIG·ECHO 배선을 확인하고, 센서 정면 0.5~1.0 m에 평판을 놓고 다시 측정한다.
2. 같은 Wi-Fi의 PC에서 `/scan`이 수신되고 RViz2의 원점·점·거리 표시가 갱신되는지 확인한다.
3. 같은 방향에서 평판을 연속해서 접근시켜 `APPROACHING`을, 발행 중지 후 거리 점의 삭제를 확인한다.

[배선 및 설치 안내](README.md) · [장비 검증 절차](docs/PROJECT_REPORT.md#실제-장비-검증)
