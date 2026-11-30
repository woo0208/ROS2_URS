
#include "mock_scan.hpp"
#include "router_client.hpp"
#include "scan_data.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>

#include <chrono>
#include <fstream>
#include <iostream>
#include <locale>
#include <memory>
#include <optional>
#include <random>
#include <string>

// F07~F09: MCU 측정 결과를 가져와 검증하고 ROS 2 /scan으로 발행한다.
namespace radar {
namespace {
using namespace std::chrono_literals;
using LaserScan = sensor_msgs::msg::LaserScan;

// ROS 2 노드: 센서 데이터 수신, LaserScan 발행, CSV 저장을 담당한다.
class RadarNode : public rclcpp::Node {
public:
  RadarNode() : Node("radar_node") {
    // 실행 시 변경 가능한 설정값을 읽는다.
    // mock=true이면 실제 센서 대신 가상 측정 데이터를 사용한다.
    mock_ = declare_parameter("mock", false);
    const auto path = declare_parameter("router_socket", socket_path);
    const auto timeout = declare_parameter("rpc_timeout_ms", 400);
    const auto csv_path = declare_parameter("csv_path", std::string{});
    if (timeout < 1 || timeout > 10000) {
      throw std::invalid_argument("rpc_timeout_ms must be in [1, 10000]");
    }

    // 실제 보드 모드에서는 Arduino Router와 통신할 클라이언트를 생성한다.
    if (!mock_) {
      router_ = std::make_unique<RouterClient>(path, timeout);
    }

    // CSV 저장 경로가 지정된 경우에만 파일을 열고 기록할 항목을 설정한다.
    if (!csv_path.empty()) {
      csv_.open(csv_path, std::ios::out | std::ios::app);
      csv_.imbue(std::locale::classic());
      if (!csv_) {
        throw std::runtime_error("cannot open CSV: " + csv_path);
      }
      if (csv_.tellp() == 0) {
        csv_ << "source,scan_id,sample_index,angle_deg,distance_mm,valid,timestamp_mcu_ms,"
                "first_ros_ns,requested_width_deg,step_deg,sweep_ms,scan_period_ms\n";
        csv_.flush();
      }
      if (!csv_) {
        throw std::runtime_error("cannot write CSV header: " + csv_path);
      }
    }

    // 재실행 후에도 이전 스캔 번호와 충돌할 가능성을 줄이기 위해 임의의 ID로 시작한다.
    std::mt19937 generator(std::random_device{}());
    scan_id_ = std::uniform_int_distribution<std::int32_t>(1, max_scan_id)(generator);

    // LaserScan 메시지를 /scan 토픽으로 발행한다.
    // SensorDataQoS는 센서의 최신 데이터를 전달하는 데 적합한 ROS 2 통신 설정이다.
    publisher_ = create_publisher<LaserScan>("/scan", rclcpp::SensorDataQoS());

    // RViz2가 센서의 위치를 인식할 수 있도록 고정 좌표 관계(TF)를 등록한다.
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
    geometry_msgs::msg::TransformStamped mounting;
    mounting.header.stamp = now();
    mounting.header.frame_id = "radar_base";
    mounting.child_frame_id = "radar_link";
    mounting.transform.rotation.w = 1.0;
    static_tf_->sendTransform(mounting);

    // 일정 시간마다 poll_scan()을 실행해 측정 결과를 확인한다.
    timer_ = create_wall_timer(mock_ ? std::chrono::milliseconds(mock_period_ms) : 40ms,
                               [this] { poll_scan(); });

    RCLCPP_INFO(get_logger(), "Publishing /scan from %s", mock_ ? "mock" : path.c_str());
  }

private:
  /**
   * 새로운 스캔을 요청하고 완료된 측정값을 가져오는 함수.
   *
   * 1. MCU에 스캔을 요청하거나 진행 상태를 확인한다.
   * 2. 측정이 완료되면 최대 4개씩 표본을 가져온다.
   * 3. 모든 표본을 검사하고 하나의 스캔으로 조립한다.
   * 4. 완성된 스캔만 ROS 2로 발행한다.
   *
   * 통신 오류가 발생하면 잘못된 데이터를 발행하지 않고 다음 주기에 재시도한다.
   */
  void poll_scan() {
    try {
      // Mock 모드에서는 가상 데이터를, 실제 모드에서는 Arduino Bridge 데이터를 읽는다.
      const auto metadata = mock_
          ? mock_metadata(scan_id_, mock_tick_ms_)
          : decode_array<Metadata>(router_->call(scan_method, {scan_id_}));
      const auto received = now();

      // MCU와 Linux가 같은 통신 규격과 스캔 번호를 사용하는지 확인한다.
      if (metadata[version] != protocol_version ||
          metadata[scan_id] != static_cast<std::uint32_t>(scan_id_)) {
        throw std::runtime_error("incompatible protocol version or scan ID");
      }

      // 측정 중이거나 MCU가 다른 작업 중이면 다음 주기에 다시 확인한다.
      if (metadata[status] == pending || metadata[status] == busy) {
        return;
      }
      if (metadata[status] == servo_fault) {
        throw std::runtime_error("UNO Q servo PWM initialization failed");
      }

      // 완료된 스캔 정보를 확인하고 측정값을 순서대로 조립한다.
      Scan scan(metadata, scan_id_);
      while (!scan.complete()) {
        scan.append(mock_
            ? mock_chunk(scan_id_, scan.next_index())
            : decode_array<Chunk>(router_->call(read_method, {scan_id_, scan.next_index()})));
      }

      // 모든 표본을 정상적으로 받았을 때만 발행한다.
      publish_scan(scan, received);
      advance_id();
      mock_tick_ms_ += mock_period_ms_;

    } catch (const SnapshotExpired & error) {
      // MCU의 측정 결과가 사라졌다면 다음 스캔 번호로 넘어간다.
      advance_id();
      RCLCPP_WARN(get_logger(), "%s", error.what());

    } catch (const std::exception & error) {
      // 일반 통신 오류는 기록하고 같은 스캔 번호로 다음 주기에 재시도한다.
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "%s", error.what());
    }
  }

  // 다음 스캔 번호를 생성하며 최대값을 넘으면 1부터 다시 시작한다.
  void advance_id() { scan_id_ = scan_id_ == max_scan_id ? 1 : scan_id_ + 1; }

  /**
   * 검증된 측정값을 ROS 2 LaserScan 메시지로 만들어 발행한다.
   *
   * - 각도: 도(°) → 라디안(rad)
   * - 거리: mm → m
   * - 측정 실패: NaN으로 표시
   *
   * CSV 경로가 설정되어 있다면 같은 측정 결과를 파일에도 저장한다.
   */
  void publish_scan(const Scan & scan, const rclcpp::Time & received) {
    // MCU가 보고한 데이터 경과 시간을 이용해 첫 측정 시각을 추정한다.
    const auto first_ns = std::max<std::int64_t>(
        0, received.nanoseconds() - static_cast<std::int64_t>(scan.scan_age_ms) * 1000000);

    LaserScan message;
    message.header.stamp = rclcpp::Time(first_ns, received.get_clock_type());
    message.header.frame_id = "radar_link";

    // 스캔 시작·종료 각도와 측정 간격을 ROS 2의 라디안 단위로 변환한다.
    message.angle_min = radians(scan.geometry.start());
    message.angle_max = radians(scan.geometry.angle(scan.geometry.count() - 1));
    message.angle_increment = radians(scan.geometry.step_deg);

    // 유효 거리 범위와 스캔 주기를 설정한다.
    message.range_min = min_range_mm / 1000.0f;
    message.range_max = max_range_mm / 1000.0f;
    message.scan_time = scan.scan_period_ms / 1000.0f;
    message.time_increment = scan.time_increment();

    // 각도별 거리 배열을 저장하고 /scan 토픽으로 발행한다.
    message.ranges = scan.ranges_m();
    publisher_->publish(message);

    // CSV 저장이 설정된 경우 측정값과 시간 정보를 파일에 기록한다.
    if (csv_.is_open()) {
      for (const auto & row : scan.samples) {
        csv_ << (mock_ ? "mock" : "router") << ',' << row.scan_id << ',' << row.sample_index
             << ',' << row.angle_deg << ',' << row.distance_mm << ',' << row.valid << ','
             << row.timestamp_ms << ',' << first_ns << ',' << scan.geometry.width_deg << ','
             << scan.geometry.step_deg << ',' << scan.sweep_duration_ms << ',' << scan.scan_period_ms
             << '\n';
      }
      csv_.flush();

      // 파일 기록이 실패해도 ROS 2 데이터 발행은 계속한다.
      if (!csv_) {
        RCLCPP_ERROR(get_logger(), "CSV write failed; /scan continues without recording");
        csv_.close();
      }
    }
  }

  // 노드에서 사용하는 상태값과 통신·발행·기록 객체
  bool mock_ = false;
  std::int32_t scan_id_ = 0;
  std::uint32_t mock_tick_ms_ = 0;
  std::ofstream csv_;
  std::unique_ptr<RouterClient> router_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  rclcpp::Publisher<LaserScan>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// 실제 스캔을 시작하지 않고 Router 연결 및 MCU 통신 상태를 확인한다.
int probe(const std::string & path, bool check_firmware) {
  RouterClient router(path, 1000);

  // Arduino Router가 정상적으로 RPC 요청에 응답하는지 확인한다.
  if (!router.call("$/reset", {}).get().as<bool>()) {
    throw std::runtime_error("Router did not acknowledge the probe");
  }
  std::cout << "Router socket RPC OK at " << path << '\n';

  // 요청한 경우 MCU 펌웨어의 통신 규격과 스캔 설정도 확인한다.
  if (check_firmware) {
    const auto meta = decode_array<Metadata>(router.call(scan_method, {0}));
    if (meta[version] != protocol_version || meta[scan_id] != 0 || meta[status] != busy) {
      throw std::runtime_error("firmware protocol mismatch or servo initialization failure");
    }
    std::cout << "Firmware RPC OK: " << meta[width_deg] << " deg / " << meta[step_deg]
              << " deg / " << meta[count] << " samples\n";
  }
  return 0;
}
}  // namespace
}  // namespace radar

// 프로그램 진입점: 통신 점검 모드 또는 ROS 2 노드 실행
int main(int argc, char ** argv) {
  try {
    if (argc >= 2) {
      const std::string option = argv[1];
      if (option == "--check-router" || option == "--check-firmware") {
        if (argc > 3) {
          throw std::invalid_argument("usage: radar_node --check-router|--check-firmware [socket]");
        }
        return radar::probe(argc == 3 ? argv[2] : radar::socket_path, option == "--check-firmware");
      }
    }

    // ROS 2를 초기화하고 radar_node를 계속 실행한다.
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<radar::RadarNode>());
    rclcpp::shutdown();

  } catch (const std::exception & error) {
    // 실행 중 오류가 발생하면 메시지를 출력하고 정상적으로 종료한다.
    std::cerr << "radar_node: " << error.what() << '\n';
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  return 0;
}
