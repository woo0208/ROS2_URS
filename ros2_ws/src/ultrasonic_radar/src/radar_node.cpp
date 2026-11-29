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

// F07~F09. 보드 또는 Mock의 스캔을 검증하고 /scan으로 발행하며 선택적으로 CSV에 남긴다.
namespace radar {
namespace {
using namespace std::chrono_literals;
using LaserScan = sensor_msgs::msg::LaserScan;

class RadarNode : public rclcpp::Node {
public:
  RadarNode() : Node("radar_node") {
    mock_ = declare_parameter("mock", false);
    const auto path = declare_parameter("router_socket", socket_path);
    const auto timeout = declare_parameter("rpc_timeout_ms", 400);
    const auto csv_path = declare_parameter("csv_path", std::string{});
    if (timeout < 1 || timeout > 10000) {
      throw std::invalid_argument("rpc_timeout_ms must be in [1, 10000]");
    }
    if (!mock_) {
      router_ = std::make_unique<RouterClient>(path, timeout);
    }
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

    // 프로세스 재시작 시 이전 MCU 측정 요청 ID를 재사용할 가능성을 낮춘다.
    std::mt19937 generator(std::random_device{}());
    scan_id_ = std::uniform_int_distribution<std::int32_t>(1, max_scan_id)(generator);

    // RViz2의 Best Effort, Volatile 구독과 호환되는 ROS 센서 데이터 QoS다.
    publisher_ = create_publisher<LaserScan>("/scan", rclcpp::SensorDataQoS());
    // RViz2의 고정 프레임이 TF에 등록되도록 레이더 받침과 센서 원점의 관계를 전송한다.
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
    geometry_msgs::msg::TransformStamped mounting;
    mounting.header.stamp = now();
    mounting.header.frame_id = "radar_base";
    mounting.child_frame_id = "radar_link";
    mounting.transform.rotation.w = 1.0;
    static_tf_->sendTransform(mounting);
    timer_ = create_wall_timer(mock_ ? std::chrono::milliseconds(mock_period_ms) : 40ms,
                              [this] { poll_scan(); });
    RCLCPP_INFO(get_logger(), "Publishing /scan from %s", mock_ ? "mock" : path.c_str());
  }

private:
  // 동일 스캔의 메타데이터와 모든 표본을 읽는다. 부분 응답이나 전송 실패는 발행하지
  // 않는다. 타임아웃 후 동일 요청 ID를 다시 사용해 MCU 스냅샷을 처음부터 읽는다.
  void poll_scan() {
    try {
      const auto metadata = mock_
          ? mock_metadata(scan_id_, mock_tick_ms_)
          : decode_array<Metadata>(router_->call(scan_method, {scan_id_}));
      const auto received = now();
      if (metadata[version] != protocol_version ||
          metadata[scan_id] != static_cast<std::uint32_t>(scan_id_)) {
        throw std::runtime_error("incompatible protocol version or scan ID");
      }
      if (metadata[status] == pending || metadata[status] == busy) {
        return;
      }
      if (metadata[status] == servo_fault) {
        throw std::runtime_error("UNO Q servo PWM initialization failed");
      }
      Scan scan(metadata, scan_id_);
      while (!scan.complete()) {
        scan.append(mock_
            ? mock_chunk(scan_id_, scan.next_index())
            : decode_array<Chunk>(router_->call(read_method, {scan_id_, scan.next_index()})));
      }
      publish_scan(scan, received);
      advance_id();
      mock_tick_ms_ += mock_period_ms;
    } catch (const SnapshotExpired & error) {
      advance_id();
      RCLCPP_WARN(get_logger(), "%s", error.what());
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "%s", error.what());
    }
  }

  void advance_id() { scan_id_ = scan_id_ == max_scan_id ? 1 : scan_id_ + 1; }

  // header.stamp는 첫 표본 시각이다. MCU가 보고한 경과 시간을 응답 수신 시각에서
  // 뺀다. 각도는 rad, 거리는 m, scan_time과 time_increment는 초 단위다.
  void publish_scan(const Scan & scan, const rclcpp::Time & received) {
    const auto first_ns = std::max<std::int64_t>(
        0, received.nanoseconds() - static_cast<std::int64_t>(scan.scan_age_ms) * 1000000);
    LaserScan message;
    message.header.stamp = rclcpp::Time(first_ns, received.get_clock_type());
    message.header.frame_id = "radar_link";
    message.angle_min = radians(scan.geometry.start());
    message.angle_max = radians(scan.geometry.angle(scan.geometry.count() - 1));
    message.angle_increment = radians(scan.geometry.step_deg);
    message.range_min = min_range_mm / 1000.0f;
    message.range_max = max_range_mm / 1000.0f;
    message.scan_time = scan.scan_period_ms / 1000.0f;
    message.time_increment = scan.time_increment();
    message.ranges = scan.ranges_m();
    publisher_->publish(message);

    if (csv_.is_open()) {
      for (const auto & row : scan.samples) {
        csv_ << (mock_ ? "mock" : "router") << ',' << row.scan_id << ',' << row.sample_index
             << ',' << row.angle_deg << ',' << row.distance_mm << ',' << row.valid << ','
             << row.timestamp_ms << ',' << first_ns << ',' << scan.geometry.width_deg << ','
             << scan.geometry.step_deg << ',' << scan.sweep_duration_ms << ',' << scan.scan_period_ms
             << '\n';
      }
      csv_.flush();
      if (!csv_) {
        RCLCPP_ERROR(get_logger(), "CSV write failed; /scan continues without recording");
        csv_.close();
      }
    }
  }

  bool mock_ = false;
  std::int32_t scan_id_ = 0;
  std::uint32_t mock_tick_ms_ = 0;
  std::ofstream csv_;
  std::unique_ptr<RouterClient> router_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  rclcpp::Publisher<LaserScan>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// 소켓에 접속한 새 클라이언트에서만 $/reset을 호출한다. 펌웨어 확인 모드의 ID=0도
// 예약된 진단 값이라 스캔을 시작하지 않는다.
int probe(const std::string & path, bool check_firmware) {
  RouterClient router(path, 1000);
  if (!router.call("$/reset", {}).get().as<bool>()) {
    throw std::runtime_error("Router did not acknowledge the probe");
  }
  std::cout << "Router socket RPC OK at " << path << '\n';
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
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<radar::RadarNode>());
    rclcpp::shutdown();
  } catch (const std::exception & error) {
    std::cerr << "radar_node: " << error.what() << '\n';
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  return 0;
}
