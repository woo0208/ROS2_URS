#include "obstacle_analysis.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <utility>

// 외부 PC에서 /scan을 분석하고 RViz2 마커, 진단 메시지와 선택적 스캔별 CSV를 생성한다.
namespace radar {
namespace {
using namespace std::chrono_literals;
using LaserScan = sensor_msgs::msg::LaserScan;
using Alert = diagnostic_msgs::msg::DiagnosticArray;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using Marker = visualization_msgs::msg::Marker;
using MarkerArray = visualization_msgs::msg::MarkerArray;
using SteadyClock = std::chrono::steady_clock;

geometry_msgs::msg::Point project(const Observation & point, double height_m) {
  geometry_msgs::msg::Point position;
  position.x = point.distance_m * std::cos(point.angle_rad);
  position.y = point.distance_m * std::sin(point.angle_rad);
  position.z = height_m;
  return position;
}

void set_color(Marker & marker, float red, float green, float blue, float alpha = 1.0f) {
  marker.color.r = red;
  marker.color.g = green;
  marker.color.b = blue;
  marker.color.a = alpha;
}

void set_risk_color(Marker & marker, Risk risk) {
  switch (risk) {
    case Risk::safe: set_color(marker, 0.2f, 1.0f, 0.35f); break;
    case Risk::warning: set_color(marker, 1.0f, 0.86f, 0.0f); break;
    case Risk::danger: set_color(marker, 1.0f, 0.22f, 0.22f); break;
    case Risk::unknown: set_color(marker, 0.65f, 0.68f, 0.72f); break;
  }
}

class ObstacleMonitor : public rclcpp::Node {
public:
  ObstacleMonitor() : Node("obstacle_monitor"), analysis_(settings()) {
    timeout_s_ = startup_parameter("scan_timeout_s", 4.0, "Seconds before received scan data expires");
    if (!std::isfinite(timeout_s_) || timeout_s_ < 0.1 || timeout_s_ > 60.0) {
      throw std::invalid_argument("scan_timeout_s must be in [0.1, 60]");
    }
    const auto csv_path = startup_parameter("csv_path", std::string{}, "Optional assessment CSV path");
    if (!csv_path.empty()) {
      csv_.open(csv_path, std::ios::out | std::ios::app);
      csv_.imbue(std::locale::classic());
      if (csv_ && csv_.tellp() == 0) {
        csv_ << assessment_csv_header << std::flush;
      }
      if (!csv_) {
        throw std::runtime_error("cannot open or write assessment CSV: " + csv_path);
      }
    }
    const auto output_qos = rclcpp::QoS(5).reliable().durability_volatile();
    markers_ = create_publisher<MarkerArray>("/obstacle_markers", output_qos);
    alerts_ = create_publisher<Alert>("/obstacle_alert", output_qos);
    scan_ = create_subscription<LaserScan>("/scan", rclcpp::SensorDataQoS(),
        [this](const LaserScan & scan) { receive(scan); });
    watchdog_ = create_wall_timer(100ms, [this] { expire_if_stale(SteadyClock::now()); });
  }

private:
  template<class T>
  T startup_parameter(const char * name, const T & fallback, const char * description) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    descriptor.description = description;
    return declare_parameter(name, fallback, descriptor);
  }

  MonitorSettings settings() {
    MonitorSettings values;
    values.danger_m = startup_parameter("danger_m", values.danger_m, "Danger boundary in meters");
    values.warning_m = startup_parameter("warning_m", values.warning_m, "Warning boundary in meters");
    values.hysteresis_m = startup_parameter("hysteresis_m", values.hysteresis_m, "Recovery margin in meters");
    values.approach_delta_m = startup_parameter("approach_delta_m", values.approach_delta_m,
                                              "Minimum same-bearing reduction in meters");
    values.approach_rate_mps = startup_parameter("approach_rate_mps", values.approach_rate_mps,
                                               "Minimum same-bearing reduction per second");
    values.approach_confirmations = startup_parameter("approach_confirmations", values.approach_confirmations,
                                                     "Consecutive reductions on the same bearing");
    values.max_pair_interval_s = startup_parameter("max_pair_interval_s", values.max_pair_interval_s,
                                                 "Maximum seconds between compared samples");
    return values;
  }

  void receive(const LaserScan & scan) {
    const auto receipt = SteadyClock::now();
    expire_if_stale(receipt);
    const auto stamp_ns = static_cast<std::int64_t>(scan.header.stamp.sec) * 1000000000LL +
        scan.header.stamp.nanosec;
    const auto result = analysis_.analyze({scan.header.frame_id, stamp_ns, scan.angle_min,
        scan.angle_increment, scan.time_increment, scan.range_min, scan.range_max, scan.ranges});
    last_receipt_ = receipt;
    last_header_ = scan.header;
    ++sequence_;
    publish_alert(result, false);
    publish_markers(result, false);
    if (csv_.is_open()) {
      write_assessment_csv(csv_, sequence_, stamp_ns, result);
      csv_.flush();
      if (!csv_) {
        RCLCPP_ERROR(get_logger(), "Assessment CSV write failed; monitoring continues");
        csv_.close();
      }
    }
  }

  // 수신이 끊기면 시스템 시계 보정과 관계없이 과거 점과 접근 판단을 폐기한다.
  void expire_if_stale(SteadyClock::time_point now) {
    if (!last_receipt_ || std::chrono::duration<double>(now - *last_receipt_).count() < timeout_s_) {
      return;
    }
    last_receipt_.reset();
    analysis_.reset();
    publish_alert({}, true);
    publish_markers({}, true);
  }

  void publish_alert(const Assessment & result, bool stale) {
    Alert message;
    message.header = last_header_;
    Status status;
    status.name = "obstacle_monitor";
    status.message = stale ? "NO RECENT SCAN" : label(result.risk);
    if (result.risk == Risk::unknown) {
      status.level = Status::STALE;
    } else if (result.risk == Risk::danger) {
      status.level = Status::ERROR;
    } else if (result.risk == Risk::warning || result.approach == Approach::approaching) {
      status.level = Status::WARN;
    } else {
      status.level = Status::OK;
    }
    auto add = [&status](const char * key, std::string value) {
      diagnostic_msgs::msg::KeyValue field;
      field.key = key;
      field.value = std::move(value);
      status.values.push_back(std::move(field));
    };
    add("sequence", std::to_string(sequence_));
    add("input", stale ? "STALE" : "SCAN");
    add("valid_count", std::to_string(result.valid_count));
    add("min_distance_m", result.nearest ? std::to_string(result.nearest->distance_m) : "");
    add("risk", label(result.risk));
    add("approach", label(result.approach));
    if (result.change) {
      add("reduction_m", std::to_string(result.change->reduction_m));
      add("pair_interval_s", std::to_string(result.change->elapsed_s));
      add("angle_rad", std::to_string(result.change->angle_rad));
    }
    message.status.push_back(std::move(status));
    alerts_->publish(std::move(message));
  }

  Marker & marker(MarkerArray & array, const char * name, int id, int type, bool visible) const {
    auto & result = array.markers.emplace_back();
    result.header = last_header_;
    result.ns = name;
    result.id = id;
    result.type = type;
    result.action = visible ? Marker::ADD : Marker::DELETE;
    result.pose.orientation.w = 1.0;
    result.lifetime = rclcpp::Duration::from_seconds(timeout_s_);
    return result;
  }

  // ID 0은 최신 주기다. 주기마다 별도 POINTS를 써서 RViz2에서 과거 주기의 알파를 지정한다.
  void publish_markers(const Assessment & result, bool stale) {
    MarkerArray array;
    array.markers.reserve(ObstacleAnalysis::history_limit + 2);
    const auto & history = analysis_.history();
    const bool has_frame = !last_header_.frame_id.empty();
    for (std::size_t age = 0; age < ObstacleAnalysis::history_limit; ++age) {
      const bool visible = has_frame && age < history.size() &&
          !history[history.size() - 1 - age].points.empty();
      auto & dots = marker(array, "scan_by_age", static_cast<int>(age), Marker::POINTS, visible);
      if (visible) {
        dots.scale.x = dots.scale.y = age == 0 ? 0.045 : 0.030;
        if (age == 0) {
          set_color(dots, 0.87f, 0.95f, 1.0f);
        } else {
          set_color(dots, 0.33f, 0.61f, 0.93f, 0.54f - 0.05f * age);
        }
        for (const auto & point : history[history.size() - 1 - age].points) {
          dots.points.push_back(project(point, age == 0 ? 0.02 : 0.01));
        }
      }
    }
    auto & closest = marker(array, "nearest", 0, Marker::SPHERE, has_frame && result.nearest.has_value());
    if (closest.action == Marker::ADD) {
      closest.pose.position = project(*result.nearest, 0.05);
      closest.scale.x = closest.scale.y = closest.scale.z = 0.10;
      set_risk_color(closest, result.risk);
    }
    auto & caption = marker(array, "status", 0, Marker::TEXT_VIEW_FACING, has_frame);
    if (has_frame) {
      caption.pose.position.x = -0.55;
      caption.pose.position.z = 0.10;
      caption.scale.z = 0.11;
      set_risk_color(caption, result.risk);
      if (stale) {
        caption.text = "UNKNOWN | NO RECENT SCAN";
      } else {
        std::ostringstream text;
        text.imbue(std::locale::classic());
        text << label(result.risk) << " | min ";
        if (result.nearest) {
          text << std::fixed << std::setprecision(2) << result.nearest->distance_m << " m";
        } else {
          text << "--";
        }
        text << "\nApproach " << label(result.approach);
        caption.text = text.str();
      }
    }
    markers_->publish(std::move(array));
  }

  ObstacleAnalysis analysis_;
  double timeout_s_;
  std::ofstream csv_;
  std::uint64_t sequence_ = 0;
  std::optional<SteadyClock::time_point> last_receipt_;
  std_msgs::msg::Header last_header_;
  rclcpp::Publisher<MarkerArray>::SharedPtr markers_;
  rclcpp::Publisher<Alert>::SharedPtr alerts_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};

}  // namespace
}  // namespace radar

int main(int argc, char ** argv) {
  try {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<radar::ObstacleMonitor>());
    rclcpp::shutdown();
  } catch (const std::exception & error) {
    std::cerr << "obstacle_monitor: " << error.what() << '\n';
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  return 0;
}
