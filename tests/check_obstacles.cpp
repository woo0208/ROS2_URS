#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>

// 실제 DDS에서 기존 Mock 입력, 정적 좌표 변환, 분석 메시지와 마커 수명을 검사한다.
namespace {
using namespace std::chrono_literals;
using Alert = diagnostic_msgs::msg::DiagnosticArray;
using LaserScan = sensor_msgs::msg::LaserScan;
using Marker = visualization_msgs::msg::Marker;
using Markers = visualization_msgs::msg::MarkerArray;

void check(bool passed, const char * reason) {
  if (!passed) {
    throw std::runtime_error(reason);
  }
}

std::string field(const Alert & alert, const std::string & key) {
  check(alert.status.size() == 1, "expected one diagnostic status");
  for (const auto & value : alert.status.front().values) {
    if (value.key == key) {
      return value.value;
    }
  }
  throw std::runtime_error("missing diagnostic field " + key);
}

const Marker & marker(const Markers & markers, const std::string & name, int id = 0) {
  for (const auto & entry : markers.markers) {
    if (entry.ns == name && entry.id == id) {
      return entry;
    }
  }
  throw std::runtime_error("missing marker " + name);
}

template<typename Predicate>
void wait_for(const rclcpp::Node::SharedPtr & node, Predicate done, const char * reason) {
  const auto timeout = std::chrono::steady_clock::now() + 8s;
  while (rclcpp::ok() && std::chrono::steady_clock::now() < timeout) {
    rclcpp::spin_some(node);
    if (done()) {
      return;
    }
    std::this_thread::sleep_for(10ms);
  }
  throw std::runtime_error(reason);
}

void check_mock(const rclcpp::Node::SharedPtr & node, const Alert::ConstSharedPtr & alert,
                const Markers::ConstSharedPtr & markers) {
  tf2_ros::Buffer buffer(node->get_clock());
  tf2_ros::TransformListener listener(buffer, node, false);
  const rclcpp::Time latest(0, 0, RCL_ROS_TIME);
  wait_for(node, [&] { return alert && markers && buffer.canTransform("radar_base", "radar_link", latest); },
           "Mock analysis messages or static transform timed out");
  const auto transform = buffer.lookupTransform("radar_base", "radar_link", latest).transform;
  check(transform.translation.x == 0.0 && transform.translation.y == 0.0 &&
      transform.translation.z == 0.0 && transform.rotation.w == 1.0, "static sensor mounting");
  check(alert->header.frame_id == "radar_link" && field(*alert, "risk") == "DANGER" &&
      field(*alert, "valid_count") == "11" && field(*alert, "min_distance_m") == "0.500000",
      "Mock LaserScan reached the best-effort subscriber");
  const auto & closest = marker(*markers, "nearest");
  check(closest.header.frame_id == alert->header.frame_id && std::abs(closest.pose.position.x - 0.5) < 0.0001 &&
      std::abs(closest.pose.position.y) < 0.0001 && closest.color.r > closest.color.g &&
      marker(*markers, "scan_by_age").points.size() == 11, "Mock scan projects forward in radar_link");
}

void check_scenarios(const rclcpp::Node::SharedPtr & node, const Alert::ConstSharedPtr & alert,
                     const Markers::ConstSharedPtr & markers) {
  auto publisher = node->create_publisher<LaserScan>("/scan", rclcpp::SensorDataQoS());
  wait_for(node, [&] {
    return publisher->get_subscription_count() > 0 && node->count_publishers("/obstacle_alert") > 0 &&
        node->count_publishers("/obstacle_markers") > 0;
  }, "DDS graph did not become ready");

  LaserScan scan;
  scan.header.frame_id = "radar_link";
  scan.angle_increment = 0.25f;
  scan.range_min = 0.02f;
  scan.range_max = 2.0f;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float ranges[] = {1.35f, 1.22f, 1.10f, 0.78f, 0.48f, nan, 1.26f, 1.27f, 1.28f, 1.29f, 1.30f};
  for (float distance : ranges) {
    ++scan.header.stamp.sec;
    scan.ranges = {distance};
    publisher->publish(scan);
    wait_for(node, [&] {
      return alert && markers && alert->header == scan.header && field(*alert, "input") == "SCAN" &&
          marker(*markers, "status").header == scan.header;
    }, "scan did not produce a matching diagnostic and MarkerArray");
    const auto & caption = marker(*markers, "status");
    check(caption.action == Marker::ADD && caption.lifetime.sec == 2, "caption action and lifetime");
    const auto step = scan.header.stamp.sec;
    if (step == 3) {
      check(field(*alert, "risk") == "SAFE" && field(*alert, "approach") == "APPROACHING" &&
          caption.text.find("APPROACHING") != std::string::npos, "confirmed approach appears in RViz2 and alert");
    } else if (step == 4) {
      check(field(*alert, "risk") == "WARNING" && caption.color.r > 0.7f &&
          caption.color.g > 0.7f && caption.color.b < 0.2f, "WARNING appears in yellow");
    } else if (step == 5) {
      check(field(*alert, "risk") == "DANGER" && caption.color.r > caption.color.g,
          "DANGER updates the caption and alert");
    } else if (step == 6) {
      check(field(*alert, "risk") == "UNKNOWN" && field(*alert, "min_distance_m").empty() &&
          marker(*markers, "nearest").action == Marker::DELETE &&
          marker(*markers, "scan_by_age").action == Marker::DELETE &&
          marker(*markers, "scan_by_age", 1).action == Marker::ADD,
          "invalid scan deletes current points and keeps valid history");
    } else if (step == 7) {
      check(field(*alert, "risk") == "SAFE" && caption.color.g > caption.color.r &&
          marker(*markers, "nearest").action == Marker::ADD, "normal state restores marker and color");
    } else if (step == 8) {
      check(field(*alert, "approach") == "NOT_APPROACHING" &&
          caption.text.find("NOT_APPROACHING") != std::string::npos, "approach warning clears");
    }
  }
  const auto & oldest = marker(*markers, "scan_by_age", 9);
  const auto & newest = marker(*markers, "scan_by_age");
  check(markers->markers.size() == 12 && oldest.action == Marker::ADD && oldest.points.size() == 1 &&
      std::abs(oldest.points.front().x - 1.22) < 0.0001 && oldest.color.a < newest.color.a &&
      marker(*markers, "scan_by_age", 5).action == Marker::DELETE,
      "eleventh scan evicts the first and preserves the empty cycle gap");

  wait_for(node, [&] { return field(*alert, "input") == "STALE" &&
      marker(*markers, "status").text.find("NO RECENT SCAN") != std::string::npos; },
      "stale scan timeout did not clear the display");
  check(alert->header == scan.header && field(*alert, "risk") == "UNKNOWN" &&
      field(*alert, "approach") == "UNKNOWN" &&
      std::all_of(markers->markers.begin(), markers->markers.end(), [](const Marker & entry) {
        return entry.ns == "status" || entry.action == Marker::DELETE;
      }), "staleness keeps the last observation stamp and deletes all position markers");
}
}  // namespace

int main(int argc, char ** argv) {
  if (argc != 2) {
    return 2;
  }
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<rclcpp::Node>("obstacle_pipeline_check");
    Alert::ConstSharedPtr alert;
    Markers::ConstSharedPtr markers;
    const auto qos = rclcpp::QoS(5).reliable().durability_volatile();
    auto alert_sub = node->create_subscription<Alert>("/obstacle_alert", qos,
        [&](Alert::ConstSharedPtr msg) { alert = msg; });
    auto markers_sub = node->create_subscription<Markers>("/obstacle_markers", qos,
        [&](Markers::ConstSharedPtr msg) { markers = msg; });
    if (std::string(argv[1]) == "mock") {
      check_mock(node, alert, markers);
    } else {
      check_scenarios(node, alert, markers);
    }
    std::cout << "obstacle pipeline passed: " << argv[1] << '\n';
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
