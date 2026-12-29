// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
#include "trayecto/ros/filter_node.hpp"

#include <chrono>
#include <stdexcept>
#include <thread>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

namespace trayecto::ros
{

namespace
{
constexpr int kWarnEveryMs = 5000;
constexpr double kTiltWarning = 0.17;  // about 10 degrees [rad]

bool wanted(const rclcpp::PublisherBase::SharedPtr & publisher)
{
  return publisher && publisher->get_subscription_count() +
         publisher->get_intra_process_subscription_count() > 0;
}
}  // namespace

FilterNode::FilterNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("trayecto", options),
  options_(declareNodeOptions(*this)),
  config_(declareConfig(*this)),
  filter_(std::make_unique<Filter>(config_))
{
  if (!options_.fixed_frame.empty()) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, true);
  }

  rclcpp::QoS out(rclcpp::KeepLast(5));
  if (!options_.output_reliable) {out.best_effort();}
  auto advertise = [&](auto & publisher, const std::string & topic) {
    using Publisher = typename std::decay_t<decltype(publisher)>::element_type;
    if (!topic.empty()) {
      publisher = create_publisher<typename Publisher::ROSMessageType>(topic, out);
    }
  };
  advertise(static_pub_, options_.static_scan_topic);
  advertise(dynamic_pub_, options_.dynamic_scan_topic);
  advertise(tracks_pub_, options_.tracks_topic);
  advertise(labels_pub_, options_.labels_topic);
  advertise(stats_pub_, options_.stats_topic);
  advertise(markers_pub_, options_.markers_topic);
  advertise(detected_pub_, options_.detected_topic);

  reset_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/reset",
    [this](
      const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
      filter_->reset();
      response->success = true;
      response->message = "memory cleared";
      RCLCPP_INFO(get_logger(), "Memory cleared on request.");
    });

  parameters_handle_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & p) {return onParameters(p);});

  rclcpp::QoS in(rclcpp::KeepLast(5));
  if (!options_.input_reliable) {in.best_effort();}
  scan_sub_ = create_subscription<LaserScan>(
    options_.scan_topic, in, [this](const LaserScan::ConstSharedPtr scan) {onScan(scan);});

  RCLCPP_INFO(
    get_logger(), "Filtering '%s' in frame '%s': static returns to '%s', dynamic returns to '%s'.",
    scan_sub_->get_topic_name(),
    options_.fixed_frame.empty() ? "(none)" : options_.fixed_frame.c_str(),
    static_pub_ ? static_pub_->get_topic_name() : "(off)",
    dynamic_pub_ ? dynamic_pub_->get_topic_name() : "(off)");
}

rcl_interfaces::msg::SetParametersResult FilterNode::onParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  Config next = config_;
  try {
    if (!applyParameters(parameters, next)) {return result;}
    for (const auto & problem : next.validate()) {
      result.successful = false;
      result.reason += (result.reason.empty() ? "" : "; ") + problem;
    }
  } catch (const std::invalid_argument & e) {
    result.successful = false;
    result.reason = e.what();
  }
  if (result.successful) {
    config_ = next;
    rebuild_ = true;
  }
  return result;
}

std::optional<SensorPose> FilterNode::lookUpPose(const LaserScan & scan)
{
  if (!tf_buffer_) {return std::nullopt;}
  const std::string & frame =
    options_.sensor_frame.empty() ? scan.header.frame_id : options_.sensor_frame;
  const tf2::TimePoint stamp = tf2_ros::fromMsg(scan.header.stamp);

  // Wait by the wall clock: a paused simulation must not block the node.
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(options_.tf_timeout_s);
  std::string error;
  while (!tf_buffer_->canTransform(
      options_.fixed_frame, frame, stamp, tf2::durationFromSec(0.0), &error))
  {
    if (std::chrono::steady_clock::now() >= deadline) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarnEveryMs,
        "No pose of '%s' in '%s' for this scan; aligning it with the memory instead (%s)",
        frame.c_str(), options_.fixed_frame.c_str(), error.c_str());
      return std::nullopt;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    error.clear();
  }
  try {
    const auto transform = tf_buffer_->lookupTransform(options_.fixed_frame, frame, stamp);
    return toSensorPose(transform.transform);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnEveryMs, "%s", e.what());
    return std::nullopt;
  }
}

void FilterNode::onScan(const LaserScan::ConstSharedPtr & scan)
{
  if (scan->ranges.empty() || scan->angle_increment == 0.0F) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnEveryMs, "Ignoring an empty scan.");
    return;
  }
  if (rebuild_) {
    filter_ = std::make_unique<Filter>(config_);
    rebuild_ = false;
    RCLCPP_INFO(get_logger(), "Parameters changed: the memory starts again.");
  }

  const auto sensor = lookUpPose(*scan);
  std::optional<Pose2> pose;
  if (sensor) {
    pose = sensor->pose;
    flipped_ = sensor->flipped;
    if (sensor->tilt_rad > kTiltWarning) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarnEveryMs,
        "The scan plane is tilted by %.0f degrees; the filter assumes a horizontal scan.",
        sensor->tilt_rad * 57.2958);
    }
  }
  const FilterResult & result = filter_->process(toView(*scan, flipped_), pose);

  // A SLAM system may build its map from the first scan it receives, so none is
  // published before the filter knows what is static.
  if (static_pub_ && !result.stats.warming_up) {
    static_pub_->publish(
      std::make_unique<LaserScan>(staticScan(*scan, result, options_.static_scan_fill)));
  }
  if (dynamic_pub_) {
    dynamic_pub_->publish(
      std::make_unique<LaserScan>(
        dynamicScan(
          *scan, result, options_.dynamic_scan_fill, options_.pending_in_dynamic_scan)));
  }
  if (wanted(labels_pub_)) {labels_pub_->publish(toLabels(scan->header, result));}
  if (wanted(stats_pub_)) {
    stats_pub_->publish(toStats(scan->header, result, sensor.has_value()));
  }
  if (detected_pub_) {
    std_msgs::msg::Bool detected;
    detected.data = result.stats.moving + result.stats.paused > 0;
    detected_pub_->publish(detected);
  }
  std_msgs::msg::Header header = scan->header;
  if (!result.tracks_in_sensor_frame) {header.frame_id = options_.fixed_frame;}
  if (tracks_pub_) {tracks_pub_->publish(toTracks(header, result));}
  if (wanted(markers_pub_)) {markers_pub_->publish(toMarkers(header, result));}
}

}  // namespace trayecto::ros

RCLCPP_COMPONENTS_REGISTER_NODE(trayecto::ros::FilterNode)
