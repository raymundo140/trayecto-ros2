// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// Runs the real node with real topics, services and TF.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "scene.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "trayecto/ros/filter_node.hpp"

using trayecto::Pose2;
using sensor_msgs::msg::LaserScan;
using namespace std::chrono_literals;

namespace
{
class NodeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    peer_ = std::make_shared<rclcpp::Node>("peer");
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*peer_);
    scan_pub_ = peer_->create_publisher<LaserScan>("scan", rclcpp::SensorDataQoS());
  }

  void TearDown() override
  {
    executor_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  void start(const std::vector<rclcpp::Parameter> & parameters = {})
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    node_ = std::make_shared<trayecto::ros::FilterNode>(options);
    subscribe(static_, "static_scan");
    subscribe(dynamic_, "dynamic_scan");
    subscribe(tracks_, "trayecto/tracks");
    subscribe(labels_, "trayecto/labels");
    subscribe(stats_, "trayecto/stats");
    subscribe(markers_, "trayecto/markers");
    executor_->add_node(node_);
    executor_->add_node(peer_);
    ASSERT_TRUE(
      spinUntil(
        [&]() {
          return scan_pub_->get_subscription_count() > 0 &&
                 node_->count_subscribers("static_scan") > 0;
        }));
  }

  template<typename Message>
  void subscribe(std::vector<Message> & store, const std::string & topic)
  {
    subscriptions_.push_back(
      peer_->create_subscription<Message>(
        topic, 10, [&store](const typename Message::ConstSharedPtr m) {store.push_back(*m);}));
  }

  bool spinUntil(const std::function<bool()> & done, std::chrono::milliseconds limit = 5000ms)
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!done()) {
      if (std::chrono::steady_clock::now() > end) {return false;}
      executor_->spin_some(5ms);
      std::this_thread::sleep_for(1ms);
    }
    return true;
  }

  // Publishes one scan (ten per second of scan time) and waits for its result.
  bool send(bool with_pose = true, bool flipped = false)
  {
    stamp_ += rclcpp::Duration(100ms);
    if (with_pose) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = stamp_;
      t.header.frame_id = "odom";
      t.child_frame_id = "laser";
      t.transform.translation.x = robot_.x;
      t.transform.translation.y = robot_.y;
      if (flipped) {  // half a turn around the x axis, then the yaw
        t.transform.rotation.x = std::cos(0.5 * robot_.yaw);
        t.transform.rotation.y = std::sin(0.5 * robot_.yaw);
        t.transform.rotation.w = 0.0;
      } else {
        t.transform.rotation.z = std::sin(0.5 * robot_.yaw);
        t.transform.rotation.w = std::cos(0.5 * robot_.yaw);
      }
      broadcaster_->sendTransform(t);
    }
    LaserScan scan;
    scan.header.stamp = stamp_;
    scan.header.frame_id = "laser";
    scan.ranges = room_.scan(robot_, 720, flipped);
    scan.angle_min = static_cast<float>(-scene::kPi);
    scan.angle_increment = static_cast<float>(2.0 * scene::kPi / 720.0);
    scan.angle_max = scan.angle_min + 719.0F * scan.angle_increment;
    scan.range_min = 0.1F;
    scan.range_max = 12.0F;
    const auto before = dynamic_.size();
    scan_pub_->publish(scan);
    return spinUntil([&]() {return dynamic_.size() > before;}, 2000ms);
  }

  scene::Scene room_;
  Pose2 robot_{0.2, -0.1, 0.4};
  rclcpp::Time stamp_{1000, 0};
  std::vector<LaserScan> static_, dynamic_;
  std::vector<trayecto_msgs::msg::TrackArray> tracks_;
  std::vector<trayecto_msgs::msg::ScanLabels> labels_;
  std::vector<trayecto_msgs::msg::FilterStats> stats_;
  std::vector<visualization_msgs::msg::MarkerArray> markers_;
  std::shared_ptr<trayecto::ros::FilterNode> node_;
  std::shared_ptr<rclcpp::Node> peer_;

private:
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Publisher<LaserScan>::SharedPtr scan_pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};

int removed(const LaserScan & scan)
{
  int n = 0;
  for (const float r : scan.ranges) {
    n += r == scan.range_max + 1.0F ? 1 : 0;
  }
  return n;
}
}  // namespace

TEST_F(NodeTest, SplitsTheScanAndTracksAPerson)
{
  start();
  for (int i = 0; i < 20; ++i) {
    ASSERT_TRUE(send()) << i;
  }
  // No static scan during the warm-up of one second, then one per scan.
  spinUntil([&]() {return static_.size() >= 10;});
  EXPECT_LT(static_.size(), dynamic_.size());
  ASSERT_GE(static_.size(), 5U);
  EXPECT_EQ(removed(static_.back()), 0);
  EXPECT_EQ(removed(dynamic_.back()), 720);

  room_.discs.push_back({{2.0, -2.5}, 0.2});
  for (int i = 0; i < 25; ++i) {
    room_.discs[0].center.y += 0.1;
    ASSERT_TRUE(send());
  }
  ASSERT_TRUE(
    spinUntil(
      [&]() {
        return !tracks_.empty() && tracks_.back().tracks.size() == 1U && !labels_.empty() &&
               !stats_.empty() && !markers_.empty() &&
               static_.back().header.stamp == dynamic_.back().header.stamp;
      }));
  const int person = 720 - removed(dynamic_.back());
  EXPECT_GT(person, 5);
  EXPECT_EQ(removed(static_.back()), person);

  EXPECT_EQ(tracks_.back().header.frame_id, "odom");
  const auto & track = tracks_.back().tracks[0];
  EXPECT_EQ(track.state, trayecto_msgs::msg::Track::MOVING);
  EXPECT_NEAR(track.position.x, 2.0, 0.2);
  EXPECT_NEAR(track.position.y, room_.discs[0].center.y, 0.25);
  EXPECT_NEAR(track.speed, 1.0, 0.35);
  EXPECT_NEAR(track.heading, 0.5 * scene::kPi, 0.4);
  EXPECT_EQ(labels_.back().header.frame_id, "laser");
  EXPECT_EQ(labels_.back().labels.size(), 720U);
  EXPECT_TRUE(stats_.back().has_pose);
  EXPECT_GT(stats_.back().returns_moving, 5U);
  EXPECT_GE(markers_.back().markers.size(), 3U);
}

TEST_F(NodeTest, CanReportWhetherAnythingIsDetected)
{
  std::vector<std_msgs::msg::Bool> detected;
  subscribe(detected, "detected");
  start({{"detected_topic", "detected"}});
  for (int i = 0; i < 20; ++i) {
    ASSERT_TRUE(send());
  }
  ASSERT_TRUE(spinUntil([&]() {return !detected.empty();}));
  EXPECT_FALSE(detected.back().data);
  room_.discs.push_back({{2.0, -2.5}, 0.2});
  for (int i = 0; i < 20; ++i) {
    room_.discs[0].center.y += 0.1;
    ASSERT_TRUE(send());
  }
  ASSERT_TRUE(spinUntil([&]() {return detected.back().data;}));
}

TEST_F(NodeTest, UpsideDownSensorIsRecognizedFromTf)
{
  start();
  for (int i = 0; i < 20; ++i) {
    ASSERT_TRUE(send(true, true));
  }
  room_.discs.push_back({{2.0, -2.5}, 0.2});
  for (int i = 0; i < 20; ++i) {
    room_.discs[0].center.y += 0.1;
    ASSERT_TRUE(send(true, true));
  }
  ASSERT_TRUE(spinUntil([&]() {return tracks_.back().tracks.size() == 1U;}));
  EXPECT_NEAR(tracks_.back().tracks[0].position.y, room_.discs[0].center.y, 0.25);
}

TEST_F(NodeTest, WorksWhilePosesAreMissing)
{
  start({{"tf_timeout_s", 0.0}});
  for (int i = 0; i < 30; ++i) {
    ASSERT_TRUE(send(i % 4 == 0));
  }
  EXPECT_EQ(removed(static_.back()), 0);
}

TEST_F(NodeTest, WorksWithoutTf)
{
  start({{"fixed_frame", ""}, {"static_scan_fill", "inf"}});
  for (int i = 0; i < 20; ++i) {
    ASSERT_TRUE(send(false));
  }
  room_.discs.push_back({{2.0, -2.5}, 0.2});
  for (int i = 0; i < 20; ++i) {
    room_.discs[0].center.y += 0.1;
    ASSERT_TRUE(send(false));
  }
  ASSERT_TRUE(spinUntil([&]() {return tracks_.back().tracks.size() == 1U;}));
  EXPECT_EQ(tracks_.back().header.frame_id, "laser");
  int infinite = 0;
  for (const float r : static_.back().ranges) {
    infinite += std::isinf(r) ? 1 : 0;
  }
  EXPECT_GT(infinite, 5);
}

TEST_F(NodeTest, ParametersAreCheckedAndAppliedWhileRunning)
{
  start();
  for (int i = 0; i < 15; ++i) {
    ASSERT_TRUE(send());
  }
  EXPECT_FALSE(node_->set_parameter({"resolution_m", -1.0}).successful);
  EXPECT_FALSE(node_->set_parameter({"release_policy", "sometimes"}).successful);
  EXPECT_FALSE(node_->set_parameter({"scan_topic", "other"}).successful);
  EXPECT_TRUE(node_->set_parameter({"full_proof_s", 30.0}).successful);
  ASSERT_TRUE(send());
  ASSERT_TRUE(spinUntil([&]() {return !stats_.empty() && stats_.back().scans == 1U;}));
}

TEST_F(NodeTest, ResetServiceClearsTheMemory)
{
  start();
  for (int i = 0; i < 15; ++i) {
    ASSERT_TRUE(send());
  }
  const auto client = peer_->create_client<std_srvs::srv::Trigger>("trayecto/reset");
  ASSERT_TRUE(spinUntil([&]() {return client->service_is_ready();}));
  bool cleared = false;
  client->async_send_request(
    std::make_shared<std_srvs::srv::Trigger::Request>(),
    [&](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {cleared = f.get()->success;});
  ASSERT_TRUE(spinUntil([&]() {return cleared;}));
  ASSERT_TRUE(send());
  ASSERT_TRUE(spinUntil([&]() {return stats_.back().scans == 1U;}));
  EXPECT_TRUE(stats_.back().warming_up);
}

TEST(NodeStartup, RejectsAnInvalidConfiguration)
{
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"max_range_m", -3.0}});
  EXPECT_THROW(trayecto::ros::FilterNode node(options), std::invalid_argument);
  options.parameter_overrides({{"static_scan_fill", "zero"}});
  EXPECT_THROW(trayecto::ros::FilterNode node(options), std::invalid_argument);
  rclcpp::shutdown();
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
