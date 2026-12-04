// Exercise the actual Qt sample slot with synthetic TF/joints and no MoveGroup.
// Run only in an isolated ROS_DOMAIN_ID; never publishes to a hardware domain.
#include <moveit/handeye_calibration_rviz_plugin/handeye_calibration_display.h>
#include <moveit/handeye_calibration_rviz_plugin/handeye_control_widget.h>
#include <QApplication>
#include <QTreeView>
#include <tf2_ros/transform_broadcaster.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <thread>

void require(bool value, const char* message)
{
  if (!value) throw std::runtime_error(message);
}

int main(int argc, char** argv)
{
  const char* domain = std::getenv("ROS_DOMAIN_ID");
  if (!domain || std::string(domain) != "226")
  {
    std::cerr << "This smoke requires reserved test ROS_DOMAIN_ID=226.\n";
    return 2;
  }
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  const std::string urdf = R"(<robot name="test_arm"><link name="base"/><link name="middle"/><link name="tool"/>
    <joint name="j1" type="revolute"><parent link="base"/><child link="middle"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
    <joint name="j2" type="revolute"><parent link="middle"/><child link="tool"/><axis xyz="0 1 0"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint></robot>)";
  const std::string srdf = R"(<robot name="test_arm"><group name="arm"><joint name="j1"/><joint name="j2"/></group></robot>)";
  auto node = std::make_shared<rclcpp::Node>("calibration_sample_test", rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("robot_description", urdf), rclcpp::Parameter("robot_description_semantic", srdf)}));
  auto pub_node = std::make_shared<rclcpp::Node>("calibration_sample_fixture");
  auto joints = pub_node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
  tf2_ros::TransformBroadcaster tf(pub_node);
  std::atomic<bool> running{true};
  std::atomic<int> mode{0};  // 0 none; 1 partial; 2 complete; 3 NaN; 4 future
  std::atomic<double> angle{0.3};
  std::thread publisher([&] {
    while (running)
    {
      const auto stamp = pub_node->now();
      geometry_msgs::msg::TransformStamped transform;
      transform.header.stamp = stamp;
      transform.header.frame_id = "base";
      transform.child_frame_id = "tool";
      transform.transform.rotation.z = std::sin(angle.load() / 2);
      transform.transform.rotation.w = std::cos(angle.load() / 2);
      tf.sendTransform(transform);
      transform.header.frame_id = "camera";
      transform.child_frame_id = "target";
      tf.sendTransform(transform);
      const int current = mode.load();
      if (current)
      {
        sensor_msgs::msg::JointState msg;
        msg.header.stamp = current == 4 ? stamp + rclcpp::Duration::from_seconds(10) : stamp;
        msg.name = {"j1"}; msg.position = {angle.load()};
        if (current != 1) { msg.name.push_back("j2"); msg.position.push_back(current == 3 ? NAN : 0.2); }
        joints->publish(msg);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  int result = 0;
  try
  {
    moveit_rviz_plugin::HandEyeCalibrationDisplay display;
    moveit_rviz_plugin::ControlTabWidget widget(node, &display);
    widget.updateFrameNames({{"base", "base"}, {"eef", "tool"}, {"sensor", "camera"}, {"object", "target"}});
    auto tree = widget.findChild<QTreeView*>();
    require(tree && tree->model(), "missing sample tree");
    auto sample = [&] { require(QMetaObject::invokeMethod(&widget, "takeSampleBtnClicked", Qt::DirectConnection, Q_ARG(bool, false)), "sample slot not invoked"); };
    auto rows = [&] { return tree->model()->rowCount(); };
    sample(); require(rows() == 0, "missing joints stored a partial sample");
    mode = 1; std::this_thread::sleep_for(std::chrono::milliseconds(150));
    sample(); require(rows() == 0, "partial joints stored a sample");
    mode = 2; std::this_thread::sleep_for(std::chrono::milliseconds(150));
    sample(); require(rows() == 1, "fresh joints without MoveGroup must record a sample");
    mode = 0; angle = 0.6; std::this_thread::sleep_for(std::chrono::milliseconds(650));
    sample(); require(rows() == 1, "stale joints changed sample count");
    mode = 3; std::this_thread::sleep_for(std::chrono::milliseconds(150));
    sample(); require(rows() == 1, "non-finite joints stored a sample");
    mode = 4; std::this_thread::sleep_for(std::chrono::milliseconds(150));
    sample(); require(rows() == 1, "future timestamp stored a sample");
    mode = 2; std::this_thread::sleep_for(std::chrono::milliseconds(150));
    sample(); require(rows() == 2, "recovery failed to record the second sample");
    require(QMetaObject::invokeMethod(&widget, "deleteLatestSampleBtnClicked", Qt::DirectConnection, Q_ARG(bool, false)), "delete slot not invoked");
    require(rows() == 1, "joint/TF sample counts diverged on delete");
    QMetaObject::invokeMethod(&widget, "clearSamplesBtnClicked", Qt::DirectConnection, Q_ARG(bool, false));
    require(rows() == 0, "clear failed");
    std::cout << "PASS: no scene service; missing, partial, stale, NaN, future feedback rejected; fresh sampling, recovery, delete and clear succeed\n";
  }
  catch (const std::exception& ex) { std::cerr << "FAIL: " << ex.what() << '\n'; result = 1; }
  running = false; publisher.join(); rclcpp::shutdown();
  return result;
}
