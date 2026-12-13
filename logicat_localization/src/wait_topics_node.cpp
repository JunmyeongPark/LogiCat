// Wait until each topic has delivered a message (any type), for the run.sh `check` step. One process for all
// topics: `ros2 topic echo --once` started a Python CLI per topic (~4 s on a Pi 4) and often gave up before
// discovery found the publisher.
//
//   wait_topics [--timeout 5] /odom /scan /imu      prints "<topic> ok" / "<topic> no data"; exit 0 if all arrived
#include <chrono>
#include <cstdio>
#include <map>
#include <thread>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  double timeout = 5.0;
  std::vector<std::string> topics;
  std::vector<char *> ros_argv{argv[0]};
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--timeout" && i + 1 < argc) {timeout = std::stod(argv[++i]);} else if (a.rfind("--timeout=", 0) == 0) {
      timeout = std::stod(a.substr(10));
    } else if (a == "--ros-args") {
      for (; i < argc; ++i) {ros_argv.push_back(argv[i]);}
    } else {topics.push_back(a);}
  }
  rclcpp::init(int(ros_argv.size()), ros_argv.data());
  auto n = rclcpp::Node::make_shared("wait_topics");
  std::map<std::string, bool> got;
  std::vector<rclcpp::GenericSubscription::SharedPtr> subs;
  auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(n);
  while (std::chrono::steady_clock::now() < end) {
    for (const auto & t : topics) {   // subscribe as soon as discovery knows the type
      if (got.count(t)) {continue;}
      auto types = n->get_topic_names_and_types();
      auto it = types.find(t);
      if (it == types.end() || it->second.empty()) {continue;}
      got[t] = false;
      subs.push_back(n->create_generic_subscription(t, it->second[0], rclcpp::SensorDataQoS(),
        [&got, t](std::shared_ptr<const rclcpp::SerializedMessage>) {got[t] = true;}));
    }
    bool all = got.size() == topics.size();
    for (auto & [t, ok] : got) {all = all && ok;}
    if (all) {break;}
    ex.spin_some(std::chrono::milliseconds(50));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  int bad = 0;
  for (const auto & t : topics) {
    bool ok = got.count(t) && got[t];
    std::printf("%s %s\n", t.c_str(), ok ? "ok" : "no data");
    bad += !ok;
  }
  rclcpp::shutdown();
  return bad ? 1 : 0;
}
