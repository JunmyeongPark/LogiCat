// C++ replacement of yawcomp_localization_kit/scripts/odom_tf_off.sh: turn off diff_drive_controller's
// odom -> base_footprint TF on a running robot in one process (the script ran `ros2` six times, ~4 s each on a Pi 4).
// The controller reads enable_odom_tf only when it is configured: deactivate -> cleanup -> set false -> configure ->
// activate (wheels stop for well under a second).
//
//   odom_tf_off [controller]        (default diff_drive_controller)
//   odom_tf_off --check [controller]   exit 0 if the TF is on, 1 if off or the controller is not found
#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "controller_manager_msgs/srv/cleanup_controller.hpp"
#include "controller_manager_msgs/srv/configure_controller.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;
namespace cm = controller_manager_msgs::srv;

template <class S>
typename S::Response::SharedPtr call(rclcpp::Node::SharedPtr n, const std::string & name,
  typename S::Request::SharedPtr req)
{
  auto c = n->create_client<S>(name);
  if (!c->wait_for_service(10s)) {
    std::fprintf(stderr, "[odom_tf] service %s not found\n", name.c_str());
    return nullptr;
  }
  auto f = c->async_send_request(req);
  if (rclcpp::spin_until_future_complete(n, f, 10s) != rclcpp::FutureReturnCode::SUCCESS) {
    std::fprintf(stderr, "[odom_tf] %s: no answer\n", name.c_str());
    return nullptr;
  }
  return f.get();
}

int main(int argc, char ** argv)
{
  std::vector<std::string> args(argv + 1, argv + argc);
  bool check = !args.empty() && args[0] == "--check";
  if (check) {args.erase(args.begin());}
  std::string C = "diff_drive_controller";
  if (!args.empty() && args[0].rfind("--", 0) != 0) {C = args[0];}
  rclcpp::init(argc, argv);
  auto n = rclcpp::Node::make_shared("odom_tf_off");
  auto params = std::make_shared<rclcpp::SyncParametersClient>(n, "/" + C);
  auto done = [](int code) {rclcpp::shutdown(); return code;};
  if (!params->wait_for_service(10s)) {
    std::fprintf(stderr, "[odom_tf] controller /%s not found\n", C.c_str());
    return done(1);
  }
  auto cur = params->get_parameters({"enable_odom_tf"});
  bool on = !cur.empty() && cur[0].get_type() == rclcpp::ParameterType::PARAMETER_BOOL && cur[0].as_bool();
  if (check) {return done(on ? 0 : 1);}
  if (!on) {
    std::printf("[odom_tf] %s enable_odom_tf is already false\n", C.c_str());
    return done(0);
  }
  std::printf("[odom_tf] %s: enable_odom_tf=true -> false (controller is restarted, wheels stop briefly)\n", C.c_str());
  auto sw = [&](bool activate) {
      auto r = std::make_shared<cm::SwitchController::Request>();
      (activate ? r->activate_controllers : r->deactivate_controllers).push_back(C);
      r->strictness = cm::SwitchController::Request::STRICT;
      r->timeout.sec = 5;
      auto res = call<cm::SwitchController>(n, "/controller_manager/switch_controller", r);
      return res && res->ok;
    };
  if (!sw(false)) {std::fprintf(stderr, "[odom_tf] deactivate failed\n"); return done(1);}
  auto cl = std::make_shared<cm::CleanupController::Request>();
  cl->name = C;
  auto clr = call<cm::CleanupController>(n, "/controller_manager/cleanup_controller", cl);
  if (!clr || !clr->ok) {std::fprintf(stderr, "[odom_tf] cleanup failed\n"); return done(1);}
  auto set = params->set_parameters({rclcpp::Parameter("enable_odom_tf", false)});
  if (set.empty() || !set[0].successful) {std::fprintf(stderr, "[odom_tf] setting the parameter failed\n");}
  auto cf = std::make_shared<cm::ConfigureController::Request>();
  cf->name = C;
  auto cfr = call<cm::ConfigureController>(n, "/controller_manager/configure_controller", cf);
  if (!cfr || !cfr->ok) {std::fprintf(stderr, "[odom_tf] configure failed\n"); return done(1);}
  if (!sw(true)) {std::fprintf(stderr, "[odom_tf] activate failed\n"); return done(1);}
  auto now = params->get_parameters({"enable_odom_tf"});
  std::printf("[odom_tf] done: enable_odom_tf=%s\n", !now.empty() && now[0].as_bool() ? "true" : "false");
  return done(set.empty() || !set[0].successful ? 1 : 0);
}
