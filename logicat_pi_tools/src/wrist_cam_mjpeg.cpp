// C++ port of tools/wrist_cam_mjpeg.py for the --no-crosshair case: serve the camera driver's own JPEG
// (CompressedImage) as an MJPEG stream on http://<pi>:<port>/ without decoding or re-encoding.
// For the crosshair or a raw Image topic use the Python tool.
//
//   ros2 run logicat_pi_tools wrist_cam_mjpeg --ros-args -p topic:=/camera/wrist_d435/color/image_raw/compressed -p max_fps:=10.0
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"

using sensor_msgs::msg::CompressedImage;

struct Latest {
  std::mutex mu;
  std::condition_variable cv;
  std::shared_ptr<const std::string> jpg;
  unsigned long seq = 0;
};

static bool send_all(int fd, const char *p, size_t n) {
  while (n > 0) {
    ssize_t w = send(fd, p, n, MSG_NOSIGNAL);
    if (w <= 0) return false;
    p += w;
    n -= w;
  }
  return true;
}

static void serve_client(int fd, Latest *L) {
  char req[1024];
  ssize_t n = recv(fd, req, sizeof req - 1, 0);
  std::string r(req, n > 0 ? n : 0);
  bool root = r.rfind("GET / ", 0) == 0, stream = r.rfind("GET /stream ", 0) == 0;
  if (!root && !stream) {
    const char *nf = "HTTP/1.0 404 Not Found\r\nContent-Length: 0\r\n\r\n";
    send_all(fd, nf, strlen(nf));
  } else if (root) {
    std::string body = "<html><body style=\"margin:0;background:#111\"><img src=\"/stream\" style=\"width:100%\"></body></html>";
    std::string h = "HTTP/1.0 200 OK\r\nContent-Type: text/html\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n";
    send_all(fd, h.data(), h.size()) && send_all(fd, body.data(), body.size());
  } else {
    const char *h = "HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
    if (send_all(fd, h, strlen(h))) {
      unsigned long seen = 0;
      for (;;) {
        std::shared_ptr<const std::string> jpg;
        {
          std::unique_lock<std::mutex> lk(L->mu);
          L->cv.wait_for(lk, std::chrono::seconds(2), [&] { return L->seq != seen; });
          if (L->seq == seen || !L->jpg) continue;
          seen = L->seq;
          jpg = L->jpg;
        }
        static const char part[] = "--frame\r\nContent-Type: image/jpeg\r\n\r\n";
        if (!send_all(fd, part, sizeof part - 1) || !send_all(fd, jpg->data(), jpg->size()) || !send_all(fd, "\r\n", 2))
          break;
      }
    }
  }
  close(fd);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("wrist_cam_mjpeg");
  auto topic = node->declare_parameter<std::string>("topic", "/camera/wrist_d435/color/image_raw/compressed");
  int port = node->declare_parameter<int>("port", 8080);
  double max_fps = node->declare_parameter<double>("max_fps", 0.0);  // 0 = every frame
  Latest L;
  auto last = std::chrono::steady_clock::time_point{};
  auto sub = node->create_subscription<CompressedImage>(topic, rclcpp::SensorDataQoS(), [&](CompressedImage::ConstSharedPtr m) {
    auto now = std::chrono::steady_clock::now();
    if (max_fps > 0 && std::chrono::duration<double>(now - last).count() < 1.0 / max_fps - 0.005) return;
    if (m->format.find("jpeg") == std::string::npos) {
      RCLCPP_WARN_ONCE(node->get_logger(), "format '%s' is not JPEG: frames dropped", m->format.c_str());
      return;
    }
    last = now;
    auto jpg = std::make_shared<const std::string>(m->data.begin(), m->data.end());
    {
      std::lock_guard<std::mutex> lk(L.mu);
      L.jpg = jpg;
      ++L.seq;
    }
    L.cv.notify_all();
  });

  int srv = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = INADDR_ANY;
  addr.sin_port = htons(port);
  if (bind(srv, (sockaddr *)&addr, sizeof addr) < 0 || listen(srv, 8) < 0) {
    RCLCPP_FATAL(node->get_logger(), "cannot listen on port %d", port);
    return 1;
  }
  std::thread([srv, &L, one] {
    for (;;) {
      int fd = accept(srv, nullptr, nullptr);
      if (fd < 0) continue;
      setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
      std::thread(serve_client, fd, &L).detach();
    }
  }).detach();
  RCLCPP_INFO(node->get_logger(), "serving %s on http://0.0.0.0:%d/", topic.c_str(), port);
  rclcpp::spin(node);
  rclcpp::shutdown();
}
