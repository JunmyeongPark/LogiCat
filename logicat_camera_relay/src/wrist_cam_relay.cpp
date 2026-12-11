// Wrist D435 relay on the robot Pi (C++ port of tools/wrist_cam_throttle.py + tools/wrist_cam_mjpeg.py in one node).
//
// 1. Relay: matched colour JPEG / aligned depth compressedDepth pairs + camera_info from <ns> republished under <out>
//    at about `hz`, so only those cross the Wi-Fi to the PC.
// 2. MJPEG: the driver's own colour JPEG (d435.yaml jpeg_quality 90) served at http://<pi>:<http_port>/stream at
//    most `http_max_fps` frames a second, for the VLA. The Python server decoded nothing but took the raw 900 kB
//    frames at 30 fps and encoded them again at the same quality: 41 % of a Pi core (2026-12-11).
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "pairing.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::CompressedImage;

namespace
{
double stamp(const std_msgs::msg::Header & h) {return h.stamp.sec + h.stamp.nanosec * 1e-9;}

bool send_all(int fd, const void * data, size_t n)
{
  auto p = static_cast<const char *>(data);
  while (n > 0) {
    ssize_t k = ::send(fd, p, n, MSG_NOSIGNAL);
    if (k <= 0) {
      return false;
    }
    p += k;
    n -= static_cast<size_t>(k);
  }
  return true;
}
}  // namespace

class WristCamRelay : public rclcpp::Node
{
public:
  WristCamRelay()
  : Node("wrist_cam_relay")
  {
    const auto ns = declare_parameter("ns", "/camera");
    const auto out = declare_parameter("out", "/camera/relay");
    hz_ = declare_parameter("hz", 15.0);
    slop_ = declare_parameter("slop", 0.02);
    const bool reliable = declare_parameter("reliable", false);
    const int port = declare_parameter("http_port", 8080);
    http_max_fps_ = declare_parameter("http_max_fps", 10.0);

    const rclcpp::QoS sensor = rclcpp::SensorDataQoS();
    const rclcpp::QoS out_qos = reliable ? rclcpp::QoS(5).reliable() : sensor;
    const std::string color = "/color/image_raw/compressed";
    const std::string depth = "/aligned_depth_to_color/image_raw/compressedDepth";
    const std::string info = "/color/camera_info";
    if (hz_ > 0) {
      pub_color_ = create_publisher<CompressedImage>(out + color, out_qos);
      pub_depth_ = create_publisher<CompressedImage>(out + depth, out_qos);
      pub_info_ = create_publisher<CameraInfo>(out + info, out_qos);
      sub_depth_ = create_subscription<CompressedImage>(
        ns + depth, sensor, [this](CompressedImage::ConstSharedPtr m) {on_depth(m);});
      sub_info_ = create_subscription<CameraInfo>(
        ns + info, sensor, [this](CameraInfo::ConstSharedPtr m) {info_ = m;});
    }
    sub_color_ = create_subscription<CompressedImage>(
      ns + color, sensor, [this](CompressedImage::ConstSharedPtr m) {on_color(m);});
    if (port > 0) {
      start_http(port);
    }
    RCLCPP_INFO(
      get_logger(), "relay %s -> %s at %.1f Hz; MJPEG of %s%s on port %d at %.1f fps", ns.c_str(), out.c_str(), hz_,
      ns.c_str(), color.c_str(), port, http_max_fps_);
  }

  ~WristCamRelay() override
  {
    stop_ = true;
    if (listen_fd_ >= 0) {
      ::shutdown(listen_fd_, SHUT_RDWR);
      ::close(listen_fd_);
    }
    jpg_cv_.notify_all();
    if (accept_thread_.joinable()) {
      accept_thread_.join();
    }
  }

private:
  void on_color(const CompressedImage::ConstSharedPtr & m)
  {
    if (listen_fd_ >= 0) {
      const auto now = std::chrono::steady_clock::now();
      if (http_max_fps_ <= 0 ||
        std::chrono::duration<double>(now - jpg_t_).count() >= 1.0 / http_max_fps_ - 0.005)
      {
        jpg_t_ = now;
        {
          std::lock_guard<std::mutex> lk(jpg_mx_);
          jpg_ = m;  // shared, never copied: the HTTP threads send its bytes
          ++jpg_seq_;
        }
        jpg_cv_.notify_all();
      }
    }
    if (hz_ > 0) {
      colors_.push_back(m);
      if (colors_.size() > 6) {
        colors_.pop_front();
      }
      try_send();
    }
  }

  void on_depth(const CompressedImage::ConstSharedPtr & m)
  {
    depths_.push_back(m);
    if (depths_.size() > 3) {
      depths_.pop_front();
    }
    try_send();
  }

  void try_send()
  {
    std::deque<double> ct, dt;
    for (auto & c : colors_) {ct.push_back(stamp(c->header));}
    for (auto & d : depths_) {dt.push_back(stamp(d->header));}
    auto pair = logicat_camera_relay::pick_pair(ct, dt, sent_t_, hz_, slop_);
    if (!pair) {
      return;
    }
    sent_t_ = dt[pair->second];
    pub_color_->publish(*colors_[pair->first]);
    pub_depth_->publish(*depths_[pair->second]);
    if (info_) {
      pub_info_->publish(*info_);
    }
  }

  void start_http(int port)
  {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0 || ::listen(listen_fd_, 4) < 0) {
      // e.g. tools/wrist_cam_mjpeg.py already on the port: keep relaying, serve no MJPEG
      RCLCPP_ERROR(get_logger(), "MJPEG port %d: %s, no MJPEG from this node", port, std::strerror(errno));
      ::close(listen_fd_);
      listen_fd_ = -1;
      return;
    }
    accept_thread_ = std::thread([this] {
        while (!stop_) {
          int fd = ::accept(listen_fd_, nullptr, nullptr);
          if (fd < 0) {
            continue;
          }
          // shortcut: detached client threads are not joined on shutdown; fine for a node that ends with its process
          std::thread([this, fd] {serve(fd); ::close(fd);}).detach();
        }
      });
  }

  void serve(int fd)
  {
    char req[1024];
    ssize_t n = ::recv(fd, req, sizeof(req) - 1, 0);
    if (n <= 0) {
      return;
    }
    req[n] = 0;
    const std::string line(req, strcspn(req, "\r\n"));
    if (line.rfind("GET / ", 0) == 0) {
      const std::string body =
        "<html><body style=\"margin:0;background:#111\"><img src=\"/stream\" style=\"width:100%\"></body></html>";
      const std::string h = "HTTP/1.0 200 OK\r\nContent-Type: text/html\r\nContent-Length: " +
        std::to_string(body.size()) + "\r\n\r\n" + body;
      send_all(fd, h.data(), h.size());
      return;
    }
    if (line.rfind("GET /stream ", 0) != 0) {
      const std::string h = "HTTP/1.0 404 Not Found\r\nContent-Length: 0\r\n\r\n";
      send_all(fd, h.data(), h.size());
      return;
    }
    const std::string h = "HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
    if (!send_all(fd, h.data(), h.size())) {
      return;
    }
    uint64_t seen = 0;
    while (!stop_) {
      CompressedImage::ConstSharedPtr jpg;
      {
        std::unique_lock<std::mutex> lk(jpg_mx_);
        jpg_cv_.wait_for(lk, std::chrono::seconds(2), [&] {return stop_ || jpg_seq_ != seen;});
        if (jpg_seq_ == seen) {
          continue;
        }
        seen = jpg_seq_;
        jpg = jpg_;
      }
      const std::string part = "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
        std::to_string(jpg->data.size()) + "\r\n\r\n";
      if (!send_all(fd, part.data(), part.size()) || !send_all(fd, jpg->data.data(), jpg->data.size()) ||
        !send_all(fd, "\r\n", 2))
      {
        return;  // client left
      }
    }
  }

  double hz_, slop_, http_max_fps_, sent_t_ = -1.0;
  std::deque<CompressedImage::ConstSharedPtr> colors_, depths_;
  CameraInfo::ConstSharedPtr info_;
  rclcpp::Publisher<CompressedImage>::SharedPtr pub_color_, pub_depth_;
  rclcpp::Publisher<CameraInfo>::SharedPtr pub_info_;
  rclcpp::Subscription<CompressedImage>::SharedPtr sub_color_, sub_depth_;
  rclcpp::Subscription<CameraInfo>::SharedPtr sub_info_;

  int listen_fd_ = -1;
  std::thread accept_thread_;
  std::atomic<bool> stop_{false};
  std::mutex jpg_mx_;
  std::condition_variable jpg_cv_;
  CompressedImage::ConstSharedPtr jpg_;
  uint64_t jpg_seq_ = 0;
  std::chrono::steady_clock::time_point jpg_t_{};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WristCamRelay>());
  rclcpp::shutdown();
  return 0;
}
