// Takes finished camera messages from Unity over TCP and publishes them, unopened.
//
// Unity's own endpoint carries everything else. Raw video gets this separate line because it
// is 260 MB a second, and nothing that moves the robot should queue behind it.
//
// Each message is three length-prefixed parts: topic, type, and the CDR-serialised message.
// rclcpp can publish those bytes exactly as they are, so no pixel is ever decoded here.
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <map>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

constexpr uint32_t kBiggestName = 512;
constexpr uint32_t kBiggestMessage = 64u << 20;

class FrameBridge : public rclcpp::Node
{
public:
  FrameBridge() : Node("frame_bridge")
  {
    const int port = declare_parameter("port", 10001);
    // Announced before Unity starts, so a recorder is already listening when the very first
    // frame arrives.
    for (const auto & topic : declare_parameter("image_topics", std::vector<std::string>{}))
      publisher(topic, "sensor_msgs/msg/Image");
    for (const auto & topic : declare_parameter("info_topics", std::vector<std::string>{}))
      publisher(topic, "sensor_msgs/msg/CameraInfo");

    server_ = socket(AF_INET, SOCK_STREAM, 0);
    const int yes = 1;
    setsockopt(server_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(port);
    if (bind(server_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0 || listen(server_, 8) < 0)
      throw std::runtime_error("can't listen on port " + std::to_string(port));
    std::thread([this] { listen_loop(); }).detach();
    RCLCPP_INFO(get_logger(), "Waiting for camera frames on port %d", port);
  }

private:
  std::shared_ptr<rclcpp::GenericPublisher> publisher(const std::string & topic, const std::string & type)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto & p = publishers_[topic];  // kept for good: Unity comes and goes, subscribers shouldn't notice
    if (!p) p = create_generic_publisher(topic, type, rclcpp::QoS(60).reliable());
    return p;
  }

  void listen_loop()
  {
    for (;;) {
      const int conn = accept(server_, nullptr, nullptr);
      if (conn < 0) return;
      std::thread([this, conn] { serve(conn); close(conn); }).detach();
    }
  }

  static bool read(int conn, void * to, size_t size)
  {
    auto * p = static_cast<uint8_t *>(to);
    while (size > 0) {
      const ssize_t n = recv(conn, p, size, MSG_WAITALL);
      if (n <= 0) return false;
      p += n;
      size -= n;
    }
    return true;
  }

  static bool read_name(int conn, std::string & s)
  {
    uint32_t size;
    if (!read(conn, &size, 4) || size > kBiggestName) return false;
    s.resize(size);
    return read(conn, s.data(), size);
  }

  void serve(int conn)
  {
    std::string topic, type;
    uint32_t size;
    rclcpp::SerializedMessage msg;
    while (rclcpp::ok() && read_name(conn, topic) && read_name(conn, type) &&
           read(conn, &size, 4) && size <= kBiggestMessage)
    {
      msg.reserve(size);
      auto & raw = msg.get_rcl_serialized_message();
      if (!read(conn, raw.buffer, size)) break;
      raw.buffer_length = size;
      try {
        publisher(topic, type)->publish(msg);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "%s: %s", topic.c_str(), e.what());
      }
    }
  }

  int server_ = -1;
  std::mutex mutex_;
  std::map<std::string, std::shared_ptr<rclcpp::GenericPublisher>> publishers_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FrameBridge>());
  rclcpp::shutdown();
}
