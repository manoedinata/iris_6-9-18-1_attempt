// WASD teleop: keys set speed and steering, published to /pc2stm.
// A terminal reports no key release, so commands are held until changed.
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cctype>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <nlohmann/json.hpp>
#include <string>

#include "fira_parking/apply_key.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{

constexpr int kPeriodMs = 50;  // must stay below the bridge's 500 ms command timeout

volatile std::sig_atomic_t running = 1;

void onSignal(int) {running = 0;}

std_msgs::msg::String toMsg(const fira_parking::Command & cmd)
{
  std_msgs::msg::String msg;
  msg.data = nlohmann::json{
    {"speed", cmd.speed}, {"steering", cmd.steer}, {"enable", 1}, {"mode", "manual"}
  }.dump();
  return msg;
}

}  // namespace

int main(int argc, char ** argv)
{
  // ros2 launch gives nodes no keyboard input, so talk to the launching terminal directly.
  if (!isatty(STDIN_FILENO)) {
    const int tty = open("/dev/tty", O_RDWR);
    if (tty >= 0) {
      dup2(tty, STDIN_FILENO);
      dup2(tty, STDOUT_FILENO);
      close(tty);
    }
  }
  termios old{};
  if (tcgetattr(STDIN_FILENO, &old) != 0) {
    std::fprintf(stderr, "wasd_teleop needs a terminal.\n");
    return 1;
  }
  // Handle signals here, not in rclcpp, so the final stop command can still be sent.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  for (int sig : {SIGINT, SIGTERM, SIGHUP}) {
    std::signal(sig, onSignal);
  }
  auto node = rclcpp::Node::make_shared("wasd_teleop");
  auto pub = node->create_publisher<std_msgs::msg::String>("/pc2stm", 10);

  termios raw = old;
  raw.c_lflag &= ~(ICANON | ECHO);
  tcsetattr(STDIN_FILENO, TCSANOW, &raw);
  std::printf("w/s: forward/reverse  a/d: steer left/right  c: centre  space: stop  q: quit\n");

  fira_parking::Command cmd;
  pollfd in{STDIN_FILENO, POLLIN, 0};
  while (running) {
    if (poll(&in, 1, kPeriodMs) > 0) {
      char buf[64];
      const ssize_t n = read(STDIN_FILENO, buf, sizeof(buf));
      if (n <= 0) {
        break;  // terminal closed
      }
      const std::string keys(buf, n);
      // Arrow keys send escape sequences containing letters: ignore them.
      if (keys.find('\x1b') == std::string::npos) {
        for (unsigned char c : keys) {
          const char key = std::tolower(c);
          if (key == 'q') {
            running = 0;
            break;
          }
          cmd = fira_parking::applyKey(key, cmd);
        }
      }
    }
    pub->publish(toMsg(cmd));
    std::printf("\rspeed %+.2f m/s  steer %+.2f rad ", cmd.speed, cmd.steer);
    std::fflush(stdout);
  }

  tcsetattr(STDIN_FILENO, TCSADRAIN, &old);
  std::printf("\n");
  pub->publish(toMsg({}));
  pub->wait_for_all_acked(std::chrono::milliseconds(500));
  rclcpp::shutdown();
  return 0;
}
