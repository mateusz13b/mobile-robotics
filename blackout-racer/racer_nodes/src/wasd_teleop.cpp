// Drives the robot from the terminal: reads keys, publishes velocity commands.
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "racer_core/keyboard_drive.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

/// Delivers keys at once and without echo; restores the terminal on exit.
class RawTerminal
{
public:
  RawTerminal()
  {
    ok_ = tcgetattr(STDIN_FILENO, &saved_) == 0;
    if (ok_) {
      termios raw = saved_;
      raw.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO);
      ok_ = tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0;
    }
  }
  ~RawTerminal()
  {
    if (ok_) {tcsetattr(STDIN_FILENO, TCSANOW, &saved_);}
  }
  RawTerminal(const RawTerminal &) = delete;
  RawTerminal & operator=(const RawTerminal &) = delete;

  bool ok() const {return ok_;}

private:
  termios saved_{};
  bool ok_{false};
};

double now_seconds()
{
  using Clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("wasd_teleop");
  const auto publisher = node->create_publisher<geometry_msgs::msg::Twist>("cmd_vel_request", 10);

  racer_core::KeyboardDriveConfig config;
  config.max_speed = node->declare_parameter("max_speed", config.max_speed);
  config.turn_rate = node->declare_parameter("turn_rate", config.turn_rate);
  racer_core::KeyboardDrive drive(config);

  const RawTerminal terminal;
  if (!terminal.ok()) {
    RCLCPP_ERROR(node->get_logger(), "Needs a terminal: start it with `ros2 run`, not from a launch file");
    rclcpp::shutdown();
    return 1;
  }
  std::printf("W/S speed   A/D steer   Space stop   Q quit\n");

  const auto publish = [&publisher](const racer_core::DriveCommand & command) {
      geometry_msgs::msg::Twist message;
      message.linear.x = command.linear;
      message.angular.z = command.angular;
      publisher->publish(message);
    };

  bool running = true;
  while (running && rclcpp::ok()) {
    pollfd input{STDIN_FILENO, POLLIN, 0};
    if (poll(&input, 1, 50) > 0) {
      char key = 0;
      if (read(STDIN_FILENO, &key, 1) != 1 || key == 'q' || key == 'Q') {
        running = false;
      } else {
        drive.press(key, now_seconds());
      }
    }
    const auto command = drive.command(now_seconds());
    publish(command);
    std::printf("\rspeed %+.1f m/s  turn %+.1f rad/s ", command.linear, command.angular);
    std::fflush(stdout);
  }

  // Speed is kept between key presses, so the robot must be stopped explicitly.
  if (rclcpp::ok()) {
    publish({});
    publisher->wait_for_all_acked(std::chrono::seconds(1));
  }
  std::printf("\n");
  rclcpp::shutdown();
  return 0;
}
