#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include <gflags/gflags.h>
#include <lcm/lcm-cpp.hpp>
#include <optional>

#include "configs/spacemouse_settings.h"
#include "core/spacemouse_state_publisher.h"
#include "robotiq/lcmt_robotiq_command.hpp"
#include "robotiq/lcmt_robotiq_status.hpp"

#include "drake/common/yaml/yaml_io.h"

DEFINE_string(state_lcm_channel, "SPACE_MOUSE_UR_STATE",
              "LCM channel to publish state messages");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0",
              "LCM URL with IP, port, and TTL settings");
DEFINE_string(settings_file_path, "configs/ur_spacemouse_settings.yaml",
              "YAML file containing the settings for the SpaceMouse");
DEFINE_int32(state_publish_rate, 2000, "Rate to publish state messages (Hz)");
DEFINE_string(gripper_command_lcm_channel, "ROBOTIQ_COMMAND",
              "LCM channel to send gripper command messages");
DEFINE_string(gripper_status_lcm_channel, "ROBOTIQ_STATUS",
              "LCM channel to receive gripper status messages");
DEFINE_int32(gripper_speed, 100, "Speed of the gripper");
DEFINE_int32(gripper_force, 24,
             "Grip force (0-255): 24 is ~40 N, as the controllers send; 0 let "
             "the belt slip out");
DEFINE_int32(release_lookahead, 20,
             "On release, stop this many units (0-255) past the measured "
             "position, in the direction of motion: the fingers coast that "
             "far anyway (12-23 at --gripper_speed 100)");

// A gripper that has not moved this long after a press has stalled, rather
// than not started yet.
constexpr auto kPressSettleTime = std::chrono::milliseconds(300);

class RobotiqGripperStateListener {
 public:
  RobotiqGripperStateListener(const std::string& lcm_url,
                              const std::string& lcm_status_channel)
      : lcm_(lcm_url), lcm_status_channel_(lcm_status_channel) {}

  void start() {
    lcm::Subscription* sub =
        lcm_.subscribe(lcm_status_channel_,
                       &RobotiqGripperStateListener::handleGripperStatus, this);
    sub->setQueueCapacity(100);

    // Read on a thread of our own. Read only on button events, the queue
    // filled up and LCM dropped the newest messages: a stale position.
    reader_ = std::thread([this] {
      while (running_) {
        lcm_.handleTimeout(50);
      }
    });
  }

  ~RobotiqGripperStateListener() {
    running_ = false;
    if (reader_.joinable()) {
      reader_.join();
    }
  }

  std::optional<robotiq::lcmt_robotiq_status> get_gripper_status() {
    std::lock_guard<std::mutex> lock(gripper_status_mutex_);
    return last_gripper_status_;
  }

  double seconds_since_position_change() {
    std::lock_guard<std::mutex> lock(gripper_status_mutex_);
    return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                         last_position_change_)
        .count();
  }

 private:
  void handleGripperStatus(const lcm::ReceiveBuffer*, const std::string&,
                           const robotiq::lcmt_robotiq_status* msg) {
    std::lock_guard<std::mutex> lock(gripper_status_mutex_);
    if (!last_gripper_status_.has_value() ||
        last_gripper_status_->position != msg->position) {
      last_position_change_ = std::chrono::steady_clock::now();
    }
    last_gripper_status_ = *msg;
  }

  lcm::LCM lcm_;
  std::string lcm_status_channel_;
  std::optional<robotiq::lcmt_robotiq_status> last_gripper_status_;
  std::chrono::steady_clock::time_point last_position_change_;
  std::mutex gripper_status_mutex_;
  std::atomic<bool> running_{true};
  std::thread reader_;
};

int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);

  RobotiqGripperStateListener gripper_listener(
      FLAGS_lcm_url, FLAGS_gripper_status_lcm_channel);
  gripper_listener.start();

  SpacemouseStatePublisherConfig config;
  config.lcm_url = FLAGS_lcm_url;
  config.state_lcm_channel = FLAGS_state_lcm_channel;
  config.state_publish_rate = FLAGS_state_publish_rate;
  config.settings =
      drake::yaml::LoadYamlFile<SpacemouseSettings>(FLAGS_settings_file_path);

  // When each button's current press began; empty while released.
  std::array<std::optional<std::chrono::steady_clock::time_point>, 2>
      press_start;

  return RunSpacemouseStatePublisher(config, [&gripper_listener, &press_start](
                                                 int button, bool pressed,
                                                 lcm::LCM& lcm) {
    if (button != 0 && button != 1) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();

    int position;
    if (pressed) {
      if (press_start[button].has_value()) {
        return;  // still held: the gripper is already heading there
      }
      press_start[button] = now;
      // Robotiq 0 = open, 255 = closed; left (0) opens, as on the Franka.
      position = button == 0 ? 0 : 255;
    } else {
      const auto started = press_start[button];
      press_start[button].reset();
      const auto gripper_status = gripper_listener.get_gripper_status();
      if (!gripper_status.has_value()) {
        return;
      }
      // Stop where released, unless the fingers have stalled (on the belt,
      // or at the end): a target at the contact point drops the grip force.
      const bool stalled =
          gripper_listener.seconds_since_position_change() > 0.15 &&
          started.has_value() && now - started.value() > kPressSettleTime;
      if (stalled) {
        return;
      }
      const int direction = button == 0 ? -1 : 1;  // 0 opens: toward 0
      position = std::clamp(
          gripper_status->position + direction * FLAGS_release_lookahead, 0,
          255);
    }

    robotiq::lcmt_robotiq_command command{};
    command.utime = std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count();
    command.speed = FLAGS_gripper_speed;
    command.force = FLAGS_gripper_force;
    command.position = position;
    lcm.publish(FLAGS_gripper_command_lcm_channel, &command);
  });
}
