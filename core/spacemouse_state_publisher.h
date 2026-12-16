#pragma once

#include <functional>
#include <string>

#include <lcm/lcm-cpp.hpp>

#include "configs/spacemouse_settings.h"

struct SpacemouseStatePublisherConfig {
  std::string lcm_url;
  std::string state_lcm_channel;
  int state_publish_rate{};
  // While a button is held, re-run its handler this often (s); 0 = press only.
  double button_repeat_period{};
  SpacemouseSettings settings;
};

// (button, pressed, lcm): called on press, on release, and while held.
using ButtonHandler = std::function<void(int, bool, lcm::LCM&)>;

int RunSpacemouseStatePublisher(const SpacemouseStatePublisherConfig& config,
                                ButtonHandler handle_button);
