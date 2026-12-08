#pragma once

#include <map>
#include <memory>
#include <string>

#include "piper_x_driver/can_protocol.hpp"

namespace piper_x_driver {

struct MitShadowResult {
  std::array<RawCanFrame, 6> frames;
  MitTarget output;
  Vec6 gravity;
  Vec6 friction;
  double adaptive_scale{0.0};
  double elapsed{0.0};
  uint64_t computed_outputs{0};
  MitTarget retained_command;
  double command_age{0.0};
};

// Reuses the production Controller with an exclusively in-memory ArmBackend.
// No CAN/ROS constructor, enable, mode switch, or physical write is available.
// History advances only through explicit, validated replay steps.
class MitShadow {
public:
  MitShadow(const std::string & config_path, const std::string & arm_id,
            const std::map<std::string, double> & overrides = {});
  ~MitShadow();
  MitShadow(const MitShadow &) = delete;
  MitShadow & operator=(const MitShadow &) = delete;
  MitShadowResult step(const Feedback & feedback, const MitTarget & command, double dt);
  // Advance feedback and the production watchdog WITHOUT refreshing the command.
  // Requires a previous successful step; cannot implicitly invent a hold target.
  MitShadowResult elapse(const Feedback & feedback, double dt);

private:
  MitShadowResult advance(const Feedback & feedback, const MitTarget * command, double dt);
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace piper_x_driver
