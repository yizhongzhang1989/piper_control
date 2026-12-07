#include "piper_x_driver/node.hpp"

#include <chrono>
#include <iomanip>
#include <random>
#include <sstream>
#include <stdexcept>

namespace piper_x_driver {
namespace {
using Phase = detail::ControlledStartup::Phase;
std::string nonce() {
  std::random_device source;
  std::ostringstream result;
  for (int i = 0; i < 4; ++i) result << std::hex << std::setw(8) << std::setfill('0') << source();
  return result.str();
}
const char * phase_name(Phase phase) {
  switch (phase) {
    case Phase::Inactive: return "inactive";
    case Phase::Observing: return "observing";
    case Phase::Prepared: return "prepared";
    case Phase::AwaitStandby: return "await_standby";
    case Phase::AwaitSeed: return "await_seed";
    case Phase::AwaitCan: return "await_can";
    case Phase::Settling: return "settling";
    case Phase::Holding: return "holding";
    case Phase::Ready: return "ready";
    case Phase::Committed: return "committed";
    case Phase::HeldCancelled: return "held_cancelled";
    case Phase::Cancelled: return "cancelled";
    case Phase::Uncertain: return "uncertain";
  }
  return "unknown";
}
bool terminal(Phase phase) {
  return phase == Phase::Cancelled || phase == Phase::Uncertain || phase == Phase::HeldCancelled;
}
}

bool DriverNode::controlled_uncommitted() const {
  return controlled_startup_ && (!startup_socket_ || !startup_socket_->controlled_startup_status().transferred);
}
bool DriverNode::controlled_commands_blocked() const {
  if (!controlled_startup_) return false;
  if (controlled_uncommitted() || (control_ && control_->startup_faulted())) return true;
  return startup_socket_->controlled_startup_status().phase == Phase::Uncertain;
}
void DriverNode::require_control_available() {
  control_->require_no_physical_teach();
  if (controlled_commands_blocked()) throw std::runtime_error("Controlled startup is uncommitted or faulted");
}

void DriverNode::create_startup_interface() {
  startup_instance_ = nonce();
  // This is an immutable in-memory configuration revision, not a file hash.
  // Runtime parameter/model mutation is blocked until verified transfer.
  startup_configuration_ = nonce();
  startup_srv_ = create_service<StartupSrv>("startup/transaction",
    std::bind(&DriverNode::handle_startup, this, std::placeholders::_1, std::placeholders::_2));
}

void DriverNode::fill_startup_response(StartupSrv::Response & response) const {
  const auto status = startup_socket_->controlled_startup_status();
  response.instance_id = startup_instance_;
  response.configuration_id = startup_configuration_;
  response.operation_id = startup_identity_.operation;
  response.phase = startup_preparation_ ? "preparing" : phase_name(status.phase);
  if (status.transferred && status.phase != Phase::Uncertain) response.phase = "running";
  response.failure = status.failure;
  if (control_->startup_faulted()) { response.phase = "faulted"; response.failure = control_->hold_reason; }
  response.firmware = status.firmware;
  response.cancel_requested = startup_cancel_requested_;
  response.hold_confirmed = status.hold_confirmed;
  response.transferred = status.transferred;
  response.interfaces_ready = status.transferred && startup_interfaces_created_;
  response.can_tx_frames = arm_->can_tx_frames();
  response.output_present = status.frozen_output.has_value();
  if (status.frozen_output) {
    const auto & output = *status.frozen_output;
    response.actuator_position = output.position;
    response.gravity_offset = output.gravity_offset;
    response.kp = output.kp; response.kd = output.kd; response.torque = output.torque;
    for (size_t i = 0; i < 6; ++i) response.nominal_position[i] = output.position[i] - output.gravity_offset[i];
  }
}

void DriverNode::handle_startup(const std::shared_ptr<StartupSrv::Request> request,
                               std::shared_ptr<StartupSrv::Response> response) {
  try {
    if (request->action == "status") {
      response->accepted = true;
      response->message = "Read-only transaction status";
      fill_startup_response(*response);
      return;
    }
    if (request->instance_id != startup_instance_ || request->configuration_id != startup_configuration_ ||
        request->owner_token != startup_owner_token_ || request->operation_id.empty() ||
        request->operation_id.size() > 128) {
      throw std::invalid_argument("Startup instance, configuration, owner or operation differs");
    }
    const detail::StartupIdentity identity{request->operation_id, request->owner_token, request->configuration_id};
    if (request->action == "prepare" || request->action == "prepare_recovery") {
      const bool reseed = request->action == "prepare_recovery";
      if (!startup_identity_.operation.empty()) {
        if (!(identity == startup_identity_)) throw std::invalid_argument("A different operation already owns startup");
        if (reseed != startup_reseed_) throw std::invalid_argument("Startup intent cannot change within an operation");
        response->message = "Existing operation returned; preparation was not repeated";
      } else {
        startup_identity_ = identity;
        startup_reseed_ = reseed;
        auto promise = std::make_shared<std::promise<std::string>>();
        startup_preparation_ = promise->get_future().share();
        startup_preparation_thread_ = std::thread([socket = startup_socket_, identity, promise, reseed] {
          try { socket->prepare_controlled_startup(identity, reseed); promise->set_value(""); }
          catch (const std::exception & error) { promise->set_value(error.what()); }
        });
        response->message = reseed
          ? "Explicit stationary MIT reseed preparation accepted; no old target is assumed or inherited"
          : "Preparation accepted; query status for firmware and static observation";
      }
    } else {
      if (!(identity == startup_identity_)) throw std::invalid_argument("Prepare this exact startup operation first");
      if (request->action == "cancel") {
        if (startup_socket_->controlled_startup_status().transferred) {
          throw std::runtime_error("Startup transferred; use the current controller's stop transaction");
        }
        startup_cancel_requested_ = true;
        startup_commit_requested_ = false;
        if (!startup_preparation_) startup_socket_->cancel_controlled_startup(identity);
        response->message = "Cancellation requested; inspect phase and hold confirmation";
      } else {
        if (startup_preparation_) throw std::runtime_error("Firmware preparation is still pending");
        const auto status = startup_socket_->controlled_startup_status();
        if (terminal(status.phase) || startup_cancel_requested_) throw std::runtime_error("Startup ended; automatic recovery is forbidden");
        if (request->action == "freeze") {
          if (!status.frozen_output) {
            if (status.phase != Phase::Prepared) throw std::runtime_error("Static preparation has not completed");
            const auto output = control_->prepare_startup_hold(startup_reseed_);
            startup_socket_->freeze_controlled_startup(identity, output);
          }
          response->message = "Frozen production-controller proposal; this is not physical acceptance";
        } else if (request->action == "activate") {
          startup_socket_->activate_controlled_startup(identity);
          response->message = "Activation accepted; query phase, not this response, for completion";
        } else if (request->action == "commit") {
          if (!status.transferred && !startup_commit_requested_) {
            if (status.phase != Phase::Ready) throw std::runtime_error("Verified holding interval must finish before commit");
            if (count_publishers("control_state") != 0) {
              throw std::runtime_error("Retire the old public state publisher before committing this driver");
            }
            startup_commit_requested_ = true;
            startup_commit_deadline_ = steady_now() + 3.;
          }
          response->message = "Commit requested; native hold continues until interface and controller transfer";
        } else {
          throw std::invalid_argument("Unknown startup action");
        }
      }
    }
    response->accepted = true;
  } catch (const std::exception & error) {
    response->accepted = false;
    response->message = error.what();
  }
  fill_startup_response(*response);
}

void DriverNode::advance_controlled_startup() {
  if (!controlled_startup_) return;
  if (startup_preparation_) {
    if (startup_preparation_->wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    const auto error = startup_preparation_->get();
    startup_preparation_.reset();
    startup_preparation_thread_.join();
    if (!error.empty()) set_error(error);
    if (startup_cancel_requested_) startup_socket_->cancel_controlled_startup(startup_identity_);
  }
  auto status = startup_socket_->controlled_startup_status();
  if (terminal(status.phase)) {
    startup_commit_requested_ = false;
    if (!status.failure.empty()) set_error(status.failure);
    return;
  }
  if (!startup_commit_requested_ || status.transferred) return;
  if (steady_now() > startup_commit_deadline_) {
    startup_cancel_requested_ = true; startup_commit_requested_ = false;
    startup_socket_->cancel_controlled_startup(startup_identity_);
    throw std::runtime_error("Startup commit deadline elapsed; same owned hold retained if confirmed");
  }
  if (status.phase == Phase::Ready) {
    if (startup_socket_->tx_confirmation_status().pending != 0) return;
    try { startup_socket_->commit_controlled_startup(startup_identity_); }
    catch (const std::runtime_error &) {
      if (startup_socket_->controlled_startup_status().phase == Phase::Ready) return;
      throw;
    }
    status = startup_socket_->controlled_startup_status();
  }
  if (status.phase != Phase::Committed) return;
  if (!startup_interfaces_created_) {
    try {
      if (count_publishers("control_state") != 0) {
        throw std::runtime_error("Another public state publisher appeared before interface activation");
      }
      control_->initialize_verified_startup_hold();
      create_feedback_publishers("");
      create_control_interfaces();
      startup_interfaces_created_ = true;
    } catch (...) {
      startup_socket_->cancel_controlled_startup(startup_identity_);
      startup_cancel_requested_ = true; startup_commit_requested_ = false;
      throw;
    }
  }
  if (startup_socket_->tx_confirmation_status().pending != 0) return;
  try {
    startup_socket_->transfer_controlled_startup(startup_identity_, *status.frozen_output);
  } catch (const std::runtime_error &) {
    if (startup_socket_->controlled_startup_status().phase == Phase::Committed) return;
    throw;
  }
  startup_commit_requested_ = false;
  last_error_.clear();
  last_control_state_pub_ = 0.;
}

void DriverNode::append_startup_state(std::string & out) const {
  StartupSrv::Response state;
  fill_startup_response(state);
  out += "\"controlled_startup\": {\"instance_id\": \"" + json_escape(state.instance_id) +
    "\", \"configuration_id\": \"" + json_escape(state.configuration_id) +
    "\", \"operation_id\": \"" + json_escape(state.operation_id) +
    "\", \"phase\": \"" + json_escape(state.phase) +
    "\", \"failure\": \"" + json_escape(state.failure) + "\", ";
  out += "\"hold_confirmed\": "; out += state.hold_confirmed ? "true" : "false";
  out += ", \"reseed_existing_mit\": "; out += startup_reseed_ ? "true" : "false";
  out += ", \"transferred\": "; out += state.transferred ? "true" : "false";
  out += ", \"interfaces_ready\": "; out += state.interfaces_ready ? "true" : "false";
  out += ", \"cancel_requested\": "; out += state.cancel_requested ? "true" : "false";
  out += "}, ";
}

}  // namespace piper_x_driver
