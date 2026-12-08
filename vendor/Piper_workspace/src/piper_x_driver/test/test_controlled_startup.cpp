#include <gtest/gtest.h>
#include <algorithm>
#include <limits>

#include "piper_x_driver/controlled_startup.hpp"

namespace piper_x_driver::detail {
namespace {
using Phase = ControlledStartup::Phase;
using Kind = StartupAction::Kind;

struct Harness {
  ControlledStartup transaction;
  StartupIdentity identity{"operation-1", "owner-1", "config-digest"};
  Feedback sample;
  MitTarget output;
  double time{1};
  std::vector<StartupAction> sent;

  Harness() {
    sample.position = std::array<double, 7>{{.1, .5, -.5, .2, .2, .2, .003}};
    sample.status = ArmStatusFields{2, 0, 6, 2, 0, 0, 0};
    sample.enabled.fill(true);
    sample.age.fill(.001);
    sample.motor_age.fill(.001);
    sample.has_velocity_torque = true;
    for (size_t i = 0; i < 6; ++i) output.position[i] = (*sample.position)[i];
    output.kp.fill(3); output.kd.fill(.1);
  }
  void confirm(const StartupAction & action) {
    sent.push_back(action);
    transaction.submitted(action.serial, action.frames.size());
    for (const auto & frame : action.frames) transaction.echo(frame, true, time);
    if (action.kind == Kind::Standby) sample.status->ctrl_mode = 0;
    if (action.kind == Kind::SelectCan) {
      sample.status->ctrl_mode = 1; sample.status->mode_feedback = 6;
    }
  }
  std::optional<StartupAction> tick(bool transmit = true) {
    time += .005;
    auto action = transaction.observe(identity, sample, time);
    if (action && transmit) confirm(*action);
    return action;
  }
  void prepared(bool reseed = false) {
    if (reseed) sample.status->ctrl_mode = 1;
    transaction.prepare(identity, "S-V1.9-1", sample, time, true, reseed);
    for (int i = 0; i < 210 && transaction.phase() == Phase::Observing; ++i) EXPECT_FALSE(tick());
    ASSERT_EQ(transaction.phase(), Phase::Prepared);
    transaction.freeze(identity, output, sample, time);
    EXPECT_TRUE(sent.empty());
  }
  void settling(bool reseed = false) {
    prepared(reseed);
    auto action = transaction.activate(identity, sample, time); ASSERT_TRUE(action);
    EXPECT_EQ(action->kind, reseed ? Kind::Seed : Kind::Standby); confirm(*action);
    if (!reseed) {
      action = tick(); ASSERT_TRUE(action); EXPECT_EQ(action->kind, Kind::Seed);
      action = tick(); ASSERT_TRUE(action); EXPECT_EQ(action->kind, Kind::SelectCan);
    }
    action = tick(); ASSERT_TRUE(action); EXPECT_EQ(action->kind, Kind::Retain);
    ASSERT_EQ(transaction.phase(), Phase::Settling);
    EXPECT_FALSE(transaction.controlled_hold_confirmed());
  }
  void holding() {
    settling();
    for (int i = 0; i < 30 && transaction.phase() == Phase::Settling; ++i) tick();
    ASSERT_EQ(transaction.phase(), Phase::Holding);
  }
  void ready() {
    holding();
    for (int i = 0; i < 110 && transaction.phase() == Phase::Holding; ++i) tick();
    ASSERT_EQ(transaction.phase(), Phase::Ready);
  }
};

void same_frames(const std::vector<RawCanFrame> & a, const std::vector<RawCanFrame> & b) {
  ASSERT_EQ(a.size(), b.size());
  for (size_t i = 0; i < a.size(); ++i) {
    EXPECT_EQ(a[i].can_id, b[i].can_id); EXPECT_EQ(a[i].dlc, b[i].dlc); EXPECT_EQ(a[i].data, b[i].data);
  }
}

TEST(ControlledStartup, FullTransactionKeepsSameSixFramesAndNeverEnablesOrMovesGripper) {
  Harness h;
  EXPECT_EQ(h.transaction.phase(), Phase::Inactive);
  EXPECT_EQ(h.transaction.action_count(), 0u);
  h.ready();
  EXPECT_TRUE(h.transaction.controlled_hold_confirmed());
  h.transaction.commit(h.identity, h.sample, h.time);
  EXPECT_EQ(h.transaction.phase(), Phase::Committed);
  for (int i = 0; i < 5; ++i) h.tick();
  ASSERT_GE(h.sent.size(), 4u);
  EXPECT_EQ(h.sent[0].frames[0].data[0], 0);
  EXPECT_EQ(h.sent[2].frames[0].data[0], 1);
  EXPECT_EQ(h.sent[2].frames[0].data[1], 6);
  for (size_t i = 3; i < h.sent.size(); ++i) same_frames(h.sent[1].frames, h.sent[i].frames);
  for (const auto & action : h.sent) for (const auto & frame : action.frames) {
    EXPECT_TRUE(frame.can_id == 0x151 || (frame.can_id >= 0x15a && frame.can_id <= 0x15f));
  }
  EXPECT_FALSE(h.transaction.activate(h.identity, h.sample, h.time));
}

TEST(ControlledStartup, TransferRequiresCommittedConfirmedAndFreshHold) {
  Harness h; h.ready();
  EXPECT_THROW(h.transaction.transfer(h.identity, h.sample, h.time), std::runtime_error);
  h.transaction.commit(h.identity, h.sample, h.time);
  const auto action = h.tick(false); ASSERT_TRUE(action);
  EXPECT_THROW(h.transaction.transfer(h.identity, h.sample, h.time), std::runtime_error);
  h.confirm(*action);
  EXPECT_NO_THROW(h.transaction.transfer(h.identity, h.sample, h.time));
  EXPECT_EQ(h.transaction.phase(), Phase::Committed);

  Harness lost; lost.ready();
  lost.transaction.commit(lost.identity, lost.sample, lost.time);
  lost.sample.motor_age[0] = .2;
  EXPECT_THROW(lost.transaction.transfer(lost.identity, lost.sample, lost.time), std::runtime_error);
  EXPECT_EQ(lost.transaction.phase(), Phase::Uncertain);
  EXPECT_FALSE(lost.transaction.controlled_hold_confirmed());
}

TEST(ControlledStartup, PreparationCannotReplaceAnExistingCanController) {
  Harness h; h.sample.status->ctrl_mode = 1;
  EXPECT_THROW(h.transaction.prepare(h.identity, "S-V1.9-1", h.sample, h.time, true), std::runtime_error);
  EXPECT_EQ(h.transaction.action_count(), 0u);
}

TEST(ControlledStartup, ExplicitRecoveryReseedsOnlyExistingMitWithoutPowerOrModeCommands) {
  Harness h; h.settling(true);
  for (int i = 0; i < 140 && h.transaction.phase() != Phase::Ready; ++i) h.tick();
  ASSERT_EQ(h.transaction.phase(), Phase::Ready);
  h.transaction.commit(h.identity, h.sample, h.time);
  for (const auto & action : h.sent) {
    same_frames(action.frames, h.sent.front().frames);
    for (const auto & frame : action.frames) EXPECT_TRUE(frame.can_id >= 0x15a && frame.can_id <= 0x15f);
  }
  for (int mode : {0, 2}) {
    Harness other; other.sample.status->ctrl_mode = mode;
    EXPECT_THROW(other.transaction.prepare(other.identity, "S-V1.9-1", other.sample, other.time, true, true), std::runtime_error);
    EXPECT_EQ(other.transaction.action_count(), 0u);
  }
}

TEST(ControlledStartup, MotorCoordinatesBindProposalAndRemainBoundedIndependently) {
  Harness h;
  h.sample.motor_position = Vec6{{.103, .498, -.508, .205, .196, .201}};
  h.sample.status->ctrl_mode = 1;
  h.transaction.prepare(h.identity, "S-V1.9-1", h.sample, h.time, true, true);
  for (int i = 0; i < 210 && h.transaction.phase() == Phase::Observing; ++i) h.tick();
  ASSERT_EQ(h.transaction.phase(), Phase::Prepared);
  EXPECT_THROW(h.transaction.freeze(h.identity, h.output, h.sample, h.time), std::invalid_argument);
  EXPECT_TRUE(h.sent.empty());
  h.output.position = *h.sample.motor_position;
  EXPECT_NO_THROW(h.transaction.freeze(h.identity, h.output, h.sample, h.time));
  auto seed = h.transaction.activate(h.identity, h.sample, h.time);
  ASSERT_TRUE(seed); h.confirm(*seed);
  for (int i = 0; i < 140 && h.transaction.phase() != Phase::Ready; ++i) h.tick();
  ASSERT_EQ(h.transaction.phase(), Phase::Ready);
  (*h.sample.motor_position)[3] += .003; // Joint feedback still unchanged.
  EXPECT_THROW(h.transaction.commit(h.identity, h.sample, h.time), std::runtime_error);
  EXPECT_EQ(h.transaction.phase(), Phase::Uncertain);
}

TEST(ControlledStartup, MissingOrNonfiniteMotorCoordinatesCannotPassStartup) {
  Harness invalid;
  invalid.sample.motor_position = invalid.output.position;
  (*invalid.sample.motor_position)[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(invalid.transaction.prepare(invalid.identity, "S-V1.9-1", invalid.sample,
    invalid.time, true), std::runtime_error);
  EXPECT_TRUE(invalid.sent.empty());
  Harness missing;
  missing.sample.motor_position = missing.output.position;
  missing.prepared();
  missing.sample.motor_position.reset();
  EXPECT_THROW(missing.tick(), std::runtime_error);
  EXPECT_EQ(missing.transaction.phase(), Phase::Cancelled);
  EXPECT_TRUE(missing.sent.empty());
}

TEST(ControlledStartup, BoundedStartupTransientMustBecomeQuietBeforeHoldingAndCommit) {
  Harness h; h.settling();
  h.sample.velocity[0] = -.016;
  (*h.sample.position)[0] -= .0002;
  for (int i = 0; i < 3; ++i) ASSERT_TRUE(h.tick());
  EXPECT_EQ(h.transaction.phase(), Phase::Settling);
  EXPECT_FALSE(h.transaction.controlled_hold_confirmed());
  EXPECT_THROW(h.transaction.commit(h.identity, h.sample, h.time), std::runtime_error);
  h.sample.velocity[0] = 0.;
  for (int i = 0; i < 15; ++i) h.tick();
  EXPECT_EQ(h.transaction.phase(), Phase::Settling);
  for (int i = 0; i < 10; ++i) h.tick();
  EXPECT_EQ(h.transaction.phase(), Phase::Holding);
  h.sample.velocity[0] = .006; // Transient allowance ends when quiet is established.
  EXPECT_THROW(h.tick(), std::runtime_error);
  EXPECT_EQ(h.transaction.phase(), Phase::Uncertain);
}

TEST(ControlledStartup, SettlingHasHardSpeedExcursionAndTimeBounds) {
  for (const auto & bad : {"speed", "excursion", "time"}) {
    SCOPED_TRACE(bad); Harness h; h.settling();
    if (std::string(bad) == "speed") h.sample.velocity[0] = .021;
    if (std::string(bad) == "excursion") (*h.sample.position)[0] += .0021;
    if (std::string(bad) == "time") {
      for (int i = 0; i < 105; ++i) {
        h.sample.velocity[0] = i % 10 == 0 ? .006 : 0.;
        h.tick();
      }
    } else EXPECT_THROW(h.tick(), std::runtime_error);
    EXPECT_EQ(h.transaction.phase(), Phase::Uncertain);
    EXPECT_FALSE(h.transaction.controlled_hold_confirmed());
    EXPECT_FALSE(h.tick());
  }
}

TEST(ControlledStartup, TransientVelocityTravelIsBoundedEvenWhenJointAngleDoesNotChange) {
  Harness h; h.settling();
  h.sample.velocity[0] = .016;
  EXPECT_THROW({ for (int i = 0; i < 30; ++i) h.tick(); }, std::runtime_error);
  EXPECT_EQ(h.transaction.phase(), Phase::Uncertain);
  EXPECT_NE(h.transaction.failure().find("velocity integral"), std::string::npos);
  EXPECT_FALSE(h.tick());
}

TEST(ControlledStartup, CancellationDuringSettlingRetainsSameOutputWithoutPrematureHoldClaim) {
  Harness h; h.settling(); h.sample.velocity[0] = .016;
  h.transaction.cancel(h.identity);
  ASSERT_TRUE(h.tick());
  EXPECT_EQ(h.transaction.phase(), Phase::Settling);
  EXPECT_FALSE(h.transaction.controlled_hold_confirmed());
  EXPECT_THROW(h.transaction.commit(h.identity, h.sample, h.time), std::runtime_error);
  h.sample.velocity[0] = 0.;
  for (int i = 0; i < 25; ++i) h.tick();
  EXPECT_EQ(h.transaction.phase(), Phase::HeldCancelled);
  EXPECT_TRUE(h.transaction.controlled_hold_confirmed());
  same_frames(h.sent.back().frames, h.sent[1].frames);
  EXPECT_THROW(h.transaction.commit(h.identity, h.sample, h.time), std::runtime_error);
}

TEST(ControlledStartup, RecoveryStillRejectsPartialSeedOrMissingConfirmationWithoutRetry) {
  for (bool partial : {false, true}) {
    Harness h; h.prepared(true);
    auto action = h.transaction.activate(h.identity, h.sample, h.time); ASSERT_TRUE(action);
    ASSERT_EQ(action->kind, Kind::Seed);
    h.transaction.submitted(action->serial, partial ? 5 : 6);
    for (int i = 0; i < 7; ++i) EXPECT_FALSE(h.tick());
    EXPECT_EQ(h.transaction.phase(), Phase::Uncertain);
    EXPECT_FALSE(h.transaction.activate(h.identity, h.sample, h.time));
    EXPECT_EQ(h.transaction.action_count(), 1u);
  }
}

TEST(ControlledStartup, InvalidPreconditionsCannotProduceCommands) {
  for (const auto & bad : {"version", "echo", "owner", "teach", "replay", "fault", "disabled", "partial", "stale", "velocity", "nan"}) {
    SCOPED_TRACE(bad); Harness h;
    std::string version = "S-V1.9-1"; bool echo = true;
    if (std::string(bad) == "version") version = "unknown";
    if (std::string(bad) == "echo") echo = false;
    if (std::string(bad) == "owner") h.identity.owner.clear();
    if (std::string(bad) == "teach") h.sample.status->teach_status = 1;
    if (std::string(bad) == "replay") h.sample.status->teach_status = 3;
    if (std::string(bad) == "fault") h.sample.status->arm_status = 1;
    if (std::string(bad) == "disabled") h.sample.enabled.fill(false);
    if (std::string(bad) == "partial") h.sample.enabled[2] = false;
    if (std::string(bad) == "stale") h.sample.motor_age[1] = .2;
    if (std::string(bad) == "velocity") h.sample.velocity[1] = .01;
    if (std::string(bad) == "nan") (*h.sample.position)[2] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(h.transaction.prepare(h.identity, version, h.sample, h.time, echo), std::exception);
    EXPECT_EQ(h.transaction.action_count(), 0u);
  }
}

TEST(ControlledStartup, NominalTargetCannotBeOffsetOrReplacedAfterFreezing) {
  Harness h; h.prepared();
  EXPECT_THROW(h.transaction.freeze(h.identity, h.output, h.sample, h.time), std::runtime_error);
  for (bool offset : {false, true}) {
    Harness other;
    other.transaction.prepare(other.identity, "S-V1.9-0", other.sample, other.time, true);
    for (int i = 0; i < 105; ++i) other.tick();
    if (offset) other.output.gravity_offset[0] = .001; else other.output.position[0] += .001;
    EXPECT_THROW(other.transaction.freeze(other.identity, other.output, other.sample, other.time), std::invalid_argument);
    EXPECT_EQ(other.transaction.action_count(), 0u);
  }
}

TEST(ControlledStartup, BoundedGravityOffsetPreservesMeasuredNominalTarget) {
  Harness h;
  h.transaction.prepare(h.identity, "S-V1.9-1", h.sample, h.time, true);
  for (int i = 0; i < 105; ++i) h.tick();
  h.output.position[1] += .025;
  h.output.gravity_offset[1] = .025;
  EXPECT_NO_THROW(h.transaction.freeze(h.identity, h.output, h.sample, h.time));
  auto standby = h.transaction.activate(h.identity, h.sample, h.time); ASSERT_TRUE(standby);
  h.confirm(*standby);
  const auto seed = h.tick(); ASSERT_TRUE(seed);
  const auto expected = encode_mit_command(h.output);
  for (size_t i = 0; i < 6; ++i) EXPECT_EQ(seed->frames[i].data, expected[i].data);
}

TEST(ControlledStartup, PreparedProposalExpiresWithoutAnyActuatorCommand) {
  Harness h; h.prepared();
  for (int i = 0; i < 205; ++i) h.tick();
  EXPECT_EQ(h.transaction.phase(), Phase::Cancelled);
  EXPECT_THROW(h.transaction.activate(h.identity, h.sample, h.time), std::runtime_error);
  EXPECT_TRUE(h.sent.empty());
}

TEST(ControlledStartup, ForeignWriterInvalidatesPreparationAndAcceptedHold) {
  for (bool active : {false, true}) {
    Harness h; if (active) h.holding(); else h.prepared();
    h.transaction.echo(encode_mode_ctrl(1, 6, 50, 0xAD), false, h.time);
    EXPECT_EQ(h.transaction.phase(), active ? Phase::Uncertain : Phase::Cancelled);
    EXPECT_FALSE(h.tick()); EXPECT_FALSE(h.transaction.controlled_hold_confirmed());
  }
}

TEST(ControlledStartup, ChangedIdentityCannotActivateOrCancelAnotherOperation) {
  Harness h; h.prepared(); auto wrong = h.identity; wrong.owner = "other";
  EXPECT_THROW(h.transaction.activate(wrong, h.sample, h.time), std::invalid_argument);
  EXPECT_THROW(h.transaction.cancel(wrong), std::invalid_argument);
  wrong = h.identity; wrong.configuration = "changed";
  EXPECT_THROW(h.transaction.activate(wrong, h.sample, h.time), std::invalid_argument);
  EXPECT_EQ(h.transaction.phase(), Phase::Prepared); EXPECT_TRUE(h.sent.empty());
}

TEST(ControlledStartup, ObservedOwnershipOrConfigurationChangeInvalidatesTheTransaction) {
  for (bool active : {false, true}) {
    Harness h; if (active) h.holding(); else h.prepared();
    auto changed = h.identity; changed.configuration = "new-live-configuration";
    EXPECT_THROW(h.transaction.observe(changed, h.sample, h.time), std::invalid_argument);
    EXPECT_EQ(h.transaction.phase(), active ? Phase::Uncertain : Phase::Cancelled);
    EXPECT_FALSE(h.tick());
  }
}

TEST(ControlledStartup, PartialFirstTargetNeverLeadsToCanModeOrRetry) {
  for (size_t accepted = 0; accepted < 6; ++accepted) {
    Harness h; h.prepared(); h.confirm(*h.transaction.activate(h.identity, h.sample, h.time));
    auto seed = h.tick(false); ASSERT_TRUE(seed); ASSERT_EQ(seed->kind, Kind::Seed);
    h.transaction.submitted(seed->serial, accepted);
    EXPECT_EQ(h.transaction.phase(), Phase::Uncertain);
    EXPECT_FALSE(h.tick()); EXPECT_FALSE(h.transaction.activate(h.identity, h.sample, h.time));
    EXPECT_EQ(h.transaction.action_count(), 2u);
  }
}

TEST(ControlledStartup, OldOrIncompleteEchoCannotConfirmFirstTarget) {
  for (bool old : {false, true}) {
    Harness h; h.prepared(); h.confirm(*h.transaction.activate(h.identity, h.sample, h.time));
    auto seed = h.tick(false); ASSERT_TRUE(seed);
    h.transaction.submitted(seed->serial, 6);
    for (size_t i = 0; i < (old ? 6u : 5u); ++i) h.transaction.echo(seed->frames[i], true, old ? h.time - .01 : h.time);
    for (int i = 0; i < 7; ++i) EXPECT_FALSE(h.tick());
    EXPECT_EQ(h.transaction.phase(), Phase::Uncertain); EXPECT_EQ(h.transaction.action_count(), 2u);
  }
}

TEST(ControlledStartup, StatusMustBeNewerThanModeRequest) {
  Harness h; h.prepared(); h.sample.status->ctrl_mode = 0;
  h.confirm(*h.transaction.activate(h.identity, h.sample, h.time));
  h.sample.age[4] = .02;
  for (int i = 0; i < 3; ++i) EXPECT_FALSE(h.tick());
  h.sample.age[4] = .001;
  EXPECT_EQ(h.tick()->kind, Kind::Seed);
}

TEST(ControlledStartup, CancelBeforeAcceptanceDoesNotClaimControlledHold) {
  for (int phase = 0; phase < 3; ++phase) {
    Harness h; h.prepared();
    if (phase > 0) h.confirm(*h.transaction.activate(h.identity, h.sample, h.time));
    if (phase > 1) h.tick();
    h.transaction.cancel(h.identity);
    EXPECT_EQ(h.transaction.phase(), phase == 0 ? Phase::Cancelled : Phase::Uncertain);
    EXPECT_FALSE(h.transaction.controlled_hold_confirmed()); EXPECT_FALSE(h.tick());
  }
}

TEST(ControlledStartup, CancelAcceptedHoldRetainsSameTargetAndCannotCommit) {
  Harness h; h.holding(); h.transaction.cancel(h.identity);
  EXPECT_EQ(h.transaction.phase(), Phase::HeldCancelled);
  for (int i = 0; i < 5; ++i) {
    auto action = h.tick(); ASSERT_TRUE(action); EXPECT_EQ(action->kind, Kind::Retain);
    same_frames(action->frames, h.sent[1].frames);
  }
  EXPECT_THROW(h.transaction.commit(h.identity, h.sample, h.time), std::runtime_error);
}

TEST(ControlledStartup, LostOrMovingFeedbackLatchesFailureWithoutFurtherCommands) {
  for (const auto & bad : {"gap", "motor", "move", "mode"}) {
    SCOPED_TRACE(bad); Harness h; h.holding();
    if (std::string(bad) == "gap") h.time += .1;
    if (std::string(bad) == "motor") h.sample.motor_age[4] = .1;
    if (std::string(bad) == "move") (*h.sample.position)[4] += .003;
    if (std::string(bad) == "mode") h.sample.status->ctrl_mode = 2;
    if (std::string(bad) == "mode") EXPECT_FALSE(h.tick()); else EXPECT_THROW(h.tick(), std::runtime_error);
    EXPECT_EQ(h.transaction.phase(), Phase::Uncertain); EXPECT_FALSE(h.tick());
    EXPECT_FALSE(h.transaction.controlled_hold_confirmed());
  }
}

TEST(ControlledStartup, CommitRequiresConfirmedCurrentHoldAndFullVerificationInterval) {
  Harness h; h.holding();
  EXPECT_THROW(h.transaction.commit(h.identity, h.sample, h.time), std::runtime_error);
  while (h.transaction.phase() == Phase::Holding) h.tick();
  auto pending = h.tick(false); ASSERT_TRUE(pending);
  EXPECT_THROW(h.transaction.commit(h.identity, h.sample, h.time), std::runtime_error);
  h.confirm(*pending); h.transaction.commit(h.identity, h.sample, h.time);
  EXPECT_EQ(h.transaction.phase(), Phase::Committed);
}

}  // namespace
}  // namespace piper_x_driver::detail
