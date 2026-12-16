#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
namespace openarmx_control_core {
using Seven = std::array<double, 7>;
enum class GuardState : uint8_t {
  Disabled = 0,
  Normal = 1,
  Pending = 2,
  Stopping = 3,
  Hold = 4,
  Recovery = 5,
  Ready = 6,
  Locked = 7
};
enum class GuardReason : uint8_t {
  None = 0,
  Overload = 1,
  Feedback = 2,
  MotorFault = 3,
  StopTimeout = 4,
  Coordinator = 5,
  JointLimit = 6,
  LinkedArm = 7,
  InvalidReference = 8
};
struct GuardConfig {
  bool enabled{false};
  Seven limit{120, 120, 60, 60, 14, 14, 14};
  double trip{.90}, release{.85}, trip_s{.10}, release_s{1.}, feedback_s{.05},
      stopped_velocity{.02}, stop_s{1.}, heartbeat_s{1.};
  void validate() const {
    const Seven peak{120, 120, 60, 60, 14, 14, 14};
    for (size_t i = 0; i < 7; ++i)
      if (!std::isfinite(limit[i]) || limit[i] <= 0 || limit[i] > peak[i])
        throw std::invalid_argument("invalid torque reference");
    for (double v : {trip, release, trip_s, release_s, feedback_s,
                     stopped_velocity, stop_s, heartbeat_s})
      if (!std::isfinite(v) || v <= 0)
        throw std::invalid_argument("invalid guard parameter");
    if (trip > 1 || release >= trip || feedback_s > .5 || trip_s > 10 ||
        release_s > 60 || stop_s > 10 || heartbeat_s > 10)
      throw std::invalid_argument("guard parameter outside range");
  }
};
struct GuardSample {
  Seven q{}, dq{}, tau{};
  std::array<uint64_t, 7> sequence{};
  std::array<double, 7> received{};
  std::array<bool, 7> running{}, fault{};
};
class TorqueGuard {
public:
  static constexpr size_t kVelocityWindow = 32;
  // Read-only explanation of the same predicate used for recovery. A missing
  // history is distinct from an observed moving joint.
  struct StopObservation {
    size_t samples{0};
    double duration_s{0}, median_abs_velocity{0}, position_range{0};
    bool history_ready{false}, stopped{false};
  };
  std::array<StopObservation, 7> stop_observations() const {
    std::array<StopObservation, 7> result{};
    for (size_t i = 0; i < result.size(); ++i)
      result[i] = stop_observation(i);
    return result;
  }
  GuardConfig config;
  GuardState state{GuardState::Disabled};
  GuardReason reason{GuardReason::None};
  uint64_t event{0};
  int joint{-1};
  double triggered{0}, trip_torque{0}, recovery_elapsed{0};
  bool cleanup{false}, physically_ready{false};
  bool measured_stopped{false};
  void reset(double now) {
    config.validate();
    state = config.enabled ? GuardState::Normal : GuardState::Disabled;
    reason = GuardReason::None;
    event = 0;
    joint = -1;
    cleanup = false;
    physically_ready = false;
    measured_stopped = false;
    last_now_ = now;
    heartbeat_ = now;
    pending_.fill(-1);
    recovery_since_ = -1;
    last_sequences_.fill(0);
    recovery_sequences_.fill(0);
    last_received_.fill(0);
    velocity_count_.fill(0);
    velocity_head_.fill(0);
    velocity_time_ = {};
    velocity_history_ = {};
    position_history_ = {};
  }
  bool blocked() const {
    return state >= GuardState::Stopping && state != GuardState::Ready;
  }
  void heartbeat(double now) {
    if (std::isfinite(now) && now >= heartbeat_)
      heartbeat_ = now;
  }
  void stop(double now, GuardReason why, int j = -1, double torque = 0) {
    if (!config.enabled || blocked())
      return;
    ++event;
    state = GuardState::Stopping;
    reason = why;
    joint = j;
    trip_torque = torque;
    triggered = now;
    cleanup = false;
    physically_ready = false;
    recovery_since_ = -1;
    recovery_elapsed = 0;
  }
  void lock(double now, GuardReason why, int j = -1, double torque = 0) {
    // Preserve the first nonrecoverable cause across later feedback or
    // coordinator failures. A new runtime instance is needed to clear it.
    if (!config.enabled || state == GuardState::Locked)
      return;
    if (!blocked())
      stop(now, why, j, torque);
    else if (j >= 0) {
      joint = j;
      trip_torque = torque;
    }
    state = GuardState::Locked;
    reason = why;
    physically_ready = false;
    recovery_since_ = -1;
    recovery_elapsed = 0;
  }
  bool acknowledge(uint64_t id) {
    if (id != event || !blocked() || state == GuardState::Locked)
      return false;
    cleanup = true;
    return true;
  }
  bool release(uint64_t id) {
    if (id != event || state != GuardState::Recovery || !cleanup ||
        !physically_ready)
      return false;
    state = GuardState::Ready;
    pending_.fill(-1);
    return true;
  }
  void update(const GuardSample &s, double now, bool reference_done) {
    if (!config.enabled)
      return;
    if (!std::isfinite(now) || now < last_now_) {
      lock(last_now_, GuardReason::Feedback);
      return;
    }
    last_now_ = now;
    bool advanced = true, stopped = reference_done, low = true;
    for (size_t i = 0; i < 7; ++i) {
      if (s.fault[i] || !s.running[i]) {
        lock(now, GuardReason::MotorFault, i,
             std::isfinite(s.tau[i]) ? s.tau[i] : 0);
        return;
      }
      if (!std::isfinite(s.q[i]) || !std::isfinite(s.dq[i]) ||
          !std::isfinite(s.tau[i]) || !s.sequence[i] ||
          !std::isfinite(s.received[i]) || now < s.received[i] ||
          now - s.received[i] > config.feedback_s) {
        lock(now, GuardReason::Feedback);
        return;
      }
      if (s.sequence[i] < last_sequences_[i] ||
          s.received[i] < last_received_[i]) {
        lock(now, GuardReason::Feedback);
        return;
      }
      last_received_[i] = s.received[i];
      const auto latest_index = (velocity_head_[i] + kVelocityWindow - 1) % kVelocityWindow;
      if (s.sequence[i] > last_sequences_[i] &&
          (!velocity_count_[i] || s.received[i] - velocity_time_[i][latest_index] >= .004 - 1e-9)) {
        velocity_history_[i][velocity_head_[i]] = std::abs(s.dq[i]);
        position_history_[i][velocity_head_[i]] = s.q[i];
        velocity_time_[i][velocity_head_[i]] = s.received[i];
        velocity_head_[i] = (velocity_head_[i] + 1) % kVelocityWindow;
        velocity_count_[i] = std::min(kVelocityWindow, velocity_count_[i] + 1);
      }
      advanced = advanced && s.sequence[i] > recovery_sequences_[i];
      stopped = stopped && velocity_is_stopped(i);
      low = low && std::abs(s.tau[i]) < config.limit[i] * config.release;
    }
    if (now - heartbeat_ > config.heartbeat_s) {
      lock(now, GuardReason::Coordinator);
      return;
    }
    if (state == GuardState::Locked)
      return;
    measured_stopped = stopped;
    if (!blocked()) {
      bool pending = false;
      for (size_t i = 0; i < 7; ++i) {
        if (s.sequence[i] == last_sequences_[i]) {
          pending = pending || pending_[i] >= 0;
          continue;
        }
        last_sequences_[i] = s.sequence[i];
        if (std::abs(s.tau[i]) >= config.limit[i] * config.trip) {
          if (pending_[i] < 0)
            pending_[i] = s.received[i];
          pending = true;
          if (s.received[i] - pending_[i] + 1e-12 >= config.trip_s) {
            stop(now, GuardReason::Overload, i, s.tau[i]);
            return;
          }
        } else
          pending_[i] = -1;
      }
      state = pending ? GuardState::Pending
                      : (state == GuardState::Ready ? GuardState::Ready
                                                    : GuardState::Normal);
      return;
    }
    if (state == GuardState::Stopping) {
      if (stopped)
        state = GuardState::Hold;
      else if (now - triggered > config.stop_s) {
        lock(now, GuardReason::StopTimeout);
        return;
      }
    }
    if (!low || !stopped) {
      recovery_since_ = -1;
      recovery_elapsed = 0;
      physically_ready = false;
      recovery_sequences_ = s.sequence;
      if (state != GuardState::Stopping)
        state = GuardState::Hold;
    } else if (advanced && state != GuardState::Stopping) {
      if (recovery_since_ < 0)
        recovery_since_ = now;
      recovery_elapsed = now - recovery_since_;
      state = GuardState::Recovery;
      physically_ready = recovery_elapsed + 1e-12 >= config.release_s;
      recovery_sequences_ = s.sequence;
    }
    last_sequences_ = s.sequence;
  }

private:
  bool velocity_is_stopped(size_t joint_index) const {
    return stop_observation(joint_index).stopped;
  }
  StopObservation stop_observation(size_t joint_index) const {
    StopObservation result;
    const auto count = velocity_count_[joint_index];
    result.samples = count;
    if (count == 0)
      return result;
    std::array<double, kVelocityWindow> values{};
    for (size_t i = 0; i < count; ++i)
      values[i] = velocity_history_[joint_index][i];
    std::sort(values.begin(), values.begin() + count);
    result.median_abs_velocity = count % 2
        ? values[count / 2]
        : .5 * (values[count / 2 - 1] + values[count / 2]);
    double oldest = velocity_time_[joint_index][0];
    for (size_t i = 1; i < count; ++i)
      oldest = std::min(oldest, velocity_time_[joint_index][i]);
    const double newest = *std::max_element(
        velocity_time_[joint_index].begin(),
        velocity_time_[joint_index].begin() + count);
    const auto range = std::minmax_element(position_history_[joint_index].begin(),
        position_history_[joint_index].begin() + count);
    result.duration_s = newest - oldest;
    result.position_range = *range.second - *range.first;
    result.history_ready = count >= 5 && result.duration_s >= .08;
    result.stopped = result.history_ready &&
        result.median_abs_velocity < config.stopped_velocity &&
        result.position_range < config.stopped_velocity * result.duration_s;
    return result;
  }
  Seven pending_{}, last_received_{};
  std::array<std::array<double, kVelocityWindow>, 7> velocity_history_{};
  std::array<std::array<double, kVelocityWindow>, 7> position_history_{};
  std::array<std::array<double, kVelocityWindow>, 7> velocity_time_{};
  std::array<size_t, 7> velocity_count_{}, velocity_head_{};
  std::array<uint64_t, 7> last_sequences_{}, recovery_sequences_{};
  double last_now_{0}, heartbeat_{0}, recovery_since_{-1};
};
class StopReference {
public:
  // Accept encoder quantisation near a limit, but keep references within it.
  static constexpr double kPositionTolerance = .001;
  Seven q{}, dq{}, ddq{}, lower{}, upper{}, amax{2, 2, 2, 2, 3, 3.5, 3.5},
      vmax{1, 1, 1, 1, 1, 1, 1};
  bool valid{true};
  void reset(const Seven &p, const Seven &v) {
    q = p;
    dq = v;
    ddq.fill(0);
    valid = true;
    for (size_t i = 0; i < 7; ++i)
      if (!std::isfinite(q[i]) || !std::isfinite(dq[i]) ||
          q[i] < lower[i] - kPositionTolerance ||
          q[i] > upper[i] + kPositionTolerance || std::abs(dq[i]) > vmax[i] + 1e-9)
        valid = false;
    if (valid)
      for (size_t i = 0; i < 7; ++i) {
        q[i] = std::clamp(q[i], lower[i], upper[i]);
        if ((q[i] == lower[i] && dq[i] < 0 && dq[i] >= -.02) ||
            (q[i] == upper[i] && dq[i] > 0 && dq[i] <= .02))
          dq[i] = 0;
      }
  }
  bool done() const {
    for (double v : dq)
      if (std::abs(v) > 1e-9)
        return false;
    return true;
  }
  void step(double dt) {
    if (!valid || !std::isfinite(dt) || dt <= 0 || dt > .05) {
      valid = false;
      return;
    }
    for (size_t i = 0; i < 7; ++i) {
      const double v = dq[i] - std::clamp(dq[i], -amax[i] * dt, amax[i] * dt);
      const double p = q[i] + .5 * (dq[i] + v) * dt;
      ddq[i] = (v - dq[i]) / dt;
      dq[i] = v;
      if (p < lower[i] || p > upper[i]) {
        q[i] = std::clamp(p, lower[i], upper[i]);
        dq[i] = 0;
        ddq[i] = 0;
        valid = false;
      } else
        q[i] = p;
    }
  }
};
} // namespace openarmx_control_core
