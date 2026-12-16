#pragma once

#include <cstddef>
#include <cstdint>

namespace openarmx_hardware {
enum class StartupObservation { Waiting, Ready, Fault };

// A new frame count alone cannot date an old queued packet. Require its
// conservative ingress bound to follow this attempt's empty-queue boundary.
inline bool fresh_startup_state(uint64_t sequence, uint64_t before_sequence,
                                uint64_t received_ns, uint64_t not_before_ns,
                                uint64_t now_ns, uint64_t max_age_ns) noexcept {
  return sequence > before_sequence && not_before_ns > 0 && received_ns > 0 &&
    received_ns >= not_before_ns && now_ns >= received_ns && max_age_ns > 0 &&
    now_ns - received_ns <= max_age_ns;
}

// Transport and clock callbacks keep the actual startup ordering testable
// without a CAN interface. Enable is attempted once; runtime reset is never
// retried here. The caller must compare fresh state sequences, not cached flags.
template <class Enable, class Hold, class Poll, class Observe, class Pending,
          class Pause>
const char * startup_handshake(std::size_t count, Enable enable, Hold hold,
                              Poll poll, Observe observe, Pending pending,
                              Pause pause) {
  if (count == 0) return "no motors configured";
  for (std::size_t i = 0; i < count; ++i) {
    if (!pending()) return "fresh Motor-state confirmation timed out";
    if (!enable(i)) return "enable transmission failed";
  }
  do {
    for (std::size_t i = 0; i < count; ++i) {
      if (!pending()) return "fresh Motor-state confirmation timed out";
      if (!hold(i)) return "startup hold transmission failed";
    }
    poll();
    bool ready = true;
    for (std::size_t i = 0; i < count; ++i) {
      const auto state = observe(i);
      if (state == StartupObservation::Fault) return "motor fault after enable";
      ready = ready && state == StartupObservation::Ready;
    }
    // A delayed poll/observer must not turn an expired attempt into success.
    if (!pending()) return "fresh Motor-state confirmation timed out";
    if (ready) return nullptr;
    pause();
  } while (pending());
  return "fresh Motor-state confirmation timed out";
}
}  // namespace openarmx_hardware
