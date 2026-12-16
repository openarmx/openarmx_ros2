// Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
//
// Copyright (c) 2026 Tianjin Oribot Intelligent Robot Co., Ltd.
// https://www.openarmx.com

#include "openarmx_hardware/can_bus_scheduler.hpp"

#include <algorithm>
#include <cerrno>
#include <stdexcept>
#include <utility>

namespace openarmx_hardware {

namespace {

BusBudgetConfig default_budget_for(bool can_fd) noexcept {
  BusBudgetConfig cfg;
  cfg.nominal_tick_us = 4000;
  cfg.can2_frame_us = 150;
  cfg.canfd_frame_us = 65;
  cfg.max_tail_frames_per_tick = can_fd ? 4U : 1U;
  cfg.max_bus_load_percent = 65.0;
  return cfg;
}

}  // namespace

CanBusChannel::CanBusChannel(
    std::string can_interface, bool can_fd, BusBudgetConfig budget)
    : can_interface_(std::move(can_interface)),
      can_fd_(can_fd),
      budget_(budget) {
  if (budget_.nominal_tick_us == 0) {
    budget_.nominal_tick_us = 4000;
  }
  if (budget_.max_tail_frames_per_tick == 0) {
    budget_.max_tail_frames_per_tick = can_fd_ ? 4U : 1U;
  }
  receive_epoch_.reset();
  openarmx_ = std::make_unique<openarmx::can::socket::OpenArmX>(
      can_interface_, can_fd_);
}

bool CanBusChannel::is_can_id_registered_locked(uint32_t can_id) const noexcept {
  if (arm_registered_) {
    for (uint32_t id : arm_can_ids_) {
      if (id == can_id) return true;
    }
  }
  for (const auto& slot : ee_slots_) {
    if (slot.active && slot.send_can_id == can_id) return true;
  }
  return false;
}

std::size_t CanBusChannel::active_ee_count_locked() const noexcept {
  std::size_t count = 0;
  for (const auto& slot : ee_slots_) {
    if (slot.active) ++count;
  }
  return count;
}

void CanBusChannel::register_arm(
    const std::vector<openarmx::oribot_motor::MotorType>& motor_types,
    const std::vector<uint32_t>& send_can_ids,
    const std::vector<uint32_t>& recv_can_ids) {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  if (arm_registered_) {
    throw std::runtime_error(
        "CanBusChannel[" + can_interface_ + "]: Layer-1 arm is already registered");
  }
  for (uint32_t id : send_can_ids) {
    if (is_can_id_registered_locked(id)) {
      throw std::invalid_argument(
          "CanBusChannel[" + can_interface_ + "]: arm CAN ID " +
          std::to_string(id) + " collides with an existing device");
    }
  }
  openarmx_->init_arm_motors(motor_types, send_can_ids, recv_can_ids);
  arm_can_ids_ = send_can_ids;
  arm_registered_ = true;
}

bool CanBusChannel::has_arm() const noexcept {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  return arm_registered_;
}

void CanBusChannel::unregister_arm() noexcept {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  arm_registered_ = false;
  arm_can_ids_.clear();
}

EndEffectorSlotHandle CanBusChannel::register_end_effector(
    const std::string& client_name,
    openarmx::oribot_motor::MotorType motor_type,
    uint32_t send_can_id,
    uint32_t recv_can_id,
    uint32_t bus_divider,
    EndEffectorTransport transport) {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  if (is_can_id_registered_locked(send_can_id)) {
    throw std::invalid_argument(
        "CanBusChannel[" + can_interface_ + "]: end-effector '" + client_name +
        "' CAN ID " + std::to_string(send_can_id) +
        " collides with an already registered motor");
  }

  const uint32_t clamped_divider = std::clamp<uint32_t>(bus_divider, 1U, 50U);

  auto& gripper_collection = openarmx_->get_gripper();
  openarmx::oribot_motor::Motor* motor = gripper_collection.get_motor(send_can_id);
  openarmx::oribot_motor::OribotCANDevice* device =
      gripper_collection.get_device(send_can_id);
  if (motor == nullptr || device == nullptr) {
    gripper_collection.init_motor_device(
        motor_type, send_can_id, recv_can_id, can_fd_);
    motor = gripper_collection.get_motor(send_can_id);
    device = gripper_collection.get_device(send_can_id);
    if (motor == nullptr || device == nullptr) {
      throw std::runtime_error(
          "CanBusChannel[" + can_interface_ + "]: failed to create end-effector motor ID " +
          std::to_string(send_can_id));
    }
    openarmx_->get_master_can_device_collection().add_device(
        std::shared_ptr<openarmx::canbus::CANDevice>(
            static_cast<openarmx::canbus::CANDevice*>(device),
            [](openarmx::canbus::CANDevice*) {}));
  }

  const std::size_t phase_offset = active_ee_count_locked();
  const std::size_t slot_id = ee_slots_.size();
  EndEffectorSlot slot;
  slot.slot_id = slot_id;
  slot.client_name = client_name;
  slot.send_can_id = send_can_id;
  slot.bus_divider = clamped_divider;
  slot.transport = transport;
  slot.active = true;
  // Stagger initial due tick across co-bus end-effectors so multi-motor hands
  // naturally spread across successive 250 Hz ticks with zero burst overlap.
  slot.next_due_tick = master_tick_ + 1ULL + static_cast<uint64_t>(phase_offset);
  slot.last_tx_tick = 0;
  slot.motor = motor;
  slot.device = device;
  ee_slots_.push_back(std::move(slot));

  return EndEffectorSlotHandle{slot_id, send_can_id, motor, device};
}

void CanBusChannel::unregister_end_effector(std::size_t slot_id) noexcept {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  if (slot_id < ee_slots_.size()) {
    ee_slots_[slot_id].active = false;
  }
}

bool CanBusChannel::set_ee_bus_divider(
    std::size_t slot_id, uint32_t bus_divider) noexcept {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  if (slot_id >= ee_slots_.size() || !ee_slots_[slot_id].active) {
    return false;
  }
  ee_slots_[slot_id].bus_divider = std::clamp<uint32_t>(bus_divider, 1U, 50U);
  return true;
}

uint32_t CanBusChannel::ee_bus_divider(std::size_t slot_id) const noexcept {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  if (slot_id >= ee_slots_.size() || !ee_slots_[slot_id].active) {
    return 0;
  }
  return ee_slots_[slot_id].bus_divider;
}

void CanBusChannel::set_max_tail_frames_per_tick(uint32_t max_frames) noexcept {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  budget_.max_tail_frames_per_tick = std::max<uint32_t>(1U, max_frames);
}

openarmx::oribot_motor::Motor* CanBusChannel::peek_ee_motor_locked(
    uint32_t send_can_id) const noexcept {
  for (const auto& slot : ee_slots_) {
    if (slot.active && slot.send_can_id == send_can_id) {
      return slot.motor;
    }
  }
  return nullptr;
}

openarmx::canbus::ReceiveBatchResult CanBusChannel::drain_rx_bounded(
    int first_wait_us, std::size_t max_frames, int budget_us) {
  auto result = openarmx_->recv_bounded(
      first_wait_us, max_frames, budget_us, receive_epoch_);
  last_rx_drain_tick_ = master_tick_;
  return result;
}

openarmx::canbus::ReceiveBatchResult CanBusChannel::drain_rx_for_ee(
    int standalone_wait_us, std::size_t max_frames, int budget_us) {
  if (!arm_registered_) {
    return drain_rx_bounded(standalone_wait_us, max_frames, budget_us);
  }
  // On a shared bus, never stall the 250 Hz control cycle waiting for RX in the
  // gripper's read() callback: perform a 0-us nonblocking drain so frames are
  // always up-to-date regardless of hardware read() ordering.
  return drain_rx_bounded(0, max_frames, budget_us);
}

double CanBusChannel::estimate_load_percent(
    uint32_t total_tx_frames, bool can_fd, const BusBudgetConfig& budget) noexcept {
  const double frame_us = static_cast<double>(
      can_fd ? budget.canfd_frame_us : budget.can2_frame_us);
  const double tick_us = static_cast<double>(
      budget.nominal_tick_us > 0 ? budget.nominal_tick_us : 4000U);
  // Each ORIBOT command produces 1 TX frame + 1 Type-2 RX reply frame = 2 wire frames.
  const double wire_us = static_cast<double>(total_tx_frames) * 2.0 * frame_us;
  return (wire_us / tick_us) * 100.0;
}

void CanBusChannel::update_current_tick_load_locked() noexcept {
  const uint32_t total = arm_tx_this_tick_ + ee_tx_this_tick_;
  const double load = estimate_load_percent(total, can_fd_, budget_);
  stats_.last_tick_arm_frames = arm_tx_this_tick_;
  stats_.last_tick_ee_frames = ee_tx_this_tick_;
  stats_.last_estimated_load_pct = load;
  if (total > stats_.peak_tick_total_frames) {
    stats_.peak_tick_total_frames = total;
  }
  if (load > stats_.peak_estimated_load_pct) {
    stats_.peak_estimated_load_pct = load;
  }
}

void CanBusChannel::finalize_previous_tick_locked() noexcept {
  if (master_tick_ > 0) {
    update_current_tick_load_locked();
  }
}

uint64_t CanBusChannel::begin_arm_tick(uint64_t /*now_ns*/) noexcept {
  finalize_previous_tick_locked();
  ++master_tick_;
  stats_.master_ticks = master_tick_;
  arm_tx_this_tick_ = 0;
  ee_tx_this_tick_ = 0;
  arm_tx_failed_this_tick_ = false;
  return master_tick_;
}

bool CanBusChannel::try_send_arm_frame(
    openarmx::oribot_motor::OribotCANDevice* device,
    const openarmx::oribot_motor::CANPacket& packet,
    int* out_errno) noexcept {
  if (device == nullptr) {
    if (out_errno) *out_errno = EINVAL;
    arm_tx_failed_this_tick_ = true;
    ++stats_.tx_errors;
    return false;
  }
  const auto frame = device->create_can_frame(packet.send_can_id, packet.data);
  errno = 0;
  if (socket().try_write_can_frame(frame)) {
    ++arm_tx_this_tick_;
    ++stats_.arm_tx_frames;
    update_current_tick_load_locked();
    return true;
  }
  if (out_errno) *out_errno = errno;
  arm_tx_failed_this_tick_ = true;
  ++stats_.tx_errors;
  return false;
}

void CanBusChannel::mark_arm_tx_fault() noexcept {
  arm_tx_failed_this_tick_ = true;
}

SlotDecision CanBusChannel::request_ee_tx_slot(
    std::size_t slot_id, uint64_t now_ns) noexcept {
  if (slot_id >= ee_slots_.size() || !ee_slots_[slot_id].active) {
    return SlotDecision::InvalidSlot;
  }

  // If no Layer-1 arm drives the master tick (standalone gripper mode),
  // advance the master tick on the first EE request of each new timestamp.
  if (!arm_registered_) {
    if (master_tick_ == 0 || now_ns == 0 || now_ns != last_standalone_tick_ns_) {
      finalize_previous_tick_locked();
      ++master_tick_;
      stats_.master_ticks = master_tick_;
      arm_tx_this_tick_ = 0;
      ee_tx_this_tick_ = 0;
      arm_tx_failed_this_tick_ = false;
      last_standalone_tick_ns_ = now_ns;
    }
  } else {
    // Shared bus: if arm hasn't started its first tick yet, wait cleanly.
    if (master_tick_ == 0) {
      return SlotDecision::NotDue;
    }
    if (arm_tx_failed_this_tick_) {
      ++stats_.ee_deferred_arm_fault;
      return SlotDecision::DeferredArmFault;
    }
  }

  auto& slot = ee_slots_[slot_id];

  // Already transmitted on this exact tick.
  if (slot.last_tx_tick == master_tick_) {
    return SlotDecision::NotDue;
  }

  // Not yet due according to bus_divider.
  if (master_tick_ < slot.next_due_tick) {
    return SlotDecision::NotDue;
  }

  // Enforce strict per-tick Layer-2 tail-slot frame ceiling so aggregate bus
  // load never crosses the 60-65% red line even with multi-motor hands.
  if (ee_tx_this_tick_ >= budget_.max_tail_frames_per_tick) {
    ++stats_.ee_deferred_quota;
    return SlotDecision::DeferredQuotaFull;
  }

  // Round-robin fairness when multiple Layer-2 clients are simultaneously due
  // on the same tick: only grant if this slot is the highest-priority due slot
  // starting from rr_cursor_.
  if (active_ee_count_locked() > 1 && !ee_slots_.empty()) {
    const std::size_t n = ee_slots_.size();
    std::size_t chosen = n;
    for (std::size_t offset = 0; offset < n; ++offset) {
      const std::size_t idx = (rr_cursor_ + offset) % n;
      const auto& cand = ee_slots_[idx];
      if (cand.active && cand.last_tx_tick != master_tick_ &&
          master_tick_ >= cand.next_due_tick) {
        chosen = idx;
        break;
      }
    }
    if (chosen != slot_id) {
      ++stats_.ee_deferred_quota;
      return SlotDecision::DeferredQuotaFull;
    }
    rr_cursor_ = (chosen + 1) % n;
  }

  // Grant tail slot and schedule next due tick cleanly.
  ++ee_tx_this_tick_;
  slot.last_tx_tick = master_tick_;
  slot.next_due_tick = master_tick_ + static_cast<uint64_t>(slot.bus_divider);
  update_current_tick_load_locked();
  return SlotDecision::Allowed;
}

bool CanBusChannel::try_send_ee_frame(
    std::size_t slot_id,
    const openarmx::oribot_motor::CANPacket& packet,
    int* out_errno) noexcept {
  if (slot_id >= ee_slots_.size() || !ee_slots_[slot_id].active ||
      ee_slots_[slot_id].device == nullptr) {
    if (out_errno) *out_errno = EINVAL;
    ++stats_.tx_errors;
    return false;
  }
  const auto frame = ee_slots_[slot_id].device->create_can_frame(
      packet.send_can_id, packet.data);
  errno = 0;
  if (socket().try_write_can_frame(frame)) {
    ++stats_.ee_tx_frames;
    return true;
  }
  if (out_errno) *out_errno = errno;
  ++stats_.tx_errors;
  return false;
}

bool CanBusChannel::send_blocking_frame(
    openarmx::oribot_motor::OribotCANDevice* device,
    const openarmx::oribot_motor::CANPacket& packet) noexcept {
  if (device == nullptr) return false;
  const auto frame = device->create_can_frame(packet.send_can_id, packet.data);
  return socket().write_can_frame(frame);
}

bool CanBusChannel::refresh_motor(
    openarmx::oribot_motor::Motor* motor,
    openarmx::oribot_motor::OribotCANDevice* device) noexcept {
  if (motor == nullptr || device == nullptr) return false;
  const auto pkt =
      openarmx::oribot_motor::CanPacketEncoder::create_state_request_command(*motor);
  return send_blocking_frame(device, pkt);
}

bool CanBusChannel::disable_motor(
    openarmx::oribot_motor::Motor* motor,
    openarmx::oribot_motor::OribotCANDevice* device) noexcept {
  if (motor == nullptr || device == nullptr) return false;
  const auto pkt =
      openarmx::oribot_motor::CanPacketEncoder::create_disable_command(*motor);
  return send_blocking_frame(device, pkt);
}

BusStats CanBusChannel::stats() const noexcept {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  return stats_;
}

// ============================================================================
// CanBusScheduler (process-wide CAN interface registry)
// ============================================================================

CanBusScheduler& CanBusScheduler::instance() {
  static CanBusScheduler scheduler;
  return scheduler;
}

std::shared_ptr<CanBusChannel> CanBusScheduler::acquire(
    const std::string& can_interface, bool can_fd) {
  return acquire(can_interface, can_fd, default_budget_for(can_fd));
}

std::shared_ptr<CanBusChannel> CanBusScheduler::acquire(
    const std::string& can_interface, bool can_fd, const BusBudgetConfig& budget) {
  if (can_interface.empty()) {
    throw std::invalid_argument("CanBusScheduler: can_interface must not be empty");
  }
  std::lock_guard<std::mutex> lock(registry_mutex_);
  auto it = channels_.find(can_interface);
  if (it != channels_.end()) {
    if (auto existing = it->second.lock()) {
      if (existing->can_fd() != can_fd) {
        throw std::invalid_argument(
            "CanBusScheduler[" + can_interface + "]: CAN-FD mode mismatch "
            "(active=" + std::string(existing->can_fd() ? "true" : "false") +
            ", requested=" + std::string(can_fd ? "true" : "false") +
            "); CAN 2.0 and CAN FD devices cannot mix on one physical bus");
      }
      return existing;
    }
    channels_.erase(it);
  }
  auto channel = std::make_shared<CanBusChannel>(can_interface, can_fd, budget);
  channels_[can_interface] = channel;
  return channel;
}

std::shared_ptr<CanBusChannel> CanBusScheduler::find(
    const std::string& can_interface) const {
  std::lock_guard<std::mutex> lock(registry_mutex_);
  auto it = channels_.find(can_interface);
  if (it == channels_.end()) return nullptr;
  return it->second.lock();
}

std::size_t CanBusScheduler::active_channel_count() const {
  std::lock_guard<std::mutex> lock(registry_mutex_);
  std::size_t count = 0;
  for (const auto& kv : channels_) {
    if (!kv.second.expired()) ++count;
  }
  return count;
}

void CanBusScheduler::prune_expired() {
  std::lock_guard<std::mutex> lock(registry_mutex_);
  for (auto it = channels_.begin(); it != channels_.end();) {
    if (it->second.expired()) {
      it = channels_.erase(it);
    } else {
      ++it;
    }
  }
}

}  // namespace openarmx_hardware
