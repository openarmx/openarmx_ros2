// Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
//
// Copyright (c) 2026 Tianjin Oribot Intelligent Robot Co., Ltd.
// https://www.openarmx.com

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <openarmx/can/socket/openarmx.hpp>
#include <openarmx/canbus/receive_epoch.hpp>
#include <openarmx/oribot_motor/oribot_motor_constants.hpp>
#include <openarmx/oribot_motor/oribot_motor_control.hpp>

namespace openarmx_hardware {

enum class EndEffectorTransport : uint8_t {
  SharedCan = 0,
  StandaloneCan = 1,
};

enum class SlotDecision : uint8_t {
  Allowed = 0,
  NotDue = 1,
  DeferredQuotaFull = 2,
  DeferredArmFault = 3,
  InvalidSlot = 4,
};

struct BusBudgetConfig {
  uint32_t nominal_tick_us{4000};         // 250 Hz master bus clock
  uint32_t can2_frame_us{150};            // CAN 2.0B 29-bit 8B @ 1 Mbps
  uint32_t canfd_frame_us{65};            // CAN FD 1M/5M
  uint32_t max_tail_frames_per_tick{1};   // Default 1 on CAN 2.0 (=> 60% load), 4 on CAN FD
  double max_bus_load_percent{65.0};
};

struct BusStats {
  uint64_t master_ticks{0};
  uint64_t arm_tx_frames{0};
  uint64_t ee_tx_frames{0};
  uint64_t ee_deferred_quota{0};
  uint64_t ee_deferred_arm_fault{0};
  uint64_t tx_errors{0};
  uint32_t last_tick_arm_frames{0};
  uint32_t last_tick_ee_frames{0};
  uint32_t peak_tick_total_frames{0};
  double last_estimated_load_pct{0.0};
  double peak_estimated_load_pct{0.0};
};

struct EndEffectorSlotHandle {
  std::size_t slot_id{0};
  uint32_t send_can_id{0};
  openarmx::oribot_motor::Motor* motor{nullptr};
  openarmx::oribot_motor::OribotCANDevice* device{nullptr};
};

/**
 * @brief Process-shared physical CAN bus channel implementing 250 Hz two-layer
 *        time-sliced scheduling:
 *          - Layer 1 (Priority 0): 7-DOF Arm (J1..J7), guaranteed every tick (250 Hz).
 *          - Layer 2 (Tail-Slot Quota): End-effectors (J8 gripper / dexterous hand /
 *            pump), divided and strictly quota-capped per tick so aggregate CAN 2.0
 *            bus load stays <= 60-65% with zero arm interference.
 *
 * Owns the single openarmx::can::socket::OpenArmX (and thus single CANSocket +
 * flock ownership lock + ReceiveEpoch) for one physical CAN interface.
 */
class CanBusChannel {
 public:
  CanBusChannel(std::string can_interface, bool can_fd, BusBudgetConfig budget);
  ~CanBusChannel() = default;

  CanBusChannel(const CanBusChannel&) = delete;
  CanBusChannel& operator=(const CanBusChannel&) = delete;

  const std::string& can_interface() const noexcept { return can_interface_; }
  bool can_fd() const noexcept { return can_fd_; }
  const BusBudgetConfig& budget() const noexcept { return budget_; }

  std::mutex& bus_mutex() noexcept { return bus_mutex_; }
  openarmx::can::socket::OpenArmX& bus() noexcept { return *openarmx_; }
  openarmx::canbus::CANSocket& socket() noexcept {
    return openarmx_->get_master_can_device_collection().get_can_socket();
  }
  openarmx::canbus::ReceiveEpoch& receive_epoch() noexcept { return receive_epoch_; }

  // Layer 1 registration (Arm J1..J7). Caller does not need to pre-lock bus_mutex_.
  void register_arm(
      const std::vector<openarmx::oribot_motor::MotorType>& motor_types,
      const std::vector<uint32_t>& send_can_ids,
      const std::vector<uint32_t>& recv_can_ids);
  bool has_arm() const noexcept;
  void unregister_arm() noexcept;

  // Layer 2 registration (J8 gripper or future multi-motor end-effector).
  // Rejects CAN ID collisions with registered arm or other end-effectors.
  EndEffectorSlotHandle register_end_effector(
      const std::string& client_name,
      openarmx::oribot_motor::MotorType motor_type,
      uint32_t send_can_id,
      uint32_t recv_can_id,
      uint32_t bus_divider,
      EndEffectorTransport transport);
  void unregister_end_effector(std::size_t slot_id) noexcept;
  bool set_ee_bus_divider(std::size_t slot_id, uint32_t bus_divider) noexcept;
  uint32_t ee_bus_divider(std::size_t slot_id) const noexcept;
  void set_max_tail_frames_per_tick(uint32_t max_frames) noexcept;

  // Passive read-only lookup for co-bus end-effector telemetry display (caller MUST hold bus_mutex_).
  openarmx::oribot_motor::Motor* peek_ee_motor_locked(uint32_t send_can_id) const noexcept;

  // Shared RX drain (caller MUST hold bus_mutex_).
  openarmx::canbus::ReceiveBatchResult drain_rx_bounded(
      int first_wait_us, std::size_t max_frames, int budget_us);

  // Nonblocking / bounded helper for Layer 2 read(): drains if standalone or if
  // no arm has drained yet on the current tick (caller MUST hold bus_mutex_).
  openarmx::canbus::ReceiveBatchResult drain_rx_for_ee(
      int standalone_wait_us, std::size_t max_frames, int budget_us);

  // Layer 1 scheduling hooks (caller MUST hold bus_mutex_).
  uint64_t begin_arm_tick(uint64_t now_ns) noexcept;
  bool try_send_arm_frame(
      openarmx::oribot_motor::OribotCANDevice* device,
      const openarmx::oribot_motor::CANPacket& packet,
      int* out_errno = nullptr) noexcept;
  void mark_arm_tx_fault() noexcept;

  // Layer 2 scheduling hooks (caller MUST hold bus_mutex_).
  SlotDecision request_ee_tx_slot(std::size_t slot_id, uint64_t now_ns) noexcept;
  bool try_send_ee_frame(
      std::size_t slot_id,
      const openarmx::oribot_motor::CANPacket& packet,
      int* out_errno = nullptr) noexcept;

  // Single-motor targeted helpers (caller MUST hold bus_mutex_).
  // Never touch other devices sharing this physical CAN bus!
  bool send_blocking_frame(
      openarmx::oribot_motor::OribotCANDevice* device,
      const openarmx::oribot_motor::CANPacket& packet) noexcept;
  bool refresh_motor(
      openarmx::oribot_motor::Motor* motor,
      openarmx::oribot_motor::OribotCANDevice* device) noexcept;
  bool disable_motor(
      openarmx::oribot_motor::Motor* motor,
      openarmx::oribot_motor::OribotCANDevice* device) noexcept;

  // Snapshot of scheduling & bus-load statistics (thread-safe).
  BusStats stats() const noexcept;

  static double estimate_load_percent(
      uint32_t total_tx_frames, bool can_fd, const BusBudgetConfig& budget) noexcept;

 private:
  struct EndEffectorSlot {
    std::size_t slot_id{0};
    std::string client_name;
    uint32_t send_can_id{0};
    uint32_t bus_divider{5};
    EndEffectorTransport transport{EndEffectorTransport::SharedCan};
    bool active{false};
    uint64_t next_due_tick{1};
    uint64_t last_tx_tick{0};
    openarmx::oribot_motor::Motor* motor{nullptr};
    openarmx::oribot_motor::OribotCANDevice* device{nullptr};
  };

  void finalize_previous_tick_locked() noexcept;
  void update_current_tick_load_locked() noexcept;
  bool is_can_id_registered_locked(uint32_t can_id) const noexcept;
  std::size_t active_ee_count_locked() const noexcept;

  std::string can_interface_;
  bool can_fd_{false};
  BusBudgetConfig budget_;

  mutable std::mutex bus_mutex_;
  std::unique_ptr<openarmx::can::socket::OpenArmX> openarmx_;
  openarmx::canbus::ReceiveEpoch receive_epoch_;

  bool arm_registered_{false};
  std::vector<uint32_t> arm_can_ids_;
  std::vector<EndEffectorSlot> ee_slots_;

  // 250 Hz master tick state (guarded by bus_mutex_).
  uint64_t master_tick_{0};
  uint64_t last_standalone_tick_ns_{0};
  uint64_t last_rx_drain_tick_{0};
  uint32_t arm_tx_this_tick_{0};
  uint32_t ee_tx_this_tick_{0};
  bool arm_tx_failed_this_tick_{false};
  std::size_t rr_cursor_{0};

  BusStats stats_{};
};

/**
 * @brief Process-wide registry of CanBusChannel instances keyed by CAN interface.
 *
 * Guarantees at most one CANSocket (and flock lock) per physical CAN interface
 * inside a controller_manager process, enabling ArmHardware and GripperHardware
 * (or future co-bus end-effectors) to safely share a physical CAN line.
 */
class CanBusScheduler {
 public:
  static CanBusScheduler& instance();

  std::shared_ptr<CanBusChannel> acquire(
      const std::string& can_interface, bool can_fd);

  std::shared_ptr<CanBusChannel> acquire(
      const std::string& can_interface, bool can_fd, const BusBudgetConfig& budget);

  std::shared_ptr<CanBusChannel> find(const std::string& can_interface) const;

  std::size_t active_channel_count() const;

  // Clears expired entries (and any stale map keys); safe for unit tests.
  void prune_expired();

 private:
  CanBusScheduler() = default;

  mutable std::mutex registry_mutex_;
  std::unordered_map<std::string, std::weak_ptr<CanBusChannel>> channels_;
};

}  // namespace openarmx_hardware
