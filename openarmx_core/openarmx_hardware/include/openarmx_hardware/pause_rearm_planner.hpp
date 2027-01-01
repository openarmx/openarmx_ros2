// Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
//
// Copyright (c) 2026 Tianjin Oribot Intelligent Robot Co., Ltd.
// https://www.openarmx.com

#pragma once

#include <algorithm>
#include <array>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace openarmx_hardware {

struct ControllerSnapshot {
  std::string name;
  std::string state;  // "active", "inactive", "unconfigured", "finalized"
  std::string type;
  std::vector<std::string> claimed_interfaces;
  std::vector<std::string> required_command_interfaces;
};

struct RearmPlan {
  bool ok{false};
  std::string error;
  std::array<std::string, 2> target_controller{};
  std::array<bool, 2> used_standby_fallback{{false, false}};
  std::vector<std::string> activate_controllers;
  std::vector<std::string> deactivate_controllers;
  std::vector<std::string> active_arm_controllers_before;
};

struct RearmVerification {
  bool ok{false};
  std::string error;
  std::string summary;
};

inline bool interface_belongs_to_joints(const std::string& iface,
                                        const std::vector<std::string>& joints) {
  for (const auto& j : joints) {
    if (!j.empty() && iface.size() > j.size() && iface[j.size()] == '/' &&
        iface.compare(0, j.size(), j) == 0) {
      return true;
    }
  }
  return false;
}

inline bool interface_is_gripper_or_finger(const std::string& iface) {
  return iface.find("finger") != std::string::npos ||
         iface.find("gripper") != std::string::npos;
}

inline bool controller_claims_any_joint(const ControllerSnapshot& ctrl,
                                        const std::vector<std::string>& joints) {
  for (const auto& iface : ctrl.claimed_interfaces) {
    if (interface_belongs_to_joints(iface, joints)) {
      return true;
    }
  }
  return false;
}

inline bool controller_requires_any_joint(const ControllerSnapshot& ctrl,
                                          const std::vector<std::string>& joints) {
  for (const auto& iface : ctrl.required_command_interfaces) {
    if (interface_belongs_to_joints(iface, joints)) {
      return true;
    }
  }
  return controller_claims_any_joint(ctrl, joints);
}

inline const std::vector<std::string>& controller_effective_command_interfaces(
    const ControllerSnapshot& ctrl) {
  return !ctrl.required_command_interfaces.empty() ? ctrl.required_command_interfaces
                                                   : ctrl.claimed_interfaces;
}

inline bool is_known_arm_motion_controller(const std::string& name, const std::string& side) {
  if (name.empty() || side.empty()) return false;
  const std::string p = side + "_";
  return name == p + "forward_position_controller" ||
         name == p + "forward_velocity_controller" ||
         name == p + "cartesian_controller" ||
         name == p + "mit_joint_trajectory_controller" ||
         name == p + "mit_cartesian_trajectory_controller" ||
         name == p + "joint_trajectory_controller" ||
         name == p + "jtc_backend" ||
         name == p + "cartesian_trajectory_controller";
}

inline bool is_trajectory_controller_name(const std::string& name) {
  return name.find("trajectory_controller") != std::string::npos ||
         name.find("_jtc_backend") != std::string::npos;
}

inline std::string find_standby_forward_controller(
    const std::string& side,
    const std::vector<std::string>& arm_joints,
    const std::unordered_map<std::string, const ControllerSnapshot*>& by_name) {
  const std::array<std::string, 2> candidates = {
      side + "_forward_position_controller",
      side + "_forward_velocity_controller",
  };
  for (const auto& cand : candidates) {
    const auto it = by_name.find(cand);
    if (it == by_name.end()) continue;
    const auto* ctrl = it->second;
    if (ctrl->state != "inactive" && ctrl->state != "active") continue;
    if (!controller_requires_any_joint(*ctrl, arm_joints)) continue;
    return cand;
  }
  return {};
}

/**
 * @brief Build a conflict-free STRICT SwitchController plan for a pause group.
 *
 * Guarantees:
 *  - Exactly ONE motion controller selected per configured arm.
 *  - Never touches broadcasters or independent J8/gripper controllers.
 *  - Rejects if initial pause snapshot was ambiguous, an unknown/unmanaged
 *    active controller owns arm interfaces, or selected targets share any
 *    command interface.
 *  - Never resumes a trajectory controller when a standby forward controller
 *    is available (safely falls back to zero-motion standby hold).
 *  - Produces minimal STRICT diff (activate_controllers / deactivate_controllers).
 */
inline RearmPlan plan_group_rearm(
    const std::array<bool, 2>& arm_configured,
    const std::array<std::vector<std::string>, 2>& arm_joints,
    const std::array<bool, 2>& snapshot_captured,
    const std::array<std::string, 2>& restore_snapshot,
    const std::array<bool, 2>& snapshot_ambiguous,
    const std::vector<ControllerSnapshot>& controllers) {
  RearmPlan plan;
  if (!arm_configured[0] && !arm_configured[1]) {
    plan.error = "暂停组内没有任何已配置的手臂";
    return plan;
  }

  std::unordered_map<std::string, const ControllerSnapshot*> by_name;
  by_name.reserve(controllers.size());
  for (const auto& ctrl : controllers) {
    by_name[ctrl.name] = &ctrl;
  }

  // 1. Inspect currently active controllers owning any configured arm's J1..J7 interfaces.
  std::array<std::vector<std::string>, 2> active_on_arm{};
  for (const auto& ctrl : controllers) {
    if (ctrl.state != "active") continue;
    for (std::size_t a = 0; a < 2; ++a) {
      if (!arm_configured[a]) continue;
      if (controller_claims_any_joint(ctrl, arm_joints[a])) {
        active_on_arm[a].push_back(ctrl.name);
        if (std::find(plan.active_arm_controllers_before.begin(),
                      plan.active_arm_controllers_before.end(),
                      ctrl.name) == plan.active_arm_controllers_before.end()) {
          plan.active_arm_controllers_before.push_back(ctrl.name);
        }
        const std::string side = (a == 0) ? "left" : "right";
        if (!is_known_arm_motion_controller(ctrl.name, side)) {
          plan.error = "检测到未知/第三方活动控制器 '" + ctrl.name +
                       "' 占用 " + side + " 臂关节接口，拒绝自动恢复，请人工核查";
          return plan;
        }
      }
    }
  }

  // 2. Choose exactly one target controller per configured arm.
  for (std::size_t a = 0; a < 2; ++a) {
    if (!arm_configured[a]) continue;
    const std::string side = (a == 0) ? "left" : "right";
    if (arm_joints[a].size() != 7) {
      plan.error = side + " 臂关节配置不完整，无法校验控制器接口归属";
      return plan;
    }
    if (snapshot_ambiguous[a]) {
      plan.error = side + " 臂首次暂停快照存在多个互斥活动控制器，接口归属不明确，请人工处理";
      return plan;
    }

    const std::string standby = find_standby_forward_controller(side, arm_joints[a], by_name);
    std::string chosen;
    bool fallback = false;

    if (!restore_snapshot[a].empty()) {
      const auto it = by_name.find(restore_snapshot[a]);
      if (it == by_name.end()) {
        plan.error = side + " 臂快照目标控制器 '" + restore_snapshot[a] +
                     "' 在 controller_manager 中不存在";
        return plan;
      }
      if (!is_known_arm_motion_controller(restore_snapshot[a], side)) {
        plan.error = side + " 臂快照目标控制器 '" + restore_snapshot[a] +
                     "' 不是受管运动控制器，拒绝恢复，请人工核查";
        return plan;
      }
      if (is_trajectory_controller_name(restore_snapshot[a]) && !standby.empty()) {
        // Never resume an old trajectory mode when a safe realtime standby controller is loaded.
        chosen = standby;
        fallback = true;
      } else {
        chosen = restore_snapshot[a];
      }
    } else if (!snapshot_captured[a] && active_on_arm[a].size() == 1) {
      const std::string& active_name = active_on_arm[a][0];
      if (is_trajectory_controller_name(active_name) && !standby.empty()) {
        chosen = standby;
        fallback = true;
      } else {
        chosen = active_name;
      }
    } else if (!standby.empty()) {
      // Fault occurred mid-switch or with no active controller; recover to safe standby hold.
      chosen = standby;
      fallback = true;
    } else {
      plan.error = side + " 臂未记录到可恢复的运动控制器且无待命位置控制器，请手动检查 controller_manager";
      return plan;
    }

    const auto it = by_name.find(chosen);
    if (it == by_name.end()) {
      plan.error = side + " 臂目标控制器 '" + chosen + "' 未加载";
      return plan;
    }
    const auto* ctrl = it->second;
    if (ctrl->state != "inactive" && ctrl->state != "active") {
      plan.error = side + " 臂目标控制器 '" + chosen + "' 状态为 '" + ctrl->state +
                   "'（需要 inactive 或 active）";
      return plan;
    }

    // Validate interface boundaries: must own this arm's J1..J7, never peer arm or gripper.
    const auto& req_ifaces = controller_effective_command_interfaces(*ctrl);
    bool owns_this_arm = false;
    const std::size_t peer = (a == 0) ? 1 : 0;
    for (const auto& iface : req_ifaces) {
      if (interface_belongs_to_joints(iface, arm_joints[a])) {
        owns_this_arm = true;
      }
      if (arm_configured[peer] && interface_belongs_to_joints(iface, arm_joints[peer])) {
        plan.error = "目标控制器 '" + chosen + "' 跨臂占用了对侧关节接口 '" + iface + "'";
        return plan;
      }
      if (interface_is_gripper_or_finger(iface)) {
        plan.error = "目标控制器 '" + chosen + "' 占用了独立夹爪接口 '" + iface + "'，拒绝修改夹爪归属";
        return plan;
      }
    }
    if (!owns_this_arm) {
      plan.error = side + " 臂目标控制器 '" + chosen + "' 未声明本臂 J1..J7 命令接口";
      return plan;
    }

    plan.target_controller[a] = chosen;
    plan.used_standby_fallback[a] = fallback;
  }

  // 3. Verify zero command-interface overlap across selected targets.
  std::set<std::string> claimed_by_targets;
  for (std::size_t a = 0; a < 2; ++a) {
    if (!arm_configured[a]) continue;
    const auto* ctrl = by_name.at(plan.target_controller[a]);
    for (const auto& iface : controller_effective_command_interfaces(*ctrl)) {
      if (!claimed_by_targets.insert(iface).second) {
        plan.error = "恢复计划内部接口冲突：命令接口 '" + iface + "' 被多个目标控制器声明";
        return plan;
      }
    }
  }

  // 4. Build minimal STRICT diff (deactivate conflicting active arm controllers, activate targets).
  auto is_selected_target = [&](const std::string& name) {
    return (arm_configured[0] && plan.target_controller[0] == name) ||
           (arm_configured[1] && plan.target_controller[1] == name);
  };

  for (std::size_t a = 0; a < 2; ++a) {
    if (!arm_configured[a]) continue;
    for (const auto& active_name : active_on_arm[a]) {
      if (!is_selected_target(active_name) &&
          std::find(plan.deactivate_controllers.begin(),
                    plan.deactivate_controllers.end(),
                    active_name) == plan.deactivate_controllers.end()) {
        plan.deactivate_controllers.push_back(active_name);
      }
    }
  }

  // Verify no remaining active controller (outside deactivate_controllers and selected targets)
  // still holds any interface needed by our selected targets.
  for (const auto& ctrl : controllers) {
    if (ctrl.state != "active") continue;
    if (is_selected_target(ctrl.name)) continue;
    if (std::find(plan.deactivate_controllers.begin(),
                  plan.deactivate_controllers.end(),
                  ctrl.name) != plan.deactivate_controllers.end()) {
      continue;
    }
    for (const auto& iface : ctrl.claimed_interfaces) {
      if (claimed_by_targets.count(iface) > 0) {
        plan.error = "活动控制器 '" + ctrl.name + "' 占用目标所需接口 '" + iface + "'";
        return plan;
      }
    }
  }

  for (std::size_t a = 0; a < 2; ++a) {
    if (!arm_configured[a]) continue;
    const auto* ctrl = by_name.at(plan.target_controller[a]);
    if (ctrl->state != "active") {
      if (std::find(plan.activate_controllers.begin(),
                    plan.activate_controllers.end(),
                    ctrl->name) == plan.activate_controllers.end()) {
        plan.activate_controllers.push_back(ctrl->name);
      }
    }
  }

  plan.ok = true;
  return plan;
}

/**
 * @brief Verify post-switch controller_manager state: every configured arm has
 *        its exact expected controller active, claiming J1..J7 exclusively.
 */
inline RearmVerification verify_group_rearm_post_state(
    const std::array<bool, 2>& arm_configured,
    const std::array<std::vector<std::string>, 2>& arm_joints,
    const std::array<std::string, 2>& expected_targets,
    const std::vector<ControllerSnapshot>& controllers) {
  RearmVerification ver;
  std::unordered_map<std::string, const ControllerSnapshot*> by_name;
  for (const auto& ctrl : controllers) {
    by_name[ctrl.name] = &ctrl;
  }

  std::unordered_map<std::string, std::string> interface_owner;
  for (const auto& ctrl : controllers) {
    if (ctrl.state != "active") continue;
    for (const auto& iface : ctrl.claimed_interfaces) {
      for (std::size_t a = 0; a < 2; ++a) {
        if (!arm_configured[a]) continue;
        if (!interface_belongs_to_joints(iface, arm_joints[a])) continue;
        if (ctrl.name != expected_targets[a]) {
          ver.error = "切换后仍有非目标控制器 '" + ctrl.name +
                      "' 占用接口 '" + iface + "'（期望 '" + expected_targets[a] + "'）";
          return ver;
        }
        auto [it, inserted] = interface_owner.emplace(iface, ctrl.name);
        if (!inserted && it->second != ctrl.name) {
          ver.error = "切换后接口 '" + iface + "' 存在多重归属（'" +
                      it->second + "' vs '" + ctrl.name + "'）";
          return ver;
        }
      }
    }
  }

  std::string summary;
  for (std::size_t a = 0; a < 2; ++a) {
    if (!arm_configured[a]) continue;
    const std::string side = (a == 0) ? "left" : "right";
    const auto it = by_name.find(expected_targets[a]);
    if (it == by_name.end() || it->second->state != "active") {
      ver.error = side + " 臂目标控制器 '" + expected_targets[a] + "' 切换后未处于 active 状态";
      return ver;
    }
    for (const auto& j : arm_joints[a]) {
      bool joint_claimed = false;
      for (const auto& iface : it->second->claimed_interfaces) {
        if (iface.size() > j.size() && iface[j.size()] == '/' &&
            iface.compare(0, j.size(), j) == 0) {
          joint_claimed = true;
          break;
        }
      }
      if (!joint_claimed) {
        ver.error = side + " 臂目标控制器 '" + expected_targets[a] +
                    "' 切换后未申领关节 '" + j + "' 的命令接口";
        return ver;
      }
    }
    if (!summary.empty()) summary += ", ";
    summary += side + "=" + expected_targets[a] + "(active)";
  }

  ver.ok = true;
  ver.summary = summary;
  return ver;
}

}  // namespace openarmx_hardware
