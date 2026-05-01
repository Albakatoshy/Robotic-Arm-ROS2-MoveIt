/**
 * moveit_interface.cpp
 *
 * MoveIt2 interface for "robotic_arm"
 *
 * Planning group  : arm
 *   Joints        : rotating_base_joint
 *                   shoulder_joint
 *                   upper_arm_joint
 *                   wrist_joint
 *                   gripper_base_joint
 *
 * Gripper group   : gripper
 *   Joint         : left_gear_joint
 *
 * End-effector    : gripper_ee  (parent link: gripper_base)
 * Named states    : "home" (all zeros)
 *
 * Build: add this file to your CMakeLists.txt as an executable and
 *        link against moveit_ros_planning_interface, rclcpp, etc.
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/display_robot_state.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// ── Constants ──────────────────────────────────────────────────────────────
static const std::string ARM_GROUP     = "arm";
static const std::string GRIPPER_GROUP = "gripper";
static const rclcpp::Logger LOGGER     = rclcpp::get_logger("moveit_interface");

// ── Helper: print current joint values ─────────────────────────────────────
void print_joint_values(
  moveit::planning_interface::MoveGroupInterface & mgi,
  const std::string & label)
{
  RCLCPP_INFO(LOGGER, "── %s ──", label.c_str());
  auto names  = mgi.getJointNames();
  auto values = mgi.getCurrentJointValues();
  for (size_t i = 0; i < names.size(); ++i)
    RCLCPP_INFO(LOGGER, "  %-30s : %.4f rad", names[i].c_str(), values[i]);
}

// ── Move arm to a named target (e.g. "home") ───────────────────────────────
bool move_to_named(
  moveit::planning_interface::MoveGroupInterface & arm,
  const std::string & target_name)
{
  arm.setNamedTarget(target_name);
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool ok = (arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  if (ok) {
    RCLCPP_INFO(LOGGER, "Moving arm to named target: '%s'", target_name.c_str());
    arm.execute(plan);
  } else {
    RCLCPP_ERROR(LOGGER, "Failed to plan to named target: '%s'", target_name.c_str());
  }
  return ok;
}

// ── Move arm to explicit joint values ──────────────────────────────────────
//   Values correspond to:
//     [0] rotating_base_joint
//     [1] shoulder_joint
//     [2] upper_arm_joint
//     [3] wrist_joint
//     [4] gripper_base_joint
bool move_to_joint_values(
  moveit::planning_interface::MoveGroupInterface & arm,
  double rotating_base,
  double shoulder,
  double upper_arm,
  double wrist,
  double gripper_base)
{
  std::vector<double> joint_goals = {
    rotating_base,
    shoulder,
    upper_arm,
    wrist,
    gripper_base
  };

  arm.setJointValueTarget(joint_goals);
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool ok = (arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  if (ok) {
    RCLCPP_INFO(LOGGER,
      "Moving to joints [%.2f, %.2f, %.2f, %.2f, %.2f]",
      rotating_base, shoulder, upper_arm, wrist, gripper_base);
    arm.execute(plan);
  } else {
    RCLCPP_ERROR(LOGGER, "Failed to plan joint move.");
  }
  return ok;
}

// ── Move arm to a Cartesian pose ───────────────────────────────────────────
bool move_to_pose(
  moveit::planning_interface::MoveGroupInterface & arm,
  double x, double y, double z,
  double roll, double pitch, double yaw)
{
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);

  geometry_msgs::msg::Pose target_pose;
  target_pose.position.x    = x;
  target_pose.position.y    = y;
  target_pose.position.z    = z;
  target_pose.orientation   = tf2::toMsg(q);

  arm.setPoseTarget(target_pose);
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool ok = (arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  if (ok) {
    RCLCPP_INFO(LOGGER,
      "Moving to pose (%.3f, %.3f, %.3f) RPY(%.2f, %.2f, %.2f)",
      x, y, z, roll, pitch, yaw);
    arm.execute(plan);
  } else {
    RCLCPP_ERROR(LOGGER, "Failed to plan Cartesian pose move.");
  }
  arm.clearPoseTargets();
  return ok;
}

// ── Gripper control ────────────────────────────────────────────────────────
//   left_gear_joint range: -1.57 to 1.57  (from joint_limits.yaml)
//   open  ≈  0.0 rad   (fingers apart)
//   close ≈  0.8 rad   (adjust to your gripper geometry)

bool set_gripper(
  moveit::planning_interface::MoveGroupInterface & gripper,
  double left_gear_value)
{
  // Clamp to safe limits
  left_gear_value = std::clamp(left_gear_value, -1.57, 1.57);

  std::vector<double> gripper_goals = {left_gear_value};
  gripper.setJointValueTarget(gripper_goals);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool ok = (gripper.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  if (ok) {
    RCLCPP_INFO(LOGGER, "Setting gripper left_gear_joint = %.3f", left_gear_value);
    gripper.execute(plan);
  } else {
    RCLCPP_ERROR(LOGGER, "Failed to plan gripper move.");
  }
  return ok;
}

bool open_gripper(moveit::planning_interface::MoveGroupInterface & gripper)
{
  RCLCPP_INFO(LOGGER, "Opening gripper...");
  return set_gripper(gripper, 0.0);
}

bool close_gripper(moveit::planning_interface::MoveGroupInterface & gripper)
{
  RCLCPP_INFO(LOGGER, "Closing gripper...");
  return set_gripper(gripper, 0.8);  // tune this value for your gripper
}

// ── Main ───────────────────────────────────────────────────────────────────
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // Use a MultiThreadedExecutor so MoveIt callbacks are processed
  auto node = std::make_shared<rclcpp::Node>(
    "moveit_interface",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
  );

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  auto spinner = std::thread([&executor]() { executor.spin(); });

  // ── MoveGroupInterface objects ──────────────────────────────────────────
  moveit::planning_interface::MoveGroupInterface arm(node, ARM_GROUP);
  moveit::planning_interface::MoveGroupInterface gripper(node, GRIPPER_GROUP);

  // ── Planner settings ────────────────────────────────────────────────────
  arm.setPlannerId("RRTConnect");           // matches your OMPL config
  arm.setPlanningTime(5.0);                 // seconds
  arm.setMaxVelocityScalingFactor(0.1);     // matches default_velocity_scaling_factor
  arm.setMaxAccelerationScalingFactor(0.1); // matches default_acceleration_scaling_factor
  arm.setNumPlanningAttempts(5);

  gripper.setPlanningTime(3.0);
  gripper.setMaxVelocityScalingFactor(0.1);
  gripper.setMaxAccelerationScalingFactor(0.1);

  // ── Reference frames ────────────────────────────────────────────────────
  RCLCPP_INFO(LOGGER, "Planning frame  : %s", arm.getPlanningFrame().c_str());
  RCLCPP_INFO(LOGGER, "End-effector    : %s", arm.getEndEffectorLink().c_str());

  // ── Print starting state ─────────────────────────────────────────────────
  print_joint_values(arm, "Start state (arm)");

  // ════════════════════════════════════════════════════════════════════════
  //  DEMO SEQUENCE — replace / extend to suit your application
  // ════════════════════════════════════════════════════════════════════════

  // 1. Go home first (all joints = 0)
  RCLCPP_INFO(LOGGER, "Step 1: Move to HOME");
  move_to_named(arm, "home");
  rclcpp::sleep_for(std::chrono::seconds(1));

  // 2. Open gripper
  RCLCPP_INFO(LOGGER, "Step 2: Open gripper");
  open_gripper(gripper);
  rclcpp::sleep_for(std::chrono::seconds(1));

  // 3. Rotate the base 45° and raise shoulder slightly
  RCLCPP_INFO(LOGGER, "Step 3: Rotate base 45 deg, shoulder up 30 deg");
  move_to_joint_values(
    arm,
    0.785,   // rotating_base_joint  (+45°)
    0.524,   // shoulder_joint       (+30°)
    0.0,     // upper_arm_joint
    0.0,     // wrist_joint
    0.0      // gripper_base_joint
  );
  rclcpp::sleep_for(std::chrono::seconds(1));

  // 4. Move to a Cartesian pose (tune x,y,z for your workspace)
  RCLCPP_INFO(LOGGER, "Step 4: Cartesian pose move");
  move_to_pose(
    arm,
    0.15,   // x  [m]
    0.0,    // y  [m]
    0.25,   // z  [m]
    0.0,    // roll
    0.0,    // pitch
    0.0     // yaw
  );
  rclcpp::sleep_for(std::chrono::seconds(1));

  // 5. Close gripper (pick)
  RCLCPP_INFO(LOGGER, "Step 5: Close gripper");
  close_gripper(gripper);
  rclcpp::sleep_for(std::chrono::seconds(1));

  // 6. Lift the arm
  RCLCPP_INFO(LOGGER, "Step 6: Lift");
  move_to_joint_values(arm, 0.785, 0.785, -0.5, 0.3, 0.0);
  rclcpp::sleep_for(std::chrono::seconds(1));

  // 7. Return home
  RCLCPP_INFO(LOGGER, "Step 7: Return to HOME");
  move_to_named(arm, "home");
  rclcpp::sleep_for(std::chrono::seconds(1));

  // 8. Open gripper (place)
  RCLCPP_INFO(LOGGER, "Step 8: Open gripper (place)");
  open_gripper(gripper);

  // ════════════════════════════════════════════════════════════════════════
  print_joint_values(arm, "Final state (arm)");

  RCLCPP_INFO(LOGGER, "Demo complete. Shutting down.");
  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}