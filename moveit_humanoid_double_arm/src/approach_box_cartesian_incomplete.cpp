#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include <moveit_msgs/msg/display_robot_state.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>

#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>

#include <moveit_visual_tools/moveit_visual_tools.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>


static const rclcpp::Logger LOGGER = rclcpp::get_logger("moveit_humanoid_double_arm");

int main(int argc, char** argv)
{
  // Initialize ROS and create the Node
  rclcpp::init(argc, argv);
  auto const node = std::make_shared<rclcpp::Node>(
    "box_pick_n_place",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
  );

  // Create a ROS logger
  auto const logger = rclcpp::get_logger("box_pick_n_place");

  static const std::string PLANNING_GROUP_BODY = "body";
  static const std::string PLANNING_GROUP_ROBOT = "robot";
  static const std::string PLANNING_GROUP_LEFT = "left_arm";
  static const std::string PLANNING_GROUP_RIGHT = "right_arm";
  
  // Create the MoveIt MoveGroup Interface
  using moveit::planning_interface::MoveGroupInterface;
  auto move_group_body = MoveGroupInterface(node, PLANNING_GROUP_BODY);
  auto move_group_robot = MoveGroupInterface(node, PLANNING_GROUP_ROBOT);
  auto move_group_left = MoveGroupInterface(node, PLANNING_GROUP_LEFT);
  auto move_group_right = MoveGroupInterface(node, PLANNING_GROUP_RIGHT);

  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

  // Adding Collision Object

  moveit_msgs::msg::CollisionObject collision_object;
  collision_object.header.frame_id = move_group_robot.getPlanningFrame();

  collision_object.id = "box1";

  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = primitive.BOX;
  primitive.dimensions.resize(3);
  primitive.dimensions[primitive.BOX_X] = 0.5725;
  primitive.dimensions[primitive.BOX_Y] = 0.6606;
  primitive.dimensions[primitive.BOX_Z] = 0.4540;

  geometry_msgs::msg::Pose box_pose;
  box_pose.orientation.w = 0.0;
  box_pose.position.x = -0.008329;
  box_pose.position.y = 0.810238;
  box_pose.position.z = 1.242030;

  collision_object.primitives.push_back(primitive);
  collision_object.primitive_poses.push_back(box_pose);

  RCLCPP_INFO(LOGGER, "Add an object into the world");
  planning_scene_interface.applyCollisionObject(collision_object);

  moveit::planning_interface::MoveGroupInterface::Plan my_plan;
  bool success = false;

  // Cartesian Planning Parameter

  const double jump_threshold = 0.0;
  const double eef_step = 0.01;

  // moveit_msgs::msg::OrientationConstraint ocm;
  // ocm.link_name = "lj8_link";
  // ocm.header.frame_id = "body_frp";
  // ocm.orientation.w = 1.0;
  // ocm.absolute_x_axis_tolerance = 0.1;
  // ocm.absolute_y_axis_tolerance = 0.1;
  // ocm.absolute_z_axis_tolerance = 0.1;
  // ocm.weight = 1.0;

  // // Now, set it as the path constraint for the group.
  // moveit_msgs::msg::Constraints test_constraints;
  // test_constraints.orientation_constraints.push_back(ocm);
  // move_group.setPathConstraints(test_constraints);

  // move_group.setNamedTarget("ready");

  // moveit::planning_interface::MoveGroupInterface::Plan first_plan;
  // bool success = (move_group.plan(first_plan) == moveit::core::MoveItErrorCode::SUCCESS);

  //   if (success)
  //   {
  //       RCLCPP_INFO(move_group_node->get_logger(), "First plan found, executing...");
  //       move_group.execute(first_plan);
  //   }
  //   else
  //   {
  //       RCLCPP_ERROR(move_group_node->get_logger(), "Failed to find a first plan");
  //       rclcpp::shutdown();
  //       return 1;
  //   }

  // Getting robot ready
  move_group_robot.setNamedTarget("ready_1");

  success = (move_group_robot.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
  move_group_robot.execute(my_plan);
  success = false;

  // Rotating Body
  std::vector<double> body_joint {1.57};

  move_group_body.setJointValueTarget(body_joint);

  while (!success){
  success = (move_group_body.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_INFO(logger, "******************Planning for new plan*******************");
  }
  if(success) {
  move_group_body.execute(my_plan);      // Can implement number of time in while loop and add an else statement here
  success = false;
  }

  // Cartesian Planning to wards pickup
  std::vector<geometry_msgs::msg::Pose> waypoints_left;
  // geometry_msgs::msg::Pose approach_pose_left = move_group_robot.getCurrentPose().pose;
  geometry_msgs::msg::Pose approach_pose_left;

  // approach_pose_left.header.frame_id = "world";
  approach_pose_left.position.x = -0.6970292329788208;
  approach_pose_left.position.y = 0.16901326179504395;
  approach_pose_left.position.z = 1.6103012561798096;
  approach_pose_left.orientation.x = -0.05950910225510597;
  approach_pose_left.orientation.y = -0.14202086627483368;
  approach_pose_left.orientation.z = 0.1756608784198761;
  approach_pose_left.orientation.w = 0.9723332524299622;

  waypoints_left.push_back(approach_pose_left);

  moveit_msgs::msg::RobotTrajectory trajectory_left;
  double fraction_left = 0.0;
  while (fraction_left < 1.0){
    RCLCPP_INFO(logger, "Calculating Cartesian Path for Left_arm.....!!");
    fraction_left = move_group_left.computeCartesianPath(waypoints_left, eef_step, jump_threshold, trajectory_left);
  }

  // move_group_robot.setPoseTarget(approach_pose_left, "lj8_link");

  std::vector<geometry_msgs::msg::Pose> waypoints_right;
  geometry_msgs::msg::Pose approach_pose_right;

  // approach_pose_right.header.frame_id = "world";
  approach_pose_right.position.x = 0.6473920941352844;
  approach_pose_right.position.y = 0.22024716436862946;
  approach_pose_right.position.z = 1.617680311203003;
  approach_pose_right.orientation.x = 0.07065742462873459;
  approach_pose_right.orientation.y = 0.08146017044782639;
  approach_pose_right.orientation.z = 0.9939932227134705;
  approach_pose_right.orientation.w = 0.018688444048166275;

  waypoints_right.push_back(approach_pose_right);

  moveit_msgs::msg::RobotTrajectory trajectory_right;
  double fraction_right = 0.0;
  while (fraction_right < 1.0){
    RCLCPP_INFO(logger, "Calculating Cartesian Path for Right_arm.....!!");
    fraction_right = move_group_right.computeCartesianPath(waypoints_right, eef_step, jump_threshold, trajectory_right);
  }

  // move_group_robot.setPoseTarget(approach_pose_right, "rj8_Link");

  if (fraction_left == 1.0 && fraction_right == 1.0)
  {
    fraction_left = 0.0;
    fraction_right = 0.0;
    RCLCPP_INFO(logger, "Excecuting Planned Path......!!");
    // Execute both trajectories in separate threads
    std::thread left_arm_thread([&]() {
        move_group_left.execute(trajectory_left);
    });

    std::thread right_arm_thread([&]() {
        move_group_right.execute(trajectory_right);
    });

    // Join threads to ensure both trajectories start at the same time
    left_arm_thread.join();
    right_arm_thread.join();

    RCLCPP_INFO(logger, "Both arms Cartesian paths executed successfully.");
  }
  else
  {
    RCLCPP_WARN(logger, "Failed to compute a complete Cartesian path for both arms.");
  }

//   move_group_robot.setPlanningTime(10.0);
//   // move_group.setNumPlanningAttempts(5);

// while (!success){
//   success = (move_group_robot.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
//   RCLCPP_INFO(logger, "******************Planning for new plan*******************");
// }

// // Execute the plan
// if(success) {
//   move_group_robot.execute(my_plan);
//   success = false;
// } 

rclcpp::shutdown();
return 0;
}