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
  // planning_scene_interface.applyCollisionObject(collision_object);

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
  RCLCPP_INFO(logger, "******************Planning for new plan*******************");
  success = (move_group_body.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
  }
  if(success) {
  move_group_body.execute(my_plan);      // Can implement number of time in while loop and add an else statement here
  success = false;
  }

  // geometry_msgs::msg::Pose approach_pose_left = move_group_robot.getCurrentPose().pose;
  geometry_msgs::msg::Pose approach_pose_left;

  approach_pose_left.position.x = -0.4158640503883362;
  approach_pose_left.position.y = 0.49706220626831055;
  approach_pose_left.position.z = 1.3753877878189087;
  approach_pose_left.orientation.x = -0.044371239840984344;
  approach_pose_left.orientation.y = -0.1474497765302658;
  approach_pose_left.orientation.z = 0.06354468315839767;
  approach_pose_left.orientation.w = 0.9860283136367798;

  move_group_robot.setPoseTarget(approach_pose_left, "lj8_link");

  geometry_msgs::msg::Pose approach_pose_right;

  approach_pose_right.position.x = 0.402976930141449;
  approach_pose_right.position.y = 0.5013982653617859;
  approach_pose_right.position.z = 1.3803173303604126;
  approach_pose_right.orientation.x = 0.07105498760938644;
  approach_pose_right.orientation.y = 0.08110745996236801;
  approach_pose_right.orientation.z = 0.9938891530036926;
  approach_pose_right.orientation.w = 0.023603400215506554;

  move_group_robot.setPoseTarget(approach_pose_right, "rj8_Link");


  move_group_robot.setPlanningTime(7.0);
  // move_group.setNumPlanningAttempts(5);

  while (!success){
    RCLCPP_INFO(logger, "******************Planning for new plan*******************");
    success = (move_group_robot.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
  }

  // Execute the plan
  if(success) {
    move_group_robot.execute(my_plan);
    success = false;
  } 

  // Planning for Grasp
  approach_pose_left.position.x = -0.3843213903903961;
  approach_pose_right.position.y = 0.48827481269836426;
  approach_pose_right.position.z = 1.3754000663757324;
  move_group_robot.setPoseTarget(approach_pose_left, "lj8_link");

  approach_pose_right.position.x = 0.336642634749412537;
  approach_pose_right.position.y = 0.5005597472190857;
  approach_pose_right.position.z = 1.3811917304992676;

  move_group_robot.setPoseTarget(approach_pose_right, "rj8_Link");

  move_group_robot.setPlanningTime(7.0);
  // move_group.setNumPlanningAttempts(5);

  while (!success){
    RCLCPP_INFO(logger, "******************Planning for new plan*******************");
    success = (move_group_robot.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
  }

  // Execute the plan
  if(success) {
    move_group_robot.execute(my_plan);
    success = false;
  } 

rclcpp::shutdown();
return 0;
}