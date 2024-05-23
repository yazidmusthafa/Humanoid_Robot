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

  static const std::string PLANNING_GROUP = "robot";

  // Create the MoveIt MoveGroup Interface
  using moveit::planning_interface::MoveGroupInterface;
  auto move_group = MoveGroupInterface(node, PLANNING_GROUP);

  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

  // move_group.getCurrentState()->getJointModelGroup(PLANNING_GROUP);

  // Adding Collision Object

  moveit_msgs::msg::CollisionObject collision_object;
  collision_object.header.frame_id = move_group.getPlanningFrame();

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

  // geometry_msgs::msg::Pose approach_pose_body;

  // // Body Pose
  // approach_pose_body.position.x = 0.0;
  // approach_pose_body.position.y = 0.0;
  // approach_pose_body.position.z = 1.1375000476837158;
  // approach_pose_body.orientation.x = 1.723318199253754e-08;
  // approach_pose_body.orientation.y = -5.301438843474671e-09;
  // approach_pose_body.orientation.z = 0.7096568942070007;
  // approach_pose_body.orientation.w = 0.7045474052429199;

  // move_group.setStartState(*move_group.getCurrentState());
  
  // Test pose Ready
  geometry_msgs::msg::PoseStamped approach_pose_left;

  approach_pose_left.header.frame_id = "world";
  approach_pose_left.pose.position.x = 0.1764894276857376;
  approach_pose_left.pose.position.y = 0.6955630779266357;
  approach_pose_left.pose.position.z = 1.6105194091796875;
  approach_pose_left.pose.orientation.x = -0.14280670881271362;
  approach_pose_left.pose.orientation.y = -0.057597797363996506;
  approach_pose_left.pose.orientation.z = -0.5675744414329529;
  approach_pose_left.pose.orientation.w = 0.8087941408157349;

  move_group.setPoseTarget(approach_pose_left, "lj8_link");

  move_group.setPlanningTime(10.0);
  // move_group.setNumPlanningAttempts(5);
  moveit::planning_interface::MoveGroupInterface::Plan my_plan;
  bool success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

while (!success){
  success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_ERROR(logger, "Planning for new plan *********************************");
}

// Execute the plan
if(success) {
  move_group.execute(my_plan);
} 
// else {
//   RCLCPP_ERROR(logger, "Planing failed!");
// }

 // Test pose Ready
  geometry_msgs::msg::PoseStamped approach_pose_left_2;

  approach_pose_left_2.header.frame_id = "world";
  approach_pose_left_2.pose.position.x = -0.06995951384305954;
  approach_pose_left_2.pose.position.y = 1.2487818002700806;
  approach_pose_left_2.pose.position.z = 2.017902374267578;
  approach_pose_left_2.pose.orientation.x = -1.7763568394002505e-15;
  approach_pose_left_2.pose.orientation.y = 1.7763568394002505e-15;
  approach_pose_left_2.pose.orientation.z = 3.1554436208840472e-30;
  approach_pose_left_2.pose.orientation.w = 1.0;

  move_group.setPoseTarget(approach_pose_left_2, "lj8_link");

  move_group.setPlanningTime(20.0);
  success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

// Execute the plan
if(success) {
  move_group.execute(my_plan);
} else {
  RCLCPP_ERROR(logger, "Planing failed!");
}

rclcpp::shutdown();
return 0;
}