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
  static const std::string PLANNING_GROUP_ARMS = "arms";
  
  // Create the MoveIt MoveGroup Interface
  using moveit::planning_interface::MoveGroupInterface;
  auto move_group_body = MoveGroupInterface(node, PLANNING_GROUP_BODY);
  auto move_group_robot = MoveGroupInterface(node, PLANNING_GROUP_ROBOT);
  auto move_group_left = MoveGroupInterface(node, PLANNING_GROUP_LEFT);
  auto move_group_right = MoveGroupInterface(node, PLANNING_GROUP_RIGHT);
  auto move_group_arms = MoveGroupInterface(node, PLANNING_GROUP_ARMS);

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
  move_group_arms.setNamedTarget("ready_arms");

  success = (move_group_arms.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
  move_group_arms.execute(my_plan);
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

  approach_pose_left.position.x = -0.4159124791622162;
  approach_pose_left.position.y = 0.4969175159931183;
  approach_pose_left.position.z = 1.3753833770751953;
  approach_pose_left.orientation.x = -0.023105159401893616;
  approach_pose_left.orientation.y = -0.004433160647749901;
  approach_pose_left.orientation.z = 0.0052014621905982494;
  approach_pose_left.orientation.w = 0.9997096657752991;

  move_group_robot.setPoseTarget(approach_pose_left, "lj8_link");

  geometry_msgs::msg::Pose approach_pose_right;

  approach_pose_right.position.x = 0.4031267762184143;
  approach_pose_right.position.y = 0.5080848336219788;
  approach_pose_right.position.z = 1.3746387958526611;
  approach_pose_right.orientation.x = -0.006709781009703875;
  approach_pose_right.orientation.y = 0.07010737806558609;
  approach_pose_right.orientation.z = 0.9975168108940125;
  approach_pose_right.orientation.w = 0.0003385614836588502;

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
  approach_pose_left.position.x = -0.35898643732070923;
  approach_pose_left.position.y = 0.49761494994163513;
  approach_pose_left.position.z = 1.3758702278137207;

  move_group_robot.setPoseTarget(approach_pose_left, "lj8_link");

  approach_pose_right.position.x = 0.34262213110923767;
  approach_pose_right.position.y = 0.5081127285957336;
  approach_pose_right.position.z = 1.373772144317627;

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

  // Planning for Pickup
  approach_pose_left.position.x = -0.35985109210014343;
  approach_pose_left.position.y = 0.5020137429237366;
  approach_pose_left.position.z = 1.4709166288375854;

  move_group_robot.setPoseTarget(approach_pose_left, "lj8_link");

  approach_pose_right.position.x = 0.3414207398891449;
  approach_pose_right.position.y = 0.5217700600624084;
  approach_pose_right.position.z = 1.4715162515640259;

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

  // Planning to Rotate
  body_joint = {-1.57};

  move_group_body.setJointValueTarget(body_joint);

  while (!success){
  RCLCPP_INFO(logger, "******************Planning for new plan*******************");
  success = (move_group_body.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
  }
  if(success) {
  move_group_body.execute(my_plan);      // Can implement number of time in while loop and add an else statement here
  success = false;
  }

  // Planning to Place
  approach_pose_left.position.x = 0.3604852557182312;
  approach_pose_left.position.y = -0.4970838129520416;
  approach_pose_left.position.z = 1.3794552087783813;
  approach_pose_left.orientation.x = 0.0044328696094453335;
  approach_pose_left.orientation.y = -0.023508017882704735;
  approach_pose_left.orientation.z = 0.9996978044509888;
  approach_pose_left.orientation.w = -0.005654220934957266;

  move_group_robot.setPoseTarget(approach_pose_left, "lj8_link");

  approach_pose_right.position.x = -0.34182003140449524;
  approach_pose_right.position.y = -0.5091434717178345;
  approach_pose_right.position.z = 1.3782005310058594;
  approach_pose_right.orientation.x = 0.07065380364656448;
  approach_pose_right.orientation.y = 0.007456179708242416;
  approach_pose_right.orientation.z = 0.0012694475008174777;
  approach_pose_right.orientation.w = 0.9974722266197205;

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

  // Planning for Retreat
  approach_pose_left.position.x = 0.46347376704216003;
  approach_pose_left.position.y = -0.4958955645561218;
  approach_pose_left.position.z = 1.3785457611083984;

  move_group_robot.setPoseTarget(approach_pose_left, "lj8_link");

  approach_pose_right.position.x = -0.4395930767059326;
  approach_pose_right.position.y = -0.5095709562301636;
  approach_pose_right.position.z = 1.3796666860580444;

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

  move_group_arms.setNamedTarget("ready_arms");

  success = (move_group_arms.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
  move_group_arms.execute(my_plan);
  success = false;

  // Planning to Rotate
  body_joint = {0};

  move_group_body.setJointValueTarget(body_joint);

  while (!success){
  RCLCPP_INFO(logger, "******************Planning for new plan*******************");
  success = (move_group_body.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
  }
  if(success) {
  move_group_body.execute(my_plan);      // Can implement number of time in while loop and add an else statement here
  success = false;
  }

rclcpp::shutdown();
return 0;
}