#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include <moveit_msgs/msg/display_robot_state.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>

#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>

#include <moveit_visual_tools/moveit_visual_tools.h>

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

  // Create the MoveIt MoveGroup Interface
  using moveit::planning_interface::MoveGroupInterface;
  auto move_group = MoveGroupInterface(node, "arms");

  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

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

  // geometry_msgs::msg::Pose approach_pose_left;

  // // Left_arm Pose
  // approach_pose_left.position.x = -0.40617209672927856;
  // approach_pose_left.position.y = 0.48096218705177307;
  // approach_pose_left.position.z = 1.3797348737716675;
  // approach_pose_left.orientation.x = -0.09707703441381454;
  // approach_pose_left.orientation.y = -0.15084855258464813;
  // approach_pose_left.orientation.z = 0.051565349102020264;
  // approach_pose_left.orientation.w = 0.9824264645576477;

  // geometry_msgs::msg::Pose approach_pose_right;

  // // Right_arm Pose
  // approach_pose_right.position.x = 0.3887356221675873;
  // approach_pose_right.position.y = 0.486550897359848;
  // approach_pose_right.position.z = 1.399084448814392;
  // approach_pose_right.orientation.x = 0.07187844812870026;
  // approach_pose_right.orientation.y = 0.12596195936203003;
  // approach_pose_right.orientation.z = 0.9892449378967285;
  // approach_pose_right.orientation.w = 0.019017986953258514;

  // move_group.setPoseTarget(approach_pose_body);
  // move_group.setPoseTarget(approach_pose_left, "left_arm");
  // move_group.setPoseTarget(approach_pose_right, "right_arm");

  // Cartesian Planning towards Position 1

  // std::vector<geometry_msgs::msg::Pose> waypoints;
  // geometry_msgs::msg::Pose target_pose1;

  // target_pose1.orientation.x = 0.5;
  // target_pose1.orientation.y = -0.5;
  // target_pose1.orientation.z = -0.5;
  // target_pose1.orientation.w = 0.5;
  // target_pose1.position.x = 0.573;
  // target_pose1.position.y = 0.456;
  // target_pose1.position.z = 1.363;
  // waypoints.push_back(target_pose1); 

  // target_pose1.position.z = 1.663;          // An extra point to move around the Object
  // waypoints.push_back(target_pose1); 

  // // move_group.setPoseTarget(target_pose1);

  // target_pose1.position.y = -0.566;      // Point 2 for linear transilation

  // waypoints.push_back(target_pose1); 

  // moveit_msgs::msg::RobotTrajectory trajectory;
  // const double jump_threshold = 0.0;
  // const double eef_step = 0.01;
  // double fraction = move_group.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

  // move_group.execute(trajectory);

  // Back to Home
  // move_group.setNamedTarget("ready");

  auto const approach_pose_body = []{
    geometry_msgs::msg::Pose msg;
    msg.position.x = 0.12117564678192139;
    msg.position.y = -1.1436213254928589;
    msg.position.z = 2.0730371475219727;
    msg.orientation.x = 0.010237917304039001;
    msg.orientation.y = -0.0006119062309153378;
    msg.orientation.z = 0.03615895286202431;
    msg.orientation.w = 0.9992934465408325;

    return msg;
  }();
  move_group.setPoseTarget(approach_pose_body,"rj8_Link");

  auto const [success, plan] = [&move_group]{
  moveit::planning_interface::MoveGroupInterface::Plan msg;
  auto const ok = static_cast<bool>(move_group.plan(msg));
  return std::make_pair(ok, msg);
}();

// Execute the plan
if(success) {
  move_group.execute(plan);
} else {
  RCLCPP_ERROR(logger, "Planing failed!");
}

  rclcpp::shutdown();
  return 0;
}