#include "fwmid_turn_controller/controllers.hpp"
#include <nav2_core/exceptions.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>
#include <cmath>
namespace fwmid_turn_controller {
geometry_msgs::msg::PoseStamped freshTransform(
 tf2_ros::Buffer & tf, rclcpp::Clock & clock,
 const geometry_msgs::msg::PoseStamped & source, const std::string & target)
{
 if(source.header.frame_id==target)return source;
 auto tr=tf.lookupTransform(target,source.header.frame_id,tf2::TimePointZero);
 const double age=(clock.now()-rclcpp::Time(tr.header.stamp)).seconds();
 if(!std::isfinite(age)||age<-.2||age>.5)
  throw nav2_core::PlannerException("Turn TF is stale or future-dated: age="+std::to_string(age));
 const auto &p=tr.transform.translation;const auto &q=tr.transform.rotation;
 if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
    !std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.z)||!std::isfinite(q.w))
  throw nav2_core::PlannerException("Turn TF contains nonfinite values");
 geometry_msgs::msg::PoseStamped result;tf2::doTransform(source,result,tr);return result;
}
void RotationShim::activate(){
 nav2_rotation_shim_controller::RotationShimController::activate();last_call_={};
}
geometry_msgs::msg::TwistStamped RotationShim::computeVelocityCommands(
 const geometry_msgs::msg::PoseStamped & input_pose,const geometry_msgs::msg::Twist & velocity,
 nav2_core::GoalChecker * goal_checker)
{
 std::lock_guard<std::mutex> lock(mutex_);
 auto *costmap=costmap_ros_->getCostmap();
 std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*costmap->getMutex());
 const auto now=std::chrono::steady_clock::now();
 if(last_call_==std::chrono::steady_clock::time_point{}||
    std::chrono::duration<double>(now-last_call_).count()>.25){
  last_angular_vel_=0.;path_updated_=true;in_rotation_=false;
 }
 last_call_=now;
 try {
  // Use fresh measured pose for footprint simulation, in the costmap frame.
  geometry_msgs::msg::PoseStamped origin;origin.header.frame_id=costmap_ros_->getBaseFrameID();
  origin.pose.orientation.w=1.;
  auto pose=freshTransform(*tf_,*clock_,origin,costmap_ros_->getGlobalFrameID());
  if(rotate_to_goal_heading_){
   // Goal and robot are compared in base_link, avoiding a future-stamped
   // map->odom lookup. The composed map->base TF still has a 0.5s age gate.
   auto goal=freshTransform(*tf_,*clock_,getSampledPathGoal(),costmap_ros_->getBaseFrameID());
   geometry_msgs::msg::Pose tolerance;geometry_msgs::msg::Twist vel_tolerance;
   goal_checker->getTolerances(tolerance,vel_tolerance);
   position_goal_checker_->setXYGoalTolerance(tolerance.position.x);
   if(position_goal_checker_->isGoalReached(origin.pose,goal.pose,velocity)){
    auto cmd=computeRotateToHeadingCommand(tf2::getYaw(goal.pose.orientation),pose,velocity);
    last_angular_vel_=cmd.twist.angular.z;return cmd;
   }
  }
  if(path_updated_||in_rotation_){
   geometry_msgs::msg::PoseStamped sample;
   // A short path still has a valid heading to its goal. Only this geometric
   // condition falls back; TF/collision failures stop instead of changing controllers.
   try{sample=getSampledPathPt();}
   catch(const nav2_core::PlannerException&){sample=getSampledPathGoal();}
   auto local=freshTransform(*tf_,*clock_,sample,costmap_ros_->getBaseFrameID());
   const double angle=std::atan2(local.pose.position.y,local.pose.position.x);
   const double threshold=in_rotation_?angular_disengage_threshold_:angular_dist_threshold_;
   if(std::abs(angle)>threshold){
    in_rotation_=true;
    auto cmd=computeRotateToHeadingCommand(angle,pose,velocity);
    last_angular_vel_=cmd.twist.angular.z;return cmd;
   }
   path_updated_=false;
  }
  in_rotation_=false;
  auto cmd=primary_controller_->computeVelocityCommands(pose,velocity,goal_checker);
  last_angular_vel_=cmd.twist.angular.z;return cmd;
 }catch(const std::exception &e){
  last_angular_vel_=0.;last_call_={};
  throw nav2_core::PlannerException(e.what());
 }
}
void PurePursuit::activate(){
 nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController::activate();
 last_command_wz_=0.;last_call_={};
}
geometry_msgs::msg::TwistStamped PurePursuit::computeVelocityCommands(
 const geometry_msgs::msg::PoseStamped &pose,const geometry_msgs::msg::Twist &velocity,
 nav2_core::GoalChecker *goal_checker)
{
 const auto now=std::chrono::steady_clock::now();
 if(last_call_==std::chrono::steady_clock::time_point{}||
    std::chrono::duration<double>(now-last_call_).count()>.25)last_command_wz_=0.;
 last_call_=now;
 // Keep the actual linear velocity and the pose feedback. Only the angular
 // acceleration ramp uses the last command, so steering actuator delay cannot
 // pin every tick to 0 + acceleration*dt. Base RPP still checks collisions.
 auto ramp_velocity=velocity;ramp_velocity.angular.z=last_command_wz_;
 try{
  auto cmd=nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController::computeVelocityCommands(pose,ramp_velocity,goal_checker);
  last_command_wz_=cmd.twist.angular.z;return cmd;
 }catch(...){last_command_wz_=0.;last_call_={};throw;}
}
}
PLUGINLIB_EXPORT_CLASS(fwmid_turn_controller::RotationShim,nav2_core::Controller)
PLUGINLIB_EXPORT_CLASS(fwmid_turn_controller::PurePursuit,nav2_core::Controller)
