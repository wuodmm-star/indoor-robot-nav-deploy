#include "fwmid_tf_rotation_shim/nav2_rotation_shim_controller.hpp"
#include <nav2_rotation_shim_controller/nav2_rotation_shim_controller.hpp>
#include <nav2_controller/plugins/simple_goal_checker.hpp>
#include <iostream>
#include <stdexcept>
#include <algorithm>
#include <functional>
#include <fstream>
void require(bool v,const char*msg){if(!v)throw std::runtime_error(msg);}
int main(int argc,char**argv){
 rclcpp::init(argc,argv);
 auto n=std::make_shared<rclcpp_lifecycle::LifecycleNode>("tf_only_test");
 auto cm=std::make_shared<nav2_costmap_2d::Costmap2DROS>("tf_only_test_costmap");
 cm->set_parameter(rclcpp::Parameter("plugins",std::vector<std::string>{}));
 require(cm->on_configure(rclcpp_lifecycle::State())==nav2_util::CallbackReturn::SUCCESS,"costmap configure");
 cm->getCostmap()->resizeMap(200,200,.05,-5.,-5.);
 auto tf=std::make_shared<tf2_ros::Buffer>(n->get_clock());tf->setUsingDedicatedThread(true);
 auto fill=[&](unsigned char c){auto*m=cm->getCostmap();std::fill(m->getCharMap(),m->getCharMap()+m->getSizeInCellsX()*m->getSizeInCellsY(),c);};fill(0);
 auto stamp=[&](double age,bool bracket=false){
  tf->clear();
  builtin_interfaces::msg::Time last_stamp;
  for(int i=0;i<(bracket?2:1);i++){
   geometry_msgs::msg::TransformStamped t;t.header.frame_id="map";t.child_frame_id="odom";
   t.header.stamp=n->now()-rclcpp::Duration::from_seconds(bracket?(i==0?.3:-.02):age);
   last_stamp=t.header.stamp;
   t.transform.rotation.w=1.;require(tf->setTransform(t,"test",false),"set map odom");
   t.header.frame_id="odom";t.child_frame_id="base_link";require(tf->setTransform(t,"test",false),"set odom base");
  }
  return bracket ? static_cast<builtin_interfaces::msg::Time>(n->now()-rclcpp::Duration::from_seconds(.01)) : last_stamp;
 };
 geometry_msgs::msg::PoseStamped pose;pose.header.frame_id="odom";pose.pose.orientation.w=1.;pose.header.stamp=stamp(.15);
 geometry_msgs::msg::Twist stopped;
 nav2_controller::SimpleGoalChecker goal;goal.initialize(n,"goal",cm);
 n->set_parameter(rclcpp::Parameter("goal.xy_goal_tolerance",.1));
 n->declare_parameter("controller_frequency",20.);
 for(auto name:{std::string("original"),std::string("fixed")}){
  n->declare_parameter(name+".max_angular_accel",.6);
  n->declare_parameter(name+".rotate_to_heading_angular_vel",.3);
  n->declare_parameter(name+".rotate_to_heading_min_angle",.6);
  n->declare_parameter(name+".primary_controller",std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"));
  n->declare_parameter(name+".closed_loop",false);
  n->declare_parameter(name+".angular_dist_threshold",.35);
  n->declare_parameter(name+".angular_disengage_threshold",.1);
  n->declare_parameter(name+".rotate_to_goal_heading",true);
  n->declare_parameter(name+".desired_linear_vel",.12);
 }
 auto path=[&](double x,double y,double yaw){nav_msgs::msg::Path p;p.header.frame_id="map";
  geometry_msgs::msg::PoseStamped a;a.header=p.header;a.pose.orientation.w=1.;p.poses.push_back(a);
  a.pose.position.x=x;a.pose.position.y=y;a.pose.orientation.z=sin(yaw/2);a.pose.orientation.w=cos(yaw/2);p.poses.push_back(a);return p;};
 nav2_rotation_shim_controller::RotationShimController original;
 fwmid_tf_rotation_shim::RotationShimController fixed;
 original.configure(n,"original",tf,cm);fixed.configure(n,"fixed",tf,cm);original.activate();fixed.activate();
 int cases=0;
 // With valid current-time TF, patch must produce identical upstream outputs,
 // including rotation ramps, reversal, handoff and final yaw alignment.
 for(auto p:{path(0,2,0),path(0,-2,0),path(2,0,0),path(.02,0,1.57),path(0,.3,0)}){
  original.setPlan(p);fixed.setPlan(p);
  for(int i=0;i<12;i++){
   pose.header.stamp=stamp(0,true);
   auto a=original.computeVelocityCommands(pose,stopped,&goal);
   auto b=fixed.computeVelocityCommands(pose,stopped,&goal);
   require(std::abs(a.twist.linear.x-b.twist.linear.x)<1e-8 && std::abs(a.twist.angular.z-b.twist.angular.z)<1e-8,"upstream motion behavior changed");cases++;
  }
 }
 std::cout<<"PASS 60 upstream command-equivalence cases"<<std::endl;
 fixed.deactivate();fixed.activate();fixed.setPlan(path(0,2,0));
 for(int i=1;i<=12;i++){
  pose.header.stamp=stamp(.15);auto out=fixed.computeVelocityCommands(pose,stopped,&goal);
  require(std::abs(out.twist.angular.z-std::min(.03*i,.3))<1e-6,"delayed TF failed shim turn");
  require(out.twist.linear.x==0.,"delayed TF fell through to translation");cases++;
 }
 std::cout<<"PASS 150ms delayed TF uses native shim turn successfully"<<std::endl;
 auto fail=[&](const char*label){bool failed=false;try{fixed.computeVelocityCommands(pose,stopped,&goal);}catch(const nav2_core::PlannerException&e){failed=true;}require(failed,label);cases++;};
 pose.header.stamp=stamp(.7);fail("stale pose and TF accepted");
 pose.header.stamp=n->now();fail("stale TF accepted with fresh pose");
 tf->clear();pose.header.stamp=n->now();fail("missing TF accepted");
 pose.header.stamp=stamp(-.4);fail("future pose accepted");
 pose.header.stamp=n->now();fail("future TF accepted");
 pose.header.stamp=stamp(.15);tf->clear();
 // Incomplete chain also fails; cached robot pose is not sufficient.
 geometry_msgs::msg::TransformStamped partial;partial.header.frame_id="odom";partial.child_frame_id="base_link";partial.header.stamp=n->now();partial.transform.rotation.w=1.;tf->setTransform(partial,"test",false);fail("missing map chain accepted");
 std::cout<<"PASS stale/missing/future/incomplete TF rejected without fallback"<<std::endl;
 pose.header.stamp=stamp(.15);fixed.setPlan(path(.02,0,1.57));
 auto at_goal=fixed.computeVelocityCommands(pose,stopped,&goal);require(at_goal.twist.angular.z>0&&at_goal.twist.linear.x==0.,"delayed goal-frame transform failed");cases++;
 pose.header.stamp=stamp(.15);fixed.setPlan(path(2,0,0));
 auto track=fixed.computeVelocityCommands(pose,stopped,&goal);require(track.twist.linear.x>0&&std::abs(track.twist.angular.z)<.01,"delayed primary handoff failed");cases++;
 pose.header.stamp=stamp(.7);pose.header.stamp=n->now();fail("primary tracking bypassed freshness");
 pose.header.stamp=stamp(.15);fill(254);fixed.setPlan(path(0,2,0));fail("collision checking bypassed");fill(0);
 std::cout<<"PASS delayed goal transform, primary handoff, tracking freshness and collision rejection"<<std::endl;
 // Production localizer publishes map->odom ~1s ahead; odom->base is delayed.
 // Validate the common-time query instead of incorrectly rejecting map->odom.
 tf->clear();
 const auto common_stamp=static_cast<builtin_interfaces::msg::Time>(n->now()-rclcpp::Duration::from_seconds(.15));
 for(double age:{.5,-1.}){
  geometry_msgs::msg::TransformStamped tr;tr.header.frame_id="map";tr.child_frame_id="odom";
  tr.header.stamp=n->now()-rclcpp::Duration::from_seconds(age);tr.transform.rotation.w=1.;
  require(tf->setTransform(tr,"forward_stamped_localizer",false),"set localization tf");
 }
 geometry_msgs::msg::TransformStamped tr;tr.header.frame_id="odom";tr.child_frame_id="base_link";
 tr.header.stamp=common_stamp;tr.transform.rotation.w=1.;require(tf->setTransform(tr,"delayed_lio",false),"set delayed odom");
 pose.header.stamp=common_stamp;fixed.setPlan(path(.02,0,1.57));
 auto common_goal=fixed.computeVelocityCommands(pose,stopped,&goal);
 require(common_goal.twist.linear.x==0. && common_goal.twist.angular.z>0.,"forward-stamped map/odom rejected");cases++;
 fixed.setPlan(path(0,2,0));
 auto common_turn=fixed.computeVelocityCommands(pose,stopped,&goal);
 require(common_turn.twist.linear.x==0. && common_turn.twist.angular.z>0.,"common-time turn failed");cases++;
 std::cout<<"PASS future-published map/odom with delayed odom/base uses common timestamp"<<std::endl;

 original.deactivate();original.cleanup();fixed.deactivate();fixed.cleanup();
 cm->on_cleanup(rclcpp_lifecycle::State());rclcpp::shutdown();
 std::cout<<"ALL PASS "<<cases<<" cases; ROS_DOMAIN_ID="<<getenv("ROS_DOMAIN_ID")<<std::endl;
}
