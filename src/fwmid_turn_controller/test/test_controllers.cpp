#include "fwmid_turn_controller/controllers.hpp"
#include <nav2_controller/plugins/simple_goal_checker.hpp>
#include <iostream>
#include <stdexcept>
#include <algorithm>
using namespace fwmid_turn_controller;
void require(bool v,const char*msg){if(!v)throw std::runtime_error(msg);}
int main(int argc,char**argv){
 rclcpp::init(argc,argv);
 auto n=std::make_shared<rclcpp_lifecycle::LifecycleNode>("turn_test");
 auto cm=std::make_shared<nav2_costmap_2d::Costmap2DROS>("test_costmap");
 cm->set_parameter(rclcpp::Parameter("plugins",std::vector<std::string>{}));
 require(cm->on_configure(rclcpp_lifecycle::State())==nav2_util::CallbackReturn::SUCCESS,"costmap configure");
 cm->getCostmap()->resizeMap(200,200,.05,-5.,-5.);
 auto tf=std::make_shared<tf2_ros::Buffer>(n->get_clock());tf->setUsingDedicatedThread(true);
 auto fill=[&](unsigned char c){auto*m=cm->getCostmap();std::fill(m->getCharMap(),m->getCharMap()+m->getSizeInCellsX()*m->getSizeInCellsY(),c);};fill(0);
 auto stamp=[&](double age,double yaw=0.){tf->clear();geometry_msgs::msg::TransformStamped t;t.header.frame_id="map";t.child_frame_id="base_link";t.header.stamp=n->now()-rclcpp::Duration::from_seconds(age);t.transform.rotation.w=cos(yaw/2);t.transform.rotation.z=sin(yaw/2);require(tf->setTransform(t,"test",false),"set tf");return t.header.stamp;};
 geometry_msgs::msg::PoseStamped pose;pose.header.frame_id="map";pose.pose.orientation.w=1.;pose.header.stamp=stamp(.15);
 geometry_msgs::msg::Twist stopped;
 nav2_controller::SimpleGoalChecker goal;goal.initialize(n,"goal",cm);
 n->set_parameter(rclcpp::Parameter("goal.xy_goal_tolerance",.1));
 n->declare_parameter("controller_frequency",20.);
 for(auto name:{std::string("shim"),std::string("rpp")}){
  n->declare_parameter(name+".max_angular_accel",.6);
  n->declare_parameter(name+".rotate_to_heading_angular_vel",.3);
  n->declare_parameter(name+".rotate_to_heading_min_angle",.6);
 }
 n->declare_parameter("shim.primary_controller",std::string("fwmid_turn_controller::PurePursuit"));
 n->declare_parameter("shim.closed_loop",false);
 n->declare_parameter("shim.angular_dist_threshold",.35);
 n->declare_parameter("shim.angular_disengage_threshold",.1);
 n->declare_parameter("shim.rotate_to_goal_heading",true);
 auto path=[&](double x,double y,double yaw){nav_msgs::msg::Path p;p.header.frame_id="map";
  geometry_msgs::msg::PoseStamped a;a.header=p.header;a.pose.orientation.w=1.;p.poses.push_back(a);
  a.pose.position.x=x;a.pose.position.y=y;a.pose.orientation.z=sin(yaw/2);a.pose.orientation.w=cos(yaw/2);p.poses.push_back(a);return p;};
 RotationShim shim;shim.configure(n,"shim",tf,cm);shim.activate();
 shim.setPlan(path(0,2,0));
 for(int i=1;i<=12;i++){
  pose.header.stamp=stamp(.15);auto out=shim.computeVelocityCommands(pose,stopped,&goal);
  require(std::abs(out.twist.angular.z-std::min(.03*i,.3))<1e-6,"shim ramp pinned or wrong");
  require(out.twist.linear.x==0.,"shim translates during turn");
 }
 std::cout<<"PASS delayed TF 150ms and shim ramp to .3 with zero feedback"<<std::endl;
 shim.setPlan(path(0,-2,0));
 for(int i=1;i<=22;i++){
  pose.header.stamp=stamp(.15);auto out=shim.computeVelocityCommands(pose,stopped,&goal);
  require(std::abs(out.twist.angular.z-std::max(.3-.03*i,-.3))<1e-6,"reverse ramp");
 }
 std::cout<<"PASS direction reversal bounded acceleration"<<std::endl;
 shim.setPlan(path(0,2,0));pose.header.stamp=stamp(.15,M_PI/2);
 auto track=shim.computeVelocityCommands(pose,stopped,&goal);
 require(track.twist.linear.x>0.&&std::abs(track.twist.angular.z)<.01,"rotation to forward handoff");
 std::cout<<"PASS aligned path hands off to forward tracking"<<std::endl;
 pose.header.stamp=stamp(1.);
 bool failed=false;try{shim.computeVelocityCommands(pose,stopped,&goal);}catch(...){failed=true;}require(failed,"stale TF accepted/fell back");
 tf->clear();failed=false;try{shim.computeVelocityCommands(pose,stopped,&goal);}catch(...){failed=true;}require(failed,"missing TF accepted/fell back");
 pose.header.stamp=stamp(-.4);failed=false;try{shim.computeVelocityCommands(pose,stopped,&goal);}catch(...){failed=true;}require(failed,"future TF accepted");
 std::cout<<"PASS stale, missing, and future TF stop"<<std::endl;
 pose.header.stamp=stamp(.15);shim.setPlan(path(0,.3,0));
 auto short_cmd=shim.computeVelocityCommands(pose,stopped,&goal);require(short_cmd.twist.angular.z>0&&short_cmd.twist.linear.x==0.,"short path turn");
 fill(254);failed=false;try{shim.computeVelocityCommands(pose,stopped,&goal);}catch(...){failed=true;}require(failed,"collision fell back");fill(0);
 std::cout<<"PASS short path heading and collision rejection"<<std::endl;
 pose.header.stamp=stamp(.15);shim.setPlan(path(.02,0,1.57));
 auto at_goal=shim.computeVelocityCommands(pose,stopped,&goal);require(at_goal.twist.angular.z>0&&at_goal.twist.linear.x==0.,"goal yaw");
 std::cout<<"PASS final goal rotation with delayed TF"<<std::endl;
 shim.deactivate();shim.cleanup();
 PurePursuit rpp;rpp.configure(n,"rpp",tf,cm);rpp.activate();rpp.setPlan(path(0,2,0));
 for(int i=1;i<=12;i++){
  pose.header.stamp=stamp(.15);auto out=rpp.computeVelocityCommands(pose,stopped,&goal);
  require(std::abs(out.twist.angular.z-std::min(.03*i,.3))<1e-6,"RPP ramp pinned");
 }
 std::cout<<"PASS RPP fallback ramp to .3 with zero feedback"<<std::endl;
 rpp.deactivate();rpp.cleanup();
 cm->on_cleanup(rclcpp_lifecycle::State());rclcpp::shutdown();
 std::cout<<"ALL PASS; ROS_DOMAIN_ID="<<getenv("ROS_DOMAIN_ID")<<std::endl;
}
