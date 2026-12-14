// Read-only live TF probe. It computes and discards commands: no Twist publisher,
// action client, navigation goal or chassis interface exists in this executable.
#include "fwmid_tf_rotation_shim/nav2_rotation_shim_controller.hpp"
#include <nav2_controller/plugins/simple_goal_checker.hpp>
#include <tf2_ros/transform_listener.h>
#include <iostream>
#include <thread>
#include <algorithm>
int main(int argc,char**argv){
 rclcpp::init(argc,argv);
 auto n=std::make_shared<rclcpp_lifecycle::LifecycleNode>("tf_query_readonly_probe");
 auto cm=std::make_shared<nav2_costmap_2d::Costmap2DROS>("tf_query_readonly_costmap");
 cm->set_parameter(rclcpp::Parameter("plugins",std::vector<std::string>{}));
 cm->on_configure(rclcpp_lifecycle::State());
 auto tf=std::make_shared<tf2_ros::Buffer>(n->get_clock());
 tf2_ros::TransformListener listener(*tf);
 const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(12);
 while(!tf->canTransform("map","base_link",tf2::TimePointZero)||!tf->canTransform("odom","base_link",tf2::TimePointZero)){
  if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("live TF discovery timeout");
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
 }
 auto pose=[&](){auto t=tf->lookupTransform("odom","base_link",tf2::TimePointZero);geometry_msgs::msg::PoseStamped p;p.header=t.header;p.pose.position.x=t.transform.translation.x;p.pose.position.y=t.transform.translation.y;p.pose.orientation=t.transform.rotation;return p;};
 auto initial=pose();cm->getCostmap()->resizeMap(200,200,.05,initial.pose.position.x-5.,initial.pose.position.y-5.);
 auto*m=cm->getCostmap();std::fill(m->getCharMap(),m->getCharMap()+m->getSizeInCellsX()*m->getSizeInCellsY(),0);
 n->declare_parameter("controller_frequency",20.);
 n->declare_parameter("probe.primary_controller",std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"));
 n->declare_parameter("probe.closed_loop",false);n->declare_parameter("probe.rotate_to_goal_heading",true);
 n->declare_parameter("probe.max_angular_accel",.6);n->declare_parameter("probe.rotate_to_heading_angular_vel",.3);
 n->declare_parameter("probe.angular_dist_threshold",.35);n->declare_parameter("probe.angular_disengage_threshold",.1);
 nav2_controller::SimpleGoalChecker goal;goal.initialize(n,"goal",cm);
 fwmid_tf_rotation_shim::RotationShimController controller;controller.configure(n,"probe",tf,cm);controller.activate();
 int ok=0,failed=0;double max_age=0.;geometry_msgs::msg::Twist stopped;
 for(int i=0;i<100;i++){
  try {
   auto t=tf->lookupTransform("map","base_link",tf2::TimePointZero);
   max_age=std::max(max_age,(n->now()-rclcpp::Time(t.header.stamp)).seconds());
   nav_msgs::msg::Path path;path.header.frame_id="map";
   geometry_msgs::msg::PoseStamped p;p.header=path.header;p.pose.position.x=t.transform.translation.x;p.pose.position.y=t.transform.translation.y;p.pose.orientation.w=1.;path.poses.push_back(p);
   auto yaw=tf2::getYaw(t.transform.rotation);p.pose.position.x+=2.*cos(yaw+1.57);p.pose.position.y+=2.*sin(yaw+1.57);path.poses.push_back(p);
   controller.setPlan(path);
   auto discarded=controller.computeVelocityCommands(pose(),stopped,&goal);
   if(discarded.twist.linear.x!=0.||discarded.twist.angular.z<=0.)throw std::runtime_error("unexpected probe command");
   ok++;
  }catch(const std::exception&e){failed++;std::cout<<"PROBE_ERROR "<<e.what()<<std::endl;}
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
 }
 controller.deactivate();controller.cleanup();cm->on_cleanup(rclcpp_lifecycle::State());rclcpp::shutdown();
 std::cout<<"LIVE_TF_RESULT ok="<<ok<<" failed="<<failed<<" max_tf_age="<<max_age<<" motion_commands_published=0"<<std::endl;
 return failed?1:0;
}
