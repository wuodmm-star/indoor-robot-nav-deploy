// Isolated, in-memory replay. Never publishes motion commands.
#include <cmath>
#include <iostream>
#include <stdexcept>
#include "rclcpp/rclcpp.hpp"
#include "rcl/time.h"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "pluginlib/class_loader.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

void require(bool ok, const char * why) {if (!ok) {throw std::runtime_error(why);}}
geometry_msgs::msg::PoseStamped point(double x, double y, double yaw = 0) {
  geometry_msgs::msg::PoseStamped p; p.header.frame_id = "odom";
  p.pose.position.x = x; p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw/2); p.pose.orientation.w = std::cos(yaw/2); return p;
}
nav_msgs::msg::Path route(std::vector<std::pair<double,double>> points, double yaw = 0) {
  nav_msgs::msg::Path p; p.header.frame_id = "odom";
  p.poses.push_back(point(points[0].first, points[0].second, yaw));
  for (size_t i = 1; i < points.size(); ++i) {
    auto a = points[i-1], b = points[i]; int n = std::max(1, int(std::ceil(std::hypot(b.first-a.first,b.second-a.second)/.04)));
    for (int j = 1; j <= n; ++j) {p.poses.push_back(point(a.first+(b.first-a.first)*j/n,a.second+(b.second-a.second)*j/n,yaw));}
  } return p;
}
int main(int argc, char ** argv) {
  rclcpp::init(argc,argv);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("crab_policy_check");
  require(rcl_enable_ros_time_override(node->get_clock()->get_clock_handle()) == RCL_RET_OK,"clock override");
  auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("crab_test_costmap");
  map->set_parameters({rclcpp::Parameter("plugins",std::vector<std::string>{}),
    rclcpp::Parameter("global_frame", "odom"),rclcpp::Parameter("width",10),rclcpp::Parameter("height",10),
    rclcpp::Parameter("resolution",.05),rclcpp::Parameter("origin_x",-5.),rclcpp::Parameter("origin_y",-5.),
    rclcpp::Parameter("footprint", "[[-0.365,-0.25],[-0.365,0.25],[0.365,0.25],[0.365,-0.25]]")});
  map->configure(); auto grid = map->getCostmap();
  grid->resizeMap(200,200,.05,-5,-5);
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core","nav2_core::Controller");
  auto controller = loader.createSharedInstance("fwmid_crab_controller/CrabController");
  controller->configure(node,"CrabFollow",tf,map);
  double stamp = 100.;
  auto tick = [&]() {stamp+=.05; require(rcl_set_ros_time_override(node->get_clock()->get_clock_handle(),int64_t(stamp*1e9))==RCL_RET_OK,"clock tick");};
  auto clear = [&]() {std::fill(grid->getCharMap(),grid->getCharMap()+40000,0);};
  auto run = [&](const char * label, nav_msgs::msg::Path path, bool lateral, double initial_yaw = 0.) {
    clear(); controller->activate(); controller->setPlan(path);
    auto pose = point(0,0,initial_yaw); geometry_msgs::msg::Twist vel;
    bool saw_y = false, arrived = false; double max_yaw_before_goal = 0.;
    for (int i = 0; i < 4000; ++i) {
      tick(); if (i % 20 == 0) {controller->setPlan(path);}
      auto cmd=controller->computeVelocityCommands(pose,vel,nullptr).twist;
      int nonzero=int(std::abs(cmd.linear.x)>1e-8)+int(std::abs(cmd.linear.y)>1e-8)+int(std::abs(cmd.angular.z)>1e-8);
      require(nonzero<=1,"mixed-axis command");
      saw_y = saw_y || std::abs(cmd.linear.y)>0;
      double yaw=tf2::getYaw(pose.pose.orientation);
      // A simple actuator lag also tests waiting for actual zero speed on mode switches.
      vel.linear.x += .25*(cmd.linear.x-vel.linear.x); vel.linear.y += .25*(cmd.linear.y-vel.linear.y);
      vel.angular.z += .25*(cmd.angular.z-vel.angular.z);
      pose.pose.position.x += .05*(std::cos(yaw)*vel.linear.x-std::sin(yaw)*vel.linear.y);
      pose.pose.position.y += .05*(std::sin(yaw)*vel.linear.x+std::cos(yaw)*vel.linear.y);
      yaw+=.05*vel.angular.z;pose.pose.orientation.z=std::sin(yaw/2);pose.pose.orientation.w=std::cos(yaw/2);
      double d=std::hypot(pose.pose.position.x-path.poses.back().pose.position.x,pose.pose.position.y-path.poses.back().pose.position.y);
      if(d>.12) {max_yaw_before_goal=std::max(max_yaw_before_goal,std::abs(yaw-initial_yaw));}
      if(d<=.10 && std::abs(std::atan2(std::sin(yaw-tf2::getYaw(path.poses.back().pose.orientation)),std::cos(yaw-tf2::getYaw(path.poses.back().pose.orientation))))<=.15) {arrived=true;break;}
    }
    require(arrived,"simulated goal not reached");require(!lateral||saw_y,"lateral motion missing");
    require(max_yaw_before_goal<.01,"heading changed during translation");
    std::cout<<"PASS "<<label<<std::endl;
  };
  run("left",route({{0,0},{0,.8}}),true);
  run("right",route({{0,0},{0,-.8}}),true);
  run("forward",route({{0,0},{.8,0}}),false);
  run("reverse",route({{0,0},{-.8,0}}),false);
  run("diagonal",route({{0,0},{.7,.7}}),true);
  run("corner",route({{0,0},{.7,0},{.7,.7}}),true);
  run("goal yaw only after translation",route({{0,0},{.0,.7}},1.),true);
  run("rotated body frame",route({{0,0},{-.7,0}},1.57079632679),true,1.57079632679);
  auto blocked = [&](const char * label, double ox,double oy,unsigned char cost) {
    clear();unsigned int mx,my;require(grid->worldToMap(ox,oy,mx,my),"obstacle out of grid");grid->setCost(mx,my,cost);
    controller->activate();controller->setPlan(route({{0,0},{0,.8}}));tick();bool rejected=false;
    try {controller->computeVelocityCommands(point(0,0),geometry_msgs::msg::Twist(),nullptr);}catch(const std::exception &){rejected=true;}
    require(rejected,"obstacle failed to stop crab");std::cout<<"PASS "<<label<<std::endl;
  };
  blocked("footprint interior obstacle",0,0,254);
  blocked("unknown footprint",0,0,255);
  blocked("lateral sweep obstacle",0,.40,254);
  // A second goal must capture its own starting heading, rather than inherit the prior goal.
  clear();controller->activate();controller->setPlan(route({{0,0},{0,.8}}));tick();
  controller->computeVelocityCommands(point(0,0),geometry_msgs::msg::Twist(),nullptr);
  controller->setPlan(route({{0,0},{-.8,0}},1.57079632679));
  geometry_msgs::msg::Twist cmd;
  for(int i=0;i<20;++i){tick();cmd=controller->computeVelocityCommands(point(0,0,1.57079632679),geometry_msgs::msg::Twist(),nullptr).twist;}
  require(cmd.linear.y>0 && cmd.angular.z==0,"new goal heading reset");
  std::cout<<"PASS new goal heading reset"<<std::endl;
  controller->cleanup();controller.reset();map->cleanup();map.reset();node.reset();rclcpp::shutdown();
}
