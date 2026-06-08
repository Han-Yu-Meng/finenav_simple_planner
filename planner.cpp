/*******************************************************************************
 * Copyright (c) 2026.
 * IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
 * All rights reserved.
 *******************************************************************************/

#include <mutex>
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>

#include <fins/node.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>

namespace finenav {

class SimplePlannerNode : public fins::Node {
public:
    SimplePlannerNode() = default;
    virtual ~SimplePlannerNode() = default;

    void define() override {
        set_name("SimplePlannerNode");
        set_description("Simple straight-line path planner");
        set_category("FineNav>Planner");

        register_input<nav_msgs::msg::Odometry>("odom", &SimplePlannerNode::onOdometry);
        register_input<geometry_msgs::msg::PoseStamped>("goal", &SimplePlannerNode::onGoal);

        register_output<nav_msgs::msg::Path>("path");
    }

    void initialize() override {
        logger->info("Initializing SimplePlannerNode...");
        
        fins::ParamLoader config("SimplePlanner");
        step_size_ = config.get("step_size", 0.1f);
        
        logger->info("SimplePlannerNode initialized with step_size: {}.", step_size_);
    }

    void run() override {
        logger->info("SimplePlannerNode is active.");
    }

    void pause() override {}

    void reset() override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        has_odom_ = false;
        has_goal_ = false;
        logger->info("SimplePlannerNode reset.");
    }

private:
    void onOdometry(const nav_msgs::msg::Odometry& msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        current_pose_.header = msg.header;
        current_pose_.pose = msg.pose.pose;
        has_odom_ = true;
        
        planAndPublish();
    }

    void onGoal(const geometry_msgs::msg::PoseStamped& msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        goal_pose_ = msg;
        has_goal_ = true;
        
        planAndPublish();
    }

    void planAndPublish() {
        if (!has_odom_ || !has_goal_) {
            return;
        }

        nav_msgs::msg::Path path;
        // path.header.stamp = fins::to_ros_msg_time(fins::now());
        path.header.frame_id = current_pose_.header.frame_id;

        double dx = goal_pose_.pose.position.x - current_pose_.pose.position.x;
        double dy = goal_pose_.pose.position.y - current_pose_.pose.position.y;
        double distance = std::sqrt(dx * dx + dy * dy);

        if (distance < step_size_) {
            path.poses.push_back(current_pose_);
            path.poses.push_back(goal_pose_);
        } else {
            int num_steps = static_cast<int>(distance / step_size_);
            for (int i = 0; i <= num_steps; ++i) {
                double ratio = static_cast<double>(i) / num_steps;
                geometry_msgs::msg::PoseStamped p;
                p.header = path.header;
                p.pose.position.x = current_pose_.pose.position.x + ratio * dx;
                p.pose.position.y = current_pose_.pose.position.y + ratio * dy;
                p.pose.position.z = current_pose_.pose.position.z;
                
                // Simple orientation calculation
                double yaw = std::atan2(dy, dx);
                p.pose.orientation.x = 0.0;
                p.pose.orientation.y = 0.0;
                p.pose.orientation.z = std::sin(yaw * 0.5);
                p.pose.orientation.w = std::cos(yaw * 0.5);
                
                path.poses.push_back(p);
            }
            // Ensure the exact goal is the last point
            path.poses.back() = goal_pose_;
        }

        send("path", path);
    }

private:
    std::mutex data_mutex_;
    geometry_msgs::msg::PoseStamped current_pose_;
    geometry_msgs::msg::PoseStamped goal_pose_;
    bool has_odom_{false};
    bool has_goal_{false};
    float step_size_{0.1f};
};

EXPORT_NODE(SimplePlannerNode)

} // namespace finenav

DEFINE_PLUGIN_ENTRY(fins::STATEFUL)
