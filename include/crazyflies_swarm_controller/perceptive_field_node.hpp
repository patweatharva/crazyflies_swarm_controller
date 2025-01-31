#ifndef PERCEPTIVE_FIELD_NODE_H
#define PERCEPTIVE_FIELD_NODE_H

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include "crazyflies_swarm_controller/msg/perceptive_field.hpp"
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include "visualization_msgs/msg/marker.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include <vector>
#include <string>

class PerceptiveFieldNode : public rclcpp::Node {
public:
    PerceptiveFieldNode();

private:
    // Node parameters
    int number_of_robots;
    int num_rays; // Number of rays to cast
    double perceptive_radius;
    double fov_alpha;
    double fov_azimuth;
    double obstacle_threshold;
    int dilation_radius;

    std::string mode;
    bool dynamic_adjMatrix;
    bool change_adjMatrix_with_pf;
    std::vector<std::vector<double>> adjMatrix;
    std::string formation_name;
    std::vector<geometry_msgs::msg::Pose> formation_poses;
    double side_length;
    double spacing;
    double radius;

    // Boundaries of the FOV
    double lower_bound_1;
    double upper_bound_1;
    double lower_bound_2;
    double upper_bound_2;

    // Subscribers and Publishers
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub;
    std::vector<rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr> odom_subs;
    std::vector<nav_msgs::msg::Odometry> odom_data;

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
    bool modified_formation;
    bool dynamic_formation;

    // Publisher for perceptive fields
    std::vector<rclcpp::Publisher<crazyflies_swarm_controller::msg::PerceptiveField>::SharedPtr> pf_pubs;

    // Publisher for visualizations
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub;

    // Timer for processing
    rclcpp::TimerBase::SharedPtr timer;
    rclcpp::TimerBase::SharedPtr timer_viz;

    // Map data
    nav_msgs::msg::OccupancyGrid map;

    // Callback functions
    void occupancyGridCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg, int robot_id);
    void timerCallback();
    void publish_visualizations();
    rcl_interfaces::msg::SetParametersResult param_callback(const std::vector<rclcpp::Parameter> &parameters);
    // Helper function for line-of-sight check
    bool hasLineOfSight(const geometry_msgs::msg::Point& start, const geometry_msgs::msg::Point& end);

    // Update the adjacency matrix
    void update_adjMatrix(std::vector<double>& new_adjMatrix_Flattened);

    geometry_msgs::msg::Pose get_formation_pose(int robot_id);
};

#endif // PERCEPTIVE_FIELD_NODE_H
