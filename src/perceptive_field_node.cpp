#include "crazyflies_swarm_controller/perceptive_field_node.hpp"

PerceptiveFieldNode::PerceptiveFieldNode() : Node("perceptive_field_node") {


    // Wait for Gazebo to be ready
    while (rclcpp::ok()) {
        RCLCPP_INFO(this->get_logger(), "Waiting for Gazebo simulation to start...");
        try {
            // Try to get simulation time - this will throw if Gazebo isn't ready
            auto clock = this->get_clock();
            if (clock->get_clock_type() == RCL_ROS_TIME) {
                RCLCPP_INFO(this->get_logger(), "Gazebo simulation detected, proceeding with initialization");
                break;
            }
        } catch (const rclcpp::exceptions::RCLError &) {
            rclcpp::sleep_for(std::chrono::seconds(1));
            continue;
        }
        rclcpp::sleep_for(std::chrono::seconds(1));
    }

    RCLCPP_INFO(this->get_logger(), "Waiting for all required parameters...");
    // Declare and get parameters for swarm mode
    this->declare_parameter<int>("num_of_robots", 4);
    this->declare_parameter<double>("view_radius", 0.0);
    this->declare_parameter<double>("view_fov_alpha", 0.0);
    this->declare_parameter<double>("view_fov_azimuth", 0.0);
    this->declare_parameter<double>("obstacle_threshold", 50.0);
    this->declare_parameter<int>("num_rays", 36);
    this->declare_parameter<int>("robot_config", 1);
    this->get_parameter("num_of_robots", number_of_robots);
    this->get_parameter("view_radius", perceptive_radius);
    this->get_parameter("view_fov_alpha", fov_alpha);
    this->get_parameter("view_fov_azimuth", fov_azimuth);
    this->get_parameter("obstacle_threshold", obstacle_threshold);
    this->get_parameter("num_rays", num_rays);
    this->get_parameter("robot_config", dilation_radius);

    this->declare_parameter<std::string>("mode", "swarm");
    this->get_parameter("mode", mode);

    // Assuming fully connected adjacency matrix by default
    std::vector<double> flattened_vector(number_of_robots * number_of_robots, 1.0);
    // Initialize adjacency matrix with self-loops excluded
    for (int i = 0; i < number_of_robots; i++) {
        flattened_vector[i * number_of_robots + i] = 0.0;
    }
    this->declare_parameter("adjMatrix", flattened_vector);

    if (mode == "swarm") {
        RCLCPP_INFO(this->get_logger(), "Swarm mode selected!");
        this->update_adjMatrix(flattened_vector);
    } else if (mode == "consensus") {
        RCLCPP_INFO(this->get_logger(), "Consensus mode selected!");

        // Retrieve the adjacency matrix parameter
        try {
            flattened_vector = this->get_parameter("adjMatrix").as_double_array();
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to retrieve adjacency matrix parameter: %s", e.what());
            throw;
        }

        // Verify the size of the retrieved adjacency matrix
        if (flattened_vector.size() != static_cast<size_t>(number_of_robots * number_of_robots)) {
            RCLCPP_ERROR(this->get_logger(), 
                        "Adjacency matrix size mismatch! Expected %d elements, got %ld", 
                        number_of_robots * number_of_robots, flattened_vector.size());
            throw std::runtime_error("Adjacency matrix size mismatch. Verify 'adjMatrix' parameter configuration.");
        }

        for (size_t i = 0; i < flattened_vector.size(); i++) {
            RCLCPP_INFO(this->get_logger(), "Flattened vector element %zu: %f", i, flattened_vector[i]);
        };

        modified_formation = false;

        this->update_adjMatrix(flattened_vector);

        this->declare_parameter<bool>("dynamic_adjMatrix", true);
        this->get_parameter("dynamic_adjMatrix", dynamic_adjMatrix);

        this->declare_parameter<bool>("change_adjMatrix_with_pf", true);
        this->get_parameter("change_adjMatrix_with_pf", change_adjMatrix_with_pf);

        this->declare_parameter<std::string>("formation_name", "square");
        this->declare_parameter<bool>("dynamic_formation", false);

        if (!this->get_parameter("dynamic_formation", dynamic_formation)) {
            if (this->get_parameter("formation_name", formation_name)) {
                if ((formation_name == "square") || (formation_name == "hexagon") || (formation_name == "pentagon") || (formation_name == "triangle") ||(formation_name == "star")) {
                    this->declare_parameter<double>("side_length", 1.0);
                    this->get_parameter("side_length", side_length);
                }else if((formation_name == "line")|| (formation_name == "grid") || (formation_name == "column") ) {
                    this->declare_parameter<double>("spacing", 1.0);
                    this->get_parameter("spacing", spacing);
                }else if(formation_name == "circle") {
                    this->declare_parameter<double>("radius", 1.0);
                    this->get_parameter("radius", radius);
                }
            }
        }

        else{
            this->get_parameter("formation_name", formation_name);
            this->declare_parameter<double>("side_length", 1.0);
            this->get_parameter("side_length", side_length);
            this->declare_parameter<double>("spacing", 1.0);
            this->get_parameter("spacing", spacing);
            this->declare_parameter<double>("radius", 1.0);
            this->get_parameter("radius", radius);
        }

        RCLCPP_INFO(this->get_logger(), "  formation_name: %s", formation_name.c_str());
        RCLCPP_INFO(this->get_logger(), "  side_length: %f", side_length);
        RCLCPP_INFO(this->get_logger(), "  spacing: %f", spacing);
        RCLCPP_INFO(this->get_logger(), "  radius: %f", radius);
        // Print given flattened matrix once
        std::string flattened_matrix_str = "  Flattened Matrix:\n";
        for (int i = 0; i < number_of_robots; i++) {
            flattened_matrix_str += "    ";  // Add indentation for better readability
            for (int j = 0; j < number_of_robots; j++) {
                flattened_matrix_str += std::to_string(flattened_vector[i * number_of_robots + j]) + " ";
            }
            flattened_matrix_str += "\n";
        }
        RCLCPP_INFO(this->get_logger(), "%s", flattened_matrix_str.c_str());


        // Print given flattened matrix once
        std::string matrix_str = "  adjMatrix:\n";
        for (const auto& row : adjMatrix) {
            matrix_str += "    ";  // Add indentation for better readability
            for (double val : row) {
                matrix_str += std::to_string(val) + " ";
            }
            matrix_str += "\n";
        }
        RCLCPP_INFO(this->get_logger(), "%s", matrix_str.c_str());
    }

    RCLCPP_INFO(this->get_logger(), "All parameters are successfully loaded:");
    RCLCPP_INFO(this->get_logger(), "  num_of_robots: %d", number_of_robots);
    RCLCPP_INFO(this->get_logger(), "  view_radius: %f", perceptive_radius);
    RCLCPP_INFO(this->get_logger(), "  view_fov_alpha: %f", fov_alpha);
    RCLCPP_INFO(this->get_logger(), "  view_fov_azimuth: %f", fov_azimuth);
    RCLCPP_INFO(this->get_logger(), "  obstacle_threshold: %f", obstacle_threshold);
    RCLCPP_INFO(this->get_logger(), "  num_rays: %d", num_rays);
    RCLCPP_INFO(this->get_logger(), "  robot_config: %d", dilation_radius);

    // Boundaries
    lower_bound_1 = fov_azimuth - (fov_alpha / 2.0);
    upper_bound_1 = fov_azimuth + (fov_alpha / 2.0);
    lower_bound_2 = -fov_azimuth - (fov_alpha / 2.0);
    upper_bound_2 = -fov_azimuth + (fov_alpha / 2.0);

    // Initialize subscribers and publishers
    map_sub = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", 10, std::bind(&PerceptiveFieldNode::occupancyGridCallback, this, std::placeholders::_1));

    for (int i = 1; i < number_of_robots+1; ++i) {
        // Odometry subscriber for each robot
        std::string topic_name = "/cf_" + std::to_string(i) + "/odom";
        odom_subs.push_back(this->create_subscription<nav_msgs::msg::Odometry>(
            topic_name, 10, [this, i](nav_msgs::msg::Odometry::SharedPtr msg) {
                odomCallback(msg, i);
            }));

        // Publisher for perceptive field of each robot
        std::string pub_topic = "/cf_" + std::to_string(i) + "/pf";
        pf_pubs.push_back(this->create_publisher<crazyflies_swarm_controller::msg::PerceptiveField>(pub_topic, 10));

        if (mode == "consensus"){
            formation_poses.push_back(get_formation_pose(i-1));
        }
    }

    // Publisher for visualizations
    marker_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("/communication_topology", 10);

    // Timer to process data periodically
    timer = this->create_wall_timer(
        std::chrono::milliseconds(10), std::bind(&PerceptiveFieldNode::timerCallback, this));

    // Timer to process data periodically
    timer_viz = this->create_wall_timer(
        std::chrono::milliseconds(10), std::bind(&PerceptiveFieldNode::publish_visualizations, this));

    // Resize odometry data vector
    odom_data.resize(number_of_robots);

    RCLCPP_INFO(this->get_logger(), "Perceptive Field Node Initialized");

    // Set up parameter callback
    param_callback_handle_ = this->add_on_set_parameters_callback(
        std::bind(&PerceptiveFieldNode::param_callback, this, std::placeholders::_1));
}

rcl_interfaces::msg::SetParametersResult PerceptiveFieldNode::param_callback(const std::vector<rclcpp::Parameter> &parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    modified_formation = true;

    RCLCPP_INFO(this->get_logger(), "Testtt");

    for (const auto &param : parameters)
    {
        if (param.get_name() == "formation_name")
        {
            formation_name = param.as_string();
            RCLCPP_INFO(this->get_logger(), "Updated formation: %s", formation_name.c_str());
        }
        else if (param.get_name() == "side_length")
        {
            side_length = param.as_double();  // Fix: Convert parameter to double
            RCLCPP_INFO(this->get_logger(), "Updated side_length: %f", side_length);
        }
        else if (param.get_name() == "spacing")
        {
            spacing = param.as_double();  // Fix: Convert parameter to double
            RCLCPP_INFO(this->get_logger(), "Updated spacing: %f", spacing);
        }
        else if (param.get_name() == "radius")
        {
            radius = param.as_double();  // Fix: Convert parameter to double
            RCLCPP_INFO(this->get_logger(), "Updated radius: %f", radius);
        }
    }
    
    return result;

}

void PerceptiveFieldNode::update_adjMatrix(std::vector<double>& new_adjMatrix_Flattened) {
    this->adjMatrix.clear();
    for (int i = 0; i < this->number_of_robots; i++) {
        std::vector<double> row;
        for (int j = 0; j < this->number_of_robots; j++) {
            row.push_back(new_adjMatrix_Flattened[i * (this->number_of_robots) + j]);
        }
        this->adjMatrix.push_back(row);
    }
}

void PerceptiveFieldNode::occupancyGridCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    // Create a temporary variable to hold the processed map
    nav_msgs::msg::OccupancyGrid processed_map = *msg;
    RCLCPP_INFO(this->get_logger(), "All parameters are successfully loaded:");

    int map_width = processed_map.info.width;
    int map_height = processed_map.info.height;

    // Prepare a copy of the map data for processing
    std::vector<int8_t> dilated_data = processed_map.data;

    // Iterate through all cells in the map
    for (int y = 0; y < map_height; ++y) {
        for (int x = 0; x < map_width; ++x) {
            int index = y * map_width + x;
            if (processed_map.data[index] > obstacle_threshold) { // Check if the cell is an obstacle
                // Apply dilation: Mark neighboring cells as obstacles
                for (int dy = -dilation_radius; dy <= dilation_radius; ++dy) {
                    for (int dx = -dilation_radius; dx <= dilation_radius; ++dx) {
                        int nx = x + dx;
                        int ny = y + dy;
                        if (nx >= 0 && nx < map_width && ny >= 0 && ny < map_height) {
                            int neighbor_index = ny * map_width + nx;
                            dilated_data[neighbor_index] = 100; // Mark as obstacle
                        }
                    }
                }
            }
        }
    }

    // Replace the map data with the dilated version
    processed_map.data = dilated_data;

    // Safely update the member variable only after processing is complete
    map = processed_map;
}

void PerceptiveFieldNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg, int robot_id) {
    RCLCPP_INFO(this->get_logger(), "Tesrting");
    odom_data[robot_id-1] = *msg;
}

bool PerceptiveFieldNode::hasLineOfSight(const geometry_msgs::msg::Point& start, const geometry_msgs::msg::Point& end) {

    int map_width = map.info.width;
    int map_height = map.info.height;
    double resolution = map.info.resolution;
    geometry_msgs::msg::Point origin = map.info.origin.position;

    // Convert world coordinates to grid coordinates
    int start_x = static_cast<int>((start.x - origin.x) / resolution);
    int start_y = static_cast<int>((start.y - origin.y) / resolution);
    int end_x = static_cast<int>((end.x - origin.x) / resolution);
    int end_y = static_cast<int>((end.y - origin.y) / resolution);

    // Ray-cast from start to end using Bresenham's algorithm
    int dx = abs(end_x - start_x), sx = start_x < end_x ? 1 : -1;
    int dy = -abs(end_y - start_y), sy = start_y < end_y ? 1 : -1;
    int err = dx + dy;

    while (true) {
        // Check if the cell is an obstacle
        if (start_x < 0 || start_x >= map_width || start_y < 0 || start_y >= map_height) {
            return false; // Out of bounds means no LOS
        }
        int index = start_y * map_width + start_x;
        if (map.data[index] > obstacle_threshold) {
            return false; // Obstacle blocks LOS
        }

        // Check if the end point is reached
        if (start_x == end_x && start_y == end_y) break;

        int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            start_x += sx;
        }
        if (e2 <= dx) {
            err += dx;
            start_y += sy;
        }
    }

    return true; // Clear line of sight
}

geometry_msgs::msg::Pose PerceptiveFieldNode::get_formation_pose(int robot_id) {
    geometry_msgs::msg::Pose formation_pose;
    
    if (formation_name == "square") {
        int corners = 4; // Number of corners
        double half_side = side_length / 2.0;

        if (robot_id < corners) {
            // Place the first 4 robots at the corners
            double x = half_side * ((robot_id)%2 ? -1 : 1);
            double y = half_side * ((robot_id)/2 ? 1 : -1);
            formation_pose.position.x = x;
            formation_pose.position.y = y;
        } 
        else {
            // Remaining robots are distributed along the edges
            int remaining_robots = number_of_robots - corners;
            int robots_per_edge = (remaining_robots + 3) / 4; // Divide among 4 edges
            int edge = (robot_id - corners) / robots_per_edge; // Determine edge (0 to 3)
            int position_on_edge = (robot_id - corners) % robots_per_edge;
            double edge_spacing = side_length / (robots_per_edge + 1); // Spacing along the edge

            switch (edge) {
                case 0: // Top edge
                    formation_pose.position.x = -half_side + (position_on_edge + 1) * edge_spacing;
                    formation_pose.position.y = half_side;
                    break;
                case 1: // Right edge
                    formation_pose.position.x = half_side;
                    formation_pose.position.y = half_side - (position_on_edge + 1) * edge_spacing;
                    break;
                case 2: // Bottom edge
                    formation_pose.position.x = half_side - (position_on_edge + 1) * edge_spacing;
                    formation_pose.position.y = -half_side;
                    break;
                case 3: // Left edge
                    formation_pose.position.x = -half_side;
                    formation_pose.position.y = -half_side + (position_on_edge + 1) * edge_spacing;
                    break;
                default:
                    RCLCPP_ERROR(rclcpp::get_logger("PerceptiveFieldNode"),
                                 "Invalid edge computation in square formation.");
                    formation_pose.position.x = 0.0;
                    formation_pose.position.y = 0.0;
            }
        }
    }
    else if (formation_name == "line") {
        formation_pose.position.x = spacing * (robot_id - (number_of_robots + 1)/2.0);
        formation_pose.position.y = 0.0;
    }
    else if (formation_name == "column") {
        formation_pose.position.y = spacing * (robot_id - (number_of_robots + 1)/2.0);
        formation_pose.position.x = 0.0;
    }
    else if (formation_name == "circle") {
        double angle = 2.0 * M_PI * (robot_id) / number_of_robots;
        formation_pose.position.x = radius * cos(angle);
        formation_pose.position.y = radius * sin(angle);
    }
    else if (formation_name == "hexagon") {
        double angle = 2.0 * M_PI * (robot_id) / 6.0;
        formation_pose.position.x = side_length * cos(angle);
        formation_pose.position.y = side_length * sin(angle);
    }
    else if (formation_name == "triangle") {
        double height = sqrt(3) / 2.0 * side_length; // Height of the equilateral triangle
        int corners = 3; // Number of corners

        // Define triangle corners
        std::vector<std::pair<double, double>> corners_positions = {
            {-side_length / 2.0, 0.0},                  // Corner A
            {side_length / 2.0, 0.0},                   // Corner B
            {0.0, height}                               // Corner C
        };

        if (robot_id < corners) {
            // Assign first 3 robots to triangle corners
            formation_pose.position.x = corners_positions[robot_id].first;
            formation_pose.position.y = corners_positions[robot_id].second;
        } else {
            // Distribute remaining robots along the edges
            int remaining_robots = number_of_robots - corners;
            int robots_per_edge = (remaining_robots + 2) / 3; // Divide evenly among edges
            int edge = (robot_id - corners) / robots_per_edge; // Determine which edge (0 to 2)
            int position_on_edge = (robot_id - corners) % robots_per_edge;
            double edge_spacing = 1.0 / (robots_per_edge + 1); // Fractional spacing along the edge

            // Start and end points of the current edge
            auto start = corners_positions[edge];
            auto end = corners_positions[(edge + 1) % 3];

            // Interpolate position along the edge
            formation_pose.position.x = start.first + (end.first - start.first) * (position_on_edge + 1) * edge_spacing;
            formation_pose.position.y = start.second + (end.second - start.second) * (position_on_edge + 1) * edge_spacing;
        }
        formation_pose.position.z = 1.0; // Default height
        formation_pose.orientation.w = 1.0; // Default orientation (no rotation)
    }

    else if (formation_name == "star") {
        double angle = 2.0 * M_PI * (robot_id) / number_of_robots;
        formation_pose.position.x = side_length * cos(angle);
        formation_pose.position.y = side_length * sin(angle);
    }
    else if (formation_name == "grid") {
        int row = (robot_id) / static_cast<int>(sqrt(number_of_robots));
        int col = (robot_id) % static_cast<int>(sqrt(number_of_robots));
        formation_pose.position.x = spacing * (col - (sqrt(number_of_robots)-1)/2.0);
        formation_pose.position.y = spacing * (row - (sqrt(number_of_robots)-1)/2.0);
    }
    else {
        RCLCPP_ERROR(rclcpp::get_logger("PerceptiveFieldNode"), 
                    "Unknown formation type: %s", formation_name.c_str());
        formation_pose.position.x = 0.0;
        formation_pose.position.y = 0.0;
    }

    formation_pose.position.z = 1.0;  // Default height
    formation_pose.orientation.w = 1.0;  // Default orientation (no rotation)
    return formation_pose;
}

void PerceptiveFieldNode::timerCallback() {
    // Ensure all odometry data is available
    if (odom_data.size() != static_cast<std::size_t>(number_of_robots) && map.data.empty()) {
        RCLCPP_WARN(this->get_logger(), "Waiting for all odometry data to be available...");
        return;
    }

    if ((mode == "consensus") && modified_formation){
        formation_poses.clear();  
        for (int i = 1; i < number_of_robots+1; ++i) {
            formation_poses.push_back(get_formation_pose(i-1));
    }

    modified_formation = false;

    }

    std::vector<double> new_adjMatrix_Flattened;
    if (mode == "consensus") {
        if (dynamic_adjMatrix && change_adjMatrix_with_pf) {
            new_adjMatrix_Flattened.resize(number_of_robots * number_of_robots, 0.0);
        }
    }else{
        new_adjMatrix_Flattened.resize(number_of_robots * number_of_robots, 0.0);
    }

    for (int i = 0; i < number_of_robots; ++i) {
        const auto& current_odom = odom_data[i];
        crazyflies_swarm_controller::msg::PerceptiveField pf_msg;

        geometry_msgs::msg::Point current_position = current_odom.pose.pose.position;
        tf2::Quaternion q(
            current_odom.pose.pose.orientation.x,
            current_odom.pose.pose.orientation.y,
            current_odom.pose.pose.orientation.z,
            current_odom.pose.pose.orientation.w
        );

        double yaw = std::atan2(current_odom.twist.twist.linear.y, current_odom.twist.twist.linear.x);

        // Collect neighbors within perceptive radius
        std::vector<nav_msgs::msg::Odometry> neighbors;
        neighbors.push_back(odom_data[i]);

        // Adding formation pose of the current robot to the message
        if (mode == "consensus"){
            pf_msg.formation_pose.push_back(formation_poses[i]);
        }

        for (int j = 0; j < number_of_robots; ++j) {
            if (i == j) {
                continue;
            }

            const auto& other_odom = odom_data[j];
            double dx = other_odom.pose.pose.position.x - current_position.x;
            double dy = other_odom.pose.pose.position.y - current_position.y;
            double distance_squared = dx * dx + dy * dy;

            if (mode == "consensus"){
                if ((change_adjMatrix_with_pf== false) && (dynamic_adjMatrix== false) && (adjMatrix[j][i] <= 0)){
                    continue;
                }else{
                    if (dynamic_adjMatrix && change_adjMatrix_with_pf){
                        if ((distance_squared <= (perceptive_radius * perceptive_radius))) {
                            // Transform coordinates to local frame based on current yaw
                            double dx_local = dx * std::cos(-yaw) - dy * std::sin(-yaw);
                            double dy_local = dx * std::sin(-yaw) + dy * std::cos(-yaw);

                            // Determine if the obstacle is within the FOV
                            double d_fov = std::atan2(dy_local, dx_local);

                            if (((d_fov >= lower_bound_1 && d_fov <= upper_bound_1) ||
                                (d_fov >= lower_bound_2 && d_fov <= upper_bound_2)) &&
                                hasLineOfSight(current_position, other_odom.pose.pose.position)) {
                                    new_adjMatrix_Flattened[j * number_of_robots + i] = 1.0;
                                    neighbors.push_back(other_odom);
                                    pf_msg.formation_pose.push_back(formation_poses[j]);
                            }else{
                                continue;
                            }
                        }else{
                            continue;
                        }
                    }else{
                        RCLCPP_INFO(this->get_logger(), "Hello, Atharvva");
                        neighbors.push_back(other_odom);
                        pf_msg.formation_pose.push_back(formation_poses[j]);
                    }
                }
            }else{
                if ((distance_squared <= (perceptive_radius * perceptive_radius))) {
                    // RCLCPP_INFO(this->get_logger(), "Hello, Atharvva");
                    // Transform coordinates to local frame based on current yaw
                    double dx_local = dx * std::cos(-yaw) - dy * std::sin(-yaw);
                    double dy_local = dx * std::sin(-yaw) + dy * std::cos(-yaw);

                    // Determine if the obstacle is within the FOV
                    double d_fov = std::atan2(dy_local, dx_local);

                    // if (((d_fov >= lower_bound_1 && d_fov <= upper_bound_1) ||
                    //     (d_fov >= lower_bound_2 && d_fov <= upper_bound_2)) &&
                    //     hasLineOfSight(current_position, other_odom.pose.pose.position)) {
                    //         RCLCPP_INFO(this->get_logger(), "Neighbors for robot %d: %d", i, j);
                    //         neighbors.push_back(other_odom);
                    //         new_adjMatrix_Flattened[j * number_of_robots + i] = 1.0;
                    // }else{
                    //     continue;
                    // }

                    RCLCPP_INFO(this->get_logger(), "Neighbors for robot %d: %d", i, j);
                    neighbors.push_back(other_odom);
                    new_adjMatrix_Flattened[j * number_of_robots + i] = 1.0;
                }
            }
        }
        
        RCLCPP_INFO(this->get_logger(), "Neighbors for robot %d: %zu", i, neighbors.size());
        // RCLCPP_INFO(this->get_logger(), "Formation poses for robot %d: %zu", i, pf_msg.formation_pose.size());
        // RCLCPP_INFO(this->get_logger(), "Formation pose for robot %d: %f, %f", i, formation_poses[i].position.x, formation_poses[i].position.y);

        if (mode == "consensus") {
            if (dynamic_adjMatrix && change_adjMatrix_with_pf) {
                update_adjMatrix(new_adjMatrix_Flattened);
            }
        }else{
            update_adjMatrix(new_adjMatrix_Flattened);
        }
        
        // Process obstacles from the map within perceptive radius using ray casting
        std::vector<geometry_msgs::msg::Pose> obstacles;
        double resolution = map.info.resolution;
        geometry_msgs::msg::Point origin = map.info.origin.position;
        int map_width = map.info.width;
        int map_height = map.info.height;

        double angle_step = 2 * M_PI / num_rays;
        double step_size = resolution / 2.0;

        for (int ray = 0; ray < num_rays; ++ray) {
            double ray_angle = yaw + ray * angle_step;
            ray_angle = std::atan2(std::sin(ray_angle), std::cos(ray_angle)); // Normalize angle

            geometry_msgs::msg::Pose closest_obstacle;
            bool obstacle_found = false;

            for (double r = 0; r <= perceptive_radius; r += step_size) {
                // Calculate the grid cell coordinates
                double ray_x = current_position.x + r * cos(ray_angle);
                double ray_y = current_position.y + r * sin(ray_angle);

                int grid_x = static_cast<int> ((ray_x - origin.x) / resolution);
                int grid_y = static_cast<int> ((ray_y - origin.y) / resolution);

                if (grid_x < 0 || grid_x >= map_width || grid_y < 0 || grid_y >= map_height) {
                    break; // Out of map bounds
                }

                int index = grid_y * map_width + grid_x;
                if (map.data[index] > obstacle_threshold) { // Assuming a threshold for occupancy
                    // Transform to local frame
                    double dx_local = (ray_x - current_position.x) * std::cos(-yaw) -
                        (ray_y - current_position.y) * std::sin(-yaw);
                    double dy_local = (ray_x - current_position.x) * std::sin(-yaw) +
                        (ray_y - current_position.y) * std::cos(-yaw);

                    // Determine if the obstacle is within the FOV
                    double d_fov = std::atan2(dy_local, dx_local);

                    if ((d_fov >= lower_bound_1 && d_fov <= upper_bound_1) ||
                        (d_fov >= lower_bound_2 && d_fov <= upper_bound_2)) {
                        
                        dx_local = (ray_x - current_position.x) * std::cos(0) -
                        (ray_y - current_position.y) * std::sin(0);
                        dy_local = (ray_x - current_position.x) * std::sin(0) +
                        (ray_y - current_position.y) * std::cos(0);

                        closest_obstacle.position.x = dx_local;
                        closest_obstacle.position.y = dy_local;
                        closest_obstacle.position.z = 0;

                        obstacle_found = true;
                        break;
                    }
                }
            }

            if (obstacle_found) {
                obstacles.push_back(closest_obstacle);
            }
        }

        // Assign neighbors and obstacles to perceptive field message
        pf_msg.neighbours = neighbors;
        pf_msg.obstacles = obstacles;
        // Publish perceptive field message
        pf_pubs[i]->publish(pf_msg);
    }
}

void PerceptiveFieldNode::publish_visualizations() {
    // Publish visualizations
    // Create marker array for communication topology visualization
    visualization_msgs::msg::MarkerArray marker_array;
    int marker_id = 0;

    // Iterate through adjacency matrix to create arrows for each connection
    for (int i = 0; i < number_of_robots; i++) {
        for (int j = i; j < number_of_robots; j++) {
            // Skip if no connection exists
            if (adjMatrix[i][j] <= 0 && adjMatrix[j][i] <= 0) {
                continue;
            }

            // Create arrow marker
            visualization_msgs::msg::Marker arrow;
            arrow.header.frame_id = "world";
            arrow.header.stamp = this->get_clock()->now();
            arrow.ns = "communication_topology";
            arrow.id = marker_id++;

            if (adjMatrix[i][j] > 0 && adjMatrix[j][i] > 0) {
                // Bidirectional connection: Blue line without arrowhead
                arrow.type = visualization_msgs::msg::Marker::LINE_STRIP;
                arrow.scale.x = 0.05;  // Line width
                arrow.color.r = 0.0;
                arrow.color.g = 0.0;
                arrow.color.b = 1.0;  // Blue
                arrow.color.a = 1.0;  // Fully opaque
            } else {
                // Unidirectional connection: Red arrow
                arrow.type = visualization_msgs::msg::Marker::ARROW;
                arrow.scale.x = 0.05;  // Shaft diameter
                arrow.scale.y = 0.2;   // Head diameter
                arrow.scale.z = 0.2;   // Head length
                arrow.color.r = 1.0;  // Red
                arrow.color.g = 0.0;
                arrow.color.b = 0.0;
                arrow.color.a = 1.0;  // Fully opaque
            }

            // Set arrow start and end points
            geometry_msgs::msg::Point start_point;
            geometry_msgs::msg::Point end_point;

            start_point = odom_data[i].pose.pose.position;
            end_point = odom_data[j].pose.pose.position;

            if ((adjMatrix[i][j] > 0 && adjMatrix[j][i] > 0) || (adjMatrix[i][j] > 0)) {
                arrow.points.push_back(start_point);
                arrow.points.push_back(end_point);
            }
            else {
                arrow.points.push_back(end_point);
                arrow.points.push_back(start_point);
            }

            marker_array.markers.push_back(arrow);
        }
    }

    // Publish marker array
    marker_pub->publish(marker_array);
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PerceptiveFieldNode>();

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}