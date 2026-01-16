#include "mppi_controller/mppi_controller_ros.hpp"

namespace mppi {
MPPIControllerROS::MPPIControllerROS() : Node("mppi_controller") {
    // Initialize TF buffer and listener
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    // set parameters from ros parameter server
        this->declare_parameter("is_simulation", false);
    this->get_parameter("is_simulation", is_simulation_);
        this->declare_parameter("is_localize_less_mode", false);
    this->get_parameter("is_localize_less_mode", is_localize_less_mode_);

        this->declare_parameter("control_sampling_time", 0.1);
    this->get_parameter("control_sampling_time", control_sampling_time_);

        this->declare_parameter("is_visualize_mppi", false);
    this->get_parameter("is_visualize_mppi", is_visualize_mppi_);
        this->declare_parameter("constant_speed_mode", false);
    this->get_parameter("constant_speed_mode", constant_speed_mode_);

    std::string control_cmd_topic;
    std::string in_reference_sdf_topic;
    std::string in_odom_topic;
    std::string is_activate_ad_topic;
    std::string occupacy_grid_id;
    std::string local_costmap_id;
    std::string in_backward_point_topic;

        this->declare_parameter("control_cmd_topic", std::string("drive"));
    this->get_parameter("control_cmd_topic", control_cmd_topic);
        this->declare_parameter("in_reference_sdf_topic", std::string("reference_sdf"));
    this->get_parameter("in_reference_sdf_topic", in_reference_sdf_topic);
        this->declare_parameter("in_odom_topic", std::string("odom"));
    this->get_parameter("in_odom_topic", in_odom_topic);
        this->declare_parameter("robot_frame_id", std::string("base_link"));
    this->get_parameter("robot_frame_id", robot_frame_id_);
        this->declare_parameter("map_frame_id", std::string("map"));
    this->get_parameter("map_frame_id", map_frame_id_);
        this->declare_parameter("costmap_id", std::string("costmap"));
    this->get_parameter("costmap_id", occupacy_grid_id);
        this->declare_parameter("local_costmap_id", std::string("local_costmap"));
    this->get_parameter("local_costmap_id", local_costmap_id);
        this->declare_parameter("backward_point_topic", std::string("backward_point"));
    this->get_parameter("backward_point_topic", in_backward_point_topic);

        this->declare_parameter("is_activate_ad_topic", std::string("is_active_ad"));
    this->get_parameter("is_activate_ad_topic", is_activate_ad_topic);
        this->declare_parameter("collision_rate_threshold", 0.95);
    this->get_parameter("collision_rate_threshold", collision_rate_threshold_);
    this->declare_parameter("speed_queue_size", 10);
    this->get_parameter("speed_queue_size", speed_deque_size_);
    this->declare_parameter("stuck_speed_threshold", 0.1);
    this->get_parameter("stuck_speed_threshold", stuck_speed_threshold_);
    this->declare_parameter("steer_1st_delay", 0.1);
    this->get_parameter("steer_1st_delay", steer_1st_delay_);

    // fill deque
    for (int i = 0; i < speed_deque_size_; i++) {
        const double enough_speed = stuck_speed_threshold_ + 1.0;
        speed_deque_.push_back(enough_speed);
    }

    // load params
    Params params;
    // Common params for all MPC methods
    params.common.is_localize_less_mode = is_localize_less_mode_;
    params.common.steer_1st_delay = steer_1st_delay_;

        this->declare_parameter("common/thread_num", 12);
    this->get_parameter("common/thread_num", params.common.thread_num);
        this->declare_parameter("reference_speed", 5.0);
    this->get_parameter("reference_speed", params.common.reference_speed);
    reference_speed_ = params.common.reference_speed;
        this->declare_parameter("common/prediction_step_size", 10);
    this->get_parameter("common/prediction_step_size", params.common.prediction_step_size);
        this->declare_parameter("common/prediction_interval", 0.1);
    this->get_parameter("common/prediction_interval", params.common.prediction_interval);

    steer_1st_delay_ = std::max(steer_1st_delay_, params.common.prediction_interval);

        this->declare_parameter("common/steer_delay", 0.1);
    this->get_parameter("common/steer_delay", params.common.steer_delay);
        this->declare_parameter("common/max_steer_angle", 3.0);
    this->get_parameter("common/max_steer_angle", params.common.max_steer_angle);
        this->declare_parameter("common/min_steer_angle", -3.0);
    this->get_parameter("common/min_steer_angle", params.common.min_steer_angle);
        this->declare_parameter("common/max_accel", 2.0);
    this->get_parameter("common/max_accel", params.common.max_accel);
        this->declare_parameter("common/min_accel", -2.0);
    this->get_parameter("common/min_accel", params.common.min_accel);
        this->declare_parameter("common/speed_prediction_mode", std::string(""));
    this->get_parameter("common/speed_prediction_mode", params.common.speed_prediction_mode);
        this->declare_parameter("common/lr", 0.17145);
    this->get_parameter("common/lr", params.common.lr);
        this->declare_parameter("common/lf", 0.15875);
    this->get_parameter("common/lf", params.common.lf);
        this->declare_parameter("common/v_max", 3.0);
    this->get_parameter("common/v_max", v_max_);
        this->declare_parameter("common/q_dist", 1.0);
    this->get_parameter("common/q_dist", params.common.q_dist);
        this->declare_parameter("common/q_angle", 0.0);
    this->get_parameter("common/q_angle", params.common.q_angle);
    //     this->declare_parameter("common/q_speed", 10.0);
    // this->get_parameter("common/q_speed", params.q_speed);
        this->declare_parameter("common/collision_weight", 0.01);
    this->get_parameter("common/collision_weight", params.common.collision_weight);
        this->declare_parameter("common/q_terminal_dist", 1.0);
    this->get_parameter("common/q_terminal_dist", params.common.q_terminal_dist);
        this->declare_parameter("common/q_terminal_angle", 0.0);
    this->get_parameter("common/q_terminal_angle", params.common.q_terminal_angle);
    //     this->declare_parameter("common/q_terminal_speed", 10.0);
    // this->get_parameter("common/q_terminal_speed", params.q_terminal_speed);

    // Forward MPPI params
        this->declare_parameter("forward_mppi/sample_batch_num", 1000);
    this->get_parameter("forward_mppi/sample_batch_num", params.forward_mppi.sample_batch_num);
        this->declare_parameter("forward_mppi/lambda", 10.0);
    this->get_parameter("forward_mppi/lambda", params.forward_mppi.lambda);
        this->declare_parameter("forward_mppi/alpha", 0.1);
    this->get_parameter("forward_mppi/alpha", params.forward_mppi.alpha);
        this->declare_parameter("forward_mppi/non_biased_sampling_rate", 0.1);
    this->get_parameter("forward_mppi/non_biased_sampling_rate", params.forward_mppi.non_biased_sampling_rate);
        this->declare_parameter("forward_mppi/steer_cov", 0.5);
    this->get_parameter("forward_mppi/steer_cov", params.forward_mppi.steer_cov);
    //     this->declare_parameter("forward_mppi/accel_cov", 0.5);
    // this->get_parameter("forward_mppi/accel_cov", params.accel_cov);
        this->declare_parameter("forward_mppi/num_itr_for_grad_estimation", 1);
    this->get_parameter("forward_mppi/num_itr_for_grad_estimation", params.forward_mppi.num_itr_for_grad_estimation);
        this->declare_parameter("forward_mppi/step_size_for_grad_estimation", 0.1);
    this->get_parameter("forward_mppi/step_size_for_grad_estimation", params.forward_mppi.step_size_for_grad_estimation);
        this->declare_parameter("forward_mppi/sample_num_for_grad_estimation", 10);
    this->get_parameter("forward_mppi/sample_num_for_grad_estimation", params.forward_mppi.sample_num_for_grad_estimation);
        this->declare_parameter("forward_mppi/steer_cov_for_grad_estimation", 0.05);
    this->get_parameter("forward_mppi/steer_cov_for_grad_estimation", params.forward_mppi.steer_cov_for_grad_estimation);

    // Reverse MPPI params
        this->declare_parameter("reverse_mppi/sample_batch_num", 1000);
    this->get_parameter("reverse_mppi/sample_batch_num", params.reverse_mppi.sample_batch_num);
        this->declare_parameter("reverse_mppi/negative_ratio", 1.0);
    this->get_parameter("reverse_mppi/negative_ratio", params.reverse_mppi.negative_ratio);
        this->declare_parameter("reverse_mppi/is_sample_rejection", true);
    this->get_parameter("reverse_mppi/is_sample_rejection", params.reverse_mppi.is_sample_rejection);
        this->declare_parameter("reverse_mppi/sample_inflation_ratio", 2.0);
    this->get_parameter("reverse_mppi/sample_inflation_ratio", params.reverse_mppi.sample_inflation_ratio);
        this->declare_parameter("reverse_mppi/iteration_num", 5);
    this->get_parameter("reverse_mppi/iteration_num", params.reverse_mppi.iteration_num);
        this->declare_parameter("reverse_mppi/step_size", 0.5);
    this->get_parameter("reverse_mppi/step_size", params.reverse_mppi.step_size);
        this->declare_parameter("reverse_mppi/warm_start_ratio", 0.5);
    this->get_parameter("reverse_mppi/warm_start_ratio", params.reverse_mppi.warm_start_ratio);
        this->declare_parameter("reverse_mppi/lambda", 10.0);
    this->get_parameter("reverse_mppi/lambda", params.reverse_mppi.lambda);
        this->declare_parameter("reverse_mppi/alpha", 0.1);
    this->get_parameter("reverse_mppi/alpha", params.reverse_mppi.alpha);
        this->declare_parameter("reverse_mppi/non_biased_sampling_rate", 0.1);
    this->get_parameter("reverse_mppi/non_biased_sampling_rate", params.reverse_mppi.non_biased_sampling_rate);
        this->declare_parameter("reverse_mppi/steer_cov", 0.5);
    this->get_parameter("reverse_mppi/steer_cov", params.reverse_mppi.steer_cov);
    //     this->declare_parameter("reverse_mppi/accel_cov", 0.5);
    // this->get_parameter("reverse_mppi/accel_cov", params.accel_cov);

    // Stein variational MPC params
        this->declare_parameter("stein_variational_mpc/sample_batch_num", 1000);
    this->get_parameter("stein_variational_mpc/sample_batch_num", params.stein_variational_mpc.sample_batch_num);
        this->declare_parameter("stein_variational_mpc/lambda", 10.0);
    this->get_parameter("stein_variational_mpc/lambda", params.stein_variational_mpc.lambda);
        this->declare_parameter("stein_variational_mpc/alpha", 0.1);
    this->get_parameter("stein_variational_mpc/alpha", params.stein_variational_mpc.alpha);
        this->declare_parameter("stein_variational_mpc/non_biased_sampling_rate", 0.1);
    this->get_parameter("stein_variational_mpc/non_biased_sampling_rate", params.stein_variational_mpc.non_biased_sampling_rate);
        this->declare_parameter("stein_variational_mpc/steer_cov", 0.5);
    this->get_parameter("stein_variational_mpc/steer_cov", params.stein_variational_mpc.steer_cov);
    //     this->declare_parameter("stein_variational_mpc/accel_cov", 0.5);
    // this->get_parameter("stein_variational_mpc/accel_cov", params.accel_cov);
        this->declare_parameter("stein_variational_mpc/num_svgd_iteration", 100);
    this->get_parameter("stein_variational_mpc/num_svgd_iteration", params.stein_variational_mpc.num_svgd_iteration);
        this->declare_parameter("stein_variational_mpc/sample_num_for_grad_estimation", 10);
    this->get_parameter("stein_variational_mpc/sample_num_for_grad_estimation", params.stein_variational_mpc.sample_num_for_grad_estimation);
        this->declare_parameter("stein_variational_mpc/steer_cov_for_grad_estimation", 0.05);
    this->get_parameter("stein_variational_mpc/steer_cov_for_grad_estimation", params.stein_variational_mpc.steer_cov_for_grad_estimation);
        this->declare_parameter("stein_variational_mpc/svgd_step_size", 0.1);
    this->get_parameter("stein_variational_mpc/svgd_step_size", params.stein_variational_mpc.svgd_step_size);
        this->declare_parameter("stein_variational_mpc/is_max_posterior_estimation", false);
    this->get_parameter("stein_variational_mpc/is_max_posterior_estimation", params.stein_variational_mpc.is_max_posterior_estimation);

    // Stein Variational Guided MPPI params
        this->declare_parameter("svg_mppi/sample_batch_num", 1000);
    this->get_parameter("svg_mppi/sample_batch_num", params.svg_mppi.sample_batch_num);
        this->declare_parameter("svg_mppi/lambda", 10.0);
    this->get_parameter("svg_mppi/lambda", params.svg_mppi.lambda);
        this->declare_parameter("svg_mppi/alpha", 0.1);
    this->get_parameter("svg_mppi/alpha", params.svg_mppi.alpha);
        this->declare_parameter("svg_mppi/non_biased_sampling_rate", 0.1);
    this->get_parameter("svg_mppi/non_biased_sampling_rate", params.svg_mppi.non_biased_sampling_rate);
        this->declare_parameter("svg_mppi/steer_cov", 0.5);
    this->get_parameter("svg_mppi/steer_cov", params.svg_mppi.steer_cov);
    //     this->declare_parameter("svg_mppi/accel_cov", 0.5);
    // this->get_parameter("svg_mppi/accel_cov", params.accel_cov);
        this->declare_parameter("svg_mppi/guide_sample_num", 1);
    this->get_parameter("svg_mppi/guide_sample_num", params.svg_mppi.guide_sample_num);
        this->declare_parameter("svg_mppi/grad_lambda", 3.0);
    this->get_parameter("svg_mppi/grad_lambda", params.svg_mppi.grad_lambda);
        this->declare_parameter("svg_mppi/sample_num_for_grad_estimation", 10);
    this->get_parameter("svg_mppi/sample_num_for_grad_estimation", params.svg_mppi.sample_num_for_grad_estimation);
        this->declare_parameter("svg_mppi/steer_cov_for_grad_estimation", 0.05);
    this->get_parameter("svg_mppi/steer_cov_for_grad_estimation", params.svg_mppi.steer_cov_for_grad_estimation);
        this->declare_parameter("svg_mppi/svgd_step_size", 0.1);
    this->get_parameter("svg_mppi/svgd_step_size", params.svg_mppi.svgd_step_size);
        this->declare_parameter("svg_mppi/num_svgd_iteration", 100);
    this->get_parameter("svg_mppi/num_svgd_iteration", params.svg_mppi.num_svgd_iteration);
        this->declare_parameter("svg_mppi/is_use_nominal_solution", true);
    this->get_parameter("svg_mppi/is_use_nominal_solution", params.svg_mppi.is_use_nominal_solution);
        this->declare_parameter("svg_mppi/is_covariance_adaptation", true);
    this->get_parameter("svg_mppi/is_covariance_adaptation", params.svg_mppi.is_covariance_adaptation);
        this->declare_parameter("svg_mppi/gaussian_fitting_lambda", 0.1);
    this->get_parameter("svg_mppi/gaussian_fitting_lambda", params.svg_mppi.gaussian_fitting_lambda);
        this->declare_parameter("svg_mppi/min_steer_cov", 0.001);
    this->get_parameter("svg_mppi/min_steer_cov", params.svg_mppi.min_steer_cov);
        this->declare_parameter("svg_mppi/max_steer_cov", 0.1);
    this->get_parameter("svg_mppi/max_steer_cov", params.svg_mppi.max_steer_cov);
    
    // Collision cost 파라미터 (멤버 변수에 직접 할당)
        this->declare_parameter("collision/risk_start_value", 20.0);
    this->get_parameter("collision/risk_start_value", risk_start_value_);
        this->declare_parameter("collision/lethal_value", 95.0);
    this->get_parameter("collision/lethal_value", lethal_value_);
        this->declare_parameter("collision/drop_cost", 1000000.0);
    this->get_parameter("collision/drop_cost", drop_cost_);
        this->declare_parameter("collision/barrier_power", 4.0);
    this->get_parameter("collision/barrier_power", barrier_power_);
        this->declare_parameter("collision/barrier_weight", 3000.0);
    this->get_parameter("collision/barrier_weight", barrier_weight_);

        this->declare_parameter("mpc_mode", std::string(""));
    std::string mpc_mode;
    this->get_parameter("mpc_mode", mpc_mode);
    if (mpc_mode == "forward_mppi") {
        mpc_solver_ptr_ = std::make_unique<mppi::cpu::ForwardMPPI>(params.common, params.forward_mppi);
    } else if (mpc_mode == "reverse_mppi") {
        mpc_solver_ptr_ = std::make_unique<mppi::cpu::ReverseMPPI>(params.common, params.reverse_mppi);
    } else if (mpc_mode == "sv_mpc") {
        mpc_solver_ptr_ = std::make_unique<mppi::cpu::SteinVariationalMPC>(params.common, params.stein_variational_mpc);
    } else if (mpc_mode == "svg_mppi") {
        mpc_solver_ptr_ = std::make_unique<mppi::cpu::SVGuidedMPPI>(params.common, params.svg_mppi);
    } else {
        RCLCPP_ERROR(this->get_logger(), "Invalid MPC mode: %s", mpc_mode.c_str());
        exit(1);
    }

    // set publishers and subscribers
    pub_ackermann_cmd_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(control_cmd_topic, rclcpp::QoS(1).transient_local());
    timer_control_ = this->create_wall_timer(std::chrono::duration<double>(control_sampling_time_), std::bind(&MPPIControllerROS::timer_callback, this));
    sub_activated_ = this->create_subscription<std_msgs::msg::Bool>(is_activate_ad_topic, 1, std::bind(&MPPIControllerROS::callback_activate_signal, this, std::placeholders::_1));
    if (is_localize_less_mode_) {
        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(in_odom_topic, 1, std::bind(&MPPIControllerROS::callback_odom, this, std::placeholders::_1));  // subscribe only odometry
        sub_grid_map_ = this->create_subscription<grid_map_msgs::msg::GridMap>(local_costmap_id, 1, std::bind(&MPPIControllerROS::callback_grid_map, this, std::placeholders::_1));
    } else {
        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(in_odom_topic, 1, std::bind(&MPPIControllerROS::callback_odom_with_pose, this, std::placeholders::_1));  // subscribe odometry and localized pose
        sub_reference_sdf_ = this->create_subscription<grid_map_msgs::msg::GridMap>(in_reference_sdf_topic, 1, std::bind(&MPPIControllerROS::callback_reference_sdf, this, std::placeholders::_1));

        sub_grid_map_ = this->create_subscription<grid_map_msgs::msg::GridMap>(local_costmap_id, 1, std::bind(&MPPIControllerROS::callback_grid_map, this, std::placeholders::_1));
    }

    sub_start_cmd_ = this->create_subscription<std_msgs::msg::Empty>("mppi/start", 1, std::bind(&MPPIControllerROS::start_cmd_callback, this, std::placeholders::_1));
    sub_stop_cmd_ = this->create_subscription<std_msgs::msg::Empty>("mppi/stop", 1, std::bind(&MPPIControllerROS::stop_cmd_callback, this, std::placeholders::_1));

    // For debug
    pub_best_path_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("mppi/best_path", rclcpp::QoS(1).transient_local());
    pub_nominal_path_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("mppi/nominal_path", rclcpp::QoS(1).transient_local());
    pub_candidate_paths_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("mppi/candidate_paths", rclcpp::QoS(1).transient_local());
    pub_proposal_state_distributions_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("mppi/proposal_state_distributions", rclcpp::QoS(1).transient_local());
    pub_control_covariances_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("mppi/control_covariances", rclcpp::QoS(1).transient_local());
    pub_calculation_time_ = this->create_publisher<std_msgs::msg::Float32>("mppi/calculation_time", rclcpp::QoS(1).transient_local());
    pub_speed_ = this->create_publisher<std_msgs::msg::Float32>("mppi/speed", rclcpp::QoS(1).transient_local());
    pub_collision_rate_ = this->create_publisher<std_msgs::msg::Float32>("mppi/collision_rate", rclcpp::QoS(1).transient_local());
    pub_cost_ = this->create_publisher<std_msgs::msg::Float32>("mppi/cost", rclcpp::QoS(1).transient_local());
    pub_mppi_metrics_ = this->create_publisher<mppi_metrics_msgs::msg::MPPIMetrics>("mppi/eval_metrics", rclcpp::QoS(1).transient_local());
    pub_collision_layer_values_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("mppi/collision_layer_values", rclcpp::QoS(1).transient_local());
    
    // Additional debug publishers (use best_effort for real-time monitoring)
    pub_path_following_cost_ = this->create_publisher<std_msgs::msg::Float32>("mppi/debug/path_following_cost", rclcpp::QoS(10));
    pub_min_distance_to_ref_ = this->create_publisher<std_msgs::msg::Float32>("mppi/debug/min_distance_to_ref", rclcpp::QoS(10));
    pub_max_collision_layer_value_ = this->create_publisher<std_msgs::msg::Float32>("mppi/debug/max_collision_layer_value", rclcpp::QoS(10));
    pub_steering_angle_ = this->create_publisher<std_msgs::msg::Float32>("mppi/debug/steering_angle", rclcpp::QoS(10));
    pub_speed_cmd_ = this->create_publisher<std_msgs::msg::Float32>("mppi/debug/speed_cmd", rclcpp::QoS(10));
    pub_ref_speed_ = this->create_publisher<std_msgs::msg::Float32>("mppi/debug/ref_speed", rclcpp::QoS(10));
}

// Get current pose and velocity used with localization model
void MPPIControllerROS::callback_odom_with_pose(const nav_msgs::msg::Odometry::SharedPtr odom) {
    /*Get current pose via tf*/
    geometry_msgs::msg::TransformStamped trans_form_stamped;
    try {
        trans_form_stamped = tf_buffer_->lookupTransform(map_frame_id_, robot_frame_id_, tf2::TimePointZero);
    } catch (const tf2::TransformException& ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), int(3.0 * 1000), "[MPPIController]: %s", ex.what());
        return;
    };

    /*Update status*/
    robot_state_.x = trans_form_stamped.transform.translation.x;
    robot_state_.y = trans_form_stamped.transform.translation.y;
    const double _yaw = tf2::getYaw(trans_form_stamped.transform.rotation);
    robot_state_.yaw = std::atan2(std::sin(_yaw), std::cos(_yaw));
    robot_state_.vel = odom->twist.twist.linear.x;

    is_robot_state_ok_ = true;
}

// Get only current velocity used with localization less model
void MPPIControllerROS::callback_odom(const nav_msgs::msg::Odometry::SharedPtr odom) {
    /*Update status*/
    robot_state_.x = 0.0;
    robot_state_.y = 0.0;
    robot_state_.yaw = 0.0;
    robot_state_.vel = odom->twist.twist.linear.x;

    is_robot_state_ok_ = true;
}

void MPPIControllerROS::callback_activate_signal(const std_msgs::msg::Bool::SharedPtr is_activate) {
    is_activate_ad_ = static_cast<bool>(is_activate->data);
}

void MPPIControllerROS::callback_grid_map(const grid_map_msgs::msg::GridMap::SharedPtr grid_map) {
    // make grid map for obstacle layer
    if (!grid_map::GridMapRosConverter::fromMessage(*grid_map, obstacle_map_)) {
        RCLCPP_ERROR(this->get_logger(), "[MPPIControllerROS]Failed to convert grid map to grid map");
        return;
    }

    is_costmap_ok_ = true;
}

void MPPIControllerROS::callback_reference_sdf(const grid_map_msgs::msg::GridMap::SharedPtr grid_map) {
    // make grid map for reference path layer
    if (!grid_map::GridMapRosConverter::fromMessage(*grid_map, reference_sdf_)) {
        RCLCPP_ERROR(this->get_logger(), "[MPPIControllerROS]Failed to convert reference sdf to grid map");
        return;
    }
    is_reference_sdf_ok_ = true;
}

void MPPIControllerROS::start_cmd_callback([[maybe_unused]] const std_msgs::msg::Empty::SharedPtr msg) {
    is_start_ = true;
    RCLCPP_INFO(this->get_logger(), "[MPD] start cmd received");
}

void MPPIControllerROS::stop_cmd_callback([[maybe_unused]] const std_msgs::msg::Empty::SharedPtr msg) {
    is_start_ = false;
    RCLCPP_INFO(this->get_logger(), "[MPD] stop cmd received");
}

// Control loop
void MPPIControllerROS::timer_callback() {
    /* Status check */
    if (is_localize_less_mode_) {
        if (!is_robot_state_ok_ || !is_costmap_ok_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), int(5.0 * 1000), "[MPPIControllerROS] Not ready: Robot state: %d, Map: %d", is_robot_state_ok_, is_costmap_ok_);
            return;
        }
    } else {
        if (!is_robot_state_ok_ || !is_reference_sdf_ok_ || !is_costmap_ok_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), int(5.0 * 1000), "[MPPIControllerROS] Not ready: Robot state: %d, "
                              "Reference SDF: %d, Map: %d",
                              is_robot_state_ok_, is_reference_sdf_ok_, is_costmap_ok_);
            return;
        }
    }

    if (!is_activate_ad_ && !is_simulation_) {
        // publish zero control command and return
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), int(5.0 * 1000), "[MPPIControllerROS] waiting to activate signal");
        control_msg_.header.stamp = this->now();
        control_msg_.drive.steering_angle = 0.0;
        control_msg_.drive.speed = 0.0;
        pub_ackermann_cmd_->publish(control_msg_);

        return;
    }

    if (!is_start_) {
        // publish zero control command and
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), int(5.0 * 1000), "[MPPIControllerROS] waiting to start signal from rviz");
        control_msg_.header.stamp = this->now();
        control_msg_.drive.steering_angle = 0.0;
        control_msg_.drive.speed = 0.0;
        pub_ackermann_cmd_->publish(control_msg_);

        // publish predicted state for debug
        const int num_visualized_samples = 100;
        const auto [predict_state_seq_batch, weights] = mpc_solver_ptr_->get_state_seq_candidates(num_visualized_samples);
        publish_candidate_paths(predict_state_seq_batch, weights, pub_candidate_paths_);

        return;
    }

    mtx_.lock();

    stop_watch_.lap();

    // MPCBase에 collision 파라미터 및 v_max 설정
    // 각 solver의 mpc_base_ptr_를 통해 설정 (SVGuidedMPPI는 mpc_base_ptr_를 가지고 있음)
    // 파라미터는 YAML에서 읽은 값이 MPCBase 생성 시 설정됨
    (void)dynamic_cast<mppi::cpu::SVGuidedMPPI*>(mpc_solver_ptr_.get());
    
    mpc_solver_ptr_->set_obstacle_map(obstacle_map_);
    if (!is_localize_less_mode_) {
        mpc_solver_ptr_->set_reference_map(reference_sdf_);
    }
    
    // v_max 및 collision 파라미터는 이미 멤버 변수에 저장됨 (위에서 get_parameter로 읽을 때 할당)
    // 추후 MPCBase에 설정하려면 각 solver에 setter 메서드 추가 필요

    // steer observer
    const double prev_steer_cmd = control_msg_.drive.steering_angle;
    robot_state_.steer = robot_state_.steer + (prev_steer_cmd - robot_state_.steer) * (1 - exp(-control_sampling_time_ / steer_1st_delay_));

    // Solve MPC
    // 시간 분해 계측: reference 계산 시작
    auto t_ref_start = std::chrono::steady_clock::now();
    
    mppi::cpu::State initial_state = mppi::cpu::State::Zero();
    initial_state[STATE_SPACE::x] = robot_state_.x;
    initial_state[STATE_SPACE::y] = robot_state_.y;
    initial_state[STATE_SPACE::yaw] = robot_state_.yaw;
    initial_state[STATE_SPACE::vel] = robot_state_.vel;
    initial_state[STATE_SPACE::steer] = robot_state_.steer;
    
    // 시간 분해 계측: reference 계산 종료
    auto t_ref_end = std::chrono::steady_clock::now();
    double ms_ref = 1e3 * std::chrono::duration<double>(t_ref_end - t_ref_start).count();
    
    // 시간 분해 계측: solve 시작
    auto t_solve_start = std::chrono::steady_clock::now();
    
    const auto [updated_control_seq, collision_rate] = mpc_solver_ptr_->solve(initial_state);
    
    // 시간 분해 계측: solve 종료
    auto t_solve_end = std::chrono::steady_clock::now();
    double ms_solve = 1e3 * std::chrono::duration<double>(t_solve_end - t_solve_start).count();
    
    // 시간 분해 계측: MPCBase의 timing stats 가져오기
    if (auto* svg_mppi = dynamic_cast<mppi::cpu::SVGuidedMPPI*>(mpc_solver_ptr_.get())) {
        auto timing_stats = svg_mppi->get_timing_stats();
        auto collision_stats = svg_mppi->get_collision_stats();
        
        // 파라미터 로깅 (한 번만 출력)
        static bool params_logged = false;
        if (!params_logged) {
            RCLCPP_INFO_ONCE(this->get_logger(),
                "[MPCBase] Collision params: v_max=%.3f r0=%.1f lethal=%.1f drop=%.1e power=%.1f weight=%.1f",
                v_max_, risk_start_value_, lethal_value_, drop_cost_, barrier_power_, barrier_weight_);
            params_logged = true;
        }
        
        // 주기적으로만 로그 출력 (1초에 1회)
        static int log_counter = 0;
        if (++log_counter % 10 == 0) {  // 10Hz 제어 주기이므로 10회 = 1초
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "[Timing Breakdown] Total: %.1fms | Solve: %.1fms | Rollout: %.1fms | Cost: %.1fms | Collision: %.1fms | Ref: %.1fms",
                timing_stats.ms_total, ms_solve, timing_stats.ms_rollout, 
                timing_stats.ms_total_cost, timing_stats.ms_collision_cost, ms_ref);
            
            // 충돌 통계 로깅 (hard_collision_rate와 risk_rate 분리)
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "[Safety] hard_collision_rate=%.3f risk_rate=%.3f risk_severity=%.3f | r0=%.1f lethal=%.1f v_max=%.1f",
                collision_stats.hard_collision_rate, collision_stats.risk_rate, collision_stats.risk_severity_mean,
                risk_start_value_, lethal_value_, v_max_);
        }
    }

    mtx_.unlock();

    // predict state seq
    const auto [best_state_seq, state_cost, collision_cost, input_error] = mpc_solver_ptr_->get_predictive_seq(initial_state, updated_control_seq);

    // Publish control command
    const double steering_angle = updated_control_seq(0, CONTROL_SPACE::steer);
    // const double accel = updated_control_seq(0, CONTROL_SPACE::accel);
    
    // 속도 계산
    double speed_cmd = 0.0;
    if (constant_speed_mode_ || is_localize_less_mode_) {
        // Note: constant speed is used in localize_less_mode because reference sdf
        // is not available
        speed_cmd = reference_speed_;
    } else {
        if (reference_sdf_.isInside(grid_map::Position(robot_state_.x, robot_state_.y))) {
            // speed_cmd = reference_sdf_.atPosition(speed_field_layer_name_,
            // grid_map::Position(ahead_x, ahead_y));
            speed_cmd = reference_sdf_.atPosition(speed_field_layer_name_, grid_map::Position(robot_state_.x, robot_state_.y));
        } else {
            speed_cmd = reference_speed_;
            RCLCPP_WARN(this->get_logger(), 
                "[MPPIControllerROS] Robot is out of reference sdf map. Use "
                "constant speed mode.");
        }
    }
    
    // v_max clamp 적용
    speed_cmd = std::max(0.0, std::min(speed_cmd, v_max_));
    
    control_msg_.header.stamp = this->now();
    control_msg_.drive.steering_angle = std::atan2(std::sin(steering_angle), std::cos(steering_angle));
    control_msg_.drive.speed = speed_cmd;

    pub_ackermann_cmd_->publish(control_msg_);

    const double calculation_time = stop_watch_.lap();

    // ==========  For debug ===============
    if (is_visualize_mppi_) {
        // publish predicted state
        const int num_visualized_samples = 100;
        const auto [predict_state_seq_batch, weights] = mpc_solver_ptr_->get_state_seq_candidates(num_visualized_samples);
        publish_candidate_paths(predict_state_seq_batch, weights, pub_candidate_paths_);

        // Get covariance of proposed distribution
        const auto cov_matrices = mpc_solver_ptr_->get_cov_matrices();

        // publish best state
        publish_traj(best_state_seq, "best_path", "red", pub_best_path_);

        // publish control covariance
        publish_control_covs(best_state_seq, cov_matrices, pub_control_covariances_);

        // publish proposed state distribution
        const auto [mean, xycov_mat] = mpc_solver_ptr_->get_proposed_state_distribution();
        publish_state_seq_dists(mean, xycov_mat, pub_proposal_state_distributions_);

        // publish nominal state
        const auto nominal_control_seq = mpc_solver_ptr_->get_control_seq();
        const auto nominal_state_seq = std::get<0>(mpc_solver_ptr_->get_predictive_seq(initial_state, nominal_control_seq));
        publish_path(nominal_state_seq, "nominal_path", "g", pub_nominal_path_);
    } else {
        // publish best state
        publish_traj(best_state_seq, "best_path", "red", pub_best_path_);
    }

    // publish cost of the best state seq
    std_msgs::msg::Float32 cost_msg;
    cost_msg.data = static_cast<float>(state_cost + collision_cost);
    pub_cost_->publish(cost_msg);

    // publish speed
    std_msgs::msg::Float32 speed_msg;
    speed_msg.data = robot_state_.vel;
    pub_speed_->publish(speed_msg);

    // publish calculate time
    std_msgs::msg::Float32 calculation_time_msg;
    calculation_time_msg.data = static_cast<float>(calculation_time);
    pub_calculation_time_->publish(calculation_time_msg);

    // publish collision rate
    std_msgs::msg::Float32 collision_rate_msg;
    collision_rate_msg.data = static_cast<float>(collision_rate);
    pub_collision_rate_->publish(collision_rate_msg);
    
    // publish collision_layer_values for distribution analysis
    std_msgs::msg::Float32MultiArray collision_values_msg;
    if (auto* svg_mppi = dynamic_cast<mppi::cpu::SVGuidedMPPI*>(mpc_solver_ptr_.get())) {
        auto collision_stats = svg_mppi->get_collision_stats();
        // Convert double to float
        collision_values_msg.data.resize(collision_stats.collision_layer_values.size());
        for (size_t i = 0; i < collision_stats.collision_layer_values.size(); i++) {
            collision_values_msg.data[i] = static_cast<float>(collision_stats.collision_layer_values[i]);
        }
    }
    pub_collision_layer_values_->publish(collision_values_msg);

    // publish mppi metrics
    mppi_metrics_msgs::msg::MPPIMetrics mppi_metrics_msg;
    mppi_metrics_msg.header.stamp = this->now();
    mppi_metrics_msg.calculation_time = calculation_time;
    mppi_metrics_msg.state_cost = state_cost;
    mppi_metrics_msg.collision_cost = collision_cost;
    mppi_metrics_msg.input_error = input_error;
    pub_mppi_metrics_->publish(mppi_metrics_msg);
    
    // ========== Additional Debug Information ==========
    // Calculate path following cost (state_cost - collision_cost)
    const double path_following_cost = state_cost;  // state_cost already excludes collision_cost from get_predictive_seq
    
    // Calculate minimum distance to reference path and maximum collision layer value along best path
    double min_distance_to_ref = std::numeric_limits<double>::max();
    double max_collision_layer_value = 0.0;
    
    // Publish debug topics (only if publishers are initialized)
    if (pub_path_following_cost_ && pub_min_distance_to_ref_ && pub_max_collision_layer_value_ && 
        pub_steering_angle_ && pub_speed_cmd_ && pub_ref_speed_) {
        std_msgs::msg::Float32 path_following_cost_msg;
        path_following_cost_msg.data = static_cast<float>(path_following_cost);
        pub_path_following_cost_->publish(path_following_cost_msg);
        
        if (!is_localize_less_mode_ && is_reference_sdf_ok_ && reference_sdf_.getSize().x() > 0 && reference_sdf_.getSize().y() > 0) {
            for (Eigen::Index i = 0; i < best_state_seq.rows(); i++) {
                const mppi::cpu::State state = best_state_seq.row(i);
                const double x = state(STATE_SPACE::x);
                const double y = state(STATE_SPACE::y);
                
                // Check distance to reference path
                if (reference_sdf_.isInside(grid_map::Position(x, y))) {
                    const double dist_to_ref = reference_sdf_.atPosition(distance_field_layer_name_, 
                                                                        grid_map::Position(x, y));
                    if (dist_to_ref < min_distance_to_ref) {
                        min_distance_to_ref = dist_to_ref;
                    }
                }
                
                // Check collision layer value
                if (obstacle_map_.isInside(grid_map::Position(x, y))) {
                    const double collision_value = obstacle_map_.atPosition(obstacle_layer_name_, 
                                                                            grid_map::Position(x, y));
                    if (collision_value > max_collision_layer_value) {
                        max_collision_layer_value = collision_value;
                    }
                }
            }
        }
        
        // Publish minimum distance to reference path
        std_msgs::msg::Float32 min_dist_msg;
        min_dist_msg.data = static_cast<float>((min_distance_to_ref == std::numeric_limits<double>::max()) ? -1.0 : min_distance_to_ref);
        pub_min_distance_to_ref_->publish(min_dist_msg);
        
        // Publish maximum collision layer value
        std_msgs::msg::Float32 max_collision_msg;
        max_collision_msg.data = static_cast<float>(max_collision_layer_value);
        pub_max_collision_layer_value_->publish(max_collision_msg);
        
        // Publish steering angle command
        std_msgs::msg::Float32 steering_msg;
        steering_msg.data = static_cast<float>(control_msg_.drive.steering_angle);
        pub_steering_angle_->publish(steering_msg);
        
        // Publish speed command
        std_msgs::msg::Float32 speed_cmd_msg;
        speed_cmd_msg.data = static_cast<float>(control_msg_.drive.speed);
        pub_speed_cmd_->publish(speed_cmd_msg);
        
        // Publish reference speed
        std_msgs::msg::Float32 ref_speed_msg;
        ref_speed_msg.data = static_cast<float>(reference_speed_);
        pub_ref_speed_->publish(ref_speed_msg);
    } else {
        // Log warning if publishers are not initialized (only once)
        static bool warned_once = false;
        if (!warned_once) {
            RCLCPP_WARN(this->get_logger(), "[MPPIControllerROS] Debug publishers not initialized!");
            warned_once = true;
        }
    }
    
    // ========== Debug Logging (periodic, 1Hz) ==========
    static int debug_log_counter = 0;
    if (++debug_log_counter % static_cast<int>(1.0 / control_sampling_time_) == 0) {  // 1Hz logging
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "[MPPI Debug] PathFollowingCost=%.3f | CollisionCost=%.3f | MinDistToRef=%.3fm | MaxCollisionLayer=%.1f | "
            "Steering=%.2frad | SpeedCmd=%.2fm/s | RefSpeed=%.2fm/s | VMax=%.2fm/s",
            path_following_cost, collision_cost, 
            (min_distance_to_ref == std::numeric_limits<double>::max()) ? -1.0 : min_distance_to_ref,
            max_collision_layer_value, control_msg_.drive.steering_angle, speed_cmd, reference_speed_, v_max_);
    }
}

void MPPIControllerROS::publish_traj(const mppi::cpu::StateSeq& state_seq,
                                     const std::string& name_space,
                                     const std::string& rgb,
                                     const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr& publisher) const {
    visualization_msgs::msg::MarkerArray marker_array;

    visualization_msgs::msg::Marker arrow;
    if (is_localize_less_mode_) {
        arrow.header.frame_id = robot_frame_id_;
    } else {
        arrow.header.frame_id = map_frame_id_;
    }
    arrow.header.stamp = this->now();
    arrow.ns = name_space;
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    arrow.action = visualization_msgs::msg::Marker::ADD;
    arrow.scale.x = 0.02; arrow.scale.y = 0.04; arrow.scale.z = 0.1;
    arrow.pose.position.x = 0.0;
    arrow.pose.position.y = 0.0;
    arrow.pose.position.z = 0.0;
    arrow.pose.orientation.x = 0.0;
    arrow.pose.orientation.y = 0.0;
    arrow.pose.orientation.z = 0.0;
    arrow.pose.orientation.w = 1.0;
    arrow.color.a = 1.0;
    arrow.color.r = ((rgb == "r" || rgb == "red") ? 1.0 : 0.0);
    arrow.color.g = ((rgb == "g" || rgb == "green") ? 1.0 : 0.0);
    arrow.color.b = ((rgb == "b" || rgb == "blue") ? 1.0 : 0.0);

    // arrow.lifetime = builtin_interfaces::msg::Duration();
    arrow.points.resize(2);

    for (int i = 0; i < state_seq.rows(); i++) {
        arrow.id = static_cast<int32_t>(i);
        const auto state = state_seq.row(i);
        const double length = abs(state[STATE_SPACE::vel]) * 0.1;
        geometry_msgs::msg::Point start;
        start.x = state[STATE_SPACE::x];
        start.y = state[STATE_SPACE::y];
        start.z = 0.1;

        geometry_msgs::msg::Point end;
        end.x = state[STATE_SPACE::x] + length * cos(state[STATE_SPACE::yaw]);
        end.y = state[STATE_SPACE::y] + length * sin(state[STATE_SPACE::yaw]);
        end.z = 0.1;

        arrow.points[0] = start;
        arrow.points[1] = end;

        marker_array.markers.push_back(arrow);
    }
    publisher->publish(marker_array);
}

void MPPIControllerROS::publish_path(const mppi::cpu::StateSeq& state_seq,
                                     const std::string& name_space,
                                     const std::string& rgb,
                                     const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr& publisher) const {
    visualization_msgs::msg::MarkerArray marker_array;

    visualization_msgs::msg::Marker line;
    if (is_localize_less_mode_) {
        line.header.frame_id = robot_frame_id_;
    } else {
        line.header.frame_id = map_frame_id_;
    }
    line.header.stamp = this->now();
    line.ns = name_space + "_line";
    line.id = static_cast<int32_t>(0);
    line.type = visualization_msgs::msg::Marker::LINE_STRIP;
    line.action = visualization_msgs::msg::Marker::ADD;
    line.pose.orientation.x = 0.0;
    line.pose.orientation.y = 0.0;
    line.pose.orientation.z = 0.0;
    line.pose.orientation.w = 1.0;
    line.scale.x = 0.01;
    line.color.a = 1.0;
    line.color.r = ((rgb == "r" || rgb == "red") ? 1.0 : 0.0);
    line.color.g = ((rgb == "g" || rgb == "green") ? 1.0 : 0.0);
    line.color.b = ((rgb == "b" || rgb == "blue") ? 1.0 : 0.0);
    // line.lifetime = builtin_interfaces::msg::Duration();

    // nodes
    visualization_msgs::msg::Marker nodes;
    if (is_localize_less_mode_) {
        nodes.header.frame_id = robot_frame_id_;
    } else {
        nodes.header.frame_id = map_frame_id_;
    }
    nodes.header.stamp = this->now();
    nodes.ns = name_space + "_nodes";
    nodes.id = static_cast<int32_t>(1);
    nodes.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    nodes.action = visualization_msgs::msg::Marker::ADD;
    nodes.pose.orientation.x = 0.0;
    nodes.pose.orientation.y = 0.0;
    nodes.pose.orientation.z = 0.0;
    nodes.pose.orientation.w = 1.0;
    const double node_size = 0.1;
    nodes.scale.x = node_size;
    nodes.scale.y = node_size;
    nodes.scale.z = node_size;
    nodes.color.a = 1.0;
    nodes.color.r = ((rgb == "r" || rgb == "red") ? 1.0 : 0.0);
    nodes.color.g = ((rgb == "g" || rgb == "green") ? 1.0 : 0.0);
    nodes.color.b = ((rgb == "b" || rgb == "blue") ? 1.0 : 0.0);
    // nodes.lifetime = builtin_interfaces::msg::Duration();

    for (int j = 0; j < state_seq.rows(); j++) {
        geometry_msgs::msg::Point point;
        point.x = state_seq(j, STATE_SPACE::x);
        point.y = state_seq(j, STATE_SPACE::y);
        point.z = 0.1;
        line.points.push_back(point);
        nodes.points.push_back(point);
    }
    marker_array.markers.push_back(line);
    marker_array.markers.push_back(nodes);

    publisher->publish(marker_array);
}

void MPPIControllerROS::publish_candidate_paths(const std::vector<mppi::cpu::StateSeq>& state_seq_batch,
                                                const std::vector<double>& weights,
                                                const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr& publisher) const {
    assert(state_seq_batch.size() == weights.size());

    visualization_msgs::msg::MarkerArray marker_array;

    const double max_weight = weights[0];
    const double max_node_size = 0.05;
    for (size_t i = 0; i < state_seq_batch.size(); i++) {
        visualization_msgs::msg::Marker line;
        if (is_localize_less_mode_) {
            line.header.frame_id = robot_frame_id_;
        } else {
            line.header.frame_id = map_frame_id_;
        }
        line.header.stamp = this->now();
        line.ns = "candidate_path_line";
        line.id = static_cast<int32_t>(i);
        line.type = visualization_msgs::msg::Marker::LINE_STRIP;
        line.action = visualization_msgs::msg::Marker::ADD;
        line.pose.orientation.x = 0.0;
        line.pose.orientation.y = 0.0;
        line.pose.orientation.z = 0.0;
        line.pose.orientation.w = 1.0;
        line.scale.x = 0.01;
        line.color.a = 0.3;
        line.color.r = 0.0;
        line.color.g = 0.5;
        line.color.b = 1.0;
        // line.lifetime = builtin_interfaces::msg::Duration();

        // nodes
        visualization_msgs::msg::Marker nodes;
        if (is_localize_less_mode_) {
            nodes.header.frame_id = robot_frame_id_;
        } else {
            nodes.header.frame_id = map_frame_id_;
        }
        nodes.header.stamp = this->now();
        nodes.ns = "candidate_path_nodes";
        nodes.id = static_cast<int32_t>(line.id + 10000 + i);
        nodes.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        nodes.action = visualization_msgs::msg::Marker::ADD;
        nodes.pose.orientation.x = 0.0;
        nodes.pose.orientation.y = 0.0;
        nodes.pose.orientation.z = 0.0;
        nodes.pose.orientation.w = 1.0;
        nodes.scale.x = weights[i] * max_node_size / max_weight + 0.01;
        nodes.scale.y = 0.01;
        nodes.scale.z = 0.01;
        nodes.color.a = 0.6;
        nodes.color.r = 0.0;
        nodes.color.g = 0.5;
        nodes.color.b = 1.0;
        // nodes.lifetime = builtin_interfaces::msg::Duration();

        for (int j = 0; j < state_seq_batch.at(0).rows(); j++) {
            geometry_msgs::msg::Point point;
            point.x = state_seq_batch.at(i)(j, STATE_SPACE::x);
            point.y = state_seq_batch.at(i)(j, STATE_SPACE::y);
            point.z = 0.0;
            line.points.push_back(point);
            nodes.points.push_back(point);
        }
        marker_array.markers.push_back(line);
        marker_array.markers.push_back(nodes);
    }
    publisher->publish(marker_array);
}

void MPPIControllerROS::publish_control_covs(const mppi::cpu::StateSeq& state_seq,
                                             const mppi::cpu::ControlSeqCovMatrices& cov_matrices,
                                             const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr& publisher) const {
    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker ellipse;
    if (is_localize_less_mode_) {
        ellipse.header.frame_id = robot_frame_id_;
    } else {
        ellipse.header.frame_id = map_frame_id_;
    }
    ellipse.header.stamp = this->now();
    ellipse.ns = "steer_covariance";
    ellipse.type = visualization_msgs::msg::Marker::SPHERE;
    ellipse.action = visualization_msgs::msg::Marker::ADD;
    ellipse.scale.x = 0.0; ellipse.scale.y = 0.0; ellipse.scale.z = 0.0;
    ellipse.pose.position.x = 0.0;
    ellipse.pose.position.y = 0.0;
    ellipse.pose.position.z = 0.0;
    ellipse.pose.orientation.x = 0.0;
    ellipse.pose.orientation.y = 0.0;
    ellipse.pose.orientation.z = 0.0;
    ellipse.pose.orientation.w = 1.0;
    ellipse.color.a = 0.4;
    // yellow
    ellipse.color.r = 1.0;
    ellipse.color.g = 1.0;
    ellipse.color.b = 0.0;
    // ellipse.lifetime = builtin_interfaces::msg::Duration();

    const double control_cov_scale = 1.5;

    for (int i = 0; i < state_seq.rows() - 1; i++) {
        // ellipse of proposal distribution
        ellipse.id = static_cast<int32_t>(i);
        const auto cov_matrix = cov_matrices[i];
        // Only publish steer
        const double cov = cov_matrix(CONTROL_SPACE::steer, CONTROL_SPACE::steer);
        const double std_dev = sqrt(cov) * control_cov_scale;
        ellipse.scale.x = 2.0 * std_dev + 0.01; ellipse.scale.y = 2.0 * std_dev + 0.01; ellipse.scale.z = 0.01;
        ellipse.pose.position.x = state_seq(i, STATE_SPACE::x);
        ellipse.pose.position.y = state_seq(i, STATE_SPACE::y);

        marker_array.markers.push_back(ellipse);
    }
    publisher->publish(marker_array);
}

void MPPIControllerROS::publish_state_seq_dists(const mppi::cpu::StateSeq& state_seq,
                                                const mppi::cpu::XYCovMatrices& cov_matrices,
                                                const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr& publisher) const {
    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker ellipse;
    if (is_localize_less_mode_) {
        ellipse.header.frame_id = robot_frame_id_;
    } else {
        ellipse.header.frame_id = map_frame_id_;
    }
    ellipse.header.stamp = this->now();
    ellipse.ns = "proposal_state_distributions";
    ellipse.type = visualization_msgs::msg::Marker::SPHERE;
    ellipse.action = visualization_msgs::msg::Marker::ADD;
    ellipse.scale.x = 0.0; ellipse.scale.y = 0.0; ellipse.scale.z = 0.0;
    ellipse.pose.position.x = 0.0;
    ellipse.pose.position.y = 0.0;
    ellipse.pose.position.z = 0.0;
    ellipse.pose.orientation.x = 0.0;
    ellipse.pose.orientation.y = 0.0;
    ellipse.pose.orientation.z = 0.0;
    ellipse.pose.orientation.w = 1.0;
    ellipse.color.a = 0.4;
    // yellow
    ellipse.color.r = 0.0;
    ellipse.color.g = 0.0;
    ellipse.color.b = 1.0;
    // ellipse.lifetime = builtin_interfaces::msg::Duration();

    for (int i = 0; i < state_seq.rows(); i++) {
        ellipse.id = static_cast<int32_t>(i);
        ellipse.pose.position.x = state_seq(i, STATE_SPACE::x);
        ellipse.pose.position.y = state_seq(i, STATE_SPACE::y);

        // get length and angle of major and minor axis
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eigensolver(cov_matrices.at(i).block<2, 2>(0, 0));
        const auto eigen_value = eigensolver.eigenvalues();
        const auto eigen_vector = eigensolver.eigenvectors();
        const double major_axis_length = std::sqrt(eigen_value(0));
        const double minor_axis_length = std::sqrt(eigen_value(1));
        const double yaw = std::atan2(eigen_vector(1, 0), eigen_vector(0, 0));

        ellipse.scale.x = 2.0 * major_axis_length + 0.1;
        ellipse.scale.y = 2.0 * minor_axis_length + 0.1;
        ellipse.scale.z = 0.1;
        // yaw to quaternion
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, yaw);
        ellipse.pose.orientation.x = q.x();
        ellipse.pose.orientation.y = q.y();
        ellipse.pose.orientation.z = q.z();
        ellipse.pose.orientation.w = q.w();

        marker_array.markers.push_back(ellipse);
    }
    publisher->publish(marker_array);
}

}  // namespace mppi