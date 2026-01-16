#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Transform
from geometry_msgs.msg import Quaternion
from ackermann_msgs.msg import AckermannDriveStamped

from std_msgs.msg import Bool, Int32, Float32
from visualization_msgs.msg import MarkerArray, Marker

from f1tenth_gym_ros.msg import RaceInfo
from tf2_ros import TransformBroadcaster
import numpy as np

# Replace tf_transformations.quaternion_from_euler
def quaternion_from_euler(roll, pitch, yaw):
    """Convert Euler angles to quaternion (w, x, y, z)"""
    cy = np.cos(yaw * 0.5)
    sy = np.sin(yaw * 0.5)
    cp = np.cos(pitch * 0.5)
    sp = np.sin(pitch * 0.5)
    cr = np.cos(roll * 0.5)
    sr = np.sin(roll * 0.5)
    
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    
    return np.array([qx, qy, qz, qw])
from agents import PurePursuitAgent, StaticAgent

# Import f110_gym from f1tenth_gym package
import sys
import os
# Add the f1tenth_gym path to sys.path
# The f1tenth_gym is installed in the same directory as this script
script_dir = os.path.dirname(os.path.abspath(__file__))
# Path: install/f1tenth_gym_ros/lib/f1tenth_gym_ros/f1tenth_gym/gym
f1tenth_gym_path = os.path.join(script_dir, 'f1tenth_gym', 'gym')
f1tenth_gym_path = os.path.abspath(f1tenth_gym_path)
if os.path.exists(f1tenth_gym_path) and f1tenth_gym_path not in sys.path:
    sys.path.insert(0, f1tenth_gym_path)
    print(f"Added f1tenth_gym path: {f1tenth_gym_path}")
else:
    print(f"Warning: f1tenth_gym path not found: {f1tenth_gym_path}")

from f110_gym.envs.base_classes import Integrator

import gym


class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')
        # get params
        self.declare_parameter('ego_scan_topic', 'ego_racecar/scan')
        self.declare_parameter('ego_odom_topic', 'ego_racecar/odom')
        self.declare_parameter('opp_odom_topic', 'opp_racecar/odom')
        self.declare_parameter('ego_drive_topic', 'ego_racecar/drive')
        self.declare_parameter('race_info_topic', 'race_info')
        self.declare_parameter('gym_reset_topic', 'reset_gym_env')

        self.declare_parameter('scan_distance_to_base_link', 0.265)

        self.declare_parameter('map_path', '')
        self.declare_parameter('map_img_ext', '.png')

        self.ego_scan_topic = self.get_parameter('ego_scan_topic').value
        self.ego_odom_topic = self.get_parameter('ego_odom_topic').value
        self.opp_odom_topic = self.get_parameter('opp_odom_topic').value
        self.ego_drive_topic = self.get_parameter('ego_drive_topic').value
        self.race_info_topic = self.get_parameter('race_info_topic').value
        self.reset_gym_env_topic = self.get_parameter('gym_reset_topic').value

        self.scan_distance_to_base_link = self.get_parameter('scan_distance_to_base_link').value

        self.map_path = self.get_parameter('map_path').value
        self.map_img_ext = self.get_parameter('map_img_ext').value
        
        # If map_path is empty or invalid, try to find default map
        import os
        if not self.map_path or self.map_path == "":
            # Try to find map in package share directory
            try:
                from ament_index_python.packages import get_package_share_directory
                package_dir = get_package_share_directory('f1tenth_gym_ros')
                default_map = os.path.join(package_dir, 'maps', 'map.yaml')
                if os.path.exists(default_map):
                    self.map_path = default_map
                    self.get_logger().info(f"Using default map: {self.map_path}")
                else:
                    self.get_logger().error(f"Map file not found: {default_map}")
            except Exception as e:
                self.get_logger().error(f"Failed to find default map: {e}")
        
        # Validate map file exists
        if self.map_path and not os.path.exists(self.map_path):
            self.get_logger().error(f"Map file does not exist: {self.map_path}")
        
        print(f"Map path: {self.map_path}, Map ext: {self.map_img_ext}")

        self.declare_parameter('scan_fov', 4.7)
        self.declare_parameter('scan_beams', 1080)
        scan_fov = self.get_parameter('scan_fov').value
        scan_beams = self.get_parameter('scan_beams').value
        self.angle_min = -scan_fov / 2.0
        self.angle_max = scan_fov / 2.0
        self.angle_inc = scan_fov / scan_beams

        self.declare_parameter('waypoints_path', '')
        waypoints_path_param = self.get_parameter('waypoints_path').value
        if not waypoints_path_param or waypoints_path_param == "":
            # Use default path from package
            from ament_index_python.packages import get_package_share_directory
            import os
            package_dir = get_package_share_directory('f1tenth_gym_ros')
            self.csv_path = os.path.join(package_dir, 'maps', 'opp_ref_path.csv')
        else:
            self.csv_path = waypoints_path_param

        self.wheelbase = 0.3302
        # mass = 3.47
        # l_r = 0.17145
        # I_z = 0.04712
        # mu = 0.523
        # h_cg = 0.074
        # cs_f = 4.718
        # cs_r = 5.4562
        # init gym backend
        self._lf = 0.15875
        self._lr = 0.17145
        self._length = 0.58
        self._width = 0.31
        num_ego_vehicle = 1
        self.num_opponent_vehicle = 1
        # get param as private param
        self.declare_parameter('num_static_obstacles', 0)
        self.num_static_obstacles = self.get_parameter('num_static_obstacles').value

        # remove extension from map path
        # Handle both absolute paths and relative paths
        import os
        # Convert to absolute path if relative
        if self.map_path and not os.path.isabs(self.map_path):
            # Try relative to current working directory first
            abs_map_path = os.path.abspath(self.map_path)
            if os.path.exists(abs_map_path):
                self.map_path = abs_map_path
            else:
                # Try relative to package directory
                try:
                    from ament_index_python.packages import get_package_share_directory
                    package_dir = get_package_share_directory('f1tenth_gym_ros')
                    abs_map_path = os.path.join(package_dir, os.path.basename(self.map_path))
                    if os.path.exists(abs_map_path):
                        self.map_path = abs_map_path
                except:
                    pass
        
        if os.path.exists(self.map_path):
            # If it's a full path to yaml file, remove .yaml extension
            if self.map_path.endswith('.yaml'):
                map_wo_ext = self.map_path[:-5]  # Remove .yaml
            else:
                map_wo_ext = os.path.splitext(self.map_path)[0]
        else:
            # Fallback: just remove extension
            map_wo_ext = os.path.splitext(self.map_path)[0]
            self.get_logger().warn(f"Map path does not exist, using: {map_wo_ext}")
        
        self.racecar_env = gym.make(
            "f110_gym:f110-v0",
            map=map_wo_ext,
            map_ext=self.map_img_ext,
            num_agents=num_ego_vehicle
            + self.num_opponent_vehicle
            + self.num_static_obstacles,
            timestep=0.01,
            integrator=Integrator.RK4,
        )

        # init opponent agent
        self.opp_agent = PurePursuitAgent(self.csv_path, self.wheelbase)

        # init static obstacles list, num is num_static_obstacles
        self.static_obstacles = []
        self.declare_parameter('seed', 0)
        self.seed_rank = self.get_parameter('seed').value
        for i in range(self.num_static_obstacles):
            self.static_obstacles.append(
                StaticAgent(csv_path=self.csv_path, seed=i + self.seed_rank)
            )

        # Initialize obs to None to check if reset was successful
        self.obs = None
        self.reset_env(
            num_static_obs=self.num_static_obstacles,
            num_opponent_vehicle=self.num_opponent_vehicle,
        )

        # Check if reset was successful
        if self.obs is None:
            self.get_logger().error("Failed to reset environment in __init__")
            raise RuntimeError("Failed to reset gym environment")

        # keep track of latest sim state
        self.ego_scan = list(self.obs["scans"][0])

        # keep track of collision
        self.ego_collision = False

        self.static_obs_collisions = [False for _ in range(self.num_static_obstacles)]

        # transform broadcaster
        self.br = TransformBroadcaster(self)

        # pubs
        self.ego_scan_pub = self.create_publisher(
            LaserScan, self.ego_scan_topic, 1
        )
        self.ego_odom_pub = self.create_publisher(Odometry, self.ego_odom_topic, 1)
        self.opp_odom_pub = self.create_publisher(Odometry, self.opp_odom_topic, 1)
        self.info_pub = self.create_publisher(RaceInfo, self.race_info_topic, 1)
        self.static_obstacles_markers_pub = self.create_publisher(
            MarkerArray, "/static_obstacles", 1
        )
        self.collision_check_pub = self.create_publisher(
            Marker, "/collision_check", 1
        )
        
        # Joint states publishers for robot_state_publisher
        # robot_state_publisher needs joint_states to publish TF, even if empty
        # In ROS 2, robot_state_publisher publishes static TF for fixed joints
        # but we still need to publish joint_states to trigger it
        self.ego_joint_states_pub = self.create_publisher(
            JointState, '/ego_racecar/joint_states', 1
        )
        self.opp_joint_states_pub = self.create_publisher(
            JointState, '/opp_racecar/joint_states', 1
        )

        # subs
        self.drive_sub = self.create_subscription(
            AckermannDriveStamped,
            self.ego_drive_topic,
            self.drive_callback,
            1,
        )
        self.resetenv_sub = self.create_subscription(
            Bool, self.reset_gym_env_topic, self.reset_gym_env_callback, 1
        )  # signal to reset gym env

        # Timer
        self.timer = self.create_timer(0.004, self.timer_callback)

    def reset_env(self, num_static_obs, num_opponent_vehicle):
        # # init opponent agent
        # self.opp_agent = PurePursuitAgent(self.csv_path, self.wheelbase)

        # load ego initial states
        self.declare_parameter('ego_initial_x', 0.0)
        self.declare_parameter('ego_initial_y', 0.0)
        self.declare_parameter('ego_initial_theta', 0.0)
        ego_initial_x = self.get_parameter('ego_initial_x').value
        ego_initial_y = self.get_parameter('ego_initial_y').value
        ego_initial_theta = self.get_parameter('ego_initial_theta').value

        ego_initial_state = np.array(
            [[ego_initial_x, ego_initial_y, ego_initial_theta]]
        )

        # load opp initial states
        self.declare_parameter('opp_initial_x', 0.0)
        self.declare_parameter('opp_initial_y', 0.0)
        self.declare_parameter('opp_initial_theta', 0.0)
        opp_initial_x = self.get_parameter('opp_initial_x').value
        opp_initial_y = self.get_parameter('opp_initial_y').value
        opp_initial_theta = self.get_parameter('opp_initial_theta').value

        opp_initial_state = np.array(
            [[opp_initial_x, opp_initial_y, opp_initial_theta]]
        )

        self.static_obstacles = []
        self.seed_rank = self.get_parameter('seed').value
        for i in range(self.num_static_obstacles):
            self.static_obstacles.append(
                StaticAgent(csv_path=self.csv_path, seed=i + self.seed_rank)
            )

        random_static_obs_state = []
        radius = 0.1
        for i in range(num_static_obs):
            random_static_obs_state.append(
                self.static_obstacles[i].get_random_pos(radius=radius)
            )

        # reset gym environment and initialize
        initial_state = np.concatenate((ego_initial_state, opp_initial_state), axis=0)
        for obs_state in random_static_obs_state:
            initial_state = np.concatenate((initial_state, obs_state), axis=0)
        # f110_gym requires reset() with poses argument, but OrderEnforcing wrapper doesn't accept it
        # Solution: Use unwrapped environment directly for reset and step operations
        # Set wrapper's _has_reset flag to True to bypass wrapper checks
        if hasattr(self.racecar_env, 'unwrapped'):
            # Get the actual f110_gym environment (unwrap all wrappers)
            unwrapped_env = self.racecar_env.unwrapped
            # Store reference to unwrapped environment for future step() calls
            self._unwrapped_env = unwrapped_env
            # Reset the unwrapped environment with initial_state
            self.obs, reward, self.done, info = unwrapped_env.reset(initial_state)
            # Manually set the wrapper's _has_reset flag to True
            # This is needed because OrderEnforcing wrapper checks this flag in step()
            # The wrapper stores the env in self.env, and _has_reset is on the wrapper itself
            if hasattr(self.racecar_env, '_has_reset'):
                self.racecar_env._has_reset = True
            else:
                # If _has_reset doesn't exist, try to find it in nested wrappers
                wrapper = self.racecar_env
                while hasattr(wrapper, 'env') or hasattr(wrapper, 'unwrapped'):
                    if hasattr(wrapper, '_has_reset'):
                        wrapper._has_reset = True
                        break
                    if hasattr(wrapper, 'env'):
                        wrapper = wrapper.env
                    elif hasattr(wrapper, 'unwrapped'):
                        wrapper = wrapper.unwrapped
                    else:
                        break
        else:
            # No wrapper, reset directly
            self.obs, reward, self.done, info = self.racecar_env.reset(initial_state)
            self._unwrapped_env = self.racecar_env

        self.ego_pose = [ego_initial_x, ego_initial_y, ego_initial_theta]
        self.ego_speed = [0.0, 0.0, 0.0]
        self.ego_steer = 0.0

        self.opp_pose = [ego_initial_x, ego_initial_y, ego_initial_theta]
        self.opp_speed = [0.0, 0.0, 0.0]
        self.opp_steer = 0.0

        self.static_obstacles_poses = []
        for pos in random_static_obs_state:
            self.static_obstacles_poses.append([pos[0][0], pos[0][1], pos[0][2]])

    def update_sim_state(self):
        self.ego_scan = list(self.obs["scans"][0])

        self.ego_pose[0] = self.obs["poses_x"][0]
        self.ego_pose[1] = self.obs["poses_y"][0]
        self.ego_pose[2] = self.obs["poses_theta"][0]
        self.ego_speed[0] = self.obs["linear_vels_x"][0]
        self.ego_speed[1] = self.obs["linear_vels_y"][0]
        self.ego_speed[2] = self.obs["ang_vels_z"][0]

        self.opp_pose[0] = self.obs["poses_x"][1]
        self.opp_pose[1] = self.obs["poses_y"][1]
        self.opp_pose[2] = self.obs["poses_theta"][1]
        self.opp_speed[0] = self.obs["linear_vels_x"][1]
        self.opp_speed[1] = self.obs["linear_vels_y"][1]
        self.opp_speed[2] = self.obs["ang_vels_z"][1]

    def drive_callback(self, drive_msg):
        # print('in drive callback')
        # TODO: trigger opp agent plan, step env, update pose and steer and vel
        
        # Check if environment is initialized
        if self.obs is None:
            self.get_logger().warn("Environment not initialized, skipping drive callback")
            return
        
        ego_speed = drive_msg.drive.speed
        self.ego_steer = drive_msg.drive.steering_angle
        ego_control_vec = np.array([[self.ego_steer, ego_speed]])

        # activate opp_car path-tracking
        opp_speed, self.opp_steer = self.opp_agent.plan(self.obs)
        opp_control_vec = np.array([[self.opp_steer, opp_speed]])

        action_vec = np.concatenate((ego_control_vec, opp_control_vec), axis=0)
        for static_obs in self.static_obstacles_poses:
            action_vec = np.concatenate((action_vec, np.array([[0.0, 0.0]])), axis=0)
        # Use unwrapped environment for step() to bypass OrderEnforcing wrapper
        if hasattr(self, '_unwrapped_env') and self._unwrapped_env is not None:
            self.obs, step_reward, self.done, info = self._unwrapped_env.step(action_vec)
        else:
            self.obs, step_reward, self.done, info = self.racecar_env.step(action_vec)

        if self.obs["collisions"][0]:
            self.ego_collision = True
        else:
            self.ego_collision = False

        for i in range(self.num_static_obstacles):
            self.static_obs_collisions[i] = self.obs["collisions"][i + 2]

        self.update_sim_state()

    def reset_gym_env_callback(self, reset_gym_env_msg):
        if reset_gym_env_msg.data == True:
            print("reset gym environment")
            self.reset_env(
                num_opponent_vehicle=self.num_opponent_vehicle,
                num_static_obs=self.num_static_obstacles,
            )

            self.ego_collision = False
            self.static_obs_collisions = [
                False for _ in range(self.num_static_obstacles)
            ]

    def timer_callback(self):
        ts = self.get_clock().now().to_msg()

        # pub scan
        scan = LaserScan()
        scan.header.stamp = ts
        scan.header.frame_id = "ego_racecar/laser"
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_inc
        scan.range_min = 0.0
        scan.range_max = 30.0
        scan.ranges = self.ego_scan
        self.ego_scan_pub.publish(scan)

        # pub tf
        self.publish_odom(ts)
        self.publish_transforms(ts)
        self.publish_laser_transforms(ts)
        self.publish_wheel_transforms(ts)
        
        # publish joint states (required by robot_state_publisher)
        # Even though our joints are mostly fixed, we need to publish joint_states
        # to trigger robot_state_publisher to publish static TF
        self.publish_joint_states(ts)

        # publish static obstacles marker
        self.publish_static_obstacle_markers(ts)

        # pub race info
        self.publish_race_info(ts)

        self.publish_collision_check(ts)

    def publish_race_info(self, ts):
        info = RaceInfo()
        info.header.stamp = ts
        info.header.frame_id = ""
        info.ego_collision = bool(self.ego_collision)
        info.ego_elapsed_time = float(self.obs["lap_times"][0])
        info.ego_lap_count = int(self.obs["lap_counts"][0])
        info.num_obstacles = int(self.num_static_obstacles)
        for i in range(self.num_static_obstacles):
            info.static_obstacle_collisions.append(bool(self.static_obs_collisions[i]))
        self.info_pub.publish(info)

    def publish_odom(self, ts):
        ego_odom = Odometry()
        ego_odom.header.stamp = ts
        ego_odom.header.frame_id = "map"
        ego_odom.child_frame_id = "ego_racecar/base_link"
        ego_odom.pose.pose.position.x = self.ego_pose[0]
        ego_odom.pose.pose.position.y = self.ego_pose[1]
        ego_quat = quaternion_from_euler(0.0, 0.0, self.ego_pose[2])
        ego_odom.pose.pose.orientation.x = ego_quat[0]
        ego_odom.pose.pose.orientation.y = ego_quat[1]
        ego_odom.pose.pose.orientation.z = ego_quat[2]
        ego_odom.pose.pose.orientation.w = ego_quat[3]
        ego_odom.twist.twist.linear.x = self.ego_speed[0]
        ego_odom.twist.twist.linear.y = self.ego_speed[1]
        ego_odom.twist.twist.angular.z = self.ego_speed[2]
        self.ego_odom_pub.publish(ego_odom)

        opp_odom = Odometry()
        opp_odom.header.stamp = ts
        opp_odom.header.frame_id = "map"
        opp_odom.child_frame_id = "opp_racecar/base_link"
        opp_odom.pose.pose.position.x = self.opp_pose[0]
        opp_odom.pose.pose.position.y = self.opp_pose[1]
        opp_quat = quaternion_from_euler(0.0, 0.0, self.opp_pose[2])
        opp_odom.pose.pose.orientation.x = opp_quat[0]
        opp_odom.pose.pose.orientation.y = opp_quat[1]
        opp_odom.pose.pose.orientation.z = opp_quat[2]
        opp_odom.pose.pose.orientation.w = opp_quat[3]
        opp_odom.twist.twist.linear.x = self.opp_speed[0]
        opp_odom.twist.twist.linear.y = self.opp_speed[1]
        opp_odom.twist.twist.angular.z = self.opp_speed[2]
        self.opp_odom_pub.publish(opp_odom)

    def publish_transforms(self, ts):
        ego_t = Transform()
        # center to baselink
        ego_t.translation.x = self.ego_pose[0] - self._lr * np.cos(self.ego_pose[2])
        ego_t.translation.y = self.ego_pose[1] - self._lr * np.sin(self.ego_pose[2])
        ego_t.translation.z = 0.0
        ego_quat = quaternion_from_euler(0.0, 0.0, self.ego_pose[2])
        ego_t.rotation.x = ego_quat[0]
        ego_t.rotation.y = ego_quat[1]
        ego_t.rotation.z = ego_quat[2]
        ego_t.rotation.w = ego_quat[3]

        ego_ts = TransformStamped()
        ego_ts.transform = ego_t
        ego_ts.header.stamp = ts
        ego_ts.header.frame_id = "map"
        ego_ts.child_frame_id = "ego_racecar/base_link"

        opp_t = Transform()
        opp_t.translation.x = self.opp_pose[0]
        opp_t.translation.y = self.opp_pose[1]
        opp_t.translation.z = 0.0
        opp_quat = quaternion_from_euler(0.0, 0.0, self.opp_pose[2])
        opp_t.rotation.x = opp_quat[0]
        opp_t.rotation.y = opp_quat[1]
        opp_t.rotation.z = opp_quat[2]
        opp_t.rotation.w = opp_quat[3]

        opp_ts = TransformStamped()
        opp_ts.transform = opp_t
        opp_ts.header.stamp = ts
        opp_ts.header.frame_id = "map"
        opp_ts.child_frame_id = "opp_racecar/base_link"

        self.br.sendTransform(ego_ts)
        self.br.sendTransform(opp_ts)

        # publish static obstacles
        for i, pos in enumerate(self.static_obstacles_poses):
            obs_t = Transform()
            obs_t.translation.x = pos[0] - self._lr * np.cos(pos[2])
            obs_t.translation.y = pos[1] - self._lr * np.sin(pos[2])
            obs_t.translation.z = 0.0
            obs_quat = quaternion_from_euler(0.0, 0.0, pos[2])
            obs_t.rotation.x = obs_quat[0]
            obs_t.rotation.y = obs_quat[1]
            obs_t.rotation.z = obs_quat[2]
            obs_t.rotation.w = obs_quat[3]

            obs_ts = TransformStamped()
            obs_ts.transform = obs_t
            obs_ts.header.stamp = ts
            obs_ts.header.frame_id = "map"
            obs_ts.child_frame_id = "static_obstacle_" + str(i) + "/base_link"

            self.br.sendTransform(obs_ts)

    def publish_wheel_transforms(self, ts):
        ego_wheel_ts = TransformStamped()
        ego_wheel_quat = quaternion_from_euler(0.0, 0.0, self.ego_steer)
        ego_wheel_ts.transform.rotation.x = ego_wheel_quat[0]
        ego_wheel_ts.transform.rotation.y = ego_wheel_quat[1]
        ego_wheel_ts.transform.rotation.z = ego_wheel_quat[2]
        ego_wheel_ts.transform.rotation.w = ego_wheel_quat[3]
        ego_wheel_ts.header.stamp = ts
        ego_wheel_ts.header.frame_id = "ego_racecar/front_left_hinge"
        ego_wheel_ts.child_frame_id = "ego_racecar/front_left_wheel"
        self.br.sendTransform(ego_wheel_ts)
        ego_wheel_ts.header.frame_id = "ego_racecar/front_right_hinge"
        ego_wheel_ts.child_frame_id = "ego_racecar/front_right_wheel"
        self.br.sendTransform(ego_wheel_ts)

        opp_wheel_ts = TransformStamped()
        opp_wheel_quat = quaternion_from_euler(0.0, 0.0, self.opp_steer)
        opp_wheel_ts.transform.rotation.x = opp_wheel_quat[0]
        opp_wheel_ts.transform.rotation.y = opp_wheel_quat[1]
        opp_wheel_ts.transform.rotation.z = opp_wheel_quat[2]
        opp_wheel_ts.transform.rotation.w = opp_wheel_quat[3]
        opp_wheel_ts.header.stamp = ts
        opp_wheel_ts.header.frame_id = "opp_racecar/front_left_hinge"
        opp_wheel_ts.child_frame_id = "opp_racecar/front_left_wheel"
        self.br.sendTransform(opp_wheel_ts)
        opp_wheel_ts.header.frame_id = "opp_racecar/front_right_hinge"
        opp_wheel_ts.child_frame_id = "opp_racecar/front_right_wheel"
        self.br.sendTransform(opp_wheel_ts)

    def publish_laser_transforms(self, ts):
        ego_scan_ts = TransformStamped()
        ego_scan_ts.transform.translation.x = self.scan_distance_to_base_link
        ego_scan_ts.transform.rotation.w = 1.0
        ego_scan_ts.header.stamp = ts
        # TODO: check frame names
        ego_scan_ts.header.frame_id = "ego_racecar/base_link"
        ego_scan_ts.child_frame_id = "ego_racecar/laser"
        self.br.sendTransform(ego_scan_ts)

        opp_scan_ts = TransformStamped()
        opp_scan_ts.transform.translation.x = self.scan_distance_to_base_link
        opp_scan_ts.transform.rotation.w = 1.0
        opp_scan_ts.header.stamp = ts
        # TODO: check frame names
        opp_scan_ts.header.frame_id = "opp_racecar/base_link"
        opp_scan_ts.child_frame_id = "opp_racecar/laser"
        self.br.sendTransform(opp_scan_ts)

    def publish_joint_states(self, ts):
        """Publish joint states for robot_state_publisher.
        
        In ROS 2, robot_state_publisher publishes static TF for fixed joints
        from the URDF, but we need to publish joint_states to trigger it.
        For continuous joints (front wheels), we publish the steering angles.
        """
        # Ego racecar joint states
        ego_joint_state = JointState()
        ego_joint_state.header.stamp = ts
        ego_joint_state.header.frame_id = ""  # Joint states don't need frame_id
        # Add joint names for continuous joints (front wheels)
        ego_joint_state.name = [
            'front_left_hinge_to_wheel',
            'front_right_hinge_to_wheel'
        ]
        # Steering angles (in radians) for front wheels
        ego_joint_state.position = [self.ego_steer, self.ego_steer]
        ego_joint_state.velocity = [0.0, 0.0]  # We don't track wheel velocities
        ego_joint_state.effort = []
        self.ego_joint_states_pub.publish(ego_joint_state)
        
        # Opponent racecar joint states
        opp_joint_state = JointState()
        opp_joint_state.header.stamp = ts
        opp_joint_state.header.frame_id = ""
        opp_joint_state.name = [
            'front_left_hinge_to_wheel',
            'front_right_hinge_to_wheel'
        ]
        opp_joint_state.position = [self.opp_steer, self.opp_steer]
        opp_joint_state.velocity = [0.0, 0.0]
        opp_joint_state.effort = []
        self.opp_joint_states_pub.publish(opp_joint_state)

    def publish_static_obstacle_markers(self, ts):
        marker_array = MarkerArray()
        for i, pos in enumerate(self.static_obstacles_poses):
            # baselink to center of obstacle
            pos_center_x = 0.5 * (self._lr + self._lr)
            pos_center_y = 0.0

            marker = Marker()
            marker.header.frame_id = "static_obstacle_" + str(i) + "/base_link"
            # marker.header.frame_id = "map"
            marker.header.stamp = ts
            marker.ns = "static_obstacles"
            marker.id = i
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose.position.x = pos_center_x
            marker.pose.position.y = pos_center_y
            marker.pose.position.z = 0.6
            quaternion = quaternion_from_euler(0.0, 0.0, 0.0)
            marker.pose.orientation.x = quaternion[0]
            marker.pose.orientation.y = quaternion[1]
            marker.pose.orientation.z = quaternion[2]
            marker.pose.orientation.w = quaternion[3]
            marker.scale.x = self._length
            marker.scale.y = self._width
            marker.scale.z = 2.0
            marker.color.a = 1.0
            marker.color.r = 0.5
            marker.color.g = 0.5
            marker.color.b = 0.5

            marker_array.markers.append(marker)
        self.static_obstacles_markers_pub.publish(marker_array)

    def publish_collision_check(self, ts):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = ts
        marker.ns = "collision_check"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = self.ego_pose[0]
        marker.pose.position.y = self.ego_pose[1]
        marker.pose.position.z = 0.3
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.2
        marker.scale.y = 0.2
        marker.scale.z = 0.2
        marker.color.a = 0.7
        if self.ego_collision:
            # red
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
        else:
            # green
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 0.0
        self.collision_check_pub.publish(marker)


if __name__ == "__main__":
    rclpy.init()
    gym_bridge = GymBridge()
    rclpy.spin(gym_bridge)
    rclpy.shutdown()
