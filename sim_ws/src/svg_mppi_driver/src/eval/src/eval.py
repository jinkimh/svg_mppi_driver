#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Evaluate local planner on a simulation."""
import os
import rclpy
from rclpy.node import Node
import time
import csv
from std_msgs.msg import Bool, Float32
import message_filters
from message_filters import ApproximateTimeSynchronizer, Subscriber
from eval_local_planner.msg import RaceInfo
from mppi_metrics_msgs.msg import MPPIMetrics


class Evaluator(Node):
    def __init__(self, log_dir: str, eval_name: str, trial_num: int = 100):
        super().__init__('eval_node')
        # existence check of log_dir
        if not os.path.exists(log_dir):
            raise FileNotFoundError("log_dir: {} does not exist.".format(log_dir))

        self._log_dir = log_dir
        self._eval_name = eval_name

        self.TRIAL_NUM = trial_num
        self.MAX_ELAPSED_TIME = 50.0

        self._lock = False
        self._done_initial_reset = False

        self._num_of_trials = 0
        self._success_list = [0] * self.TRIAL_NUM
        self._num_obstacles = 0
        self._static_obstacles_collision_patterns = []
        self._collision_list = [0] * self.TRIAL_NUM
        self._timeout_list = [0] * self.TRIAL_NUM
        self._seed_list = [0] * self.TRIAL_NUM
        self._state_cost_list_per_lap = []
        self._collision_cost_list_per_lap = []
        self._input_error_list_per_lap = []
        self._mean_state_cost_list = [1e6] * self.TRIAL_NUM
        self._mean_collision_cost_list = [1e6] * self.TRIAL_NUM
        self._mean_input_error_list = [1e6] * self.TRIAL_NUM
        self._calculation_time_per_lap = []
        self._mean_calculation_time_list = [0.0] * self.TRIAL_NUM
        self._max_calculation_time_list = [0.0] * self.TRIAL_NUM
        self._min_calculation_time_list = [1e6] * self.TRIAL_NUM

        # Pub and Sub
        race_info_topic = "race_info"
        self._sub_race_info = Subscriber(
            self, RaceInfo, race_info_topic, qos_profile=1
        )

        mppi_metrics_topic = "mppi/eval_metrics"
        self._mppi_metrics_sub = Subscriber(
            self, MPPIMetrics, mppi_metrics_topic, qos_profile=1
        )

        ts = ApproximateTimeSynchronizer(
            [self._sub_race_info, self._mppi_metrics_sub],
            10,
            0.1,
            allow_headerless=False,
        )
        ts.registerCallback(self._callback)

        reset_env_topic = "reset_gym_env"
        self._pub_reset_env = self.create_publisher(Bool, reset_env_topic, 1)

    def _callback(self, race_info_msg, mppi_metrics_msg):
        if not self._done_initial_reset:
            init_seed = 0
            self._reset_env(seed=init_seed)
            self._num_of_trials = 0
            self._seed_list[self._num_of_trials] = init_seed
            self._done_initial_reset = True
            self._static_obstacles_collision_patterns = []

        if self._num_of_trials >= self.TRIAL_NUM:
            self._end_eval()
            return

        if self._lock:
            return
        else:
            self._lock = True

        ego_collision = race_info_msg.ego_collision
        lap_count = race_info_msg.ego_lap_count
        elapsed_time = race_info_msg.ego_elapsed_time
        self._num_obstacles = race_info_msg.num_obstacles
        self._state_cost_list_per_lap.append(mppi_metrics_msg.state_cost)
        self._collision_cost_list_per_lap.append(mppi_metrics_msg.collision_cost)
        self._input_error_list_per_lap.append(mppi_metrics_msg.input_error)
        self._calculation_time_per_lap.append(mppi_metrics_msg.calculation_time)
        if ego_collision:
            collision_pattern = race_info_msg.static_obstacle_collisions
            if collision_pattern not in self._static_obstacles_collision_patterns:
                # Check if the collision pattern is not already registered
                self._static_obstacles_collision_patterns.append(collision_pattern)

        done = False
        # End of lap
        if lap_count > 0:
            if len(self._static_obstacles_collision_patterns) == 0:
                self._success_list[self._num_of_trials] = 1
            done = True

        # Timeout
        if elapsed_time > self.MAX_ELAPSED_TIME:
            self._timeout_list[self._num_of_trials] = 1
            done = True

        if done:
            # count collision patterns
            self._collision_list[self._num_of_trials] = len(
                self._static_obstacles_collision_patterns
            )

            # count costs per lap
            if len(self._state_cost_list_per_lap) == 0:
                self._mean_state_cost_list[self._num_of_trials] = 0.0
                self._mean_collision_cost_list[self._num_of_trials] = 0.0
                self._mean_input_error_list[self._num_of_trials] = 0.0
            else:
                self._mean_state_cost_list[self._num_of_trials] = sum(
                    self._state_cost_list_per_lap
                ) / float(len(self._state_cost_list_per_lap))

                self._mean_collision_cost_list[self._num_of_trials] = sum(
                    self._collision_cost_list_per_lap
                ) / float(len(self._collision_cost_list_per_lap))

                self._mean_input_error_list[self._num_of_trials] = sum(
                    self._input_error_list_per_lap
                ) / float(len(self._input_error_list_per_lap))
            self._state_cost_list_per_lap = []
            self._collision_cost_list_per_lap = []
            self._input_error_list_per_lap = []

            # calculate mean/max/min calculation time per lap
            if len(self._calculation_time_per_lap) == 0:
                self._mean_calculation_time_list[self._num_of_trials] = 0.0
                self._max_calculation_time_list[self._num_of_trials] = 0.0
                self._min_calculation_time_list[self._num_of_trials] = 0.0
            else:
                self._mean_calculation_time_list[self._num_of_trials] = sum(
                    self._calculation_time_per_lap
                ) / float(len(self._calculation_time_per_lap))
                self._max_calculation_time_list[self._num_of_trials] = max(
                    self._calculation_time_per_lap
                )
                self._min_calculation_time_list[self._num_of_trials] = min(
                    self._calculation_time_per_lap
                )

            self._num_of_trials += 1
            self._static_obstacles_collision_patterns = []

            # seed should be enough larger than previous seed
            # because the series of seeds are used in the same order
            if self._num_of_trials < self.TRIAL_NUM:
                seed = self._num_of_trials * (self._num_obstacles + 5)
                self._seed_list[self._num_of_trials] = seed
                self._reset_env(seed=seed)

        self._lock = False

    def _publish_reset_topic(self, rate: float = 0.1, duration: float = 0.5):
        start_time = time.time()
        while time.time() - start_time < duration:
            msg = Bool()
            msg.data = True
            self._pub_reset_env.publish(msg)
            time.sleep(0.1)

    def _reset_env(self, seed: int):
        # Note: In ROS 2, parameters are set per-node, not globally
        # These parameters should be set in the launch file or passed to gym_bridge node
        # For now, we'll just log the values - the gym_bridge node should read these from its own parameters
        self.get_logger().info(f"Setting seed: {seed}, ego_initial: (0.0, 0.0, 3.14), opp_initial: (100.0, 0.0, 1.57)")
        # In ROS 2, we can't set global parameters like ROS 1
        # The gym_bridge node should be configured with these parameters via launch file

        if self._num_of_trials != 0:
            mean_state_cost = 0.0
            mean_collision_cost = 0.0
            mean_input_error = 0.0
            for i in range(self._num_of_trials):
                mean_state_cost += self._mean_state_cost_list[i]
                mean_collision_cost += self._mean_collision_cost_list[i]
                mean_input_error += self._mean_input_error_list[i]
            mean_state_cost /= float(self._num_of_trials)
            mean_collision_cost /= float(self._num_of_trials)
            mean_input_error /= float(self._num_of_trials)
            self.get_logger().warn(
                "Seed: {}, Trial num: {} / {}, Collision num: {} / {}, Mean state cost: {}, Mean collision cost: {}, Mean input error: {}".format(
                    self._seed_list[self._num_of_trials - 1],
                    self._num_of_trials,
                    self.TRIAL_NUM,
                    sum(self._collision_list),
                    self._num_of_trials * self._num_obstacles,
                    mean_state_cost,
                    mean_collision_cost,
                    mean_input_error,
                )
            )
        else:
            self.get_logger().warn("Start {} trials.".format(self.TRIAL_NUM))

        # publish reset topic for 1 seconds
        self._publish_reset_topic()

    def _end_eval(self):
        # Save results to csv
        file_path = os.path.join(self._log_dir, self._eval_name + ".csv")
        with open(file_path, "w") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "seed",
                    "success",
                    "collision",
                    "timeout",
                    "state_cost",
                    "collision_cost",
                    "input_error",
                    "mean_calculation_time",
                    "max_calculation_time",
                    "min_calculation_time",
                ]
            )
            for i in range(self.TRIAL_NUM):
                writer.writerow(
                    [
                        self._seed_list[i],
                        self._success_list[i],
                        self._collision_list[i],
                        self._timeout_list[i],
                        self._mean_state_cost_list[i],
                        self._mean_collision_cost_list[i],
                        self._mean_input_error_list[i],
                        self._mean_calculation_time_list[i],
                        self._max_calculation_time_list[i],
                        self._min_calculation_time_list[i],
                    ]
                )

        self.get_logger().warn("Evaluation finished.")
        self.get_logger().warn("Trial num: {}".format(self._num_of_trials))
        self.get_logger().warn("Success num: {}".format(self._success_list.count(1)))
        self.get_logger().warn(
            "Collision num: {} / {}".format(
                sum(self._collision_list), self._num_of_trials * self._num_obstacles
            )
        )
        self.get_logger().warn("Not goal num: {}".format(self._timeout_list.count(1)))

        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    
    # get parameters
    node = Node('eval_param_loader')
    node.declare_parameter('eval.trial_num', 100)
    node.declare_parameter('eval.log_dir', '')
    node.declare_parameter('eval.eval_name', 'unknown')
    
    trial_num = node.get_parameter('eval.trial_num').value
    log_dir = node.get_parameter('eval.log_dir').value
    eval_name = node.get_parameter('eval.eval_name').value
    
    node.get_logger().warn("Evaluation info: ")
    node.get_logger().warn("Trial num: {}".format(trial_num))
    node.get_logger().warn("Log dir: {}".format(log_dir))
    node.get_logger().warn("Eval name: {}".format(eval_name))
    
    node.destroy_node()
    
    eval = Evaluator(log_dir=log_dir, trial_num=trial_num, eval_name=eval_name)
    rclpy.spin(eval)
    eval.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
