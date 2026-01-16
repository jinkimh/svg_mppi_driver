# SVG MPPI Driver

SVG MPPI (Stein Variational Gradient Model Predictive Path Integral) Driver for F1TENTH Gym ROS2.

This package integrates the MPPI controller with `f1tenth_gym_ros` simulation environment, using `gym_bridge` for simulation.

## Overview

This package is based on `pure_pursuit_driver` structure and integrates:
- **f1tenth_gym_ros**: F1TENTH Gym simulation via `gym_bridge`
- **MPPI Controller**: Model Predictive Path Integral control algorithm
- **Local Costmap Generator**: Local obstacle costmap generation
- **Reference Waypoint Loader**: Loads reference path from CSV files
- **Reference SDF Generator**: Generates signed distance field for path following

## Package Structure

```
svg_mppi_driver/
├── package.xml          # Package manifest with MPPI dependencies
├── setup.py              # Python setup file
├── launch/               # Launch files
│   └── svg_mppi_budapest_launch.py
├── config/               # Configuration files
│   └── svg_mppi.yaml
├── racelines/            # Reference path CSV files
│   └── Budapest_raceline_vehicleaware.csv
├── install/              # MPPI 관련 패키지 소스 (참고용, 실제 빌드는 src/ 사용)
│   ├── mppi_controller/
│   ├── local_costmap_generator/
│   ├── reference_waypoint_loader/
│   ├── reference_sdf_generator/
│   ├── mppi_metrics_msgs/
│   └── waypoint_msgs/
└── resource/             # Resource files
    └── svg_mppi_driver
```

## Dependencies

### ROS2 Packages
- `mppi_controller`: MPPI control algorithm
- `local_costmap_generator`: Local costmap generation
- `reference_waypoint_loader`: Reference path loading
- `reference_sdf_generator`: SDF generation
- `mppi_metrics_msgs`: MPPI metrics messages
- `waypoint_msgs`: Waypoint messages
- `f1tenth_gym_ros`: F1TENTH Gym simulation
- `nav2_map_server`: Map server
- `nav2_lifecycle_manager`: Lifecycle management

## Quick Start

### 1. Build the Package

```bash
cd /home/jin/ros2_prj/sim_ws
colcon build --packages-select svg_mppi_driver
source install/setup.bash
```

### 2. Run Simulation

```bash
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py
```

This will launch:
- `gym_bridge`: F1TENTH Gym simulation
- `map_server`: Map server for Budapest track
- `local_costmap_generator`: Local costmap generation
- `reference_waypoint_loader`: Reference path loading
- `reference_sdf_generator`: SDF generation
- `mppi_controller`: MPPI control algorithm
- `rviz2`: Visualization

## Configuration

### Launch Arguments

- `use_rviz`: Whether to launch RViz2 (default: `true`)
- `reference_waypoint_csv`: Path to reference waypoint CSV file (default: Budapest raceline)

### MPPI Controller Parameters

MPPI controller parameters are configured in:
```
sim_ws/src/mppi_controller/config/mppi_controller.yaml
```

Key parameters:
- `reference_speed`: Reference speed (m/s)
- `collision_weight`: Collision avoidance weight
- `q_dist`: Path following distance weight
- `q_angle`: Path following angle weight
- `lambda`: MPPI temperature parameter

## Reference Path Format

The reference waypoint CSV file should have the following format:

```csv
x_m,y_m,theta_rad,kappa_1pm,v_mps
-3.177,2.556,-2.458,0.035,12.0
-3.701,2.994,-2.457,-0.031,12.0
...
```

Required columns:
- `x_m`: X coordinate (meters)
- `y_m`: Y coordinate (meters)
- `v_mps`: Velocity profile (meters per second)

Optional columns:
- `theta_rad`: Orientation (radians)
- `kappa_1pm`: Curvature (1/meters)

## Integration with f1tenth_gym_ros

This package uses `f1tenth_gym_ros`'s `gym_bridge` for simulation:

1. **Simulation Configuration**: `f1tenth_gym_ros/config/sim_budapest.yaml`
   - Map path
   - Starting position (sx, sy, stheta)
   - Number of agents

2. **Topics**:
   - Subscribes to: `/ego_racecar/odom` (vehicle state)
   - Publishes to: `/drive` (control commands)

3. **Map Server**: Uses `nav2_map_server` to publish map data

## Differences from pure_pursuit_driver

- Uses MPPI controller instead of Pure Pursuit algorithm
- Integrates with local costmap for obstacle avoidance
- Uses reference SDF for path following
- More sophisticated control algorithm with predictive capabilities

## Troubleshooting

### Build Issues

If you encounter build errors related to duplicate packages:
```bash
# Remove backup directories
rm -rf src/svg_mppi_driver_backup_*
colcon build --packages-select svg_mppi_driver
```

### Runtime Issues

1. **Map not loading**: Check `sim_budapest.yaml` map path
2. **Reference waypoint not found**: Verify CSV file path
3. **MPPI controller not starting**: Check MPPI controller parameters

## License

MIT License
