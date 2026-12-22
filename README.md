# ros-particle-filter-localization (Monte Carlo )


A ROS 1 **Monte Carlo Localization (Particle Filter)** package for 2D mobile robot localization using an odometry motion model, an occupancy-grid likelihood field sensor model, and low-variance resampling.

 ## Applications in Robotics & Autonomous Systems

Monte Carlo Localization (MCL) is a foundational state-estimation algorithm deployed across real-world mobile robotics and autonomous systems where GPS is unavailable, unreliable, or lacks centimeter-level precision:

* **Autonomous Mobile Robots (AMRs) & Warehouse Logistics:** Enables Automated Guided Vehicles (AGVs) and warehouse fulfillment robots to localize reliably inside dynamic indoor facilities with repetitive aisles, shelving, and moving obstacles.
* **Service, Hospitality & Healthcare Robotics:** Powers navigation stacks (such as the ROS `amcl` navigation pipeline) in hospital delivery robots, floor scrubbers, and museum/hotel assistant platforms operating in human-shared spaces.
* **Global Localization & Kidnapped-Robot Recovery:** Unlike Extended Kalman Filters (EKF), which track a single unimodal Gaussian hypothesis and fail if initialized incorrectly, particle filters maintain a multi-modal belief distribution—allowing robots to recover from wheel slip, collisions, or unknown starting poses.
* **Autonomous Driving & Outdoor Navigation:** Adapted for 2D/3D LiDAR map-matching in autonomous shuttles, underground mining vehicles, and agricultural rovers operating in urban canyons, tunnels, or tree canopies.
* **Multi-Sensor Fusion Pipelines:** Serves as the LiDAR map-matching backbone paired with wheel odometry, IMUs, and visual odometry to bound long-term dead-reckoning drift.

> **Environment Note:** Originally developed and tested inside the **TUGraz Robotics ROS simulation environment**. Running this package requires a ROS 1 setup with a published 2D occupancy grid map (`map_server`), odometry, and a 2D laser scanner.

---

## Attribution & Ownership

* **Base Framework & Simulation Infrastructure:** The ROS package skeleton, subscriber/publisher setup, ray-tracing simulation wrappers, and RViz visualization utilities are part of the **Graz University of Technology (TU Graz)** robotics framework and remain the intellectual property of **TU Graz**.
* **Algorithm Implementation:** The particle initialization, probabilistic odometry motion model, likelihood field sensor scoring, weight normalization, low-variance resampling, and pose/covariance estimation logic were implemented by **Codecyrax**.

---

## How It Works

This package estimates a mobile robot's 2D pose $(x, y, \theta)$ in a known map using a particle filter loop:

1. **Particle Initialization (`initParticles`):** Queries the `/static_map` service (`nav_msgs/GetMap`) and distributes $N = 100$ particles across the map boundaries with uniform initial weights ($w_i = \frac{1}{N}$).
2. **Odometry Motion Model (`updateOdometry`):** Decomposes consecutive odometry poses into incremental motion primitives $(\delta_{rot1}, \delta_{trans}, \delta_{rot2})$ and propagates each particle with sampled Gaussian noise parameterized by $\alpha_1 \dots \alpha_4$.
3. **Likelihood Field Sensor Model (`updateLaser`):** Projects each particle's 2D LiDAR beam endpoints into the occupancy grid frame, evaluates hit probabilities against the precomputed likelihood field, and updates particle weights.
4. **Weight Normalization & Resampling (`normalizeParticleWeights` / `resamplingParticles`):** Normalizes weights into a valid probability distribution and performs **low-variance (systematic) resampling** to duplicate high-likelihood poses and prune low-weight particles.
5. **Pose & Covariance Estimation (`publishPose`):** Computes the weighted mean pose $(\bar{x}, \bar{y}, \bar{\theta})$ and $3 \times 3$ covariance matrix $\Sigma$, broadcasting the `map` → `base_link_pf` TF transform and an RViz uncertainty ellipse marker.
---

## Dependencies

* **ROS 1** (Melodic / Noetic)
* `roscpp`
* `tf`
* `nav_msgs`
* `sensor_msgs`
* `geometry_msgs`
* `visualization_msgs`
* `occupancy_grid_utils`
* **Eigen3**
* **Boost** (`boost::mutex`)

---

## Repository Structure

```text
ros-particle-filter-localization/
├── CMakeLists.txt
├── package.xml
├── README.md
├── .gitignore
├── include/
│   └── laser_based_localization_pf/
│       ├── laser_based_localization_pf.h
│       └── particles.h
├── src/
│   ├── laser_based_localization_pf.cpp
│   └── particles.cpp
└── launch/
    └── ...
```

---

## Installation & Usage

1. Clone this repository into your catkin workspace `src/` folder:
   ```bash
   cd ~/catkin_ws/src
   git clone https://github.com
   ```
2. Install dependencies and build the workspace:
   ```bash
   cd ~/catkin_ws
   rosdep install --from-paths src --ignore-src -r -y
   catkin_make
   source devel/setup.bash
   ```
3. Launch your map server, robot simulation (publishing `/gazebo/odom` and `/front_laser/scan`), and the localization node:
   ```bash
   rosrun laser_based_localization_pf laser_based_localization_pf_node
   ```
4. Open **RViz** to inspect the `/particles` (`PoseArray`), `/robot_pose_with_cov` (`PoseWithCovarianceStamped`), and `/uncertainty_marker` (`Marker`), or use the **2D Pose Estimate** tool (`/initialpose`) to re-initialize particles manually.

---

## Topics

### Subscribed Topics
* `/gazebo/odom` (`nav_msgs/Odometry`) — Robot odometry input for motion updates.
* `/front_laser/scan` (`sensor_msgs/LaserScan`) — 2D LiDAR measurements for sensor updates.
* `/map` (`nav_msgs/OccupancyGrid`) — Static map updates.
* `/initialpose` (`geometry_msgs/PoseWithCovarianceStamped`) — Manual pose re-initialization from RViz.

### Published Topics
* `/particles` (`geometry_msgs/PoseArray`) — Current particle cloud distribution.
* `/robot_pose_with_cov` (`geometry_msgs/PoseWithCovarianceStamped`) — Estimated robot pose and covariance.
* `/robot_pose_` (`geometry_msgs/PoseStamped`) — Mean estimated robot pose.
* `/uncertainty_marker` (`visualization_msgs/Marker`) — 2D confidence ellipse visualization.
* `/real_laser` (`sensor_msgs/LaserScan`) — Republished laser scan aligned with `laser_link_real`.

---

Algorithm implementation © Codecyrax. Base ROS framework and simulation templates © Graz University of Technology (TU Graz).
