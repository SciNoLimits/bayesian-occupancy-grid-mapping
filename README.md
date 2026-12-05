# Bayesian Occupancy Grid Mapping

**2D Bayesian Occupancy Grid Mapping with Known Poses using a Binary Bayes Filter (log-odds) and Inverse LiDAR Sensor Model**  
*Built from scratch in Python and ROS 2 for TurtleBot3 in Gazebo.*

---

## 🗺️ Overview

This repository implements a full 2D Bayesian Occupancy Grid Mapping system using a Binary Bayes Filter (log-odds) and an inverse LiDAR sensor model. The system is designed for the TurtleBot3 robot in the Gazebo simulation environment, leveraging ROS 2 for modularity and real-time operation.

The mapping algorithm fuses LiDAR sensor data with known robot poses to incrementally build a probabilistic map of the environment, distinguishing between occupied and free spaces.

---

## ✨ Features

- **Probabilistic Mapping:** Bayesian update of occupancy probabilities using log-odds.
- **Inverse Sensor Model:** Accurate interpretation of LiDAR data for map updates.
- **ROS 2 Native:** Modular nodes, easy integration, and real-time performance.
- **Gazebo Simulation:** Out-of-the-box support for TurtleBot3 in Gazebo.
- **RViz Visualization:** Real-time occupancy grid visualization.
- **Easy Launch:** Automated bringup with a single launch file.
- **Demo Included:** See the mapping in action below!

---

## 🎬 Demo

![Demo of Bayesian Occupancy Grid Mapping](docs/mapping_demo.gif)

---

## 🚀 Getting Started

### Prerequisites

- ROS 2 (Foxy, Galactic, Humble, or newer)
- Gazebo
- TurtleBot3 packages
- Python 3.8+

### Installation

1. **Clone the repository:**
    ```bash
    cd ~/ros2_ws/src
    git clone https://github.com/yourusername/bayesian-occupancy-grid-mapping.git
    cd ~/ros2_ws
    colcon build
    source install/setup.bash
    ```

2. **Install dependencies (if not already installed):**
    ```bash
    sudo apt install ros-<ros2-distro>-turtlebot3* ros-<ros2-distro>-gazebo*
    ```

### Running the Full Simulation & Mapping

1. **Launch everything (Gazebo, RViz, Mapper Node):**
    ```bash
    ros2 launch robot_bringup bringup.launch.py
    ```

    - This launch file will:
      - Start Gazebo with the TurtleBot3 world
      - Open RViz with the correct config
      - Start the Bayesian Occupancy Grid Mapping node

2. **Teleoperate the robot (optional):**
    ```bash
    ros2 run turtlebot3_teleop teleop_keyboard --ros-args -p stamped:=true
    ```

---

## 🧠 How It Works

1. **Data Acquisition:** Subscribes to robot pose and LiDAR scan topics.
2. **Inverse Sensor Model:** Determines which grid cells are likely occupied or free for each scan.
3. **Bayesian Update:** Updates each cell’s occupancy probability using log-odds.
4. **Map Publishing:** Publishes the occupancy grid as a ROS message for visualization and further processing.

---

## 📁 File Structure

```
bayesian-occupancy-grid-mapping/
├── bayesian_occupancy_grid_mapping/
│   ├── mapper_node.py           # Main mapping node implementation
│   └── ...                      # Other core modules
├── robot_bringup/
│   └── launch/
│       └── bringup.launch.py    # Launches Gazebo, RViz, and the mapper node
├── docs/
│   └── mapping_demo.gif                 # Demo animation
├── README.md
└── ...
```

---

## 📚 References

- [Probabilistic Robotics by Thrun, Burgard, and Fox](https://docs.ufpr.br/~danielsantos/ProbabilisticRobotics.pdf)
- [ROS 2 Documentation](https://docs.ros.org/en/jazzy/index.html)
- [TurtleBot3 Documentation](https://emanual.robotis.com/docs/en/platform/turtlebot3/overview/)

---

## 📝 License

This project is licensed under the MIT License. See the [LICENSE](LICENSE) file for details.

---

## 🙏 Acknowledgements

- Inspired by DIT Campus Cham (Advanced Methods in Robotics) lectures, classic robotics literature, and open-source robotics communities.
- Special thanks to the ROS and TurtleBot3 teams for their excellent tools and documentation.

---