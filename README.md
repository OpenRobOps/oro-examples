# ORO examples

Working examples of [ORO](https://github.com/OpenRobOps/oro) with real and simulated robots.
Each folder has its own README with how to run it and connect it to ORO.

| Example | Robot | What it shows |
|---|---|---|
| [turtlebot-gazebo-sim](turtlebot-gazebo-sim/) | TurtleBot3 Burger: fake, Gazebo or real | Teleop, waypoints, missions, SLAM + Nav2, ORO actions, statuses and incidents |
| [flatland-nav2-sim](flatland-nav2-sim/) | Diff-drive AMR in a 2D office, from [sim-flatland](https://github.com/OpenRobOps/sim-flatland) | ORO config and steps for the simulator: Nav2 on a known map, battery and docks, camera, ROS diagnostics, dashboards and actions |

Both examples use the same ORO object ids (dashboards, data sources, ModuleStates, footprint):
run one example per ORO instance, or re-apply its config when you switch.

Maintainer: Irina Terebiznik
