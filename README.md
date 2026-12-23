# Smart walker CBF demo

A ROS 2 node that slows a robot down smoothly as it gets close to an obstacle, using a control barrier function (CBF). It's a small simulation demo for a smart walker project.

![Two Gazebo runs side by side: with the CBF filter the robot stops before the wall, without it the robot drives into the wall](media/cbf_vs_no_filter.gif)

## How it works

The node takes the user's speed command and limits it based on `d`, the distance to the nearest obstacle ahead:

**v ≤ (d − d_min) / τ**

- `d_min` (0.4 m) is the closest I want the robot to get.
- `τ` (1.0 s) sets how early it slows down. A bigger τ means it starts sooner and brakes more gently.

The closer the robot gets, the lower the limit, until it hits zero at `d_min`. If the user is already going slower than the limit, nothing changes.

**Why it stops instead of reversing:** if the robot is closer than `d_min`, `d − d_min` is negative, so the formula tells the robot to back up. On a walker, that could push it into the person holding it. So I don't let the limit go below zero: the robot stops, and the user decides when to back away. Backing away is never blocked.

## Prototype result

Before using ROS, I compared four methods in a simple 1D simulation where the robot is pushed toward a wall at 0.5 m/s:

![Distance, speed and braking over time for four methods](prototype/comparison_0.5.png)

| Method | Closest to wall | Peak braking |
|---|---|---|
| No filter | hits the wall | none |
| Hard stop at `d_min` | 0.28 m | 1.0 m/s² |
| Linear warning zone | 0.40 m | 0.5 m/s² |
| CBF | 0.40 m | 0.5 m/s² |

The CBF and linear zone lines overlap because I set the zone to start at 0.9 m, which is where the CBF starts slowing at this speed. The difference shows up with a slower user. At [0.25 m/s](prototype/comparison_0.25.png), the linear zone still starts at 0.9 m, but the CBF waits until 0.65 m. The tradeoff is that the CBF brakes harder (0.25 vs 0.125 m/s²).

To reproduce this (needs numpy and matplotlib):

```bash
python3 prototype/simulate.py
python3 prototype/simulate.py --speed 0.25
```

## Run it in Gazebo

Needs Ubuntu 24.04 with ROS 2 Jazzy, plus:

```bash
sudo apt install ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-teleop-twist-keyboard
```

Clone this repo into `~/walker_ws/src`, then build:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/walker_ws
colcon build --packages-select walker_cbf
```

Then open three terminals.

**1. Simulator** (TurtleBot3 in Gazebo)

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
```

**2. CBF filter**

```bash
source /opt/ros/jazzy/setup.bash
source ~/walker_ws/install/setup.bash
ros2 run walker_cbf cbf_node
```

**3. Keyboard**, sent to the filter instead of straight to the robot

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_user
```

In the keyboard terminal, `i` drives forward, `k` stops and `,` reverses. Drive toward an obstacle and the robot should slow down and stop about 0.4 m away. Don't set a Nav2 goal while testing, because Nav2 sends its own speed commands to the robot.

To change a setting, add it to the filter command, for example `--ros-args -p tau:=2.0`. Always write the decimal: with `tau:=2`, the node won't start.

## Limitations

- **Straight ahead only.** It only checks a strip in front of the robot, slightly wider than the robot itself. It doesn't check behind.
- **Turning isn't filtered.** The robot can still swing into something beside it.
- **One flat laser slice.** It misses anything above or below the laser, like a tabletop.
- **Simulation only.** I haven't tested it on a real walker or with people.
- **τ can't be too small.** The laser only updates 5 times a second and the robot can only brake so hard, so in [my tests](prototype/tau_sweep.py) τ below about 0.5 s could overshoot `d_min`.

## License

[MIT](LICENSE)
