# crazyflies-pos-pid-simple

Fly a Crazyflie to a position setpoint that you move with a joystick.

![Flying a Crazyflie with a joystick](doc/joystick-control.gif)

The node reads `/<ns>/odom`, compares it with the setpoint and sends a world
frame velocity to `/<ns>/cmd_velocity_world` at 50 Hz.

## Requirements

- ROS 2 Jazzy
- `ros-jazzy-crazyflie-interfaces`, `ros-jazzy-joy-linux`
- A running Crazyswarm2 server with `odom` enabled
- A firmware whose controller accepts velocity setpoints (the lab uses
  Mellinger with velocity support)

## Setup

Clone into the `src` folder of a ROS 2 workspace and build:

    mkdir -p ~/ros2_ws/src
    cd ~/ros2_ws/src
    git clone git@github.com:clausqr/crazyflies-pos-pid-simple.git
    cd ~/ros2_ws
    source /opt/ros/jazzy/setup.bash
    rosdep install --from-paths src --ignore-src -y
    colcon build --packages-select crazyflies_pos_pid_simple

If Crazyswarm2 is built from source, source its workspace before building, so
that `crazyflie_interfaces` is found.

## Run

Take off and hover first. Then, in a new terminal:

    source ~/ros2_ws/install/setup.bash
    ros2 run crazyflies_pos_pid_simple start.sh -p ns:=cf1

`start.sh` starts the joystick node and `pos_pid.py`. To run only the
controller, for example with your own `/joy` source:

    ros2 run crazyflies_pos_pid_simple pos_pid.py --ros-args -p ns:=cf1

Do not start it on the ground: the lowest setpoint height is 0.2 m, so the node
would command a climb.

Press Ctrl-C before landing.

## Joystick

Axes of a Logitech Extreme 3D:

| Input | Effect |
|---|---|
| Stick forward / back | move along x |
| Stick left / right | move along y |
| Throttle | move along z; the offset from its start position sets the speed |
| Twist | turn |

x and y are world axes, not the direction of the drone's nose. Set the throttle
to the middle before starting.

## Yaw

Two settings depend on your setup:

- `yaw_sign`: `-1` (default) for the Crazyswarm2 cpp backend, `+1` for cflib.
- `yaw_kp`: the node holds the heading itself by default. If the firmware
  already holds it, turn this off with `-p yaw_kp:=0`.

## Parameters

Set them with `-p name:=value`. Gains, speed limits, the allowed flight volume
and the joystick axes are listed at the top of `pos_pid.py`.

A setpoint can also be sent as `geometry_msgs/PointStamped` on
`/<ns>/pos_setpoint`. The current setpoint is published on
`/<ns>/pos_pid/setpoint`.

## Control law

The loop runs at 50 Hz (`dt` = 0.02 s).

### Setpoint

The joystick moves the setpoint `p_sp`, which stays inside the flight volume
(x and y within +/-1.5 m, z from 0.2 to 1.5 m):

    p_sp = clamp(p_sp + stick * stick_speed * dt, box_min, box_max)

`stick` is in [-1, 1], with a deadzone of 0.1. `stick_speed` is 0.7 m/s.

### Position

A PID runs on each axis, with the position `p` from the odometry:

    e     = p_sp - p
    I     = clamp(I + ki * e * dt, -i_max, i_max)
    v_cmd = clamp(kp * e + I - kd * (p - p_prev) / dt, -v_max, v_max)

| Gain | Default |
|---|---|
| `kp` | 1.5 1/s |
| `ki` | 0 |
| `kd` | 0 |
| `i_max` | 0.2 m/s |
| `v_max` | 0.8 m/s |

With the defaults this is a proportional controller. The D term uses the measured
position, so moving the setpoint gives no kick.

### Yaw

The twist sets a turn rate `r = twist * yaw_rate_max` (20 deg/s at full twist).

With `yaw_kp = 0` the node sends this rate directly:

    yaw_rate = yaw_sign * r

With `yaw_kp > 0` the node holds a heading `psi_sp` using the yaw `psi` from the
odometry:

    psi_sp   = psi_sp + r * dt
    e        = clamp(wrap(psi_sp - psi), -45, 45)      # degrees
    psi_sp   = psi + e
    I        = clamp(I + yaw_ki * e * dt, -30, 30)     # deg/s
    yaw_rate = yaw_sign * clamp(yaw_kp * e + I, -yaw_limit, yaw_limit)

Defaults: `yaw_kp` 2.0 1/s, `yaw_ki` 0.5 1/s^2, `yaw_limit` 45 deg/s.

### Missing data

- No odometry for 0.3 s: zero velocity and yaw rate, integrals reset.
- No joystick message for 0.5 s: the setpoint stays, yaw rate is zero.
