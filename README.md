# crazyflies-pos-pid-simple

Fly a Crazyflie to a position setpoint that you move with a joystick.

The node reads `/<ns>/odom`, compares it with the setpoint and sends a world
frame velocity to `/<ns>/cmd_velocity_world` at 50 Hz.

## Requirements

- ROS 2 Jazzy
- `ros-jazzy-crazyflie-interfaces`, `ros-jazzy-joy-linux`
- A running Crazyswarm2 server with `odom` enabled
- A firmware whose controller accepts velocity setpoints (the lab uses
  Mellinger with velocity support)

## Run

Take off and hover first, then start:

    source /opt/ros/jazzy/setup.bash
    ./start.sh -p ns:=cf1

Do not start it on the ground: the lowest setpoint height is 0.2 m, so the node
would command a climb.

Press Ctrl-C before landing.

## Joystick

Axes of a Logitech Extreme 3D:

| Input | Effect |
|---|---|
| Stick forward / back | move along x |
| Stick left / right | move along y |
| Throttle | move along z, relative to its position at start |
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
