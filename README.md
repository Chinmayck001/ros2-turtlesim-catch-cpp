# ROS 2 Turtlesim Catch-Them-All (C++)

A ROS 2 project where a controller node drives the main turtle to the closest
spawned turtle and catches it. Written in C++.

## Nodes
- **spawner**: spawns turtles at random positions and publishes the alive list on `/alive_turtles`. Offers the `Catch_turtle` service, which kills a caught turtle.
- **controller**: subscribes to `/turtle1/pose` and `/alive_turtles`, chooses the closest turtle, drives to it and calls `Catch_turtle`.

## Packages
- `my_robot_interfaces`: custom messages (`Turtle`, `AliveTurtles`) and service (`CatchTurtle`)
- `turtlesim_catch_cpp`: the spawner and controller nodes
- `my_robot_launch`: launch file and parameter file

## Parameters
| Node | Parameter | Default | Meaning |
|---|---|---|---|
| spawner | `spawn_frequency` | 0.5 | turtles spawned per second |
| spawner | `turtle_prefix_name` | `turtle` | prefix of spawned turtle names |
| controller | `catch_closest_turtle_first` | true | chase the closest turtle, otherwise the first in the list |

Set them in `my_robot_launch/config/turtlesim_parameter.yaml`.

## Build
```bash
cd <your_workspace>
colcon build
source install/setup.bash
```

## Run
```bash
ros2 launch my_robot_launch turtlesim_catch_cpp.xml
```

## Requirements
ROS 2 Jazzy (Ubuntu 24.04) with the `turtlesim` package installed.
Tested on Jazzy.

# ROS 2 Turtlesim Catch-Them-All (C++)

![demo](docs/demo.gif)