# Jose De Jesus Soto
# Differential Drive Robot Waypoint Simulator

This project simulates a differential-drive robot navigating through multiple waypoints using feedback control.

The robot starts at the origin, drives through several waypoints, and returns back to origin. The simulator logs the robot path, distance error, heading error, linear velocity command, and angular velocity command.

### Demo Results

## Robot Path

![Robot Path](outputs/robot_path.png)

## Distance Error

![Distance Error](outputs/distance_error.png)

## Heading Error

![Heading Error](outputs/heading_error.png)

## Linear Velocity Command

![Linear Velocity](outputs/linear_velocity.png)

## Angular Velocity Command

![Angular Velocity](outputs/angular_velocity.png)

## Project Goals

The goal of this project was to build a robotics simulation that demonstrates:

- Differential-drive robot motion
- Waypoint navigation
- Feedback control
- Velocity limiting
- Angle wrapping
- Controller performance visualization
- Python based robotics simulation

## Robot Motion Model

The robot pose is represented as: x, y, theta

where:

- `x` is the robot's horizontal position
- `y` is the robot's vertical position
- `theta` is the robot's heading angle in radians

The robot is updated using a simple motion model:

x_new = x + v*cos(theta)*dt
y_new = y + v*sin(theta)*dt
theta_new = theta + omega*dt

where:

- `v` is the linear velocity command
- `omega` is the angular velocity command
- `dt` is the simulation time step

## Controller Model

At each simulation step, the robot calculates the distance and direction to the current waypoint.

The distance error is calculated from the robot position to the target waypoint:

distance_error = sqrt((target_x - x)^2 + (target_y - y)^2)

The desired heading is calculated using:

target_theta = atan2(target_y - y, target_x - x)

The heading error is:

heading_error = target_theta - theta

The heading error is wrapped between `-pi` and `pi` so the robot turns the shortest direction toward the target.

The controller then generates velocity commands:

linear_velocity = Kp_distance * distance_error
angular_velocity = Kp_heading * heading_error

Velocity limits are applied so the robot does not exceed the selected maximum linear or angular speed.

## Waypoints

The robot follows this waypoint path (Can be easily changed):

(0, 0) -> (2, 1) -> (5, 3) -> (7, 0) -> (0, 0)

This demonstrates that the robot can move through multiple goals and return to its starting location.

## How to Run

Clone the repository and install the required packages:

pip install -r requirements.txt

Run the simulator:

python3 main.py

The program will display the plots and save them automatically in the outputs folder.

## Files

differential-drive-waypoint-simulator/
├── README.md
├── main.py
├── requirements.txt
├── outputs/
│   ├── robot_path.png
│   ├── distance_error.png
│   ├── heading_error.png
│   ├── linear_velocity.png
│   └── angular_velocity.png
└── .gitignore


## Future Improvements

Possible future upgrades:

- Add full PID control instead of proportional only control
- Add obstacles and obstacle avoidance
- Add localization with a Kalman filter
- Convert the simulator into a ROS 2 package
- Simulate the robot in Gazebo or Isaac Sim