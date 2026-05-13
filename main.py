#Jose De Jesus Soto, Differential Drive Robot Simulation
import numpy as np
import matplotlib.pyplot as plt
import os

#Start point
x = 0.0          # robot x position
y = 0.0          # robot y position
theta = 0.0      # robot heading angle in radians

#Targets/Goals
waypoints = [
    (2.0, 1.0),
    (5.0, 3.0),
    (7.0, 0.0),
    (0.0, 0.0)
]

current_waypoint_index = 0

#Settings
dt = 0.05            # time step in seconds
total_time = 40.0    # total simulation time in seconds
steps = int(total_time / dt)

#Controller Gains
Kp_distance = 0.8
Kp_heading = 2.0

#Max Velocities
max_linear_velocity = 1.0
max_angular_velocity = 2.0

#Data for position storing (Used for plots)
x_history = []
y_history = []
distance_error_history = []
heading_error_history = []
linear_velocity_history = []
angular_velocity_history = []

#Create outputs folder if it does not already exist
os.makedirs("outputs", exist_ok=True)

def wrap_angle(angle):
    """
    Keeps angle between -pi and pi.
    This prevents the robot from turning the long way around.
    """
    return np.arctan2(np.sin(angle), np.cos(angle))

#Sim Loop
for step in range(steps):
    # Get current target waypoint
    target_x, target_y = waypoints[current_waypoint_index]

    # Save current position
    x_history.append(x)
    y_history.append(y)

    # Difference between target and robot
    dx = target_x - x
    dy = target_y - y

    # Distance from robot to target
    distance_error = np.sqrt(dx**2 + dy**2)
    distance_error_history.append(distance_error)

    # Move to next waypoint if robot is close enough
    if distance_error < 0.1:
        print(f"Robot reached waypoint {current_waypoint_index + 1}!")

        current_waypoint_index = current_waypoint_index + 1

        # Stop simulation after final waypoint
        if current_waypoint_index >= len(waypoints):
            print("Robot reached all waypoints!")
            break

        # Skip the rest of this loop and start moving to next waypoint
        continue

    # Desired heading angle toward target
    target_theta = np.arctan2(dy, dx)

    # Difference between where robot should face and where it is facing
    heading_error = wrap_angle(target_theta - theta)

    # Simple proportional controller
    linear_velocity = Kp_distance * distance_error
    angular_velocity = Kp_heading * heading_error

    # Limit velocities to realistic values
    linear_velocity = np.clip(
        linear_velocity,
        -max_linear_velocity,
        max_linear_velocity
    )

    angular_velocity = np.clip(
        angular_velocity,
        -max_angular_velocity,
        max_angular_velocity
    )

    # Save controller data for plotting
    heading_error_history.append(heading_error)
    linear_velocity_history.append(linear_velocity)
    angular_velocity_history.append(angular_velocity)

    # Robot motion model
    x = x + linear_velocity * np.cos(theta) * dt
    y = y + linear_velocity * np.sin(theta) * dt
    theta = theta + angular_velocity * dt

    # Keep theta wrapped between -pi and pi
    theta = wrap_angle(theta)

#Plotting Robot Path
plt.figure()
plt.plot(x_history, y_history, label="Robot Path")

# Plot all waypoints
waypoint_x = [point[0] for point in waypoints]
waypoint_y = [point[1] for point in waypoints]
plt.scatter(waypoint_x, waypoint_y, marker="x", s=100, label="Waypoints")

plt.scatter(x_history[0], y_history[0], marker="o", s=100, label="Start")
plt.scatter(x_history[-1], y_history[-1], marker="s", s=100, label="End")
plt.xlabel("X Position")
plt.ylabel("Y Position")
plt.title("Differential Drive Robot Path")
plt.legend()
plt.grid(True)
plt.axis("equal")
plt.savefig("outputs/robot_path.png", dpi=300)

#Plotting Dist. Error
plt.figure()
plt.plot(distance_error_history)
plt.xlabel("Simulation Step")
plt.ylabel("Distance Error")
plt.title("Distance Error Over Time")
plt.grid(True)
plt.savefig("outputs/distance_error.png", dpi=300)

#Plotting Heading Error
plt.figure()
plt.plot(heading_error_history)
plt.xlabel("Simulation Step")
plt.ylabel("Heading Error (radians)")
plt.title("Heading Error Over Time")
plt.grid(True)
plt.savefig("outputs/heading_error.png", dpi=300)

#Plotting Linear Velocity Command
plt.figure()
plt.plot(linear_velocity_history)
plt.xlabel("Simulation Step")
plt.ylabel("Linear Velocity Command")
plt.title("Linear Velocity Command Over Time")
plt.grid(True)
plt.savefig("outputs/linear_velocity.png", dpi=300)

#Plotting Angular Velocity Command
plt.figure()
plt.plot(angular_velocity_history)
plt.xlabel("Simulation Step")
plt.ylabel("Angular Velocity Command")
plt.title("Angular Velocity Command Over Time")
plt.grid(True)
plt.savefig("outputs/angular_velocity.png", dpi=300)

print("Plots saved to outputs folder.")

# Show all figures at the same time
plt.show()