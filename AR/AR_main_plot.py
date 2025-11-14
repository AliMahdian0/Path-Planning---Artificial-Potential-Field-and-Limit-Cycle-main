import numpy as np
import matplotlib.pyplot as plt

# Coordinates of robot, goal, and obstacle
x_start, y_start = 20, 20             # Initial robot coordinates
x_goal, y_goal = 90, 90               # Goal coordinates
x_o, y_o = 30, 30                     # Obstacle coordinates (on the linear path)
step_size = 0.25                      # Fixed step size (0.25 units per step)
goal_tolerance = 0.1                  # Tolerance to stop when robot is close to the goal
safe_radius = 10                       # Minimum safe distance from the obstacle

# Attractive potential function
def attractive_gradient(k_a, x, y, x_goal, y_goal):
    grad_x = -k_a * (x - x_goal)
    grad_y = -k_a * (y - y_goal)
    return grad_x, grad_y

# Improved Repulsive potential function
def repulsive_gradient(x, y, k_r):
    distance = np.sqrt((x - x_o) ** 2 + (y - y_o) ** 2)

    if distance < safe_radius:
        # Strong repulsion inside safe radius
        rep_strength = k_r * ((1 / distance) - (1 / safe_radius)) * (1 / distance**2)
        grad_x = rep_strength * (x - x_o) / distance
        grad_y = rep_strength * (y - y_o) / distance
    elif safe_radius <= distance <= safe_radius + 0.4:  # Move exactly along the safe radius
        theta = np.arctan2(y - y_o, x - x_o)
        tangent_angle = theta + np.pi / 2  # Tangent to safe circle
        grad_x = np.cos(tangent_angle) * k_r * 0.01
        grad_y = np.sin(tangent_angle) * k_r * 0.01
    else:
        grad_x, grad_y = 0, 0  # No repulsion when far from the obstacle

    return grad_x, grad_y

# Function to calculate the total distance covered along the path
def total_path_distance(path):
    total_distance = 0
    for i in range(1, len(path)):
        x1, y1 = path[i - 1]
        x2, y2 = path[i]
        total_distance += np.sqrt((x2 - x1)**2 + (y2 - y1)**2)
    return total_distance

# Robot path simulation
def simulate_robot_path(k_a, k_r):
    x_robot, y_robot = x_start, y_start  # Start at initial robot position
    path = [(x_robot, y_robot)]          # Initialize path list with start position

    for step in range(1000):  # Max steps to reach the goal
        # Compute attractive and repulsive gradients
        grad_att_x, grad_att_y = attractive_gradient(k_a, x_robot, y_robot, x_goal, y_goal)
        grad_rep_x, grad_rep_y = repulsive_gradient(x_robot, y_robot, k_r)

        # Combine gradients
        total_grad_x = grad_att_x + grad_rep_x
        total_grad_y = grad_att_y + grad_rep_y

        # Normalize the gradient vector to ensure constant step size
        norm = np.sqrt(total_grad_x**2 + total_grad_y**2)
        if norm > 0:
            total_grad_x /= norm
            total_grad_y /= norm

        # Calculate the distance to the goal
        distance_to_goal = np.sqrt((x_robot - x_goal)**2 + (y_robot - y_goal)**2)

        # If the next step overshoots the goal, adjust the step size to reach the goal exactly
        if distance_to_goal < step_size:
            step_size_adjusted = distance_to_goal
        else:
            step_size_adjusted = step_size

        # Update position based on adjusted step size and direction
        x_robot += step_size_adjusted * total_grad_x
        y_robot += step_size_adjusted * total_grad_y

        # Append new position to the path
        path.append((x_robot, y_robot))

        # Stop if the robot is within the goal tolerance
        if distance_to_goal < goal_tolerance:
            break

    # Calculate final distances
    distance_to_obstacle = np.sqrt((x_robot - x_o)**2 + (y_robot - y_o)**2)

    return path, distance_to_obstacle

# Parameters (can be changed manually)
k_a = 0.000000001  # Attractive coefficient 0.0000000001
k_r = 1.0   # Repulsive coefficient

# Simulate the robot's path
path, distance_to_obstacle = simulate_robot_path(k_a, k_r)

# Calculate the total distance traveled by the robot
total_distance_traveled = total_path_distance(path)

# Plotting the path
x_coords, y_coords = zip(*path)

plt.figure(figsize=(8, 8))
plt.plot(x_coords, y_coords, marker='o', label="Robot Path", markersize=3)
plt.scatter([x_start], [y_start], color='green', s=100, label="Start")
plt.scatter([x_goal], [y_goal], color='red', s=100, label="Goal")
plt.scatter([x_o], [y_o], color='blue', s=100, label="Obstacle")

# Draw the avoidance circle around the obstacle
circle = plt.Circle((x_o, y_o), safe_radius, color='blue', fill=False, linestyle='--', label="Safe Distance")
plt.gca().add_artist(circle)

plt.xlim(0, 100)
plt.ylim(0, 100)
plt.grid(True)
plt.title("Optimized Robot Path with Obstacle Avoidance")
plt.xlabel("X Coordinate")
plt.ylabel("Y Coordinate")
plt.legend()
plt.show()

# Print distances with 6 decimal precision
print(f"Final Distance to Obstacle: {distance_to_obstacle:.6f}")
print(f"Total Distance Traveled: {total_distance_traveled:.6f}")
