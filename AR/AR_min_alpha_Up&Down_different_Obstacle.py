import numpy as np
import math

# Robot start and goal positions
x_start, y_start = 20, 20
x_goal, y_goal = 100, 100
step_size = 0.25
goal_tolerance = 0.1
safe_radius = 10

k = 0.5  # Scaling factor (0 < k < 1); 0.5 places the obstacle at the midpoint

# Attractive potential function
def attractive_gradient(k_a, x, y):
    grad_x = -k_a * (x - x_goal)
    grad_y = -k_a * (y - y_goal)
    return grad_x, grad_y

# Repulsive potential function
def repulsive_gradient(x, y, k_r, x_o, y_o):
    distance = np.sqrt((x - x_o) ** 2 + (y - y_o) ** 2)

    if distance < safe_radius:
        rep_strength = k_r * ((1 / distance) - (1 / safe_radius)) * (1 / distance**2)
        grad_x = rep_strength * (x - x_o) / distance
        grad_y = rep_strength * (y - y_o) / distance
    elif safe_radius <= distance <= safe_radius + 0.4:
        theta = np.arctan2(y - y_o, x - x_o)
        tangent_angle = theta + np.pi / 2
        grad_x = np.cos(tangent_angle) * k_r * 0.01
        grad_y = np.sin(tangent_angle) * k_r * 0.01
    else:
        grad_x, grad_y = 0, 0

    return grad_x, grad_y

# Function to calculate total distance traveled
def total_path_distance(path):
    return sum(np.sqrt((path[i][0] - path[i - 1][0])**2 + (path[i][1] - path[i - 1][1])**2) for i in range(1, len(path)))

# Simulate robot movement
def simulate_robot_path(k_a, k_r, x_o, y_o):
    x_robot, y_robot = x_start, y_start
    path = [(x_robot, y_robot)]

    for step in range(1000):
        grad_att_x, grad_att_y = attractive_gradient(k_a, x_robot, y_robot)
        grad_rep_x, grad_rep_y = repulsive_gradient(x_robot, y_robot, k_r, x_o, y_o)

        total_grad_x = grad_att_x + grad_rep_x
        total_grad_y = grad_att_y + grad_rep_y

        norm = np.sqrt(total_grad_x**2 + total_grad_y**2)
        if norm > 0:
            total_grad_x /= norm
            total_grad_y /= norm

        distance_to_goal = np.sqrt((x_robot - x_goal)**2 + (y_robot - y_goal)**2)
        step_size_adjusted = min(step_size, distance_to_goal)

        x_robot += step_size_adjusted * total_grad_x
        y_robot += step_size_adjusted * total_grad_y
        path.append((x_robot, y_robot))

        if distance_to_goal < goal_tolerance:
            break

    return np.sqrt((x_robot - x_o)**2 + (y_robot - y_o)**2), total_path_distance(path)

# Iterate over obstacle positions and find optimal k_a, k_r
k_a_values = np.linspace(1e-11, 1e-8, 100)  # Fixed step range
k_r_values = np.arange(1, 10.1, 1)

# Define obstacle position ranges using center offsets
robot = (x_start, y_start)
target = (x_goal, y_goal)

obstacle_ranges = {}
for center_offset in range(-30, 40, 10):  # Outer loop over circle center offsets
    circle_centers = [
        (robot[0] + k * (target[0] - robot[0]) + center_offset, robot[1] + k * (target[1] - robot[1]) + center_offset),
        (robot[0] + k * (target[0] - robot[0]) + center_offset - 1.5, robot[1] + k * (target[1] - robot[1]) + center_offset + 1.5),
        (robot[0] + k * (target[0] - robot[0]) + center_offset + 1.5 + 2, robot[1] + k * (target[1] - robot[1]) + center_offset - 1.5),
        (robot[0] + k * (target[0] - robot[0]) + center_offset - 3, robot[1] + k * (target[1] - robot[1]) + center_offset + 3),
        (robot[0] + k * (target[0] - robot[0]) + center_offset + 3 + 2, robot[1] + k * (target[1] - robot[1]) + center_offset - 3),
        (robot[0] + k * (target[0] - robot[0]) + center_offset - 5, robot[1] + k * (target[1] - robot[1]) + center_offset + 4),
        (robot[0] + k * (target[0] - robot[0]) + center_offset + 4 + 2, robot[1] + k * (target[1] - robot[1]) + center_offset - 5)
    ]
    obstacle_ranges[f"Offset_{center_offset}"] = circle_centers

best_results = {}

for range_name, positions in obstacle_ranges.items():
    for x_o, y_o in positions:
        best_k_a = None
        best_k_r = None
        min_total_distance = float('inf')
        min_dist_obstacle = float('inf')

        for k_a in k_a_values:
            for k_r in k_r_values:
                dist_obstacle, total_dist = simulate_robot_path(k_a, k_r, x_o, y_o)

                if total_dist < min_total_distance:
                    min_total_distance = total_dist
                    best_k_a = k_a
                    best_k_r = k_r
                    min_dist_obstacle = dist_obstacle

        best_results[(range_name, x_o, y_o)] = (best_k_a, best_k_r, min_total_distance, min_dist_obstacle)

# Print the results
print("\n🔹 Optimal Results for Each Obstacle Position:")
for (range_name, x_o, y_o), (best_k_a, best_k_r, total_dist, dist_obstacle) in best_results.items():
    print(f"Range: {range_name}, Obstacle: ({x_o:.1f}, {y_o:.1f}) -> Best k_a: {best_k_a:.10f}, Best k_r: {best_k_r:.1f}, Total Distance: {total_dist:.6f}, Distance to Obstacle: {dist_obstacle:.6f}")
