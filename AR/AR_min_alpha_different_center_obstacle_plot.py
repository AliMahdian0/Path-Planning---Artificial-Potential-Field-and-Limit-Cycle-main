import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# Robot start and goal positions
x_start, y_start = 20, 20
x_goal, y_goal = 90, 90
step_size = 0.25
goal_tolerance = 0.1
safe_radius = 10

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
k_a_values = np.arange(0.0000000001, 0.00000001, 0.0000000003)
k_r_values = np.arange(1, 10.1, 1)
obstacle_positions = [(x, y) for x, y in zip(range(30, 91, 10), range(30, 91, 10))]  # Diagonal movement

best_x_o = []
best_k_a_values = []
best_k_r_values = []

for x_o, y_o in obstacle_positions:
    best_k_a = None
    best_k_r = None
    min_total_distance = float('inf')

    for k_a in k_a_values:
        for k_r in k_r_values:
            _, total_dist = simulate_robot_path(k_a, k_r, x_o, y_o)

            if total_dist < min_total_distance:
                min_total_distance = total_dist
                best_k_a = k_a
                best_k_r = k_r

    best_x_o.append(x_o)  # Store obstacle X-coordinate
    best_k_a_values.append(best_k_a)
    best_k_r_values.append(best_k_r)

# 3D Plotting
fig = plt.figure(figsize=(10, 7))
ax = fig.add_subplot(111, projection='3d')

ax.scatter(best_x_o, best_k_a_values, best_k_r_values, c='b', marker='o', label='Best k_a & k_r')

ax.set_xlabel("Obstacle X-coordinate (x_o)")
ax.set_ylabel("Optimized k_a values")
ax.set_zlabel("Optimized k_r values")
ax.set_title("3D Plot of Optimized k_a and k_r for Different Obstacle Positions")
ax.legend()
plt.show()

# Print the results
print("\n🔹 Optimal Results for Each Obstacle Position (Diagonal Steps):")
for i in range(len(best_x_o)):
    print(f"Obstacle: ({best_x_o[i]}, {best_x_o[i]}) -> Best k_a: {best_k_a_values[i]:.10f}, Best k_r: {best_k_r_values[i]:.1f}")
