import numpy as np

# Coordinates of robot, goal, and obstacle
x_start, y_start = 20, 20
x_goal, y_goal = 90, 90
x_o, y_o = 30, 30
step_size = 0.25
goal_tolerance = 0.1
safe_radius = 10

# Attractive potential function
def attractive_gradient(k_a, x, y, x_goal, y_goal):
    grad_x = -k_a * (x - x_goal)
    grad_y = -k_a * (y - y_goal)
    return grad_x, grad_y

# Repulsive potential function
def repulsive_gradient(x, y, k_r):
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
    total_distance = 0
    for i in range(1, len(path)):
        x1, y1 = path[i - 1]
        x2, y2 = path[i]
        total_distance += np.sqrt((x2 - x1)**2 + (y2 - y1)**2)
    return total_distance

# Simulate robot movement
def simulate_robot_path(k_a, k_r):
    x_robot, y_robot = x_start, y_start
    path = [(x_robot, y_robot)]

    for step in range(1000):
        grad_att_x, grad_att_y = attractive_gradient(k_a, x_robot, y_robot, x_goal, y_goal)
        grad_rep_x, grad_rep_y = repulsive_gradient(x_robot, y_robot, k_r)

        total_grad_x = grad_att_x + grad_rep_x
        total_grad_y = grad_att_y + grad_rep_y

        norm = np.sqrt(total_grad_x**2 + total_grad_y**2)
        if norm > 0:
            total_grad_x /= norm
            total_grad_y /= norm

        distance_to_goal = np.sqrt((x_robot - x_goal)**2 + (y_robot - y_goal)**2)
        if distance_to_goal < step_size:
            step_size_adjusted = distance_to_goal
        else:
            step_size_adjusted = step_size

        x_robot += step_size_adjusted * total_grad_x
        y_robot += step_size_adjusted * total_grad_y
        path.append((x_robot, y_robot))

        if distance_to_goal < goal_tolerance:
            break

    distance_to_obstacle = np.sqrt((x_robot - x_o)**2 + (y_robot - y_o)**2)
    total_distance_traveled = total_path_distance(path)

    return distance_to_obstacle, total_distance_traveled

# Iterate over k_a and k_r and find optimal values
k_a_values = np.arange(0.00000001, 0.0001, 0.00000005)
k_r_values = np.arange(1, 100, 5)

best_k_a = None
best_k_r = None
min_total_distance = float('inf')
max_dist_obstacle = 0.0  # Changed: find maximum (safest) distance to obstacle

for k_a in k_a_values:
    for k_r in k_r_values:
        dist_obstacle, total_dist = simulate_robot_path(k_a, k_r)
        print(f"k_a: {k_a:.10f}, k_r: {k_r:.1f} -> Distance to Obstacle: {dist_obstacle:.6f}, Total Distance: {total_dist:.6f}")

        # Find the best (shortest) total path
        if total_dist < min_total_distance:
            min_total_distance = total_dist
            best_k_a = k_a
            best_k_r = k_r

        # Find the safest distance to obstacle (maximum distance)
        if dist_obstacle > max_dist_obstacle:
            max_dist_obstacle = dist_obstacle

# Print optimal solutions
print("\n obstacle center : (", x_o,",", y_o ,")")
print("🔹 Optimal Solution:")
print(f"✅ Shortest Path: k_a = {best_k_a:.10f}, k_r = {best_k_r:.1f}, Total Distance = {min_total_distance:.6f}")
print(f"✅ Safest Distance to Obstacle: {max_dist_obstacle:.6f}")
