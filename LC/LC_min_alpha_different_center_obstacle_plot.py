import matplotlib.pyplot as plt
import numpy as np
import math

def determine_direction(radius, x1, y1, x2, y2, center):
    xc, yc = center
    dx1 = x1 - xc
    dy1 = y1 - yc
    dx2 = x2 - xc
    dy2 = y2 - yc

    angle1 = math.atan2(dy1, dx1)
    angle2 = math.atan2(dy2, dx2)

    if angle1 >= 0:
        if -math.pi <= angle2 - angle1 < 0:
            direction = "clockwise"
        else:
            direction = "counterclockwise"
    else:
        if 0 <= angle2 - angle1 < math.pi:
            direction = "counterclockwise"
        else:
            direction = "clockwise"
    return direction

# Initialize robot and target positions
target = (90, 90)
robot = (20, 20)

# Compute the obstacle's position along the line between robot and target
k = 0.5  # Scaling factor (0 < k < 1); 0.5 places the obstacle at the midpoint
circle_radius = 10

# Parameters
t = 0.00001
alpha_values = np.arange(0.0001, 0.01 + 0.001, 0.001)

# Results storage
results = []

for center_offset in range(-30, 40, 10):  # Outer loop over circle center offsets
    circle_center = (
        robot[0] + k * (target[0] - robot[0]) + center_offset,
        robot[1] + k * (target[1] - robot[1]) + center_offset
    )
    print(f"\nTesting for Obstacle Center: {circle_center}")

    x_sh, y_sh = -circle_center[0], -circle_center[1]
    shifted_target = (90 + x_sh, 90 + y_sh)
    shifted_robot = (20 + x_sh, 20 + y_sh)
    circle_center = (0, 0)

    min_distance = float('inf')
    best_alpha = None
    best_intersect_x = None
    best_intersect_y = None

    for alpha in alpha_values:  # Inner loop over alpha values
        steps = 500000
        total_distance = 0

        x1, y1 = shifted_robot
        x2, y2 = shifted_target
        x4, y4 = x1, y1

        for i in range(steps):
            m = (y2 - y1) / (x2 - x1)
            c = y1 - m * x1

            discriminant = (2 * m * c - 2 * circle_center[1] * m - 2 * circle_center[0]) ** 2 - \
                           4 * (m ** 2 + 1) * (
                               c ** 2 + circle_center[0] ** 2 + circle_center[1] ** 2 - circle_radius ** 2 - 2 *
                               circle_center[1] * c)

            if discriminant > 0:
                x_intersect_1 = (-2 * m * c + 2 * circle_center[1] * m + 2 * circle_center[0] - np.sqrt(discriminant)) / (
                        2 * (m ** 2 + 1))
                x_intersect_2 = (-2 * m * c + 2 * circle_center[1] * m + 2 * circle_center[0] + np.sqrt(discriminant)) / (
                        2 * (m ** 2 + 1))
                if abs(x_intersect_1 - x2) < abs(x_intersect_2 - x2):
                    x_intersect_1, x_intersect_2 = x_intersect_2, x_intersect_1
                y_intersect_1 = m * x_intersect_1 + c
                y_intersect_2 = m * x_intersect_2 + c

                if i == 0:
                    direction = determine_direction(circle_radius, x_intersect_1, y_intersect_1, x_intersect_2,
                                                     y_intersect_2, circle_center)

                if direction == "counterclockwise":
                    x3 = x1 + t * (-y1 + x1 * alpha * (circle_radius ** 2 - x1 ** 2 - y1 ** 2))
                    y3 = y1 + t * (x1 + y1 * alpha * (circle_radius ** 2 - x1 ** 2 - y1 ** 2))
                elif direction == "clockwise":
                    x3 = x1 + t * (y1 + x1 * alpha * (circle_radius ** 2 - x1 ** 2 - y1 ** 2))
                    y3 = y1 + t * (-x1 + y1 * alpha * (circle_radius ** 2 - x1 ** 2 - y1 ** 2))

                if abs(x4 - x3) > 1 or abs(y4 - y3) > 1:
                    distance = math.sqrt((x4 - x3) ** 2 + (y4 - y3) ** 2)
                    total_distance += distance
                    x4 = x3
                    y4 = y3

                x1 = x3
                y1 = y3

            elif discriminant == 0:
                x_intersect = (-2 * m * c + 2 * circle_center[1] * m + 2 * circle_center[0]) / (2 * (m ** 2 + 1))
                y_intersect = m * x_intersect + c

                if direction == "counterclockwise":
                    x3 = x1 + t * (-y1 + x1 * alpha * (circle_radius ** 2 - x1 ** 2 - y1 ** 2))
                    y3 = y1 + t * (x1 + y1 * alpha * (circle_radius ** 2 - x1 ** 2 - y1 ** 2))
                elif direction == "clockwise":
                    x3 = x1 + t * (y1 + x1 * alpha * (circle_radius ** 2 - x1 ** 2 - y1 ** 2))
                    y3 = y1 + t * (-x1 + y1 * alpha * (circle_radius ** 2 - x1 ** 2 - y1 ** 2))

                if abs(x4 - x3) > 1 or abs(y4 - y3) > 1:
                    distance = math.sqrt((x4 - x3) ** 2 + (y4 - y3) ** 2)
                    total_distance += distance
                    x4 = x3
                    y4 = y3

                x1 = x3
                y1 = y3

            else:
                distance = math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)
                total_distance += distance
                break

        if total_distance < min_distance:
            min_distance = total_distance
            best_alpha = alpha
            best_intersect_x = x_intersect_1 - x_sh
            best_intersect_y = y_intersect_1 - y_sh

    results.append((center_offset, best_alpha, min_distance, best_intersect_x, best_intersect_y))
    print(f"center_offset = {center_offset}, best alpha = {best_alpha:.6f}, minimum distance = {min_distance:.6f}, intersect1_x = {best_intersect_x:.6f}, intersect1_y = {best_intersect_y:.6f}")

# Summary of results
for result in results:
    print(f"center_offset = {result[0]}, best alpha = {result[1]:.6f}, minimum distance = {result[2]:.6f}, intersect1_x = {result[3]:.6f}, intersect1_y = {result[4]:.6f}")

# Plotting circle center offsets vs. alpha of minimum distance
circle_offsets = [result[0] for result in results]
best_alphas = [result[1] for result in results]

plt.figure(figsize=(10, 6))
plt.plot(circle_offsets, best_alphas, marker='o', linestyle='-', color='b')
plt.title("Circle Center Offset vs. Alpha of Minimum Distance")
plt.xlabel("Circle Center Offset")
plt.ylabel("Alpha of Minimum Distance")
plt.grid(True)
plt.show()
