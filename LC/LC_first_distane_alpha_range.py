def determine_direction(radius, x1, y1, x2, y2, center):
    # Calculate the central angle between the two points
    xc, yc = center
    dx1 = x1 - xc
    dy1 = y1 - yc
    dx2 = x2 - xc
    dy2 = y2 - yc
    
    angle1 = math.atan2(dy1,dx1)
    angle2 = math.atan2(dy2,dx2)
    #print("angle1=", angle1)
    #print("angle2=", angle2)
    
    if angle1>=0:
        if -math.pi <= angle2-angle1 < 0:
            direction = "clockwise"
        else:
            direction = "counterclockwise"
    else:
        if 0 <= angle2-angle1 < math.pi:
            direction = "counterclockwise"
        else:
            direction = "clockwise"
    return direction




import matplotlib.pyplot as plt
import numpy as np
import math

# Initialize robot and target positions
#x_sh, y_sh = -80, -48
target = (100,100)
robot = (20,20)

# Compute the obstacle's position along the line between robot and target
k = 0.5  # Scaling factor (0 < k < 1); 0.5 places the obstacle at the midpoint
circle_radius = 10
circle_center = (
    robot[0] + k * (target[0] - robot[0]),
    robot[1] + k * (target[1] - robot[1]))
x_sh,y_sh= -circle_center[0], -circle_center[1]

print(f"Obstacle Center: {circle_center}")

circle_center = (0,0)
target = (100+x_sh,100+y_sh)
robot = (20+x_sh,20+y_sh)
circle_center = (0,0)
circle_radius = 10
t = 0.00001
alpha_values = np.arange(0.001, 0.01 + 0.001, 0.001)
results = []

for alpha in alpha_values:
    #alpha =0.008
    # num = 10000
    a = 0
    steps = 500000
    total_distance = 0

    x1, y1 = robot
    x2, y2 = target
    x4, y4 = x1, y1


    for i in range(steps):
        m = (y2 - y1) / (x2 - x1)
        c = y1 - m * x1

        # Create a range of x values
        x_values = np.linspace(min(x1, x2) - a, max(x1, x2) + a, 20)
    #     x_values = np.linspace(-a+,a, 10)

        # Calculate the corresponding y values
        y_values = m * x_values + c

        # Calculate the discriminant for checking intersection
        discriminant = (2 * m * c - 2 * circle_center[1] * m - 2 * circle_center[0]) ** 2 - \
                       4 * (m ** 2 + 1) * (
                               c ** 2 + circle_center[0] ** 2 + circle_center[1] ** 2 - circle_radius ** 2 - 2 *
                               circle_center[1] * c)

        # Check if the line intersects with the circle
        if discriminant > 0:
            x_intersect_1 = (-2 * m * c + 2 * circle_center[1] * m + 2 * circle_center[0] - np.sqrt(discriminant)) / (
                    2 * (m ** 2 + 1))
            x_intersect_2 = (-2 * m * c + 2 * circle_center[1] * m + 2 * circle_center[0] + np.sqrt(discriminant)) / (
                    2 * (m ** 2 + 1))
            if abs(x_intersect_1 - x2) < abs(x_intersect_2 - x2):
                x_intersect_1, x_intersect_2 = x_intersect_2, x_intersect_1
            y_intersect_1 = m * x_intersect_1 + c
            y_intersect_2 = m * x_intersect_2 + c
            #print(x_intersect_1 - x_sh ,",", y_intersect_1 - y_sh)
            #print(x_intersect_2 - x_sh ,",", y_intersect_2 - y_sh)

            if i == 0:
                direction = determine_direction(circle_radius, x_intersect_1, y_intersect_1, x_intersect_2, y_intersect_2, circle_center)
                print("Direction:", direction)

            if direction == "counterclockwise":
                x3 = x1 + t * (- y1 + x1 * alpha * (circle_radius**2 - x1**2 - y1**2))
                y3 = y1 + t * (x1 + y1 * alpha *(circle_radius**2 - x1**2 - y1**2))
            elif direction == "clockwise":
                x3 = x1 + t * (y1 + x1 * alpha * (circle_radius**2 - x1**2 - y1**2))
                y3 = y1 + t * (-x1 + y1 * alpha *(circle_radius**2 - x1**2 - y1**2))

            if abs(x4 - x3)>1 or abs(y4 - y3)>1:
                distance = math.sqrt((x4 - x3) ** 2 + (y4 - y3) ** 2)
                total_distance  = total_distance + distance
                x4 = x3
                y4 = y3
                #print(x1-x_sh, y1-y_sh)


            x1 = x3
            y1 = y3

        elif discriminant == 0:
            x_intersect = (-2 * m * c + 2 * circle_center[1] * m + 2 * circle_center[0]) / (2 * (m ** 2 + 1))
            y_intersect = m * x_intersect + c

            # Initialize direction if this is the first iteration
            if i == 0:
                direction = "counterclockwise"  # Default direction for tangent case

            if direction == "counterclockwise":
                x3 = x1 + t * (- y1 + x1 * alpha * (circle_radius**2 - x1**2 - y1**2))
                y3 = y1 + t * (x1 + y1 * alpha *(circle_radius**2 - x1**2 - y1**2))
            elif direction == "clockwise":
                x3 = x1 + t * (y1 + x1 * alpha * (circle_radius**2 - x1**2 - y1**2))
                y3 = y1 + t * (-x1 + y1 * alpha *(circle_radius**2 - x1**2 - y1**2))

            if abs(x4 - x3)>1 or abs(y4 - y3)>1:
                distance = math.sqrt((x4 - x3) ** 2 + (y4 - y3) ** 2)
                total_distance  = total_distance + distance
                x4 = x3
                y4 = y3

            x1 = x3
            y1 = y3

        else:
            # No intersection - robot can go directly to goal
            distance = math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)
            total_distance = total_distance + distance
            print(f"alpha = {alpha:.6f}, no intersection, total_distance = {total_distance:.6f}")
            break

    results.append((alpha, total_distance))

# Find and print the best alpha
if results:
    best_result = min(results, key=lambda x: x[1])
    best_alpha, min_distance = best_result
    print(f"\n🔹 Best alpha: {best_alpha:.6f} with minimum distance: {min_distance:.6f}")
    
    # Print all results
    print("\n📊 All Results:")
    for alpha, dist in results:
        print(f"alpha = {alpha:.6f}, total_distance = {dist:.6f}")
else:
    print("No results found!")

