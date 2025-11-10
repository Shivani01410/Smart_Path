import math

# Function to calculate Euclidean distance between two points
def distance(p1, p2):
    return math.sqrt((p1[0] - p2[0])**2 + (p1[1] - p2[1])**2)

# Greedy algorithm for drone path planning
def greedy_path_planner(locations, start_index=0):
    n = len(locations)
    visited = [False] * n
    path = [start_index]
    visited[start_index] = True
    total_distance = 0

    current = start_index

    for _ in range(n - 1):
        nearest = None
        min_dist = float('inf')

        # Find the nearest unvisited location
        for i in range(n):
            if not visited[i]:
                d = distance(locations[current], locations[i])
                if d < min_dist:
                    min_dist = d
                    nearest = i
        
        # Move to the nearest point
        path.append(nearest)
        visited[nearest] = True
        total_distance += min_dist
        current = nearest

    # Return to start (optional for round trip)
    total_distance += distance(locations[current], locations[start_index])
    path.append(start_index)

    return path, total_distance


# Example drone delivery coordinates (x, y)
delivery_points = [
    (0, 0),   # Warehouse (start)
    (2, 3),
    (5, 4),
    (1, 8),
    (7, 2)
]

# Run the greedy path planner
path, total_dist = greedy_path_planner(delivery_points, start_index=0)

# Output
print("Delivery Points (x, y):", delivery_points)
print("Optimal Path (by index):", path)
print("Optimal Path (by coordinates):", [delivery_points[i] for i in path])
print("Total Distance Covered: {:.2f}".format(total_dist))
