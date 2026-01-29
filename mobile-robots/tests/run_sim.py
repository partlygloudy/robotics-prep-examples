# Math, plotting libraries
import matplotlib.pyplot as plt
from PIL import Image
import numpy as np
from pathlib import Path

# My libraries
from navigation_2d import OccupancyGrid, GridPlanner2D, Position2D


# Config
robot_radius = 0.5
safety_margin = 0.25

# Load sample map and convert to occupancy grid
data_dir = Path(__file__).parent / 'data'
filename = data_dir / 'sample_map_1.png'
base_img = Image.open(filename).convert('L')
img_array = np.array(base_img).astype(np.uint8)
img_array = np.where(img_array >= 128, 0, 100)
map = OccupancyGrid(img_array, 0.05)


planner = GridPlanner2D(
    map, 
    method="a_star_with_penalty", 
    robot_radius=robot_radius, 
    safety_margin=safety_margin)

# Show the grid
fig, ax = plt.subplots()
ax.imshow(map.grid, cmap='gray_r', vmin=0, vmax=100)

# Get two points from clicks
points = plt.ginput(2, timeout=0)
p1 = (int(points[0][1]), int(points[0][0]))
p2 = (int(points[1][1]), int(points[1][0]))

# Get the real world coordinates of the points
start = Position2D(*map.grid_to_world(p1))
goal = Position2D(*map.grid_to_world(p2))


# Find the shortest path between the points
shortest_path = planner.plan(start, goal)
if shortest_path == None:
    print("No valid path was found")
    exit(1)

# Plot start and end point
ax.plot([p1[1], p2[1]], [p1[0], p2[0]], 'bo', markersize=4)

# Plot the path
grid_coords = [map.world_to_grid(p.as_tuple()) for p in shortest_path.waypoints]
xs = [c[1] for c in grid_coords]
ys = [c[0] for c in grid_coords]
ax.plot(xs, ys, 'b-', linewidth=2)

plt.show()