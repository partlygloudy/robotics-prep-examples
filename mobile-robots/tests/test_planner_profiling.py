"""Performance profiling tests for path planning algorithms."""

# Math, plotting libraries
from PIL import Image
import numpy as np
from pathlib import Path

# Package imports
from navigation_2d.shared.types import OccupancyGrid, Position2D
from navigation_2d.planning.grid_planners import GridPlanner2D

# Profiling
import cProfile
import pstats
from pstats import SortKey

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

# Known difficult test case
start = Position2D(x=3.375, y=37.425000000000004)
goal = Position2D(x=22.675, y=4.275)

planner_methods = [
    "a_star",
    "a_star_basic",
    "a_star_with_penalty",
    "a_star_with_pruning",
    "theta_star",
    "lazy_theta_star",
]

planner = GridPlanner2D(
    map,
    method="a_star",
    robot_radius=robot_radius,
    safety_margin=safety_margin)

for method in planner_methods:

    # Configure planner
    planner.set_planning_method(method)

    print(f"\n--- Profiling planner method: {method} ---\n")

    # Run planner with profiler
    profiler = cProfile.Profile()
    profiler.enable()

    # Run planner
    shortest_path = planner.plan(start, goal)

    profiler.disable()
    stats = pstats.Stats(profiler).sort_stats(SortKey.CUMULATIVE)
    stats.print_stats(30)
