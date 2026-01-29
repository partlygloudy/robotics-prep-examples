# Core python libraries
import heapq
import copy
import math
import base64
import io

# Scientific / math packages
from scipy import ndimage
import numpy as np

# Package imports
from navigation_2d.shared.types import OccupancyGrid, Position2D, PositionPath2D

# Precompute values for speedup
SQRT_2 = 1.41421356237
NEIGHBORS_8 = [(-1,-1), (0,-1), (1,-1),
               (-1, 0),         (1, 0),
               (-1, 1), (0, 1), (1, 1)]


# ------------------------------------------------- #
# ----- PATH PLANNING MATH / HELPER FUNCTIONS ----- #
# ------------------------------------------------- #


def line_of_sight_check(map: OccupancyGrid, p1, p2):
    """
    Returns true if a straight line can be drawn from point p1
    to point p2 in the occupancy grid without crossing any
    occupied cells
    """

    # Starting and ending points
    x0, y0 = p1
    x1, y1 = p2

    # Total change in x, y, and sign of change
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 0 if x1 == x0 else (1 if x1 > x0 else -1)
    sy = 0 if y1 == y0 else (1 if y1 > y0 else -1)

    # Error term
    err = dx - dy

    # Start at p1
    x = x0
    y = y0

    while True:

        # If cell is occupied, no line of sight
        if map.grid[x, y]:
            return False

        # If we've reached the end, yes line of sight
        if x == x1 and y == y1:
            return True

        e2 = 2 * err

        if e2 > -dy:
            err = err - dy
            x = x + sx

        if e2 < dx:
            err = err + dx
            y = y + sy


def get_neighbors_4(map: OccupancyGrid, i, j):
    """
    Returns (r, c) indices for all non-corner neighbors of
    a cell in an occupancy grid, making sure all returned cells
    fall within the bounds of the grid
    """
    i = int(i)
    j = int(j)
    neighbors = [
        (i-1, j),
        (i, j-1),
        (i, j+1),
        (i+1, j)
    ]
    return filter(map.is_valid, neighbors)


def get_neighbors_8(map: OccupancyGrid, i, j):
    """
    Returns (r, c) indices for all neighbors of a cell
    in an occupancy grid, including corners, making sure
    all returned cells fall within the bounds of the grid
    """
    i = int(i)
    j = int(j)
    neighbors = [
        (i-1, j-1),
        (i-1, j),
        (i-1, j+1),
        (i, j-1),
        (i, j+1),
        (i+1, j-1),
        (i+1, j),
        (i+1, j+1)
    ]
    return filter(map.is_valid, neighbors)


def get_dist_field(map: OccupancyGrid):
    """
    Creates a new grid, with the same dimensions as the
    occupancy grid, where every cell contains the distance
    between that cell and the nearest occupied cell
    """

    # New grid with True = free, False = occupied
    free_cells = (map.grid == 0)

    # Get array containing Euclidean distance (in cells) to nearest
    # occupied cell
    dist_field = ndimage.distance_transform_edt(free_cells)

    return dist_field


def get_inflated_grid(map: OccupancyGrid, robot_radius: float, safety_margin: float):
    """
    Returns a new occupancy grid, which is the original occupancy
    grid with all occupied cells inflated by a buffer equal to
    the robot radius plus the safety margin
    """

    # Make a copy of the grid
    inflated_grid = copy.deepcopy(map)

    # Compute the inflation radius (in grid cells)
    r = int(np.ceil((robot_radius + safety_margin) / map.resolution))

    # Generate distance grid
    dist_field = get_dist_field(map)

    # Mark any cells within distance r of occupied space as occupied
    inflated_grid.grid[dist_field <= r] = 100

    # Return the new grid
    return inflated_grid


# ------------------------------------ #
# ----- CORE PLANNING ALGORITHMS ----- #
# ------------------------------------ #


def a_star(
        map: OccupancyGrid,
        start_pos: Position2D,
        goal_pos: Position2D,
        ):
    """
    Finds the shortest path between a start and end position,
    given an occupancy grid. Assumes that movement is only possible
    between a cell and its direct neighbors. Non-optimized version.
    """
    # Cost functions
    g=math.dist
    h=math.dist

    # Switch to grid coordinates
    start = map.world_to_grid(start_pos.as_tuple())
    goal = map.world_to_grid(goal_pos.as_tuple())

    # If start or goal is occupied, stop
    if (map.is_occupied(start) or map.is_occupied(goal)):
        return None

    # Data structs for tracking state
    frontier = []
    closed_set = set()
    g_score = {}
    came_from = {}
    counter = 0

    # Initialize frontier, maps with start position
    heapq.heappush(frontier, (h(start, goal), counter, start))
    counter += 1
    g_score[start] = 0
    came_from[start] = None

    # Search until we reach goal or all paths exhausted
    while len(frontier) > 0:

        # Get the lowest cost node from the frontier
        to_expand = heapq.heappop(frontier)[2]

        # If it's the goal, reconstruct and return the path
        if to_expand == goal:

            grid_path = []

            # Walk through the came_from map until we reach the beginning
            while to_expand is not None:
                grid_path.append(to_expand)
                to_expand = came_from[to_expand]

            # Reverse the order and convert to world coordinates
            grid_path.reverse()
            path = [Position2D(*map.grid_to_world(n)) for n in grid_path]
            return PositionPath2D(path)

        # If we've previosly explored this node, no need to explore
        # it again (cost will never be cheaper than it was last time)
        if to_expand in closed_set:
            continue
        closed_set.add(to_expand)

        # Iterate over neighbors of the current cell
        for node in get_neighbors_8(map, *to_expand):

            # Skip occupied cells
            if map.is_occupied(node):
                continue

            # Cost to node = cost to previous node + cost between them
            node_g = g_score[to_expand] + g(to_expand, node)

            # Check if node is unexplored or lower cost than last time
            if node not in g_score or node_g < g_score[node]:

                # Save new best score and path to this node
                came_from[node] = to_expand
                g_score[node] = node_g

                # Add the node to the frontier
                node_f = node_g + h(node, goal)
                heapq.heappush(frontier, (node_f, counter, node))
                counter += 1

    return None


def a_star_fast(
        map: OccupancyGrid,
        start_pos: Position2D,
        goal_pos: Position2D,
        any_angle=False,
        apply_penalty=False,
        penalty_field=None,
        w=3,
        sigma=3
        ):
    """
    Finds the shortest path between a start and end position,
    given an occupancy grid. Assumes that movement is only possible
    between a cell and its direct neighbors. Speed-optimized version.
    """
    # Cost functions
    g=math.dist
    h=math.dist

    # If not penalty field provided, compute it
    if apply_penalty and penalty_field is None:
        penalty_field = get_dist_field(map)

    # Switch to grid coordinates
    start = map.world_to_grid(start_pos.as_tuple())
    goal = map.world_to_grid(goal_pos.as_tuple())

    # If start or goal is occupied, stop
    if (map.is_occupied(start) or map.is_occupied(goal)):
        return None

    # Data structs for tracking state
    frontier = []
    closed_set = set()
    g_score = {}
    came_from = {}
    counter = 0

    # Initialize frontier, maps with start position
    heapq.heappush(frontier, (h(start, goal), counter, start))
    counter += 1
    g_score[start] = 0
    came_from[start] = None

    # Search until we reach goal or all paths exhausted
    while len(frontier) > 0:

        # Get the lowest cost node from the frontier
        to_expand = heapq.heappop(frontier)[2]

        # If it's the goal, reconstruct and return the path
        if to_expand == goal:

            grid_path = []

            # Walk through the came_from map until we reach the beginning
            while to_expand is not None:
                grid_path.append(to_expand)
                to_expand = came_from[to_expand]

            # Reverse the order and convert to world coordinates
            grid_path.reverse()
            path = [Position2D(*map.grid_to_world(n)) for n in grid_path]
            return PositionPath2D(path)

        # If we've previosly explored this node, no need to explore
        # it again (cost will never be cheaper than it was last time)
        if to_expand in closed_set:
            continue
        closed_set.add(to_expand)

        # Iterate over neighbors of the current cell
        for offset in NEIGHBORS_8:

            # Compute node position from offset
            node = (to_expand[0] + offset[0], to_expand[1] + offset[1])

            # If node not in grid or occupied, skip
            i, j = node
            if i < 0 or j < 0 or i >= map.height or j >= map.width or map.grid[i, j]:
                continue

            # If using any-angle (Theta*), try to connect two nodes back
            parent = to_expand
            if any_angle and parent in came_from and came_from[parent] is not None:
                if line_of_sight_check(map, came_from[parent], node):
                    parent = came_from[to_expand]

            # Cost to node = cost to previous node + cost between them
            if any_angle:
                move_cost = g(node, parent)
            else:
                move_cost = 1 if parent[0] == node[0] or parent[1] == node[1] else SQRT_2

            node_g = g_score[parent] + move_cost

            # If penalty field specified, add penalty to the move cost
            if apply_penalty:
                d = penalty_field[node[0], node[1]]
                node_g += w * math.exp(-d / sigma)

            # Check if node is unexplored or lower cost than last time
            if node not in g_score or node_g < g_score[node]:

                # Save new best score and path to this node
                came_from[node] = parent
                g_score[node] = node_g

                # Add the node to the frontier
                node_f = node_g + h(node, goal)
                heapq.heappush(frontier, (node_f, counter, node))
                counter += 1

    return None


def theta_star(
        map: OccupancyGrid,
        start_pos: Position2D,
        goal_pos: Position2D
        ):
    """
    Finds the shortest path between a start and end position,
    given an occupancy grid. Assumes motion is possible at any
    angle from a node, resulting in simplified and shorter paths
    relative to the base A* algorithm. Wraps the fast A* implementation.
    """
    return a_star_fast(map, start_pos, goal_pos, any_angle=True)


def lazy_theta_star(
        map: OccupancyGrid,
        start_pos: Position2D,
        goal_pos: Position2D,
        ):
    """
    Finds the shortest path between a start and end position,
    given an occupancy grid. Assumes motion is possible at any
    angle from a node, resulting in simplified and shorter paths
    relative to the base A* algorithm
    """
    # Cost functions
    g=math.dist
    h=math.dist

    # Switch to grid coordinates
    start = map.world_to_grid(start_pos.as_tuple())
    goal = map.world_to_grid(goal_pos.as_tuple())

    # If start or goal is occupied, stop
    if (map.is_occupied(start) or map.is_occupied(goal)):
        return None

    # Data structs for tracking state
    frontier = []
    closed_set = set()
    g_score = {}
    came_from = {}
    counter = 0

    # Initialize frontier, maps with start position
    heapq.heappush(frontier, (h(start, goal), counter, start))
    counter += 1
    g_score[start] = 0
    came_from[start] = None

    # Search until we reach goal or all paths exhausted
    while len(frontier) > 0:

        # Get the lowest cost node from the frontier
        to_expand = heapq.heappop(frontier)[2]

        # Verify line of sight from this node to parent
        if came_from[to_expand] and not line_of_sight_check(map, came_from[to_expand], to_expand):

            # No line of sight to parent, need to 'repair' the graph
            best_parent = None
            best_g = np.inf

            # Iterate over neighbors of the current cell
            for offset in NEIGHBORS_8:

                # Compute node position from offset
                cand = (to_expand[0] + offset[0], to_expand[1] + offset[1])

                # If neighbor candidate not in grid or occupied, skip
                i, j = cand
                if i < 0 or j < 0 or i >= map.height or j >= map.width or map.grid[i, j]:
                    continue

                # If neighbor candidate not expanded yet, skip
                if cand not in closed_set:
                    continue

                # Compute candidate cost, compare to current best
                cand_g = g_score[cand] + g(cand, to_expand)
                if cand_g < best_g:
                    best_parent = cand
                    best_g = cand_g

            # If a valid parent was found, 'repair' the current node
            if best_parent:
                came_from[to_expand] = best_parent
                g_score[to_expand] = best_g
                new_f = best_g + h(to_expand, goal)
                heapq.heappush(frontier, (new_f, counter, to_expand))
                counter += 1

            # We've changed 'f' for the current node, so we don't know if it's
            # still the best, therefore we continue here
            continue


        # --- We know the path up to here is valid now, continue with expanding --- #


        # If it's the goal, reconstruct and return the path
        if to_expand == goal:

            grid_path = []

            # Walk through the came_from map until we reach the beginning
            while to_expand is not None:
                grid_path.append(to_expand)
                to_expand = came_from[to_expand]

            # Reverse the order and convert to world coordinates
            grid_path.reverse()
            path = [Position2D(*map.grid_to_world(n)) for n in grid_path]
            return PositionPath2D(path)

        # If we've previosly explored this node, no need to explore
        # it again (cost will never be cheaper than it was last time)
        if to_expand in closed_set:
            continue
        closed_set.add(to_expand)

        # Iterate over neighbors of the current cell
        for offset in NEIGHBORS_8:

            # Compute node position from offset
            node = (to_expand[0] + offset[0], to_expand[1] + offset[1])

            # If node not in grid or occupied, skip
            i, j = node
            if i < 0 or j < 0 or i >= map.height or j >= map.width or map.grid[i, j]:
                continue

            # If to_expand isn't the start node, connect to its parent
            parent = to_expand
            if parent in came_from and came_from[parent] is not None:
                # if line_of_sight_check(map, came_from[parent], node):   # <<< 'lazy' part, check this later
                parent = came_from[to_expand]

            # Cost to node = cost to previous node + cost between them
            move_cost = g(node, parent)
            node_g = g_score[parent] + move_cost

            # Check if node is unexplored or lower cost than last time
            if node not in g_score or node_g < g_score[node]:

                # Save new best score and path to this node
                came_from[node] = parent
                g_score[node] = node_g

                # Add the node to the frontier
                node_f = node_g + h(node, goal)
                heapq.heappush(frontier, (node_f, counter, node))
                counter += 1

    return None


# ------------------------------------- #
# ----- POST PROCESSING FUNCTIONS ----- #
# ------------------------------------- #


def simplify_path(map: OccupancyGrid, path: PositionPath2D):
    """
    Post-processing step to simplify a path by eliminating
    intermediate waypoints between points with line-of-sight
    """

    path_simple = PositionPath2D([path.waypoints[0]])

    i = 0
    j = 1

    while (j < len(path.waypoints)):

        grid_coords_start = map.world_to_grid(path.waypoints[i].as_tuple())
        grid_coords_end = map.world_to_grid(path.waypoints[j].as_tuple())

        if not line_of_sight_check(map, grid_coords_start, grid_coords_end):
            path_simple.waypoints.append(path.waypoints[j-1])
            i = j-1

        j += 1

    path_simple.waypoints.append(path.waypoints[-1])
    return path_simple


# --------------------------------- #
# ----- PLANNER WRAPPER CLASS ----- #
# --------------------------------- #


class GridPlanner2D:
    """
    Wrapper class for 2D grid-based path planning algorithms
    """

    def __init__(self, map: OccupancyGrid, method="a_star", robot_radius=0.0, safety_margin=0.0):
        self.map = map
        self.inflated_map = None
        self.distance_field = None
        self.method = method
        self.robot_radius = robot_radius
        self.safety_margin = safety_margin
        self.use_inflated_map = (robot_radius > 0.0 or safety_margin > 0.0)

        if self.use_inflated_map:
            self.update_inflated_map()

    def set_planning_method(self, method: str):
        """
        Sets the planning method to be used by the planner
        """

        # If method not recognized, raise error
        valid_methods = [
            "a_star",
            "a_star_basic",
            "a_star_with_penalty",
            "a_star_with_pruning",
            "theta_star",
            "lazy_theta_star",
        ]

        if method not in valid_methods:
            raise ValueError(f"Unknown planning method: {method}")

        self.method = method

        # If method requires distance field, update it
        if method == "a_star_with_dist_field":
            self.update_distance_field()

    def set_robot_parameters(self, robot_radius: float, safety_margin: float):
        """
        Sets the robot parameters used for map inflation
        """

        self.robot_radius = robot_radius
        self.safety_margin = safety_margin
        self.use_inflated_map = (robot_radius > 0.0 or safety_margin > 0.0)

        # If non-zero radius or margin, update inflated map
        if self.use_inflated_map:
            self.update_inflated_map()

    def update_map(self, map: OccupancyGrid):
        """
        Updates the occupancy grid used for planning
        """
        self.map = map

        # If using inflated map, recompute it
        if self.use_inflated_map:
            self.update_inflated_map()

        # If method requires distance field, update it
        if self.method == "a_star_with_dist_field":
            self.update_distance_field()

    def update_inflated_map(self):
        """
        Computes, or recomputes, the inflated occupancy grid based
        on the current robot radius and safety margin
        """
        self.inflated_map = get_inflated_grid(
                self.map, self.robot_radius, self.safety_margin)

    def update_distance_field(self):
        """
        Computes, or recomputes, the distance field for the
        occupancy grid
        """
        self.distance_field = get_dist_field(self.map)


    def plan(self, start_pos: Position2D, goal_pos: Position2D):
        """
        Plans a path from start to goal using the specified method
        """

        planning_map = self.inflated_map if self.use_inflated_map else self.map

        # Standard a star (fast version)
        if self.method == "a_star":
            path = a_star_fast(
                planning_map, start_pos, goal_pos)

        # Standard a star (basic version)
        elif self.method == "a_star_basic":
            path = a_star(
                planning_map, start_pos, goal_pos)

        # A* with distance field penalty to stay near corridor centers
        elif self.method == "a_star_with_penalty":
            path = a_star_fast(
                planning_map, start_pos, goal_pos, apply_penalty=True, penalty_field=self.distance_field)

        # Standard Theta* (slow, lazy version generally preferred)
        elif self.method == "theta_star":
            path = theta_star(
                planning_map, start_pos, goal_pos)

        # Lazy Theta*
        elif self.method == "lazy_theta_star":
            path = lazy_theta_star(
                planning_map, start_pos, goal_pos)

        # A* followed by path simplification
        elif self.method == "a_star_with_pruning":
            path = a_star(
                planning_map, start_pos, goal_pos)
            if path:
                path = simplify_path(planning_map, path)

        # Unknown method
        else:
            raise ValueError(f"Unknown planning method: {self.method}")

        return path

    def get_state_dict(self):
        """
        Returns maps and other config state as a dictionary
        """
        # Always present
        status = {
            "base_map": self.map.to_dict(),
            "planning_method": self.method,
            "robot_radius": self.robot_radius,
            "safety_margin": self.safety_margin
        }

        # Sometimes present
        if self.inflated_map:
            status["inflated_map"] = self.inflated_map.to_dict()

        if self.distance_field is not None:
            buffer = io.BytesIO()
            np.save(buffer, self.distance_field)
            buffer.seek(0)
            df_b64 = base64.b64encode(buffer.read()).decode('utf-8')
            status["distance_field"] = df_b64

        return status