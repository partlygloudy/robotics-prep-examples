import math
from enum import Enum

import numpy as np

from navigation_2d.shared.math import bound_angle
from navigation_2d.shared.types import (
    Position2D,
    Pose2D,
    PositionPath2D,
    PathSegment2D,
    DriveCmd2D,
)


def nearest_point_on_segment(seg: PathSegment2D, P: Position2D):
    """
    Finds the nearest point on a given path segment 
    to the current robot pose
    """
    
    # Vectors from segment start > end, segment start > current pose
    SE = [seg.end.x - seg.start.x, seg.end.y - seg.start.y]
    SP = [P.x - seg.start.x, P.y - seg.start.y]

    # Scalar projection of pose vector on to path vector
    seg_len_sq = SE[0] ** 2 + SE[1] ** 2
    if seg_len_sq == 0:
        return seg.start
    t = (SE[0] * SP[0] + SE[1] * SP[1]) / seg_len_sq

    # Compute closest point
    if t <= 0:
        return seg.start
    elif t >= 1:
        return seg.end
    
    return Position2D(
        seg.start.x + (t * SE[0]),
        seg.start.y + (t * SE[1])
    )


def nearest_point_on_path(path: PositionPath2D, P: Position2D):
    """
    Finds the nearest point on any line segment of a path
    to a given point (and the index of that segment in the path)
    """

    closest_point = path.waypoints[0]
    d_min = np.inf
    idx = 0
    
    # Loop over each line segment in the path
    for i in range(len(path.waypoints) - 1):

        seg = PathSegment2D(path.waypoints[i], path.waypoints[i+1])
        C = nearest_point_on_segment(seg, P)
        d = math.dist(P.as_tuple(), C.as_tuple())

        if d < d_min:
            d_min = d
            closest_point = C
            idx = i

    # Return closest point, index of segment start
    return closest_point, idx


def lookahead_point(path: PositionPath2D, P: Position2D, ld: float):
    """
    Find the point at a lookahead distance ahead of the closest
    point on a path to a given position
    """

    # Get the closest point and segment to P
    C, idx = nearest_point_on_path(path, P)

    # Advance along the path until we find the segment where
    # the lookahead point will be, then compute the point
    i = idx
    ref_p = C
    rem_d = ld

    while i < len(path.waypoints) - 1:

        seg_len = math.dist(ref_p.as_tuple(), path.waypoints[i+1].as_tuple())

        if seg_len >= rem_d:

            # Vector from segment start to lookahead point
            t = rem_d / seg_len
            seg_vector = [
                path.waypoints[i+1].x - ref_p.x,
                path.waypoints[i+1].y - ref_p.y
            ]

            # Compute the lookahead point
            lp = Position2D(
                ref_p.x + (seg_vector[0] * t),
                ref_p.y + (seg_vector[1] * t)
            )
            return lp

        i += 1
        rem_d -= seg_len
        ref_p = path.waypoints[i]

    # End of the path comes before lookahead point
    return path.waypoints[-1]


class ControllerCondition(Enum):
    """
    Enum for passing various controller conditions
    up to higher-level code
    """
    NORMAL = 1,
    REACHED_GOAL = 2,
    PURE_PURSUIT_GOAL_BEHIND = 3


class PathFollower():
    """
    Base class for path followers. Path followers compute
    control commands to make a robot follow a given path.
    """

    def compute_control(
            self,
            path: PositionPath2D,
            pose: Pose2D,
            v_prev: float):
        """
        Computes control commands to make the robot drive
        along a given path
        """
        pass


class PurePursuitFollower(PathFollower):

    def __init__(
            self, 
            ld_min=0.5, 
            ld_max=1.5,
            kv=1.0,
            goal_tolerance=0.1):
        """
        Initializes a pure pursuit path follower with a given
        lookahead distance range
        """
        self.ld_min = ld_min
        self.ld_max = ld_max
        self.kv = kv
        self.goal_tolerance = goal_tolerance

        # State tracking
        self.lookahead_point = None
        # self.lookahead_point_idx = 0
        # self.closest_point = None
        # self.closest_point_idx = 0


    def compute_control(
            self,
            path: PositionPath2D,
            pose: Pose2D,
            v_prev):
        """
        Computes control commands to make the robot drive
        along a given path
        """
        
        P = pose.to_position()

        # Check if we've reached the goal
        if math.dist(P.as_tuple(), path.waypoints[-1].as_tuple()) < self.goal_tolerance:
            return DriveCmd2D(0.0, 0.0), ControllerCondition.REACHED_GOAL
        
        # Determine lookahead distance to use, based current speed
        ld = min((self.ld_min + self.kv * v_prev), self.ld_max)
        
        # Compute lookahead point
        L = lookahead_point(path, P, ld)
        self.lookahead_point = L

        # Convert lookahead point to the robot frame
        dx, dy = (L.x - P.x, L.y - P.y)
        L_r = Position2D(
            math.cos(pose.theta) * dx + math.sin(pose.theta) * dy,
            -math.sin(pose.theta) * dx + math.cos(pose.theta) * dy,
        )

        # If lookahead point is behind the robot, upper level 
        # code needs to handle it, pass back condition indicator
        if L_r.x < 0.0:
            return DriveCmd2D(
                0.0,
                0.0
            ), ControllerCondition.PURE_PURSUIT_GOAL_BEHIND
        
        # Compute curvature to lookahead point
        curvature = (2.0 * L_r.y) / (L_r.x ** 2 + L_r.y ** 2)

        return DriveCmd2D(
            v_prev,
            curvature
        ), ControllerCondition.NORMAL
    
    def get_state_dict(self):
        return {
            "lookahead_point": {
                "x": self.lookahead_point.x if self.lookahead_point else None,
                "y": self.lookahead_point.y if self.lookahead_point else None
            }
        }


class StanleyFollower(PathFollower):

    def __init__(self, k=1.0):
        """
        Initializes a Stanley path follower with a given
        control gain k
        """
        self.k = k


    def compute_control(
            self,
            path: PositionPath2D,
            current_pose: Pose2D):
        """
        Computes control commands to make the robot drive
        along a given path
        """
        pass