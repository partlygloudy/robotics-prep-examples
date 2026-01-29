
from math import radians
import math
import json
import numpy as np
import time

from navigation_2d.models.kinematic_models import *
from navigation_2d.planning.grid_planners import *
from navigation_2d.control.path_followers import *
from navigation_2d.shared.math import bound_angle
from navigation_2d.shared.types import *


class Robot():
    """
    Robot base class. Defines the interface any robot class
    should implement.
    """
    
    def run(self, sim_time):
        """
        Run one control loop for the robot
        """
        pass

    def simulate_motion(self, dt):
        """
        Simulate the robot motion for a timestep dt
        """
        pass


class BicycleRobot(Robot):

    def __init__(
            self, 
            wheelbase,
            robot_radius = 0.3,
            planning_safety_margin = 0.1,
            max_steering_angle=radians(45), 
            max_velocity=2.0,
            max_velocity_acc=1.0,
            max_steering_angle_rate=radians(180),
            max_lateral_accel = 1.0,
            global_planner_config={
                'map_source':'file',
                'map_filepath': None,
                'map_resolution': 0.1,
                'map_origin': {
                    'x':0.0, 
                    'y':0.0
                },
                'algorithm':'a_star_with_penalty'
            },  
            controller_config={
                'algorithm':'pure_pursuit',
                'ld_min':0.5,
                'ld_max':1.5,
                'kv':1.0,
                'goal_tolerance':0.1
            },
            time_source='sim',
            pose_source='sim',
            init_pose={
                'x': 0.0,
                'y': 0.0,
                'theta': 0.0
            },
            **kwargs):
        """
        Initializes a bicycle model robot with given parameters.
        """
        
        # Robot parameters
        self.wheelbase = wheelbase                              # m
        self.robot_radius = robot_radius                        # m
        self.planning_safety_margin = planning_safety_margin    # m
        self.max_steering_angle = max_steering_angle            # rad
        self.max_velocity = max_velocity                        # m/s
        self.max_velocity_acc = max_velocity_acc                # m/s^2
        self.max_steering_angle_rate = max_steering_angle_rate  # rad/s
        self.max_lateral_accel = max_lateral_accel

        # Initial state
        self.estimated_pose = Pose2D(**init_pose)
        self.target = Pose2D(**init_pose)
        self.at_goal = True
        self.cmd_velocity = 0.0                                   # m/s
        self.cmd_steering_angle = 0.0                             # rad
        self.last_run_time = 0.0

        # Sim/real configuration
        self.time_source = time_source
        self.pose_source = pose_source

        # Global planner config
        self.map_source = global_planner_config.get('map_source', 'file')
        self.map_filepath = global_planner_config.get('map_filepath', None)
        self.map_resolution = global_planner_config.get('map_resolution', 0.1)
        self.map_origin = global_planner_config.get('map_origin', {'x':0.0, 'y':0.0})

        # Kinematic model
        self.kinematic_model = BicycleModel(wheelbase)
        
        # --- Initialize global planner --- #

        self.global_planner = None
        self.global_plan = PositionPath2D([])

        # Initialize occupancy grid
        grid = OccupancyGrid(
            np.zeros((10,10)), 
            resolution=self.map_resolution, 
            origin_x=self.map_origin['x'], 
            origin_y=self.map_origin['y'])
        if self.map_source == 'file' and self.map_filepath is not None:
            grid.load_from_file(self.map_filepath)

        if global_planner_config:
            self.global_planner = GridPlanner2D(
                map=grid,
                method=global_planner_config['algorithm'],
                robot_radius=self.robot_radius,
                safety_margin=self.planning_safety_margin,
            )

        # --- Initialize controller --- #

        self.controller = None

        if controller_config:
            
            if controller_config['algorithm'] == 'pure_pursuit':
                self.controller = PurePursuitFollower(
                    ld_min=controller_config.get('ld_min', 0.5),
                    ld_max=controller_config.get('ld_max', 1.5),
                    kv=controller_config.get('kv', 1.0),
                    goal_tolerance=controller_config.get('goal_tolerance', 0.1)
                )


    def run(self, sim_time=None):
        """
        Run one control loop for the robot
        """
        
        # Determine elapsed time since last run
        if self.time_source == 'sim':
            dt = sim_time - self.last_run_time
            self.last_run_time = sim_time
        else:
            dt = time.time() - self.last_run_time
            self.last_run_time = time.time()

        # Update current state estimate
        if self.pose_source == 'sim':
            pass  # In sim, we assume perfect state knowledge
        else:
            pass  # Implement later

        # Get new driving commands
        drive_cmd_raw = self.get_driving_command()

        # Enforce driving acceleration limits
        v_new, sa_new = self.apply_driving_limits(drive_cmd_raw, dt)
        self.cmd_velocity = v_new
        self.cmd_steering_angle = sa_new

        # Send driving commands to actuators (if not sim)
        if self.pose_source != 'sim':
            pass  # Implement later


    def simulate_motion(self, init_pose: Pose2D, dt):
        """
        Simulate the robot motion for a timestep dt
        """

        # Get new pose from kinematic model
        new_pose = self.kinematic_model.get_new_position(
            init_pose,
            self.cmd_velocity,
            self.cmd_steering_angle,
            dt
        )

        # If pose source is sim, update estimated pose
        if self.pose_source == 'sim':
            self.estimated_pose = new_pose

        return new_pose
    
    def set_target(self, target: Position2D):
        """
        Sets a new target position for the robot to navigate to
        """

        # If using a global planner, compute a new global plan
        if self.global_planner is not None:

            # Attempt to compute new global plan to target
            self.global_plan = self.global_planner.plan(
                start_pos=Position2D(self.estimated_pose.x, self.estimated_pose.y),
                goal_pos=target
            )

            self.target = target
            self.at_goal = False

            # If no path found, set at_goal to True
            if self.global_plan is None or len(self.global_plan.waypoints) == 0:
                print("Warning: No path found to the requested target position")
                self.at_goal = True

    def set_map(self, new_map: OccupancyGrid):
        """
        Updates the occupancy grid used for global planning
        """
        if self.global_planner is not None:
            self.global_planner.update_map(new_map)


    def get_driving_command(self):
        """
        Computes driving commands using the path follower
        """

        # If at goal, stop
        if self.at_goal or math.dist(
            (self.estimated_pose.x, self.estimated_pose.y),
            (self.target.x, self.target.y)
        ) < self.controller.goal_tolerance:
            self.at_goal = True
            self.global_plan = PositionPath2D([])
            return DriveCmd2D(0.0, 0.0)

        # Use controller to compute commands
        drive_cmd, condition = self.controller.compute_control(
            path=self.global_plan,
            pose=self.estimated_pose,
            v_prev=self.cmd_velocity
        )

        # If using pure pursuit, set velocity to max
        if isinstance(self.controller, PurePursuitFollower):

            # Handle case where lookahead point is behind the robot
            if condition == ControllerCondition.PURE_PURSUIT_GOAL_BEHIND:
                drive_cmd.v = self.max_velocity / 10.0
                drive_cmd.curvature = math.tan(self.max_steering_angle) / self.wheelbase

            # Otherwise, tend towards max velocity
            else:
                drive_cmd.v = self.max_velocity

        return drive_cmd
    
    def apply_driving_limits(self, drive_cmd, dt):
        """
        Applies acceleration limits to the raw driving command
        """

        # Compute max speed based on curvature and lat accel limits
        v_max_curve = math.sqrt(self.max_lateral_accel / max(abs(drive_cmd.curvature), 0.0001))

        # Compute max speed based on remaining distance to goal
        dist_to_goal = math.dist(
            (self.estimated_pose.x, self.estimated_pose.y),
            (self.target.x, self.target.y)
        )
        v_max_goal = math.sqrt(2 * self.max_velocity_acc * dist_to_goal)

        # Target velocity is min of commanded, curvature limit, and goal limit
        v_target = min(
            drive_cmd.v,
            self.max_velocity,
            v_max_curve,
            v_max_goal
        )

        # Apply acceleration limits based on time since last command
        if v_target > self.cmd_velocity:
            v_new = min(v_target, self.cmd_velocity + self.max_velocity_acc * dt)
        else:
            v_new = max(v_target, self.cmd_velocity - self.max_velocity_acc * dt)

        # Convert curvature to steering angle
        sa_target = drive_cmd.get_bicycle_steering_angle(self.wheelbase)

        # Apply steering angle rate limits
        if sa_target > self.cmd_steering_angle:
            sa_new = min(sa_target, self.cmd_steering_angle + self.max_steering_angle_rate * dt)
        else:
            sa_new = max(sa_target, self.cmd_steering_angle - self.max_steering_angle_rate * dt)

        # Enforce absolute steering angle limits
        sa_new = max(-self.max_steering_angle, min(self.max_steering_angle, sa_new))

        # Return final commands
        return v_new, sa_new
    
    def get_state_dict(self):
        
        state = {
            "estimated_pose": {
                "x": self.estimated_pose.x,
                "y": self.estimated_pose.y,
                "theta": self.estimated_pose.theta
            },
            "target": {
                "x": self.target.x,
                "y": self.target.y
            },
            "at_goal": self.at_goal,
            "cmd_velocity": self.cmd_velocity,
            "cmd_steering": self.cmd_steering_angle,
            "global_plan_hash": hash(str(self.global_plan.to_dict())),
        }

        if self.controller is not None:
            state["controller"] = self.controller.get_state_dict()

        return state