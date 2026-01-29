
from math import sin, cos, tan, radians
from navigation_2d.shared.math import bound_angle
from navigation_2d.shared.types import Pose2D

class BicycleModel:

    def __init__(self, wheelbase):
        """
        Initializes a bicycle model robot with a given wheelbase.
        """
        self.wheelbase = wheelbase

    def get_new_position(self, init_pose: Pose2D, cmd_v, cmd_sa, dt):
        """
        Computes the new position of a bicycle model robot, given
        an initial pose, driving commands, and timestep
        """
        
        # Unpack pose for clarity
        x, y, heading = (init_pose.x, init_pose.y, init_pose.theta)

        # Compute final heading
        vh = (cmd_v / self.wheelbase) * tan(cmd_sa)
        final_heading = bound_angle(heading + (vh * dt))

        # Handle small headings / velocities to avoid numerical issues
        if abs(cmd_sa) < 0.00001 or abs(cmd_v) < 0.00001:
            x_new = x + (cmd_v * cos(heading) * dt)
            y_new =  y + (cmd_v * sin(heading) * dt)

        # Handle general case
        else:
            w = (cmd_v / self.wheelbase) * tan(cmd_sa)
            x_new = x + (cmd_v / w) * (sin(heading + w * dt) - sin(heading))
            y_new = y - (cmd_v / w) * (cos(heading + w * dt) - cos(heading))

        return Pose2D(x_new, y_new, final_heading)

    def get_front_wheel_pose(self, pose: Pose2D, steering_angle):
        """
        Computes the pose of the front wheel of a bicycle model robot,
        given the pose of the rear wheel and the steering angle
        """
        front_wheel_pose = Pose2D(
            pose.x + self.wheelbase * cos(pose.theta),
            pose.y + self.wheelbase * sin(pose.theta),
            pose.theta + steering_angle
        )
        return front_wheel_pose
    

    """
    # FOR REFERENCE
    # Euler method implementation of motion update

    def get_new_position(self, init_pose, cmd_v, cmd_sa, dt):
        
        # Unpack pose for clarity
        x, y, heading = init_pose

        # Compute instantaneous velocity and heading rates
        # For Euler method, heading is just the current heading before
        # Applying the new steering command
        vx = cmd_v * cos(heading)
        vy = cmd_v * sin(heading)
        vh = (cmd_v / self.wheelbase) * tan(cmd_sa)

        # Update the robot pose based on the instantaneous values and dt
        new_pose = (
            x + (vx * dt),
            y + (vy * dt),
            bound_angle(heading + (vh * dt))
        )

        return new_pose
    """

    """
    # FOR REFERENCE
    # Midpoint method implementation of motion update
    
    def get_new_position(self, pose, cmd_v, cmd_sa, dt):
        
        # Unpack pose for clarity
        x, y, heading = pose

        # Compute instantaneous velocity and heading rates
        # For midpoint method, heading is the average (midpoint) heading
        # over the simulation timestep
        vh = (cmd_v / self.wheelbase) * tan(cmd_sa)
        final_heading = heading + (vh * dt)
        avg_heading = (heading + final_heading) / 2.0
        vx = cmd_v * cos(avg_heading)
        vy = cmd_v * sin(avg_heading)

        # Update the robot pose based on the instantaneous values and dt
        new_pose = (
            x + (vx * dt),
            y + (vy * dt),
            bound_angle(heading + (vh * dt))
        )

        return new_pose
    """