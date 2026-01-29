
# Package imports
from math import *


class BicycleRobot:

    def __init__(self, init_pose, wheelbase=1.0, max_steering_angle=radians(45), max_velocity=2.0, sim_dt=0.1):
        
        # Initial state
        self.pose = init_pose
        self.front_wheel_pose = (0.0, 0.0, 0.0)
        self.target = None
        self.at_goal = False

        # Current control inputs
        self.cmd_velocity = 0.0
        self.cmd_steering_angle = 0.0

        # Robot parameters
        self.wheelbase = wheelbase
        self.max_steering_angle = max_steering_angle
        self.max_velocity = max_velocity
        self.max_velocity_acc = 1.0  # m/s^2
        self.max_steering_angle_rate = radians(180)  # rad/s
        self.Kv = 0.5
        self.Kh = 1.0

        # Initialize the front wheel pose
        self.update_front_wheel_pose()

        # Simulation params
        self.dt = sim_dt

    def get_driving_command(self):

        e_dist = 0
        e_head = 0
        cmd_v = 0
        cmd_sa = 0

        # If not at goal yet, compute errors and commands
        if not (self.target is None or self.at_goal):
        
            # Get distance and angle to the target point
            e_dist = sqrt((self.pose[0] - self.target[0])**2 + (self.pose[1] - self.target[1])**2)
            e_head = bound_angle(atan2(self.target[1] - self.pose[1], self.target[0] - self.pose[0]) - self.pose[2])

            # Get driving commands
            cmd_v = self.Kv * e_dist
            cmd_sa = self.Kh * e_head

        # Clamp commands to max values
        cmd_v = max(-self.max_velocity, min(self.max_velocity, cmd_v))
        cmd_sa = max(-self.max_steering_angle, min(self.max_steering_angle, cmd_sa))

        # Enforce velocity acceleration limits
        v_acc = (cmd_v - self.cmd_velocity) / self.dt
        if v_acc > self.max_velocity_acc:
            cmd_v = self.cmd_velocity + self.max_velocity_acc * self.dt
        elif v_acc < -self.max_velocity_acc:
            cmd_v = self.cmd_velocity - self.max_velocity_acc * self.dt

        # Enforce steering angle rate limits
        sa_rate = (cmd_sa - self.cmd_steering_angle) / self.dt
        if sa_rate > self.max_steering_angle_rate:
            cmd_sa = self.cmd_steering_angle + self.max_steering_angle_rate * self.dt
        elif sa_rate < -self.max_steering_angle_rate:
            cmd_sa = self.cmd_steering_angle - self.max_steering_angle_rate * self.dt

        # Check if at goal
        if e_dist < 0.1:
            self.at_goal = True

        return (cmd_v, cmd_sa)