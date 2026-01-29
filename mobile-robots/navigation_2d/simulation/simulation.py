
import json

from navigation_2d.simulation.robots import BicycleRobot
from navigation_2d.shared.types import Pose2D, Position2D

class SingleRobotSimulation:

    def __init__(self, config_path, dt):

        # Read robot config json from file
        config = json.load(open(config_path, 'r'))

        # Initialize robot based on robot type
        if config['robot_type'] == 'bicycle':
            self.robot = BicycleRobot(**config)
        
        # Initialize sim state
        self.simulation_time = 0.0
        self.dt = dt
        self.true_pose = self.robot.estimated_pose

    def advance_sim(self):
        """
        Advance the simulation by one timestep
        """

        # Run the robot control loop
        self.robot.run(self.simulation_time)

        # Simulate the true change in robot state
        self.true_pose = self.robot.simulate_motion(self.true_pose, self.dt)

        # Advance simulation time
        self.simulation_time += self.dt

    def get_state_dict(self):

        return {
            "simulation": {
                "simulation_time": self.simulation_time,
                "robot": {
                    "true_pose": {
                        "x": self.true_pose.x,
                        "y": self.true_pose.y,
                        "theta": self.true_pose.theta
                    }
                }
            },
            "robot": self.robot.get_state_dict()
        }

