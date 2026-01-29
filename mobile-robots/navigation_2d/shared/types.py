# Code formatting, typing, etc.
from dataclasses import dataclass
from typing import List
import json
import base64
from io import BytesIO

# Math, plotting imports
from matplotlib import pyplot as plt
from PIL import Image
import numpy as np
import math


@dataclass
class Position2D:
    """
    Represents a position in 2D: stores x and y position
    """
    x: float
    y: float

    def as_tuple(self):
        return (self.x, self.y)

    def to_dict(self):
        return {"x": self.x, "y": self.y}


@dataclass
class Pose2D:
    """
    Represents a pose in 2D: stores a position (x and y) and
    a heading (theta) in radians
    """
    x: float
    y: float
    theta: float

    def to_position(self):
        return Position2D(x=self.x, y=self.y)

    def as_tuple(self):
        return (self.x, self.y, self.theta)

    def to_dict(self):
        return {"x": self.x, "y": self.y, "theta": self.theta}


@dataclass
class PositionPath2D:
    """
    Represents a path in 2D space, comprised of a set of
    position waypoints
    """
    waypoints: List[Position2D]

    def to_dict(self):
        return {
            "waypoints": [wp.to_dict() for wp in self.waypoints]
        }


@dataclass
class PosePath2D:
    """
    Represents a path in 2D space, comprised of a set of
    pose waypoints
    """
    waypoints: List[Pose2D]

    def to_dict(self):
        return {
            "waypoints": [wp.to_dict() for wp in self.waypoints]
        }
    
    
@dataclass
class PathSegment2D:
    """
    Represents a line segment in 2D space, defined by
    two position endpoints
    """
    start: Position2D
    end: Position2D

    def to_dict(self):
        return {
            "start": self.start.to_dict(),
            "end": self.end.to_dict()
        }
    

@dataclass
class DriveCmd2D:
    """
    Represents a driving command for a vehicle in 2D space,
    specified by a forward velocity and a curvature
    """
    v: float
    curvature: float

    def get_bicycle_steering_angle(self, wheelbase):
        return math.atan(wheelbase * self.curvature)
    
    def to_dict(self):
        return {"v": self.v, "curvature": self.curvature}


class OccupancyGrid:
    """
    Tracks occupancy of cells across a 2D space

    Includes methods for converting between grid indices and
    map space, can be displayed as a grid or an image
    """

    def __init__(self, grid, resolution, origin_x=0, origin_y=0):
        self.grid = grid
        self.height = grid.shape[0]
        self.width = grid.shape[1]
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y

    def load_from_file(self, path):
        """
        Populates the occupancy grid from an image file
        """

        # Load the map and convert to occupancy grid
        base_img = Image.open(path).convert('L')
        img_array = np.array(base_img).astype(np.uint8)
        img_array = np.where(img_array >= 128, 0, 100)

        # Update grid, dimensions
        self.grid = img_array
        self.height = img_array.shape[0]
        self.width = img_array.shape[1]

    def is_occupied(self, coords):
        """
        Checks if a cell in the grid is occupied
        """
        i, j = coords
        return self.grid[i, j]

    def is_valid(self, coords):
        """
        Checks if a cell is valid, i.e, falls within the bounds
        of the grid
        """
        i, j = coords
        return not (i < 0 or j < 0 or i >= self.height or j >= self.width)

    def world_to_grid(self, world_coords):
        """
        Converts 'real world' coordinates (given in the same unit
        used to specify resolution) to grid indices

        :param x: x position in the real world coordinate system
        :param y: y position in the real world coordinate system
        """
        x, y = world_coords
        i = math.floor((y - self.origin_y) / self.resolution)
        j = math.floor((x - self.origin_x) / self.resolution)

        return (i, j)

    def grid_to_world(self, grid_coords):
        """
        Converts occupancy grid indices to 'real world' coordinates.
        The returned position is the location of the center of the
        specified grid cell

        :param i: row index
        :param j: column index
        """
        i, j = grid_coords
        x = self.origin_x + ((j + 0.5) * self.resolution)
        y = self.origin_y + ((i + 0.5) * self.resolution)

        return (x, y)


    def get_display_grid(self):
        """
        Returns the grid with the y axis inverted, so that when displayed
        (e.g. with Matplotlib imshow()), the y-axis will begin at the bottom
        of the image
        """
        return np.flipud(self.grid)


    def show(self):
        """
        Displays the occupancy grid as a grayscale image
        """
        plt.imshow(self.get_display_grid(), cmap='gray_r', vmin=0, vmax=100)
        plt.show()

    def to_dict(self):
        """
        Returns JSON with grid metadata and the grid as a base64-encoded PNG.
        The image uses inverted grayscale (occupied=black, free=white).
        """
        display_grid = self.get_display_grid()
        # Convert 0-100 occupancy values to 0-255 grayscale (inverted: 0=white, 100=black)
        img_data = (255 - (display_grid * 255 / 100)).astype(np.uint8)
        img = Image.fromarray(img_data, mode='L')

        buffer = BytesIO()
        img.save(buffer, format='PNG')
        img_base64 = base64.b64encode(buffer.getvalue()).decode('utf-8')

        return {
            "width": self.width,
            "height": self.height,
            "resolution": self.resolution,
            "origin_x": self.origin_x,
            "origin_y": self.origin_y,
            "grid_image": f"data:image/png;base64,{img_base64}"
        }