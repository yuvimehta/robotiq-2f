"""
robotiq - Python driver to control Robotiq grippers via Modbus RTU.

Supports: 2F-85, 2F-140, Hand-E, and compatible models.
"""

from .gripper import RobotiqGripper

__all__ = ["RobotiqGripper"]
__version__ = "0.1.0"
