"""Backward-compatible import for the live controller process client."""

from controller_process import ControllerProcess

WatchController = ControllerProcess

__all__ = ["ControllerProcess", "WatchController"]
