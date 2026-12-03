# vehicle_state.py
# version: 1.0.0
# Original Author: Taiyo Molessa
# Creation Date: 2026-10-14
# Last Modified: 2026-10-14
# Organization: PSU UAS

""" Data hierarchy for the current state of the vehicle """

from dataclasses import dataclass
from MAVez.enums.estimation_method import EstimationMethod

@dataclass(frozen=True)
class Position:
    """
        Position data in meters in north, east, down notation based on a local reference point.

            north (float): distance north in meters from reference
            east (float): distance east in meters from reference
            down (float): distance down in meters from reference (positive down, negative up)
    """
    north: float
    east: float
    down: float

@dataclass(frozen=True)
class Velocity:
    """
        Velocity data in meters per second in north, east, down notation

            north (float): velocity north in m/s
            east (float): velocity east in m/s
            down (float): velocity down in m/s
    """
    north: float
    east: float
    down: float

@dataclass(frozen=True)
class Attitude:
    """
        Attitude data in radians

            roll (float): roll in radians
            pitch (float): pitch in radians
            yaw (float): yaw in radians
    """
    roll: float
    pitch: float
    yaw: float

@dataclass(frozen=True)
class AngularVelocity:
    """
        Angular velocity data in radians per second

            roll_rate (float): roll rate in rad/s
            pitch_rate (float): pitch rate in rad/s
            yaw_rate (float): yaw rate in rad/s
    """
    roll_rate: float
    pitch_rate: float
    yaw_rate: float

@dataclass(frozen=True)
class GlobalPosition:
    """
        Latitude, longitude, altitude

            latitude (float): in degrees
            longitude (float): in degrees
            altitude (float): in meters above mean sea level
    """
    latitude: float
    longitude: float
    altitude: float

@dataclass(frozen=True)
class ComponentEstimationMetadata:
    """
        Metadata for each VehicleState component indicating how it was estimated.
        
            method (EstimationMethod): The method used
            source_timestamps (tuple[float, ...]): Timestamps of source data used for estimation in seconds since autopilot boot.
    """
    method: EstimationMethod
    source_timestamps: tuple[float, ...]

@dataclass(frozen=True)
class EstimationMetadata:
    """
        Metadata for the entire VehicleState indicating how each component was estimated.

            target_timestamp (float): Requested timestamp in seconds since autopilot boot
            position (ComponentEstimationMetadata): Metadata for local position estimation
            attitude (ComponentEstimationMetadata): Metadata for attitude estimation
            global_position (ComponentEstimationMetadata): Metadata for global position estimation
            global_velocity_timestamp (float | None): Source timestamp of velocity used for global position prediction in seconds since autopilot boot
    """
    target_timestamp: float
    position: ComponentEstimationMetadata
    attitude: ComponentEstimationMetadata
    global_position: ComponentEstimationMetadata
    global_velocity_timestamp: float | None = None

@dataclass(frozen=True)
class VehicleState:
    """
        Represents the current state of the vehicle.

            position (Position): NED in meters
            velocity (Velocity): NED in m/s
            attitude (Attitude): roll, pitch, yaw in rad
            angular_velocity (AngularVelocity): roll_rate, pitch_rate, yaw_rate in rad/s
            global_position (GlobalPosition): latitude/longitude in degrees and altitude in meters above MSL
            position_timestamp (float): timestamp in seconds since autopilot boot for position
            attitude_timestamp (float): timestamp in seconds since autopilot boot for attitude
            global_position_timestamp (float): timestamp in seconds since autopilot boot for global position
            metadata (EstimationMetadata): Metadata for state estimation, including estimation method and source timestamps
    """
    position: Position | None = None
    velocity: Velocity | None = None
    attitude: Attitude | None = None
    angular_velocity: AngularVelocity | None = None
    global_position: GlobalPosition | None = None
    position_timestamp: float | None = None
    attitude_timestamp: float | None = None
    global_position_timestamp: float | None = None
    metadata: EstimationMetadata | None = None