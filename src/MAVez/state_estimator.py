# state_estimator.py
# version: 1.0.1
# Original Author: Taiyo Molessa
# Creation Date: 2026-11-17
# Last Modified: 2026-12-02
# Organization: PSU UAS

"""
This module is responsible for estimating the state of the vehicle.
"""

import math
from dataclasses import replace
from geographiclib.geodesic import Geodesic
from scipy.spatial.transform import Rotation

from MAVez.enums import EstimationMethod
from MAVez.vehicle_state import Attitude, AngularVelocity, ComponentEstimationMetadata, EstimationMetadata, GlobalPosition, Position, Velocity, VehicleState

def predict_vehicle_state(state: VehicleState, target_timestamp: float, max_prediction_dt: float = 1.0, max_timestamp_skew: float = 0.2) -> VehicleState:
    """
    Predict the vehicle state at a requested timestamp.

    Args:
        state (VehicleState): The current state of the vehicle.
        target_timestamp (float): Requested time in seconds since autopilot boot.
        max_prediction_dt (float): Maximum allowed prediction interval in seconds. Default is 1.0s.
        max_timestamp_skew (float): Maximum allowed timestamp skew for global position and local velocity in seconds. Default is 0.2s.

    Returns:
        VehicleState: Predicted VehicleState object.
    
    Raises:
        TypeError: If the input state is not a VehicleState object.
        ValueError: If timestamp parameter is not finite or negative.
        StateEstimationError: If any required field is missing, not finite, or out of expected range.
    """
    validate_vehicle_state(state)
    if state.metadata is not None:
        raise StateEstimationError("State prediction requires an original measured state, not a predicted or interpolated one.")

    if not math.isfinite(target_timestamp):
        raise ValueError("target_timestamp must be a finite number.")
    if target_timestamp < 0:
        raise ValueError("target_timestamp must be non-negative.")
    if not math.isfinite(max_prediction_dt) or max_prediction_dt < 0:
        raise ValueError("max_prediction_dt must be finite and non-negative.")
    if not math.isfinite(max_timestamp_skew) or max_timestamp_skew < 0:
        raise ValueError("max_timestamp_skew must be finite and non-negative.")

    position_dt = target_timestamp - state.position_timestamp
    attitude_dt = target_timestamp - state.attitude_timestamp
    global_position_dt = target_timestamp - state.global_position_timestamp
    if position_dt < 0 or attitude_dt < 0 or global_position_dt < 0:
        raise StateEstimationError("target_timestamp must be greater than or equal to all measurement timestamps (position, attitude, global position)")
    if position_dt > max_prediction_dt or attitude_dt > max_prediction_dt or global_position_dt > max_prediction_dt:
        raise StateEstimationError(f"Prediction interval exceeds max_prediction_dt of {max_prediction_dt} seconds.")
    skew = abs(state.position_timestamp - state.global_position_timestamp)
    if global_position_dt > 0 and skew > max_timestamp_skew:
        raise StateEstimationError(f"Timestamp skew between position and global position ({skew}) exceeds max_timestamp_skew of {max_timestamp_skew} seconds.")

    position_p = predict_position(state.position, state.velocity, position_dt) if position_dt > 0 else state.position
    attitude_p = predict_attitude(state.attitude, state.angular_velocity, attitude_dt) if attitude_dt > 0 else state.attitude
    global_position_p = predict_global_position(state.global_position, state.velocity, global_position_dt) if global_position_dt > 0 else state.global_position

    position_metadata = ComponentEstimationMetadata(method=EstimationMethod.PREDICTED if position_dt > 0 else EstimationMethod.MEASURED, source_timestamps=(state.position_timestamp,))
    attitude_metadata = ComponentEstimationMetadata(method=EstimationMethod.PREDICTED if attitude_dt > 0 else EstimationMethod.MEASURED, source_timestamps=(state.attitude_timestamp,))
    global_position_metadata = ComponentEstimationMetadata(method=EstimationMethod.PREDICTED if global_position_dt > 0 else EstimationMethod.MEASURED, source_timestamps=(state.global_position_timestamp,))
    
    estimation_metadata = EstimationMetadata(
        target_timestamp=target_timestamp,
        position=position_metadata,
        attitude=attitude_metadata,
        global_position=global_position_metadata,
        # Only set global_velocity_timestamp if global position was predicted
        global_velocity_timestamp=state.position_timestamp if global_position_metadata.method == EstimationMethod.PREDICTED else None
    )
    return replace(state, position=position_p, attitude=attitude_p, global_position=global_position_p,
                   position_timestamp=target_timestamp, attitude_timestamp=target_timestamp, global_position_timestamp=target_timestamp,
                   metadata=estimation_metadata)
    
def validate_vehicle_state(state: VehicleState) -> None:
    """
    Validate that a VehicleState object has all required fields.

    Args:
        state (VehicleState): The VehicleState object to validate.

    Raises:
        TypeError: If the input is not a VehicleState object.
        StateEstimationError: If any required field is missing, not finite, or out of expected range.
    """
    if not isinstance(state, VehicleState):
        raise TypeError("Input must be a VehicleState object.")
    required_fields = ("position", "velocity", "attitude", "angular_velocity", "global_position",
              "position_timestamp", "attitude_timestamp", "global_position_timestamp")
    for key in required_fields:
        val = getattr(state, key)
        if val is None:
            raise StateEstimationError(f"{key} is required.")
        if isinstance(val, (Position, Velocity, Attitude, AngularVelocity, GlobalPosition)):
            for sub_key, sub_val in vars(val).items():
                if not math.isfinite(sub_val):
                    raise StateEstimationError(f"{key}.{sub_key} must be a finite number.")
        elif key in ("position_timestamp", "attitude_timestamp", "global_position_timestamp"):
            if not math.isfinite(val) or val < 0:
                raise StateEstimationError(f"{key} must be a non-negative finite number.")
    if state.global_position.latitude < -90 or state.global_position.latitude > 90:
        raise StateEstimationError("Latitude must be between -90 and 90 degrees.")
    if state.global_position.longitude < -180 or state.global_position.longitude > 180:
        raise StateEstimationError("Longitude must be between -180 and 180 degrees.")

def predict_global_position(position: GlobalPosition, velocity: Velocity, dt: float) -> GlobalPosition:
    """
    Predict global position (lat/long) assuming constant local NED velocity.

    Args:
        position (GlobalPosition): Current lat and lon in degrees and altitude in meters above mean sea level.
        velocity (Velocity): Local NED velocity in meters per second.
        dt (float): Time elapsed in seconds.
    
    Returns:
        GlobalPosition: Predicted GlobalPosition object.
    """
    north_d, east_d, down_d = velocity.north * dt, velocity.east * dt, velocity.down * dt
    horizontal_d = math.hypot(north_d, east_d)
    bearing = math.degrees(math.atan2(east_d, north_d)) # degrees CW from north

    pos_p = Geodesic.WGS84.Direct(position.latitude, position.longitude, bearing, horizontal_d)
    lat_p = pos_p['lat2']
    lon_p = pos_p['lon2']
    altitude_p = position.altitude - down_d # minus because if down is negative, altitude should increase
    return GlobalPosition(latitude=lat_p, longitude=lon_p, altitude=altitude_p)

def predict_attitude(attitude: Attitude, angular_velocity: AngularVelocity, dt: float) -> Attitude:
    """
    Predict attitude assuming constant body-frame angular velocity.

    Args:
        attitude (Attitude): Current attitude in radians.
        angular_velocity (AngularVelocity): Current angular velocity in radians per second.
        dt (float): Time elapsed in seconds.
    
    Returns:
        Attitude: Predicted Attitude object in radians.
    """
    att = attitude_to_rotation(attitude)
    angular_vel_vector = [angular_velocity.roll_rate * dt, angular_velocity.pitch_rate * dt, angular_velocity.yaw_rate * dt]
    rot = Rotation.from_rotvec(angular_vel_vector)
    predicted = att * rot # the multiplication (rotation) is overloaded by scipy

    return rotation_to_attitude(predicted)

def predict_position(position: Position, velocity: Velocity, dt: float) -> Position:
    """
    Predicts local NED position using the constant velocity model.
    
    Args:
        position (Position): Current Position object in meters.
        velocity (Velocity): Current Velocity object in meters per second.
        dt (float): Time elapsed in seconds.

    Returns:
        Position: Local NED position as a Position object in meters.
    """
    new_north = position.north + velocity.north * dt
    new_east = position.east + velocity.east * dt
    new_down = position.down + velocity.down * dt

    return Position(north=new_north, east=new_east, down=new_down)

def attitude_to_rotation(attitude: Attitude) -> Rotation:
    """
    Converts an Attitude object to a scipy Rotation object.

    Args:
        attitude (Attitude): Attitude object containing roll, pitch, and yaw in radians.

    Returns:
        Rotation: A scipy Rotation object representing the same orientation.
    """
    return Rotation.from_euler('xyz', [attitude.roll, attitude.pitch, attitude.yaw])

def rotation_to_attitude(rotation: Rotation) -> Attitude:
    """
    Converts a scipy Rotation object to an Attitude object.

    Args:
        rotation (Rotation): A scipy Rotation object.

    Returns:
        Attitude: An Attitude object containing roll, pitch, and yaw in radians.
    """
    roll, pitch, yaw = rotation.as_euler('xyz')
    return Attitude(roll=float(roll), pitch=float(pitch), yaw=float(yaw))

class StateEstimationError(ValueError):
    """Raised when a requested vehicle state cannot be estimated."""
    pass

if __name__ == "__main__":
    # Helper: Compare physical orientations
    def check_attitude(name, actual, expected):
        actual_rot = attitude_to_rotation(actual)
        expected_rot = attitude_to_rotation(expected)

        error = (expected_rot.inv() * actual_rot).magnitude()

        assert error < 1e-9, (
            f"{name} FAILED: Expected {expected}, "
            f"got {actual}, error = {error} rad"
        )

        print(f"{name}: PASSED")


    # Helper: Compare global positions
    def check_global_position(name, actual, expected):
        assert math.isclose(
            actual.latitude, expected.latitude,
            rel_tol=0, abs_tol=1e-8
        ), (
            f"{name}: Latitude FAILED. "
            f"Got {actual.latitude}, expected {expected.latitude}"
        )

        assert math.isclose(
            actual.longitude, expected.longitude,
            rel_tol=0, abs_tol=1e-8
        ), (
            f"{name}: Longitude FAILED. "
            f"Got {actual.longitude}, expected {expected.longitude}"
        )

        assert math.isclose(
            actual.altitude, expected.altitude,
            rel_tol=0, abs_tol=1e-9
        ), (
            f"{name}: Altitude FAILED. "
            f"Got {actual.altitude}, expected {expected.altitude}"
        )

        print(f"{name}: PASSED")


    # Test 1: Independent measurement timestamps
    state = VehicleState(
        position=Position(100, 50, -20),
        velocity=Velocity(10, 5, -2),
        attitude=Attitude(0, 0, 0),
        angular_velocity=AngularVelocity(0, 0, 0.5),
        global_position=GlobalPosition(0, 0, 100),
        position_timestamp=10.0,
        attitude_timestamp=10.1,
        global_position_timestamp=9.9
    )

    predicted = predict_vehicle_state(state, 10.5)

    # Position prediction: dt = 0.5
    assert math.isclose(predicted.position.north, 105)
    assert math.isclose(predicted.position.east, 52.5)
    assert math.isclose(predicted.position.down, -21)

    # Attitude prediction: dt = 0.4
    check_attitude(
        "Independent attitude timestamp",
        predicted.attitude,
        Attitude(0, 0, 0.2)
    )

    # Global position prediction: dt = 0.6
    check_global_position(
        "Independent global position timestamp",
        predicted.global_position,
        GlobalPosition(0.0000542621686, 0.0000269494585, 101.2)
    )

    print("Test 1 - Independent measurement timestamps: PASSED")


    # Test 2: Timestamp consistency
    assert predicted.position_timestamp == 10.5
    assert predicted.attitude_timestamp == 10.5
    assert predicted.global_position_timestamp == 10.5

    print("Test 2 - Timestamp consistency: PASSED")


    # Test 3: Velocity preservation
    assert predicted.velocity == state.velocity
    assert predicted.angular_velocity == state.angular_velocity

    print("Test 3 - Velocity preservation: PASSED")


    # Test 4: Original state preservation
    assert predicted is not state

    assert state.position == Position(100, 50, -20)
    assert state.attitude == Attitude(0, 0, 0)
    assert state.global_position == GlobalPosition(0, 0, 100)
    assert state.velocity == Velocity(10, 5, -2)
    assert state.angular_velocity == AngularVelocity(0, 0, 0.5)

    assert state.position_timestamp == 10.0
    assert state.attitude_timestamp == 10.1
    assert state.global_position_timestamp == 9.9

    print("Test 4 - Original state preservation: PASSED")


    # Test 5: Zero prediction interval
    synchronized_state = replace(
        state,
        position_timestamp=10.0,
        attitude_timestamp=10.0,
        global_position_timestamp=10.0
    )

    predicted_zero = predict_vehicle_state(
        synchronized_state, 10.0
    )

    assert predicted_zero.position == synchronized_state.position
    assert predicted_zero.velocity == synchronized_state.velocity
    assert predicted_zero.angular_velocity == synchronized_state.angular_velocity

    check_attitude(
        "Zero interval attitude",
        predicted_zero.attitude,
        synchronized_state.attitude
    )

    check_global_position(
        "Zero interval global position",
        predicted_zero.global_position,
        synchronized_state.global_position
    )

    assert predicted_zero.position_timestamp == 10.0
    assert predicted_zero.attitude_timestamp == 10.0
    assert predicted_zero.global_position_timestamp == 10.0

    print("Test 5 - Zero prediction interval: PASSED")


    # Test 6: Stationary aircraft
    stationary_state = VehicleState(
        position=Position(100, 50, -20),
        velocity=Velocity(0, 0, 0),
        attitude=Attitude(0.1, 0.2, 0.3),
        angular_velocity=AngularVelocity(0, 0, 0),
        global_position=GlobalPosition(40, -77, 100),
        position_timestamp=10.0,
        attitude_timestamp=10.1,
        global_position_timestamp=9.9
    )

    predicted_stationary = predict_vehicle_state(
        stationary_state, 10.5
    )

    assert predicted_stationary.position == stationary_state.position
    assert predicted_stationary.velocity == stationary_state.velocity
    assert predicted_stationary.angular_velocity == stationary_state.angular_velocity

    check_attitude(
        "Stationary attitude",
        predicted_stationary.attitude,
        stationary_state.attitude
    )

    check_global_position(
        "Stationary global position",
        predicted_stationary.global_position,
        stationary_state.global_position
    )

    assert predicted_stationary.position_timestamp == 10.5
    assert predicted_stationary.attitude_timestamp == 10.5
    assert predicted_stationary.global_position_timestamp == 10.5

    print("Test 6 - Stationary aircraft: PASSED")


    print("\nAll vehicle state prediction tests passed!")