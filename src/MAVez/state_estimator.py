# state_estimator.py
# version: 1.0.0
# Original Author: Taiyo Molessa
# Creation Date: 2026-11-17
# Last Modified: 2026-11-17
# Organization: PSU UAS

"""
This module is responsible for estimating the state of the vehicle.
"""

import math
from geographiclib.geodesic import Geodesic
from scipy.spatial.transform import Rotation

from MAVez.vehicle_state import Attitude, AngularVelocity, GlobalPosition, Position, Velocity

def predict_global_position(position: GlobalPosition, velocity: Velocity, dt: float) -> GlobalPosition:
    """
    Predict global position (lat/long) assuming constant local NED velocity.

    Args:
        position (GlobalPosition): Current lat and lon in degrees and altitude in meters above mean sea level.
        velocity (Velocity): Local NED velocity in meters per second.
        dt (float): Time elapsed in seconds.
    
    Returns:
        Predicted GlobalPosition object.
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
        Predicted Attitude object in radians.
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
        Local NED position as a Position object in meters.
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
        A scipy Rotation object representing the same orientation.
    """
    return Rotation.from_euler('xyz', [attitude.roll, attitude.pitch, attitude.yaw])

def rotation_to_attitude(rotation: Rotation) -> Attitude:
    """
    Converts a scipy Rotation object to an Attitude object.

    Args:
        rotation (Rotation): A scipy Rotation object.

    Returns:
        An Attitude object containing roll, pitch, and yaw in radians.
    """
    roll, pitch, yaw = rotation.as_euler('xyz')
    return Attitude(roll=roll, pitch=pitch, yaw=yaw)

if __name__ == "__main__":
    def check_global_position(name, actual, expected):
        assert math.isclose(
            actual.latitude, expected.latitude,
            rel_tol=0, abs_tol=1e-8
        ), f"{name}: Latitude FAILED. Got {actual.latitude}, expected {expected.latitude}"

        assert math.isclose(
            actual.longitude, expected.longitude,
            rel_tol=0, abs_tol=1e-8
        ), f"{name}: Longitude FAILED. Got {actual.longitude}, expected {expected.longitude}"

        assert math.isclose(
            actual.altitude, expected.altitude,
            rel_tol=0, abs_tol=1e-9
        ), f"{name}: Altitude FAILED. Got {actual.altitude}, expected {expected.altitude}"

        print(f"{name}: PASSED")


    # Test 1: Stationary aircraft
    check_global_position(
        "Stationary aircraft",
        predict_global_position(
            GlobalPosition(40, -77, 100),
            Velocity(0, 0, 0),
            1.0
        ),
        GlobalPosition(40, -77, 100)
    )

    # Test 2: Pure north
    check_global_position(
        "Pure north",
        predict_global_position(
            GlobalPosition(0, 0, 100),
            Velocity(10, 0, 0),
            1.0
        ),
        GlobalPosition(0.0000904369477, 0, 100)
    )

    # Test 3: Pure east
    check_global_position(
        "Pure east",
        predict_global_position(
            GlobalPosition(0, 0, 100),
            Velocity(0, 10, 0),
            1.0
        ),
        GlobalPosition(0, 0.0000898315284, 100)
    )

    # Test 4: Pure south
    check_global_position(
        "Pure south",
        predict_global_position(
            GlobalPosition(0, 0, 100),
            Velocity(-10, 0, 0),
            1.0
        ),
        GlobalPosition(-0.0000904369477, 0, 100)
    )

    # Test 5: Pure west
    check_global_position(
        "Pure west",
        predict_global_position(
            GlobalPosition(0, 0, 100),
            Velocity(0, -10, 0),
            1.0
        ),
        GlobalPosition(0, -0.0000898315284, 100)
    )

    # Test 6: Climbing
    check_global_position(
        "Climbing",
        predict_global_position(
            GlobalPosition(40, -77, 100),
            Velocity(0, 0, -5),
            2.0
        ),
        GlobalPosition(40, -77, 110)
    )

    # Test 7: Descending
    check_global_position(
        "Descending",
        predict_global_position(
            GlobalPosition(40, -77, 100),
            Velocity(0, 0, 5),
            2.0
        ),
        GlobalPosition(40, -77, 90)
    )

    # Test 8: Zero elapsed time
    check_global_position(
        "Zero elapsed time",
        predict_global_position(
            GlobalPosition(40, -77, 100),
            Velocity(10, 20, -5),
            0.0
        ),
        GlobalPosition(40, -77, 100)
    )

    # Test 9: Diagonal movement at the equator
    check_global_position(
        "Northeast movement",
        predict_global_position(
            GlobalPosition(0, 0, 100),
            Velocity(10, 10, 0),
            1.0
        ),
        GlobalPosition(0.0000904369477, 0.0000898315284, 100)
    )

    # Test 10: Simultaneous horizontal movement and climbing
    check_global_position(
        "Northeast and climbing",
        predict_global_position(
            GlobalPosition(40, -77, 100),
            Velocity(15, 20, -5),
            2.0
        ),
        GlobalPosition(40.000270185018, -76.999531580384, 110)
    )

    # Test 11: Simultaneous horizontal movement and descending
    check_global_position(
        "Southwest and descending",
        predict_global_position(
            GlobalPosition(40, -77, 100),
            Velocity(-15, -20, 5),
            2.0
        ),
        GlobalPosition(39.999729813076, -77.000468415923, 90)
    )

    # Test 12: High-latitude movement
    check_global_position(
        "High-latitude eastward movement",
        predict_global_position(
            GlobalPosition(60, 0, 100),
            Velocity(0, 20, 0),
            5.0
        ),
        GlobalPosition(59.999999987843, 0.001792114644, 100)
    )

    # Test 13: Eastward international date line crossing
    check_global_position(
        "Eastward longitude wrapping",
        predict_global_position(
            GlobalPosition(0, 179.9999, 100),
            Velocity(30, 0, 0) if False else Velocity(0, 30, 0),
            1.0
        ),
        GlobalPosition(0, -179.999830505415, 100)
    )

    # Test 14: Westward international date line crossing
    check_global_position(
        "Westward longitude wrapping",
        predict_global_position(
            GlobalPosition(0, -179.9999, 100),
            Velocity(0, -30, 0),
            1.0
        ),
        GlobalPosition(0, 179.999830505415, 100)
    )

    print("\nAll global position prediction tests passed!")