# state_estimator.py
# version: 1.0.0
# Original Author: Taiyo Molessa
# Creation Date: 2026-11-17
# Last Modified: 2026-11-17
# Organization: PSU UAS

"""
This module is responsible for estimating the state of the vehicle.
"""

from MAVez.vehicle_state import Position, Velocity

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

if __name__ == "__main__":
    print("pos1: " + str(predict_position(Position(0.0, 0.0, 0.0), Velocity(10, 4, -2), 0.5)))
    print("pos2: " + str(predict_position(Position(100.0, 50.0, -20.0), Velocity(5, -2, 1), 2)))
    print("pos3: " + str(predict_position(Position(10, 20, -5), Velocity(3, 4, 2), 0)))
