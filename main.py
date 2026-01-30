"""
ALGORITHM:
Take the average of minVolts and maxVolts, minAngle and maxAngle to get workingVolts and workingAngle
Then calculate where the ball will land(undershooting the net, overshooting the net or in the net) with those two values
Aside: itemInQuestion is a boolean representing weather we are adjusting minAngle, maxAngle, or volts
If the ball falls short and itemInQuestion is volts set minVolts to workingVolts
If the ball goes long and itemInQuestion is volts set maxVolts to workingVolts
If the ball goes short and itemInQuestion is angle
    If the ball hits the pole, ie the vertical distance is fine the horizontal distance (trailed) is to low set minAngle to workingAngle
If the ball goes over the NET_HEIGHT than set maxAngle to workingAngle
After each iteration switch itemInQuestion
Whenever you set a value (min/max)(Angle/Volts), check if expected position will enter the net or the hoop, if it is exit, working values found switch itemInQuestion and restart the loop
"""
import math
import time
import random

# CONSTANTS - These are made up numbers
BALL_WEIGHT = 15  # grams
BALL_DIAMETER = 0.1524  # meters = 6 inches
HOOP_RADIUS = 1.0922  # meters = 42 inches
HOOP_HEIGHT = 1.8288  # meters = 72 inches
ACCURACY_TOLERANCE = 0.0762  # meters = 3 inches
NET_HEIGHT = 3.048  # meters = 120 inches
BALL_EXIT_HEIGHT = 0.254  # meters = 10 inches
GRAVITY = 9.81  # m/s^2
EXIT_VELOCITY = 10.0  # m/s
MAX_ALLOWABLE_ITERATIONS = 1000  # max allowable iterations to prevent infinite loops

# Assuming falcon 500 motors
FALCON_FREE_SPEED_RPM = 6380.0        # at 12V
NOMINAL_VOLTAGE = 12.0

BALL_MASS = 0.20320938  # kg

# an empirical guess
EFFICIENCY = 0.85
GEAR_RATIO = 1.0

# made up numbers
FLYWHEEL_RADIUS = 0.1  # m
FLYWHEEL_MASS = 40  # grams


def calc_ball_exit_speed(input_volts: float) -> float:
    # Clamp voltage
    if input_volts < 0:
        input_volts = 0
    if input_volts > NOMINAL_VOLTAGE:
        input_volts = NOMINAL_VOLTAGE

    motor_rpm = FALCON_FREE_SPEED_RPM * (input_volts / NOMINAL_VOLTAGE)
    motor_omega = motor_rpm * 2.0 * math.pi / 60.0
    wheel_omega = motor_omega / GEAR_RATIO
    v_surface = wheel_omega * FLYWHEEL_RADIUS
    v_exit = EFFICIENCY * v_surface
    return v_exit


def horizontal_distance_over_time(initialVelocity: float, angle: float, time: float) -> float:
    return initialVelocity * math.cos(math.radians(angle)) * time


def vertical_distance_over_time(initialVelocity: float, angle: float, time: float) -> float:
    return (BALL_EXIT_HEIGHT
            + initialVelocity * math.sin(math.radians(angle)) * time
            - 0.5 * GRAVITY * time ** 2)


def time_to_reach_target_horizontal_distance(initialVelocity: float, angle: float, horizontalDistance: float) -> float:
    return horizontalDistance / (initialVelocity * math.cos(math.radians(angle)))


def vertical_position_at_horizontal_distance(initialVelocity: float, angle: float, horizontalDistance: float) -> float:
    time = time_to_reach_target_horizontal_distance(initialVelocity, angle, horizontalDistance)
    return vertical_distance_over_time(initialVelocity, angle, time)


def volts_to_velocity(volts: float) -> float:
    return calc_ball_exit_speed(volts)


# Net hit is now considered "going over" (a failure).
# Only trajectories that pass through the hoop height window are acceptable.
def shot_is_possible(horizontalDistance: float) -> bool:
    maxVelocity = volts_to_velocity(12.0)

    angle = 0.0
    while angle <= 90.0:
        left_edge_x = horizontalDistance - HOOP_RADIUS + ACCURACY_TOLERANCE
        right_edge_x = horizontalDistance + HOOP_RADIUS - ACCURACY_TOLERANCE

        y_left = vertical_position_at_horizontal_distance(maxVelocity, angle, left_edge_x)
        y_right = vertical_position_at_horizontal_distance(maxVelocity, angle, right_edge_x)

        if (HOOP_HEIGHT - ACCURACY_TOLERANCE) <= y_left <= (HOOP_HEIGHT + ACCURACY_TOLERANCE):
            return True
        if (HOOP_HEIGHT - ACCURACY_TOLERANCE) <= y_right <= (HOOP_HEIGHT + ACCURACY_TOLERANCE):
            return True

        angle += 0.5

    return False


def calc_optimal_volts_and_angle(horizontalDistance: float) -> tuple[float, float]:
    maxAngle: float = 90
    minAngle: float = 0
    maxVolts: float = 12
    minVolts: float = 0

    itemInQuestionIsVolts: bool = False
    workingVolts: float = 0.0
    workingAngle: float = 0.0
    iterationCount = 0

    if not shot_is_possible(horizontalDistance):
        raise RuntimeError("The shot is physically impossible with given parameters.")

    while True:
        itemInQuestionIsVolts = not itemInQuestionIsVolts
        workingVolts = (maxVolts + minVolts) / 2
        workingAngle = (maxAngle + minAngle) / 2

        expectedVerticalPos = vertical_position_at_horizontal_distance(
            volts_to_velocity(workingVolts),
            workingAngle,
            horizontalDistance
        )

        if itemInQuestionIsVolts:
            if expectedVerticalPos < (HOOP_HEIGHT - ACCURACY_TOLERANCE):
                minVolts = workingVolts
            elif expectedVerticalPos > (HOOP_HEIGHT + ACCURACY_TOLERANCE):
                # Includes net hits: anything above hoop is now "over"
                maxVolts = workingVolts
            else:
                break
        else:
            if expectedVerticalPos < (HOOP_HEIGHT - ACCURACY_TOLERANCE):
                minAngle = workingAngle
            elif expectedVerticalPos > (HOOP_HEIGHT + ACCURACY_TOLERANCE):
                # Includes net hits: anything above hoop is now "over"
                maxAngle = workingAngle
            else:
                break

        expectedVerticalPos = vertical_position_at_horizontal_distance(
            volts_to_velocity(workingVolts),
            workingAngle,
            horizontalDistance
        )

        iterationCount += 1
        if iterationCount > MAX_ALLOWABLE_ITERATIONS:
            raise RuntimeError(f"NO SOLUTION Volts = {workingVolts}, Angle = {workingAngle}")

        if (HOOP_HEIGHT - ACCURACY_TOLERANCE) <= expectedVerticalPos <= (HOOP_HEIGHT + ACCURACY_TOLERANCE):
            break

    return (workingVolts, workingAngle)


if __name__ == "__main__":
    # Example usage of the Shooter component
    from components.shooter import Shooter
    
    shooter = Shooter()
    shooter.setup()
    
    start = time.perf_counter_ns()
    target = random.uniform(0.001, 32.0)
    
    # Set target and prepare shot
    shooter.set_target_distance(target)
    if shooter.prepare_shot():
        volts, angle = shooter.get_calculated_parameters()
        end = time.perf_counter_ns()
        
        print(f"Target: {target:.2f}, Volts: {volts}, Angle: {angle}")
        print(f"Ball exit speed: {shooter.get_ball_exit_speed():.2f} meters per second")
        print(f"Calculated in {((end - start) / 1e6):.2f} ms")
    else:
        print(f"Shot at distance {target:.2f}m is not possible")