"""
Shooter component for FRC robot using MagicBot framework.
Calculates optimal voltage and angle for shooting based on horizontal distance.
"""
import math


# CONSTANTS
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

# Falcon 500 motor specs
FALCON_FREE_SPEED_RPM = 6380.0        # at 12V
NOMINAL_VOLTAGE = 12.0

BALL_MASS = 0.20320938  # kg

# Empirical values
EFFICIENCY = 0.85
GEAR_RATIO = 1.0

# Flywheel properties
FLYWHEEL_RADIUS = 0.1  # m
FLYWHEEL_MASS = 40  # grams


class Shooter:
    """
    MagicBot component for calculating and executing shots.
    
    This component calculates optimal voltage and angle settings
    for shooting a ball into a target at a given horizontal distance.
    """
    
    def __init__(self):
        self.target_distance = None
        self.calculated_volts = None
        self.calculated_angle = None
        self._should_shoot = False
        
    def setup(self):
        """Called after injection, before execute."""
        pass
    
    def set_target_distance(self, horizontal_distance: float):
        """Set the target horizontal distance for the shot."""
        self.target_distance = horizontal_distance
        
    def prepare_shot(self):
        """Calculate optimal volts and angle for the current target distance."""
        if self.target_distance is not None:
            try:
                self.calculated_volts, self.calculated_angle = self._calc_optimal_volts_and_angle(
                    self.target_distance
                )
                return True
            except RuntimeError:
                return False
        return False
    
    def shoot(self):
        """Request to take a shot with calculated parameters."""
        self._should_shoot = True
        
    def execute(self):
        """
        Execute method called by MagicBot framework.
        This is where the actual motor commands would be applied.
        """
        if self._should_shoot and self.calculated_volts is not None:
            # Here you would apply the calculated volts to the shooter motors
            # and set the angle of the shooter mechanism
            # For example:
            # self.shooter_motor.set(self.calculated_volts / 12.0)
            # self.angle_motor.set_position(self.calculated_angle)
            pass
        
        # Reset per-iteration state
        self._should_shoot = False
    
    def get_calculated_parameters(self) -> tuple[float, float]:
        """Get the most recently calculated voltage and angle."""
        if self.calculated_volts is not None and self.calculated_angle is not None:
            return (self.calculated_volts, self.calculated_angle)
        return (0.0, 0.0)
    
    def get_ball_exit_speed(self) -> float:
        """Get the expected ball exit speed with current calculated voltage."""
        if self.calculated_volts is not None:
            return self._calc_ball_exit_speed(self.calculated_volts)
        return 0.0
    
    # Physics calculation methods
    
    @staticmethod
    def _calc_ball_exit_speed(input_volts: float) -> float:
        """Calculate ball exit speed based on motor voltage."""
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

    @staticmethod
    def _horizontal_distance_over_time(initialVelocity: float, angle: float, time: float) -> float:
        """Calculate horizontal distance traveled over time."""
        return initialVelocity * math.cos(math.radians(angle)) * time

    @staticmethod
    def _vertical_distance_over_time(initialVelocity: float, angle: float, time: float) -> float:
        """Calculate vertical position over time."""
        return (BALL_EXIT_HEIGHT
                + initialVelocity * math.sin(math.radians(angle)) * time
                - 0.5 * GRAVITY * time ** 2)

    @staticmethod
    def _time_to_reach_target_horizontal_distance(initialVelocity: float, angle: float, 
                                                   horizontalDistance: float) -> float:
        """Calculate time to reach target horizontal distance."""
        return horizontalDistance / (initialVelocity * math.cos(math.radians(angle)))

    @staticmethod
    def _vertical_position_at_horizontal_distance(initialVelocity: float, angle: float, 
                                                   horizontalDistance: float) -> float:
        """Calculate vertical position at a given horizontal distance."""
        time = Shooter._time_to_reach_target_horizontal_distance(
            initialVelocity, angle, horizontalDistance
        )
        return Shooter._vertical_distance_over_time(initialVelocity, angle, time)

    def _shot_is_possible(self, horizontalDistance: float) -> bool:
        """Check if a shot is physically possible at the given distance."""
        maxVelocity = self._calc_ball_exit_speed(12.0)

        angle = 0.0
        while angle <= 90.0:
            left_edge_x = horizontalDistance - HOOP_RADIUS + ACCURACY_TOLERANCE
            right_edge_x = horizontalDistance + HOOP_RADIUS - ACCURACY_TOLERANCE

            y_left = self._vertical_position_at_horizontal_distance(maxVelocity, angle, left_edge_x)
            y_right = self._vertical_position_at_horizontal_distance(maxVelocity, angle, right_edge_x)

            if (HOOP_HEIGHT - ACCURACY_TOLERANCE) <= y_left <= (HOOP_HEIGHT + ACCURACY_TOLERANCE):
                return True
            if (HOOP_HEIGHT - ACCURACY_TOLERANCE) <= y_right <= (HOOP_HEIGHT + ACCURACY_TOLERANCE):
                return True

            angle += 0.5

        return False

    def _calc_optimal_volts_and_angle(self, horizontalDistance: float) -> tuple[float, float]:

        maxAngle: float = 90
        minAngle: float = 0
        maxVolts: float = 12
        minVolts: float = 0

        itemInQuestionIsVolts: bool = False
        workingVolts: float = 0.0
        workingAngle: float = 0.0
        iterationCount = 0

        if not self._shot_is_possible(horizontalDistance):
            raise RuntimeError("The shot is physically impossible with given parameters.")

        while True:
            itemInQuestionIsVolts = not itemInQuestionIsVolts
            workingVolts = (maxVolts + minVolts) / 2
            workingAngle = (maxAngle + minAngle) / 2

            expectedVerticalPos = self._vertical_position_at_horizontal_distance(
                self._calc_ball_exit_speed(workingVolts),
                workingAngle,
                horizontalDistance
            )

            if itemInQuestionIsVolts:
                if expectedVerticalPos < (HOOP_HEIGHT - ACCURACY_TOLERANCE):
                    minVolts = workingVolts
                elif expectedVerticalPos > (HOOP_HEIGHT + ACCURACY_TOLERANCE):
                    maxVolts = workingVolts
                else:
                    break
            else:
                if expectedVerticalPos < (HOOP_HEIGHT - ACCURACY_TOLERANCE):
                    minAngle = workingAngle
                elif expectedVerticalPos > (HOOP_HEIGHT + ACCURACY_TOLERANCE):
                    maxAngle = workingAngle
                else:
                    break

            expectedVerticalPos = self._vertical_position_at_horizontal_distance(
                self._calc_ball_exit_speed(workingVolts),
                workingAngle,
                horizontalDistance
            )

            iterationCount += 1
            if iterationCount > MAX_ALLOWABLE_ITERATIONS:
                raise RuntimeError(f"NO SOLUTION Volts = {workingVolts}, Angle = {workingAngle}")

            if (HOOP_HEIGHT - ACCURACY_TOLERANCE) <= expectedVerticalPos <= (HOOP_HEIGHT + ACCURACY_TOLERANCE):
                break

        return (workingVolts, workingAngle)
