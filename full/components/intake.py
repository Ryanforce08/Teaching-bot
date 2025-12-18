from enum import Enum
from wpilib import DutyCycleEncoder
from magicbot import will_reset_to
from wpimath import units
from phoenix5 import TalonSRX, TalonSRXControlMode
from phoenix6.hardware import TalonFX
from lemonlib.smart import SmartProfile
from lemonlib.util import Alert, AlertType
from rev import AbsoluteEncoder
from magicbot import feedback


class IntakeAngle(float, Enum):
    """
    Setpoints for the intake hinge. These are in degrees, and represent the angle of the intake hinge relative to the robot.
    """

    UP = 80.0
    DOWN = 10.0
    SAFE_START = 90.0
    SAFE_END = 0.0


class Intake:
    """Component that controls the two motors that power the lifting
    and lowering of the intake module
    """

    # Notice that all of the vars dont have intake in front of them.
    # This is because the magic injection system will automatically add the prefix "intake_" to all of these variables when they are injected into the component.
    # This allows us to write cleaner code without having to repeat "intake_" everywhere.

    left_motor: TalonSRX
    right_motor: TalonSRX
    motor: TalonFX  # This is the motor that powers the intake itself
    left_encoder: AbsoluteEncoder
    right_encoder: AbsoluteEncoder

    encoder_tolerance: float
    tolerance: units.degrees

    profile: SmartProfile

    intake_voltage = will_reset_to(
        0.0
    )  # Voltage applied to the intake motor but the will_reset_to decorator will reset it to 0.0 every loop,
    # so we don't have to worry about it being left on accidentally

    target_angle = will_reset_to(IntakeAngle.UP)
    hinge_manual_control = will_reset_to(False)
    hinge_voltage = will_reset_to(0.0)

    def setup(self):
        """
        This method is called when the component is first created. It is used to set up the motors and encoders.
        """
        self.right_motor.setInverted(True)
        self.right_motor.follow(self.left_motor)

        self.hinge_alert = Alert(
            "Claw hinge has rotated too far!", type=AlertType.ERROR
        )

    def on_enable(self):
        self.controller = self.profile.create_arm_controller(
            "intake"
        )  # Create the pid controller for the intake hinge using the profile we defined in robot.py

    @feedback
    def get_right_position(self):
        """
        Returns the current angle of the intake hinge in rotations [0, 1].
        """
        return self.right_encoder.getPosition()

    @feedback
    def get_left_position(self):
        """
        Returns the current angle of the intake hinge in rotations [0, 1].
        """
        return self.left_encoder.getPosition()

    def get_position(self):
        """
        Returns the average of the left and right encoder positions in rotations [0, 1].
        """
        return (self.get_left_position() + self.get_right_position()) / 2.0

    @feedback
    def get_angle(self):
        """
        returns the current angle of the intake hinge in degrees. [-180, 180]
        """
        angle = self.get_position() * 360
        if angle > 180:
            angle -= 360
        return angle

    def get_setpoint(self) -> units.degrees:
        """
        Returns the target angle of the intake hinge in degrees.
        """
        return self.target_angle

    def at_point(self, angle: units.degrees) -> bool:
        """
        Returns true if the current angle of the intake hinge is within the tolerance of the target angle.
        """
        return abs(angle - self.get_angle()) <= self.tolerance

    def at_setpoint(self) -> bool:
        """
        Returns true if the current angle of the intake hinge is within the tolerance of the target angle.
        """
        return self.at_point(self.target_angle)

    """
    CONTROL METHODS
    """

    def set_intake_voltage(self, voltage: units.volts):
        self.intake_voltage = voltage

    def set_target_angle(self, angle: units.degrees):
        self.target_angle = angle
        self.hinge_manual_control = False

    def set_hinge_voltage(self, voltage: units.volts):
        self.hinge_voltage = voltage
        self.hinge_manual_control = True

    """
    EXECUTE
    """

    def execute(self):

        if (
            not self.hinge_manual_control
        ):  # If the user is not manually controlling the hinge, calculate the voltage from the PID controller
            # calculate voltage from feedforward (only if voltage has not already been set)
            self.hinge_voltage = self.controller.calculate(
                self.get_angle(), self.target_angle
            )

        if (
            self.get_angle() < IntakeAngle.SAFE_END.value and self.hinge_voltage > 0
        ):  # If the angle is above the safe end and the voltage is trying to decrease the angle, set the voltage to 0 to prevent damage
            self.hinge_voltage = 0
        if self.get_angle() > IntakeAngle.SAFE_START.value and self.hinge_voltage < 0:
            self.hinge_voltage = 0

        # positive voltage = decrease angle = raise claw
        self.left_motor.set(
            TalonSRXControlMode.PercentOutput, self.hinge_voltage / 12.0
        )
