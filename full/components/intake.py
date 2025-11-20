from enum import Enum
from wpilib import DutyCycleEncoder
from magicbot import will_reset_to
from wpimath import units
from phoenix5 import TalonSRX,TalonSRXControlMode
from phoenix6.hardware import TalonFX
from lemonlib.smart import SmartProfile
from lemonlib.util import Alert, AlertType
from rev import AbsoluteEncoder

class IntakeAngle(float, Enum):
    UP = 5.0
    DOWN = 80.0
    SAFE_START = 0.0
    SAFE_END = 90.0


class Intake:
    """Component that controls the two motors that power the lifting
    and lowering of the intake module
    """

    # Notice that all of the vars dont have intake in front of them. 
    # This is because the magic injection system will automatically add the prefix "intake_" to all of these variables when they are injected into the component. 
    # This allows us to write cleaner code without having to repeat "intake_" everywhere.

    left_motor: TalonSRX
    right_motor: TalonSRX
    motor: TalonFX # This is the motor that powers the intake itself
    left_encoder: AbsoluteEncoder
    right_encoder: AbsoluteEncoder

    encoder_tolerance: float
    tolerance: units.degrees

    profile: SmartProfile

    intake_voltage = will_reset_to(0.0)

    target_angle = will_reset_to(IntakeAngle.UP)
    hinge_manual_control = will_reset_to(False)
    hinge_voltage = will_reset_to(0.0)

    def setup(self):
        self.right_motor.setInverted(True)
        self.right_motor.follow(self.left_motor)

        self.hinge_alert = Alert(
            "Claw hinge has rotated too far!", type=AlertType.ERROR
        )

    def on_enable(self):
        self.controller = self.profile.create_arm_controller("intake")

    def get_right_position(self):
        return self.right_encoder.getPosition()
    
    def get_left_position(self):
        return self.left_encoder.getPosition()
    
    def get_position(self):
        return (self.get_left_position() + self.get_right_position()) / 2.0
    
    def get_angle(self):
        angle = self.get_position() * 360
        if angle > 180:
            angle -= 360
        return angle
    
    def get_setpoint(self) -> units.degrees:
        return self.target_angle

    def at_point(self, angle: units.degrees) -> bool:
        return abs(angle - self.get_angle()) <= self.tolerance

    def at_setpoint(self) -> bool:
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
        if not self.hinge_manual_control:
            # calculate voltage from feedforward (only if voltage has not already been set)
            self.hinge_voltage = -self.controller.calculate(
                self.get_angle(), self.target_angle
            )

        if self.get_angle() - IntakeAngle.SAFE_END.value > 10 or self.get_angle() < -10:
            self.hinge_alert.enable()
            self.hinge_alert.set_text(
                f"Claw hinge has rotated too far! Current angle: {self.get_angle()}"
            )
        else:
            self.hinge_alert.disable()

        if self.get_angle() > IntakeAngle.SAFE_END.value and self.hinge_voltage < 0:
            self.hinge_voltage = 0
        if self.get_angle() < 0 and self.hinge_voltage > 0:
            self.hinge_voltage = 0
        # positive voltage = decrease angle = raise claw
        self.left_motor.set(TalonSRXControlMode.PercentOutput,self.hinge_voltage/12.0)


