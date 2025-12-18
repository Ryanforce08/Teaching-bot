from lemonlib import LemonRobot, LemonInput
from phoenix5 import TalonSRX
from phoenix6.hardware import TalonFX
from rev import SparkMax
from wpilib import DutyCycleEncoder
from wpimath import applyDeadband
from lemonlib.smart import SmartProfile

from components.intake import Intake, IntakeAngle
from components.drivetrain import Drivetrain
from components.arm_control import IntakeControl


class MyRobot(LemonRobot):
    """
    Import High level componets above lower level ones so that magicbot
    injects them properly.
    """

    intake_control: IntakeControl

    drivetrain: Drivetrain
    intake: Intake

    def createObjects(self):
        BRUSHLESS = SparkMax.MotorType.kBrushless
        # Drivetrain motors
        self.front_left_motor = SparkMax(11, BRUSHLESS)
        self.front_right_motor = SparkMax(12, BRUSHLESS)
        self.back_left_motor = SparkMax(13, BRUSHLESS)
        self.back_right_motor = SparkMax(14, BRUSHLESS)

        # intake stuff
        self.intake_left_motor = TalonSRX(21)
        self.intake_right_motor = TalonSRX(22)

        self.intake_motor = TalonFX(23)

        self.intake_right_encoder = self.back_right_motor.getAbsoluteEncoder()
        self.intake_left_encoder = self.back_left_motor.getAbsoluteEncoder()

        self.intake_encoder_tolerance = 0.1
        self.intake_tolerance = 5.0

        self.intake_arm_gear_ratio = 30.0

        # recalc estimate
        self.intake_profile = SmartProfile(
            "intake",
            {
                "kP": 0.0,
                "kI": 0.0,
                "kD": 0.0,
                "kS": 0.24,
                "kV": 0.78,
                "kA": 0.01,
                "kG": 0.42,
                "kMaxV": 150.0,
                "kMaxA": 500.0,
            },
            not self.low_bandwidth,
        )

        # shooter stuff
        self.shooter_front_left_motor = TalonSRX(31)
        self.shooter_front_right_motor = TalonSRX(32)
        self.shooter_back_left_motor = TalonSRX(33)
        self.shooter_back_right_motor = TalonSRX(34)

        # indexer stuff
        self.indexer_motor = TalonSRX(41)

        # misc
        self.primary = LemonInput(0)

    def teleopPeriodic(self):
        # self.intake_control.engage()

        if (
            self.primary.getRightTriggerAxis() > 0.1
        ):  # just to get a bool if the stick is moved
            self.intake_control.request_angle(IntakeAngle.DOWN)
            self.intake.set_target_angle(IntakeAngle.DOWN)

        if self.primary.getAButton:
            self.intake_control.request_intake_voltage(12.0)

        if self.primary.getBButton:
            self.intake_control.request_intake_voltage(-12.0)

        self.drivetrain.drive(
            applyDeadband(self.primary.getLeftY(), 0.2),
            applyDeadband(self.primary.getRightX(), 0.2),
        )
