from lemonlib import LemonRobot,LemonInput
from phoenix5 import TalonSRX
from phoenix6.hardware import TalonFX
from rev import SparkMax
from wpilib import DutyCycleEncoder
from lemonlib.smart import SmartProfile

from components.intake import Intake,IntakeAngle


class myRobot(LemonRobot):
    intake: Intake

    def createObjects(self):
        """
        This serves two purposes:

        - It puts all of your motor/sensor initialization in the same
          place, so that if you need to change a port/pin number it
          makes it really easy to find it. Additionally, if you want
          to create a simplified robot program to test a specific
          thing, it makes it really easy to copy/paste it elsewhere

        - It allows you to use the magic injection mechanism to share
          variables between components

        .. note:: Do not access your magic components in this function,
                  as their instances have not been created yet. Do not
                  create them either.
        """

        # Drivetrain motors
        self.front_left_motor = SparkMax(11)
        self.front_right_motor = SparkMax(12)
        self.back_left_motor = SparkMax(13)
        self.back_right_motor = SparkMax(14)

        # intake stuff
        self.intake_left_motor = TalonSRX(21)
        self.intakeright_motor = TalonSRX(22)

        self.intake_motor = TalonFX(23)

        self.intake_right_encoder = DutyCycleEncoder(0)
        self.intake_left_encoder = DutyCycleEncoder(1)

        self.intake_encoder_tolerance = 0.1
        self.intake_tolerance = 5.0

        self.intake_profile = SmartProfile(
            "intake",
            {
                "kP": 0.15,
                "kI": 0.0,
                "kD": 0.0,
                "kS": 0.0,
                "kV": 0.0,
                "kA": 0.0,
                "kG": 0.0,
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
        if self.primary.getAButton():
            self.intake.set_target_angle(IntakeAngle.DOWN)
        
        if self.primary.getLeftTriggerAxis() > 0.1:
            self.intake.set_hinge_voltage(-self.primary.getLeftTriggerAxis() * 12.0)
        elif self.primary.getRightTriggerAxis() > 0.1:
            self.intake.set_hinge_voltage(self.primary.getRightTriggerAxis() * 12.0)






        



