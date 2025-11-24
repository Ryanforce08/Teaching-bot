from rev import SparkMax, SparkMaxConfig, SparkRelativeEncoder, AbsoluteEncoder
from wpilib.drive import DifferentialDrive
from wpilib import SmartDashboard
from wpimath.kinematics import (
    DifferentialDriveKinematics,
    DifferentialDriveWheelSpeeds,
    ChassisSpeeds,
)
from wpimath import units
from lemonlib.smart import SmartProfile, SmartPreference
from lemonlib import LemonCamera,fms_feedback
import math
from wpiutil import Sendable, SendableBuilder
from wpimath.geometry import Pose2d, Rotation2d
from wpimath.estimator import DifferentialDrivePoseEstimator
from wpimath.controller import LTVDifferentialDriveController
from wpimath.system.plant import LinearSystemId
from wpilib import Field2d
from navx import AHRS
from magicbot import will_reset_to


class Drivetrain:
    front_right_motor: SparkMax
    back_right_motor: SparkMax
    front_left_motor: SparkMax
    back_left_motor: SparkMax
    
    vX = will_reset_to(0.0)
    omega = will_reset_to(0.0)

    def setup(self):
        # Configure the motors to follow each other and set the idle mode to coast
        self.back_right_motor.configure(
            SparkMaxConfig().follow(self.front_right_motor.getDeviceId(), True),
            SparkMax.ResetMode.kResetSafeParameters,
            SparkMax.PersistMode.kPersistParameters,
        )
        self.back_left_motor.configure(
            SparkMaxConfig().follow(self.front_left_motor.getDeviceId(), True),
            SparkMax.ResetMode.kResetSafeParameters,
            SparkMax.PersistMode.kPersistParameters,
        )
        self.front_left_motor.configure(
            SparkMaxConfig().setIdleMode(SparkMaxConfig.IdleMode.kCoast),
            SparkMax.ResetMode.kResetSafeParameters,
            SparkMax.PersistMode.kPersistParameters,
        )
        self.back_left_motor.configure(
            SparkMaxConfig().setIdleMode(SparkMaxConfig.IdleMode.kCoast),
            SparkMax.ResetMode.kResetSafeParameters,
            SparkMax.PersistMode.kPersistParameters,
        )
        self.front_right_motor.configure(
            SparkMaxConfig().setIdleMode(SparkMaxConfig.IdleMode.kCoast),
            SparkMax.ResetMode.kResetSafeParameters,
            SparkMax.PersistMode.kPersistParameters,
        )
        self.back_right_motor.configure(
            SparkMaxConfig().setIdleMode(SparkMaxConfig.IdleMode.kCoast),
            SparkMax.ResetMode.kResetSafeParameters,
            SparkMax.PersistMode.kPersistParameters,
        )

        # Invert the right side motors so that positive voltage makes the robot go forward
        self.front_right_motor.configure(
            SparkMaxConfig().inverted(True),
            SparkMax.ResetMode.kResetSafeParameters,
            SparkMax.PersistMode.kPersistParameters,
        )

        self.back_right_motor.configure(
            SparkMaxConfig().inverted(True),
            SparkMax.ResetMode.kResetSafeParameters,
            SparkMax.PersistMode.kPersistParameters,
        )

        # Create the differential drive object
        self.diff = DifferentialDrive(self.front_left_motor,self.front_right_motor)

    def drive(self, vX: float, omega: float):
        """
        Drives the robot using arcade drive. vX is the forward velocity in meters per second, and omega is the angular velocity in radians per second.
        """
        self.vX = vX
        self.omega = omega

    def execute(self):
        # Drive the robot using the arcade drive method of the differential drive object. The inputs are the forward velocity and the angular velocity.
        self.diff.arcadeDrive(self.vX,self.omega)
