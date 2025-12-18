#
# See the documentation for more details on how this works
#
# Documentation can be found at https://robotpy.readthedocs.io/projects/pyfrc/en/latest/physics.html
#
# The idea here is you provide a simulation object that overrides specific
# pieces of WPILib, and modifies motors/sensors accordingly depending on the
# state of the simulation. An example of this would be measuring a motor
# moving for a set period of time, and then changing a limit switch to turn
# on after that period of time. This can help you do more complex simulations
# of your robot code without too much extra effort.
#
# Examples can be found at https://github.com/robotpy/examples

import wpilib.simulation

from pyfrc.physics.core import PhysicsInterface
from pyfrc.physics import motor_cfgs, tankmodel
from wpilib.simulation import DifferentialDrivetrainSim, DutyCycleEncoderSim
from wpimath.system.plant import DCMotor
from wpimath.geometry import Rotation2d
from wpimath.system import LinearSystem_2_2_2
from wpimath.system.plant import DCMotor, LinearSystemId
from rev import SparkMaxSim, SparkRelativeEncoderSim, SparkMax, SparkAbsoluteEncoderSim
import typing
from wpilib import DriverStation, Mechanism2d, SmartDashboard, Color8Bit
from wpilib.simulation import (
    SingleJointedArmSim,
    ElevatorSim,
    DIOSim,
    DutyCycleEncoderSim,
)
from wpimath import units
from components.intake import IntakeAngle

from lemonlib.simulation import LemonCameraSim
from lemonlib.simulation import FalconSim

if typing.TYPE_CHECKING:
    from robot import MyRobot


class PhysicsEngine:
    """
    Simulates a 4-wheel robot using Tank Drive joystick control
    """

    def __init__(self, physics_controller: PhysicsInterface, robot: "MyRobot"):
        """
        :param physics_controller: `pyfrc.physics.core.Physics` object
                                   to communicate simulation effects to
        :param robot: your robot object
        """

        self.physics_controller = physics_controller

        self.left_drive_motor_sim = SparkMaxSim(robot.front_left_motor, DCMotor.NEO(2))
        self.right_drive_motor_sim = SparkMaxSim(
            robot.front_right_motor, DCMotor.NEO(2)
        )

        self.right_drive_encoder_sim = (
            self.right_drive_motor_sim.getRelativeEncoderSim()
        )
        self.left_drive_encoder_sim = self.left_drive_motor_sim.getRelativeEncoderSim()
        self.robot = robot

        self.drive_sim = DifferentialDrivetrainSim(
            DCMotor.NEO(4),
            10.71,  # gear ratio
            0.1,  # MOI estimate
            100,  # mass estimate,
            0.0762,  # wheel radius in meters
            0.6,  # track width in meters
        )

        # Claw Simulation
        self.arm_gearbox = DCMotor.CIM(2)
        self.arm_sim = SingleJointedArmSim(
            self.arm_gearbox,  # gearbox
            robot.intake_arm_gear_ratio,  # gear ratio
            0.1,  # MOI gross estimate
            0.2,  # arm len estimate
            units.degreesToRadians(IntakeAngle.SAFE_END.value),  # min angle in radians
            units.degreesToRadians(
                IntakeAngle.SAFE_START.value
            ),  # max angle in radians
            True,  # simulate gravity
            units.degreesToRadians(IntakeAngle.UP.value),  # initial angle in radians
            [0, 0],
        )
        self.intake_right_encoder_sim = SparkAbsoluteEncoderSim(robot.back_right_motor)
        self.intake_right_encoder_sim.setPosition(0.21)
        self.intake_right_motor_sim = robot.intake_right_motor.getSimCollection()

        self.intake_left_encoder_sim = SparkAbsoluteEncoderSim(robot.back_left_motor)
        self.intake_left_encoder_sim.setPosition(0.21)
        self.intake_left_motor_sim = robot.intake_left_motor.getSimCollection()

        # Mechanism2d Visualization for Arm
        self.arm_sim_vis = Mechanism2d(20, 50)
        self.arm_root = self.arm_sim_vis.getRoot("Arm Root", 10, 1)
        self.arm_ligament = self.arm_root.appendLigament(
            "Arm", 10, 0, color=Color8Bit(0, 150, 0)
        )

        # Put Mechanism to SmartDashboard
        SmartDashboard.putData("Arm Sim", self.arm_sim_vis)

    def update_sim(self, now: float, tm_diff: float) -> None:
        self.drive_sim.setInputs(
            self.left_drive_motor_sim.getSetpoint() * 12.0,
            self.right_drive_motor_sim.getSetpoint() * 12.0,
        )

        self.right_drive_encoder_sim.setPosition(self.drive_sim.getRightPosition())
        self.right_drive_encoder_sim.setVelocity(self.drive_sim.getRightVelocity())

        self.left_drive_encoder_sim.setPosition(self.drive_sim.getLeftPosition())
        self.left_drive_encoder_sim.setVelocity(self.drive_sim.getLeftVelocity())

        self.physics_controller.field.setRobotPose(self.drive_sim.getPose())

        self.arm_sim.setInput(0, self.intake_left_motor_sim.getMotorOutputLeadVoltage())

        arm_degrees = self.arm_sim.getAngleDegrees()
        arm_rot = arm_degrees / 360.0
        self.intake_left_encoder_sim.setPosition(arm_rot)
        self.intake_right_encoder_sim.setPosition(arm_rot)

        self.arm_ligament.setAngle(arm_degrees)
        self.arm_sim.update(tm_diff)
        self.drive_sim.update(tm_diff)
