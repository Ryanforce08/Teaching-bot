from magicbot import StateMachine, will_reset_to, tunable
from magicbot.state_machine import state
from wpimath import units

from components.intake import Intake, IntakeAngle


class IntakeControl(StateMachine):
    """State machine that controls the intake on the robot and makes its
    operation safer and easier
    """

    # other components
    intake: Intake

    joint_setpoint = will_reset_to(IntakeAngle.UP)

    intake_voltage = will_reset_to(0.0)

    """Control methods
    Note that these are all prefixed with "request." This is because the
    corresponding action is not guaranteed to happen -- it will only
    occur if the statemachine determines it to be correct to do. In
    addition, if a request does not happen for whatever reason, it
    still will not happen when the statemachine determines doing that
    request is okay -- the action must be requested again.
    """

    def request_angle(self, angle: units.degrees):
        self.joint_setpoint = angle

    def request_intake_voltage(self, voltage: units.volts):
        self.intake_voltage = voltage

    def update_shooter_state(self, state: str):
        self.shooter_state = state

    # states
    @state
    def transitioning(self):
        self.intake.set_target_angle(self.joint_setpoint)
        if self.intake.at_setpoint():
            self.next_state("idle")

    @state(first=True)
    def idle(self):
        self.intake.set_target_angle(self.joint_setpoint)
        self.intake.set_hinge_voltage(self.intake_voltage)

        if not self.intake.at_setpoint():
            self.next_state("transitioning")
