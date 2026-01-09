import time
from enum import Enum
from .rod_actuator_driver import RodActuatorModbus


class RodState(str, Enum):
    UNKNOWN = "UNKNOWN"
    EXTENDING = "EXTENDING"
    EXTENDED = "EXTENDED"
    RETRACTING = "RETRACTING"
    RETRACTED = "RETRACTED"
    STOPPED = "STOPPED"
    ERROR = "ERROR"


class RodAxis:
    def __init__(
        self,
        name: str,
        slave_id: int,
        driver: RodActuatorModbus,
        extend_pulses: int,
        retract_pulses: int,
        velocity_ve: int,
        extend_timeout_s: float,
        retract_timeout_s: float,
    ):
        self.name = name
        self.slave_id = int(slave_id)
        self.driver = driver

        self.extend_pulses = int(extend_pulses)
        self.retract_pulses = int(retract_pulses)
        self.velocity_ve = int(velocity_ve)

        self.extend_timeout_s = float(extend_timeout_s)
        self.retract_timeout_s = float(retract_timeout_s)

        self.state: RodState = RodState.UNKNOWN
        self._motion_start: float | None = None

    def extend(self):
        self.driver.servo_off(self.slave_id)
        time.sleep(0.02)

        self.driver.move_relative(self.slave_id, self.extend_pulses, self.velocity_ve)
        self._motion_start = time.time()
        self.state = RodState.EXTENDING

    def retract(self):
        self.driver.servo_off(self.slave_id)
        time.sleep(0.02)

        self.driver.move_relative(self.slave_id, self.retract_pulses, self.velocity_ve)
        self._motion_start = time.time()
        self.state = RodState.RETRACTING

    def stop(self):
        self.driver.servo_kill(self.slave_id)
        self._motion_start = None
        self.state = RodState.STOPPED

    def update(self):
        if self._motion_start is None:
            return

        dt = time.time() - self._motion_start

        if self.state == RodState.EXTENDING and dt >= self.extend_timeout_s:
            self.driver.servo_off(self.slave_id)
            self.state = RodState.EXTENDED
            self._motion_start = None

        elif self.state == RodState.RETRACTING and dt >= self.retract_timeout_s:
            self.driver.servo_off(self.slave_id)
            self.state = RodState.RETRACTED
            self._motion_start = None
