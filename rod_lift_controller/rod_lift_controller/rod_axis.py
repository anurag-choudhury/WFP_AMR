import time
from enum import Enum
from .rod_actuator_driver import RodActuatorModbus


class RodState(str, Enum):
    IDLE = "IDLE"
    MOVING = "MOVING"
    DONE = "DONE"
    ERROR = "ERROR"
    STOPPED = "STOPPED"


class RodAxis:
    BIT_UPPER_LIMIT = 0  # DI1
    BIT_LOWER_LIMIT = 1  # DI2

    def __init__(
        self,
        name: str,
        slave_id: int,
        driver: RodActuatorModbus,
        velocity_ve: int,
        move_timeout_s: float,
    ):
        self.name = name
        self.slave_id = int(slave_id)
        self.driver = driver
        self.velocity_ve = int(velocity_ve)
        self.move_timeout_s = float(move_timeout_s)

        self.state: RodState = RodState.IDLE

        self._start_ts: float = 0.0
        self._ep_start: int = 0
        self._ep_target: int = 0
        self._last_pulses: int = 0

    def command_move_relative(self, pulses: int):
        self._last_pulses = int(pulses)

        self.driver.prepare_for_motion(self.slave_id)
        time.sleep(0.02)

        self._ep_start = self.driver.read_encoder_ep(self.slave_id)
        self._ep_target = self._ep_start + int(pulses)
        self._start_ts = time.time()

        self.driver.move_relative(self.slave_id, int(pulses), self.velocity_ve)
        self.state = RodState.MOVING

    def stop(self):
        try:
            self.driver.servo_kill(self.slave_id)
        except Exception:
            pass
        self.state = RodState.STOPPED

    def servo_off(self):
        try:
            self.driver.servo_off(self.slave_id)
        except Exception:
            pass

    def timed_out(self) -> bool:
        if self.state != RodState.MOVING:
            return False
        return (time.time() - self._start_ts) >= self.move_timeout_s

    @property
    def ep_start(self) -> int:
        return self._ep_start

    @property
    def ep_target(self) -> int:
        return self._ep_target

    @property
    def last_pulses(self) -> int:
        return self._last_pulses
