import time
from pymodbus.client import ModbusSerialClient


class RodActuatorModbus:
    # 0-based refs
    ADDR_OPCODE = 124
    ADDR_VE = 348
    ADDR_DI = 350

    OP_SERVO_ON_BRAKE_RELEASE = 0x9F
    OP_SERVO_OFF_BRAKE_ENGAGE = 0x9E
    OP_SERVO_KILL = 0xE2
    OP_TRIGGER_MOVE = 0x66

    def __init__(
        self,
        port="/dev/ttyACM0",
        baudrate=115200,
        parity="N",
        stopbits=1,
        timeout=1.0,
        word_order="HI_LO",
    ):
        if word_order not in ("HI_LO", "LO_HI"):
            raise ValueError("word_order must be 'HI_LO' or 'LO_HI'")
        self.word_order = word_order

        self.client = ModbusSerialClient(
            port=port,
            baudrate=baudrate,
            bytesize=8,
            parity=parity,
            stopbits=stopbits,
            timeout=timeout,
        )
        if not self.client.connect():
            raise RuntimeError(f"Failed to connect to Modbus port {port}")

    # ---------- low level ----------

    def _wr_u16(self, addr: int, value: int, slave: int):
        rr = self.client.write_register(address=addr, value=value & 0xFFFF, slave=slave)
        if rr.isError():
            raise RuntimeError(f"Write u16 failed addr={addr} slave={slave}: {rr}")

    def _wr_u16s(self, addr: int, values: list[int], slave: int):
        rr = self.client.write_registers(address=addr, values=[v & 0xFFFF for v in values], slave=slave)
        if rr.isError():
            raise RuntimeError(f"Write u16s failed addr={addr} slave={slave}: {rr}")

    def _rd_u16s(self, addr: int, count: int, slave: int) -> list[int]:
        rr = self.client.read_holding_registers(address=addr, count=count, slave=slave)
        if rr.isError():
            raise RuntimeError(f"Read failed addr={addr} count={count} slave={slave}: {rr}")
        return rr.registers

    @staticmethod
    def _s32_to_words(value: int) -> tuple[int, int]:
        u = value & 0xFFFFFFFF
        return (u >> 16) & 0xFFFF, u & 0xFFFF

    @staticmethod
    def _words_to_s32(hi: int, lo: int) -> int:
        u = ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)
        return u - 0x100000000 if (u & 0x80000000) else u

    def _write_s32(self, addr: int, slave: int, value: int):
        hi, lo = self._s32_to_words(int(value))
        words = [hi, lo] if self.word_order == "HI_LO" else [lo, hi]
        self._wr_u16s(addr, words, slave)

    def _read_s32(self, addr: int, slave: int) -> int:
        r0, r1 = self._rd_u16s(addr, 2, slave)
        if self.word_order == "HI_LO":
            return self._words_to_s32(r0, r1)
        return self._words_to_s32(r1, r0)

    # ---------- opcodes ----------

    def servo_on(self, slave: int):
        self._wr_u16(self.ADDR_OPCODE, self.OP_SERVO_ON_BRAKE_RELEASE, slave)

    def servo_off(self, slave: int):
        self._wr_u16(self.ADDR_OPCODE, self.OP_SERVO_OFF_BRAKE_ENGAGE, slave)

    def servo_kill(self, slave: int):
        self._wr_u16(self.ADDR_OPCODE, self.OP_SERVO_KILL, slave)

    def trigger_move(self, slave: int):
        self._wr_u16(self.ADDR_OPCODE, self.OP_TRIGGER_MOVE, slave)

    # ---------- velocity (VE) ----------

    def set_velocity_ve(self, slave: int, ve_1_240_rps: int, verify: bool = True):
        ve = int(ve_1_240_rps)
        if ve < 0: ve = 0
        if ve > 24000: ve = 24000

        self._write_s32(self.ADDR_VE, slave, ve)

        if verify:
            rb = self._read_s32(self.ADDR_VE, slave)
            if rb != ve:
                raise RuntimeError(f"VE verify failed wanted={ve} got={rb}")

    # ---------- distance (DI) ----------

    def set_distance_pulses(self, slave: int, pulses: int, verify: bool = True):
        self._write_s32(self.ADDR_DI, slave, int(pulses))
        if verify:
            rb = self._read_s32(self.ADDR_DI, slave)
            if rb != int(pulses):
                raise RuntimeError(f"DI verify failed wanted={pulses} got={rb}")

    # ---------- move ----------

    def move_relative(self, slave: int, pulses: int, ve_1_240_rps: int):
        self.servo_on(slave)
        time.sleep(0.08)

        self.set_velocity_ve(slave, ve_1_240_rps, verify=True)
        time.sleep(0.05)

        self.set_distance_pulses(slave, pulses, verify=True)
        time.sleep(0.05)

        self.trigger_move(slave)

    def close(self):
        self.client.close()
