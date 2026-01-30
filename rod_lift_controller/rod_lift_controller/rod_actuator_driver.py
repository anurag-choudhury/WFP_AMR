import time
import threading
from pymodbus.client import ModbusSerialClient


class RodActuatorModbus:
    # Holding registers (drive command regs) - keep as you had (working)
    ADDR_OPCODE = 124
    ADDR_VE = 348
    ADDR_DIST = 350

    # Opcodes
    OP_MOTOR_ENABLE = 0x9F
    OP_MOTOR_DISABLE = 0x9E
    OP_STOP_KILL = 0xE2
    OP_FEED_TO_LENGTH = 0x66
    OP_ALARM_RESET = 0xBA

    # DI status input register address (0-based) - keep as you had (working)
    DI_STATUS_INPUT_ADDR = 5

    # EP manual: 40011..40012 (2 regs)
    # pymodbus is 0-based => address = 10 reads 40011
    EP_ADDR_0BASED_DEFAULT = 10  # ✅ FIXED (was 11)

    def __init__(
        self,
        port="/dev/ttyACM0",
        baudrate=115200,
        parity="N",
        stopbits=1,
        timeout=1.0,
        cmd_word_order="HI_LO",   # for VE/DIST writes/reads
        ep_word_order="HI_LO",    # for EP decode (after addr fix, HI_LO matches mbpoll)
        ep_addr_0based=EP_ADDR_0BASED_DEFAULT,
        ep_register_type="HOLDING",  # "HOLDING" or "INPUT"
    ):
        if cmd_word_order not in ("HI_LO", "LO_HI"):
            raise ValueError("cmd_word_order must be 'HI_LO' or 'LO_HI'")
        if ep_word_order not in ("HI_LO", "LO_HI"):
            raise ValueError("ep_word_order must be 'HI_LO' or 'LO_HI'")
        if ep_register_type not in ("HOLDING", "INPUT"):
            raise ValueError("ep_register_type must be 'HOLDING' or 'INPUT'")

        self.cmd_word_order = cmd_word_order
        self.ep_word_order = ep_word_order
        self.ep_addr = int(ep_addr_0based)
        self.ep_register_type = ep_register_type

        self._mb_lock = threading.Lock()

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
        with self._mb_lock:
            rr = self.client.write_register(address=addr, value=value & 0xFFFF, slave=slave)
        if rr.isError():
            raise RuntimeError(f"Write u16 failed addr={addr} slave={slave}: {rr}")

    def _wr_u16s(self, addr: int, values: list[int], slave: int):
        with self._mb_lock:
            rr = self.client.write_registers(address=addr, values=[v & 0xFFFF for v in values], slave=slave)
        if rr.isError():
            raise RuntimeError(f"Write u16s failed addr={addr} slave={slave}: {rr}")

    def _rd_holding_u16s(self, addr: int, count: int, slave: int) -> list[int]:
        with self._mb_lock:
            rr = self.client.read_holding_registers(address=addr, count=count, slave=slave)
        if rr.isError():
            raise RuntimeError(f"Read holding failed addr={addr} count={count} slave={slave}: {rr}")
        return rr.registers

    def _rd_input_u16s(self, addr: int, count: int, slave: int) -> list[int]:
        with self._mb_lock:
            rr = self.client.read_input_registers(address=addr, count=count, slave=slave)
        if rr.isError():
            raise RuntimeError(f"Read input failed addr={addr} count={count} slave={slave}: {rr}")
        return rr.registers

    def _rd_input_u16(self, addr: int, slave: int) -> int:
        return self._rd_input_u16s(addr, 1, slave)[0]

    # ---------- 32-bit helpers ----------
    @staticmethod
    def _words_to_s32(hi: int, lo: int) -> int:
        u = ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)
        return u - 0x100000000 if (u & 0x80000000) else u

    @staticmethod
    def _s32_to_words(value: int) -> tuple[int, int]:
        u = int(value) & 0xFFFFFFFF
        return (u >> 16) & 0xFFFF, u & 0xFFFF

    # Command regs (VE/DIST) read/write use cmd_word_order
    def _read_s32_cmd_holding(self, addr: int, slave: int) -> int:
        r0, r1 = self._rd_holding_u16s(addr, 2, slave)
        if self.cmd_word_order == "HI_LO":
            return self._words_to_s32(r0, r1)
        else:
            return self._words_to_s32(r1, r0)

    def _write_s32_cmd_holding(self, addr: int, slave: int, value: int):
        hi, lo = self._s32_to_words(value)
        words = [hi, lo] if self.cmd_word_order == "HI_LO" else [lo, hi]
        self._wr_u16s(addr, words, slave)

    # ---------- DI ----------
    def read_di_status(self, slave: int) -> int:
        return int(self._rd_input_u16(self.DI_STATUS_INPUT_ADDR, slave))

    def di_is_pressed(self, slave: int, bit: int) -> bool:
        # NC: pressed => bit becomes 0
        v = self.read_di_status(slave)
        return ((v >> bit) & 1) == 0

    # ---------- EP (encoder position) ----------
    def read_encoder_ep(self, slave: int) -> int:
        # ✅ FIX: address is 0-based; default ep_addr=10 reads 40011..40012
        if self.ep_register_type == "HOLDING":
            w0, w1 = self._rd_holding_u16s(self.ep_addr, 2, slave)
        else:
            w0, w1 = self._rd_input_u16s(self.ep_addr, 2, slave)

        if self.ep_word_order == "HI_LO":
            return self._words_to_s32(w0, w1)
        else:
            return self._words_to_s32(w1, w0)

    # ---------- motor / opcode ----------
    def servo_on(self, slave: int):
        self._wr_u16(self.ADDR_OPCODE, self.OP_MOTOR_ENABLE, slave)

    def servo_off(self, slave: int):
        self._wr_u16(self.ADDR_OPCODE, self.OP_MOTOR_DISABLE, slave)

    def servo_kill(self, slave: int):
        self._wr_u16(self.ADDR_OPCODE, self.OP_STOP_KILL, slave)

    def alarm_reset(self, slave: int):
        self._wr_u16(self.ADDR_OPCODE, self.OP_ALARM_RESET, slave)

    def prepare_for_motion(self, slave: int):
        try:
            self.alarm_reset(slave)
            time.sleep(0.10)
        except Exception:
            pass

        try:
            self.servo_kill(slave)
            time.sleep(0.05)
        except Exception:
            pass

        try:
            self.servo_off(slave)
            time.sleep(0.05)
        except Exception:
            pass

        try:
            self.servo_on(slave)
            time.sleep(0.10)
        except Exception:
            pass

    # ---------- VE / DIST / MOVE ----------
    def set_velocity_ve(self, slave: int, ve_1_240_rps: int, verify: bool = True):
        ve = max(0, min(24000, int(ve_1_240_rps)))
        self._write_s32_cmd_holding(self.ADDR_VE, slave, ve)
        if verify:
            rb = self._read_s32_cmd_holding(self.ADDR_VE, slave)
            if rb != ve:
                raise RuntimeError(f"VE verify failed wanted={ve} got={rb}")

    def set_distance_pulses(self, slave: int, pulses: int, verify: bool = True):
        self._write_s32_cmd_holding(self.ADDR_DIST, slave, int(pulses))
        if verify:
            rb = self._read_s32_cmd_holding(self.ADDR_DIST, slave)
            if rb != int(pulses):
                raise RuntimeError(f"DIST verify failed wanted={pulses} got={rb}")

    def move_relative(self, slave: int, pulses: int, ve_1_240_rps: int):
        self.servo_on(slave)
        time.sleep(0.05)

        self.set_velocity_ve(slave, ve_1_240_rps, verify=True)
        time.sleep(0.02)

        self.set_distance_pulses(slave, pulses, verify=True)
        time.sleep(0.02)

        self._wr_u16(self.ADDR_OPCODE, self.OP_FEED_TO_LENGTH, slave)

    def close(self):
        with self._mb_lock:
            self.client.close()
