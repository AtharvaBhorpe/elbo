"""A chain of simulated Feetech STS3215 servos behind a pseudo-terminal.

LeRobot opens the pseudo-terminal's path as if it were the arm's serial port and
talks Feetech protocol 0 to it, byte for byte. Each simulated servo keeps its own
register memory, and every instruction packet is logged raw, so a test sees exactly
what a bus call sent: the instruction, the servo id and every parameter byte (the
address, the width and the data of a write). No real serial port is opened.

A servo can also answer with an alarm in its status byte, ignore reads, ignore
writes to some registers, or stop answering, to test the calibrator's failure paths.

``record_bus_behaviour`` runs the bus calls the calibrator makes on a LeRobot bus
class against this simulator and returns them as a plain table. Run as a script, it
prints that table for the LeRobot installed in the running Python:

    python feetech_sim.py > fixtures/lerobot_0_6_1_feetech.yaml   # with LeRobot 0.6.1
"""

from __future__ import annotations

import os
import select
import threading
import time
import tty
from contextlib import contextmanager

PING, READ, WRITE, REG_WRITE, ACTION, RESET, SYNC_READ, SYNC_WRITE = 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x82, 0x83
INSTRUCTION_NAMES = {
    PING: "PING", READ: "READ", WRITE: "WRITE", REG_WRITE: "REG_WRITE", ACTION: "ACTION", RESET: "RESET",
    SYNC_READ: "SYNC_READ", SYNC_WRITE: "SYNC_WRITE",
}
READ_ONLY_INSTRUCTIONS = {"PING", "READ", "SYNC_READ"}
BROADCAST = 0xFE
STS3215_MODEL = 777
STORED_END = 40  # addresses 0..39 are kept across a power cycle (EEPROM); 40 and up are working memory

# Register addresses of the STS3215 (Feetech STS/SMS memory table), little-endian words.
REGISTERS = {
    "Firmware_Major_Version": (0, 1),
    "Firmware_Minor_Version": (1, 1),
    "Model_Number": (3, 2),
    "ID": (5, 1),
    "Baud_Rate": (6, 1),
    "Return_Delay_Time": (7, 1),
    "Response_Status_Level": (8, 1),
    "Min_Position_Limit": (9, 2),
    "Max_Position_Limit": (11, 2),
    "Phase": (18, 1),
    "Homing_Offset": (31, 2),
    "Operating_Mode": (33, 1),
    "Torque_Enable": (40, 1),
    "Acceleration": (41, 1),
    "Goal_Position": (42, 2),
    "Lock": (55, 1),
    "Present_Position": (56, 2),
    "Present_Voltage": (62, 1),
    "Status": (65, 1),
}


def _checksum(body) -> int:
    return ~sum(body) & 0xFF


class Servo:
    def __init__(self, motor_id: int, model: int = STS3215_MODEL, firmware: tuple[int, int] = (3, 10)):
        self.memory = bytearray(256)
        self.stored = bytearray(STORED_END)  # what comes back after a power cycle
        self.ignored: set[str] = set()  # registers whose writes are acknowledged but not stored
        self.answers_reads = True  # False: answers pings, never a read
        self.dead = False  # False: answers nothing at all
        self.error = 0  # status byte of every answer (alarm bits)
        self._pending: tuple[int, bytes] | None = None  # REG_WRITE waiting for ACTION
        self.memory[0], self.memory[1] = firmware
        self.set("Model_Number", model)
        self.set("ID", motor_id)
        self.set("Response_Status_Level", 1)
        self.set("Max_Position_Limit", 4095)
        self.set("Torque_Enable", 1)
        self.set("Lock", 1)
        self.set("Present_Position", 2048)
        self.set("Present_Voltage", 120)  # 12.0 V

    @property
    def id(self) -> int:
        return self.memory[REGISTERS["ID"][0]]

    def get(self, name: str) -> int:
        address, size = REGISTERS[name]
        return int.from_bytes(self.memory[address : address + size], "little")

    def set(self, name: str, raw: int) -> None:
        """Set a register as if it had always held ``raw``: stored memory too."""
        address, size = REGISTERS[name]
        self.memory[address : address + size] = raw.to_bytes(size, "little")
        if address < STORED_END:
            self.stored[address : address + size] = raw.to_bytes(size, "little")

    def reboot(self) -> None:
        """A power cycle or brown-out: stored values come back and the lock closes again."""
        self.memory[:STORED_END] = self.stored
        self.memory[REGISTERS["Lock"][0]] = 1

    def alarm(self, bits: int) -> None:
        """Report ``bits`` in the Status register and in the status byte of every answer."""
        self.error = bits
        self.set("Status", bits)


class FeetechChain:
    """Servos answering on the slave side of a pseudo-terminal; ``port`` is its path."""

    def __init__(self, ids=range(1, 8), *, models: dict[int, int] | None = None):
        self.servos = {motor_id: Servo(motor_id, (models or {}).get(motor_id, STS3215_MODEL)) for motor_id in ids}
        self.log: list[dict] = []
        self.on_write = None  # called with (servo, address, data) before a write is stored
        self._master, self._slave = os.openpty()
        tty.setraw(self._slave)
        self.port = os.ttyname(self._slave)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2)
        os.close(self._master)
        os.close(self._slave)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def die(self) -> None:
        """Every servo stops answering, as when the bus loses power or the cable comes out."""
        for servo in self.servos.values():
            servo.dead = True

    # What the bus did -------------------------------------------------------------
    def packets(self) -> list[list]:
        """Every instruction packet so far as [instruction, id, raw parameter bytes...], in order."""
        time.sleep(0.05)  # a sync write gets no answer: let the last packet arrive
        return [[entry["instruction"], entry["id"], *entry["params"]] for entry in self.log]

    def writes(self) -> list[list]:
        """Every packet that is not a plain read."""
        return [packet for packet in self.packets() if packet[0] not in READ_ONLY_INSTRUCTIONS]

    def clear_log(self) -> None:
        self.log.clear()

    # Protocol ---------------------------------------------------------------------
    def _run(self) -> None:
        buffer = bytearray()
        while not self._stop.is_set():
            ready, _, _ = select.select([self._master], [], [], 0.02)
            if not ready:
                continue
            try:
                buffer += os.read(self._master, 1024)
            except OSError:
                continue
            while True:
                packet, buffer = self._take_packet(buffer)
                if packet is None:
                    break
                self._handle(*packet)

    @staticmethod
    def _take_packet(buffer: bytearray):
        start = buffer.find(b"\xff\xff")
        if start < 0:
            return None, buffer[-1:]
        buffer = buffer[start:]
        if len(buffer) < 4:
            return None, buffer
        length = buffer[3]
        if len(buffer) < 4 + length:
            return None, buffer
        motor_id, instruction = buffer[2], buffer[4]
        params = bytes(buffer[5 : 3 + length])
        if buffer[3 + length] != _checksum(buffer[2 : 3 + length]):
            return None, buffer[2:]  # corrupt: resynchronise on the next header
        return (motor_id, instruction, params), buffer[4 + length :]

    def _reply(self, servo: Servo, data: bytes = b"") -> None:
        body = bytes([servo.id, len(data) + 2, servo.error]) + data
        os.write(self._master, b"\xff\xff" + body + bytes([_checksum(body)]))

    def _handle(self, motor_id: int, instruction: int, params: bytes) -> None:
        self.log.append({"instruction": INSTRUCTION_NAMES.get(instruction, f"0x{instruction:02x}"),
                         "id": motor_id, "params": params})
        # A servo answers at its ID register; a dead one answers nothing.
        alive = {servo.id: servo for servo in self.servos.values() if not servo.dead}
        targets = sorted(alive) if motor_id == BROADCAST else [motor_id] if motor_id in alive else []
        answer = motor_id != BROADCAST  # a broadcast is answered only by PING and SYNC_READ
        if instruction == PING:
            for target in targets:
                self._reply(alive[target])
        elif instruction == READ:
            address, size = params[0], params[1]
            for target in targets:
                if alive[target].answers_reads:
                    self._reply(alive[target], bytes(alive[target].memory[address : address + size]))
        elif instruction in (WRITE, REG_WRITE):
            for target in targets:
                servo = alive[target]
                if instruction == WRITE:
                    self._store(servo, params[0], params[1:])
                else:
                    servo._pending = (params[0], params[1:])
                if answer:
                    self._reply(servo)
        elif instruction == ACTION:
            for target in targets:
                servo = alive[target]
                if servo._pending is not None:
                    self._store(servo, *servo._pending)
                    servo._pending = None
                if answer:
                    self._reply(servo)
        elif instruction == SYNC_READ:
            address, size, ids = params[0], params[1], params[2:]
            for target in ids:
                if target in alive and alive[target].answers_reads:
                    self._reply(alive[target], bytes(alive[target].memory[address : address + size]))
        elif instruction == SYNC_WRITE:
            address, size, rest = params[0], params[1], params[2:]
            for offset in range(0, len(rest), size + 1):
                target, data = rest[offset], rest[offset + 1 : offset + 1 + size]
                if target in alive:
                    self._store(alive[target], address, data)
        else:  # RESET and anything else: logged, acknowledged, no effect here
            for target in targets:
                if answer:
                    self._reply(alive[target])

    def _store(self, servo: Servo, address: int, data: bytes) -> None:
        if self.on_write is not None:
            self.on_write(servo, address, data)
        names = {address_: name for name, (address_, _) in REGISTERS.items()}
        if names.get(address) not in servo.ignored:
            servo.memory[address : address + len(data)] = data
            if address < STORED_END and servo.get("Lock") == 0:  # Lock=1: working memory only
                servo.stored[address : address + len(data)] = data[: STORED_END - address]


@contextmanager
def chain(ids=range(1, 8), **kwargs):
    sim = FeetechChain(ids, **kwargs)
    try:
        yield sim
    finally:
        sim.close()


# The table the fixture holds ------------------------------------------------------
MOTORS = {"joint_1": 1, "joint_2": 2, "joint_3": 3, "joint_4": 4, "joint_5": 5, "joint_6": 6, "gripper": 7}

# (motor, homing_offset, range_min, range_max): zero, positive and negative offsets,
# the ends of the sign-magnitude register, limits at and inside 0..4095, every id.
WRITE_CASES = [
    ("joint_1", 0, 0, 4095),
    ("joint_2", 1000, 34, 4061),
    ("joint_3", -1000, 100, 3900),
    ("joint_4", 2047, 0, 4095),
    ("joint_5", -2047, 1, 4094),
    ("joint_6", 1, 2000, 2100),
    ("gripper", -1, 1500, 3200),
]

# Raw register contents (Homing_Offset, Min_Position_Limit, Max_Position_Limit) per motor.
READ_CASES = [
    {"joint_1": (0, 0, 4095), "joint_2": (1000, 34, 4061), "joint_3": (0x800 | 1000, 100, 3900),
     "joint_4": (2047, 0, 4095), "joint_5": (0x800 | 2047, 1, 4094), "joint_6": (1, 2000, 2100),
     "gripper": (0x801, 1500, 3200)},
    # Register contents the calibrator never writes: a negative zero and bits above the sign bit.
    {"joint_1": (0x800, 0, 4095), "joint_2": (0x1000 | 5, 0, 4095), "joint_3": (0xF000 | 0x800 | 5, 0, 4095),
     "joint_4": (0, 4095, 0), "joint_5": (0, 0, 0xFFFF), "joint_6": (0, 0, 4095), "gripper": (0, 0, 4095)},
]

# Raw Present_Position contents: inside the turn, and the sign-magnitude values a
# servo with Phase bit 4 set reports below tick 0.
POSITION_CASES = [0, 1, 2047, 2048, 4095, 0x8000 | 1, 0x8000 | 5, 0x8000 | 4095, 0x8000]


def record_bus_behaviour(bus_class, motor_class, norm_mode, calibration_class) -> dict:
    """Run the calibrator's bus calls on ``bus_class`` against simulated servos.

    Each entry of ``calls`` holds the call, every packet it sent and what it returned.
    ``alarm_replies`` holds what the bus does when a servo answers with alarm bits.
    """

    def fields(cal) -> dict:
        return {key: int(getattr(cal, key)) for key in ("id", "drive_mode", "homing_offset", "range_min", "range_max")}

    def calibration(name, offset, low, high):
        return calibration_class(id=MOTORS[name], drive_mode=0, homing_offset=offset, range_min=low, range_max=high)

    calls: list[dict] = []
    with chain() as sim:

        def record(call: str, function, *args, **kwargs):
            sim.clear_log()
            result = function(*args, **kwargs)
            calls.append({"call": call, "packets": sim.packets(), "result": result})

        motors = {name: motor_class(motor_id, "sts3215", norm_mode.RANGE_M100_100) for name, motor_id in MOTORS.items()}
        bus = bus_class(port=sim.port, motors=motors)

        record("connect()", bus.connect)
        sim.servos[3].set("Status", 0x21)  # the register only: answers carry no alarm here
        sim.servos[4].set("Present_Voltage", 68)
        for register in ("Status", "Present_Voltage", "Torque_Enable", "Lock"):
            record(f"sync_read({register!r}, normalize=False, num_retry=3)",
                   lambda r=register: {k: int(v) for k, v in bus.sync_read(r, normalize=False, num_retry=3).items()})
            record(f"read({register!r}, 'joint_3', normalize=False, num_retry=3)",
                   lambda r=register: int(bus.read(r, "joint_3", normalize=False, num_retry=3)))
        sim.servos[3].set("Status", 0)
        sim.servos[4].set("Present_Voltage", 120)
        record("disable_torque()", bus.disable_torque)

        for name, offset, low, high in WRITE_CASES:
            cal = calibration(name, offset, low, high)
            record(f"write_calibration({fields(cal)}, cache=False)",
                   bus.write_calibration, {name: cal}, cache=False)
        record("write_calibration(all seven WRITE_CASES, cache=False)",
               bus.write_calibration, {c[0]: calibration(*c) for c in WRITE_CASES}, cache=False)
        for name, offset, low, high in WRITE_CASES:
            for register, value in (("Homing_Offset", offset), ("Min_Position_Limit", low), ("Max_Position_Limit", high)):
                record(f"write({register!r}, {name!r}, {value}, normalize=False, num_retry=3)",
                       bus.write, register, name, value, normalize=False, num_retry=3)

        for index, case in enumerate(READ_CASES):
            for name, (offset, low, high) in case.items():
                servo = sim.servos[MOTORS[name]]
                servo.set("Homing_Offset", offset)
                servo.set("Min_Position_Limit", low)
                servo.set("Max_Position_Limit", high)
            record(f"read_calibration() on READ_CASES[{index}] {({k: list(v) for k, v in case.items()})}",
                   lambda: {name: fields(cal) for name, cal in bus.read_calibration().items()})
            for register in ("Homing_Offset", "Min_Position_Limit", "Max_Position_Limit"):
                record(f"read({register!r}, 'joint_3', normalize=False, num_retry=3) on READ_CASES[{index}]",
                       lambda r=register: int(bus.read(r, "joint_3", normalize=False, num_retry=3)))

        for raw in POSITION_CASES:
            for servo in sim.servos.values():
                servo.set("Present_Position", raw)
            record(f"read('Present_Position', 'joint_1', normalize=False, num_retry=3) on raw {raw}",
                   lambda: int(bus.read("Present_Position", "joint_1", normalize=False, num_retry=3)))

        alarm_replies = []
        for bits in (0x01, 0x20):
            sim.servos[1].alarm(bits)
            for call, function in (
                ("read('Present_Position', 'joint_1', normalize=False, num_retry=3)",
                 lambda: int(bus.read("Present_Position", "joint_1", normalize=False, num_retry=3))),
                ("write('Min_Position_Limit', 'joint_1', 10, normalize=False, num_retry=3)",
                 lambda: bus.write("Min_Position_Limit", "joint_1", 10, normalize=False, num_retry=3)),
            ):
                try:
                    outcome = {"returned": function()}
                except Exception as error:  # noqa: BLE001 - the table records which error
                    outcome = {"raised": type(error).__name__}
                alarm_replies.append({"status_byte": bits, "call": call, **outcome})
            sim.servos[1].alarm(0)

        record("disconnect(disable_torque=False)", bus.disconnect, disable_torque=False)
        bus.connect()
        record("disconnect(disable_torque=True)", bus.disconnect, disable_torque=True)
    return {"calls": calls, "alarm_replies": alarm_replies}


def reads_of(packets) -> list[list[int]]:
    """The registers a call read, as sorted [id, address, width]: a Sync Read counts once per id."""
    found = set()
    for instruction, motor_id, *params in packets:
        if instruction == "READ":
            found.add((motor_id, params[0], params[1]))
        elif instruction == "SYNC_READ":
            found.update((target, params[0], params[1]) for target in params[2:])
    return [list(item) for item in sorted(found)]


def writes_of(packets) -> list[list]:
    """Every packet of a call that is not a plain read, in order, raw."""
    return [packet for packet in packets if packet[0] not in READ_ONLY_INSTRUCTIONS]


if __name__ == "__main__":
    import sys
    import warnings
    from importlib.metadata import version

    import yaml
    from lerobot.motors import Motor, MotorCalibration, MotorNormMode

    warnings.simplefilter("ignore", DeprecationWarning)
    if version("lerobot").startswith("0.6."):
        from lerobot.motors.feetech import FeetechMotorsBus as Bus
    else:
        from lerobot.motors import SerialMotorsBus as Bus
    table = {"lerobot_version": version("lerobot"), **record_bus_behaviour(Bus, Motor, MotorNormMode, MotorCalibration)}
    yaml.safe_dump(table, sys.stdout, sort_keys=False, default_flow_style=None, width=120)
