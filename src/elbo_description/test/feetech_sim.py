"""A chain of simulated Feetech STS3215 servos behind a pseudo-terminal.

LeRobot opens the pseudo-terminal's path as if it were the arm's serial port and
talks Feetech protocol 0 to it, byte for byte. Each simulated servo keeps its own
register memory and every instruction packet is logged, so a test can see exactly
which registers a bus call writes, with which raw bytes, and what it reads back.
No real serial port is opened.

``record_bus_behaviour`` runs the calls the calibrator makes on a LeRobot bus class
against this simulator and returns them as a plain table. It produced
``fixtures/lerobot_0_6_1_feetech.yaml`` with LeRobot 0.6.1, and the tests compare
the installed LeRobot with that table.
"""

from __future__ import annotations

import os
import select
import threading
import time
import tty
from contextlib import contextmanager

PING, READ, WRITE, SYNC_READ, SYNC_WRITE = 0x01, 0x02, 0x03, 0x82, 0x83
BROADCAST = 0xFE
STS3215_MODEL = 777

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
}
ADDRESS_NAMES = {address: name for name, (address, _) in REGISTERS.items()}


def _checksum(body) -> int:
    return ~sum(body) & 0xFF


class Servo:
    def __init__(self, motor_id: int, model: int = STS3215_MODEL, firmware: tuple[int, int] = (3, 10)):
        self.memory = bytearray(256)
        self.ignored: set[str] = set()  # registers whose writes are acknowledged but not stored
        self.memory[0], self.memory[1] = firmware
        self.set("Model_Number", model)
        self.set("ID", motor_id)
        self.set("Response_Status_Level", 1)
        self.set("Max_Position_Limit", 4095)
        self.set("Torque_Enable", 1)
        self.set("Lock", 1)
        self.set("Present_Position", 2048)

    @property
    def id(self) -> int:
        return self.memory[REGISTERS["ID"][0]]

    def get(self, name: str) -> int:
        address, size = REGISTERS[name]
        return int.from_bytes(self.memory[address : address + size], "little")

    def set(self, name: str, raw: int) -> None:
        address, size = REGISTERS[name]
        self.memory[address : address + size] = raw.to_bytes(size, "little")


class FeetechChain:
    """Servos answering on the slave side of a pseudo-terminal; ``port`` is its path."""

    def __init__(self, ids=range(1, 8), *, models: dict[int, int] | None = None):
        self.servos = {motor_id: Servo(motor_id, (models or {}).get(motor_id, STS3215_MODEL)) for motor_id in ids}
        self.log: list[dict] = []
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

    # What the bus did -------------------------------------------------------------
    def writes(self) -> list[list]:
        """Every register write so far as [id, register, raw value], in order."""
        time.sleep(0.05)  # a sync write gets no answer: let the last packet arrive
        result = []
        for entry in self.log:
            if entry["instruction"] in (WRITE, SYNC_WRITE):
                for motor_id, address, data in entry["writes"]:
                    result.append([motor_id, ADDRESS_NAMES.get(address, address), int.from_bytes(bytes(data), "little")])
        return result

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

    def _reply(self, motor_id: int, data: bytes = b"", error: int = 0) -> None:
        body = bytes([motor_id, len(data) + 2, error]) + data
        os.write(self._master, b"\xff\xff" + body + bytes([_checksum(body)]))

    def _handle(self, motor_id: int, instruction: int, params: bytes) -> None:
        entry = {"instruction": instruction, "id": motor_id, "params": list(params), "writes": []}
        self.log.append(entry)
        by_id = {servo.id: servo for servo in self.servos.values()}  # a servo answers at its ID register
        if instruction == PING:
            targets = sorted(by_id) if motor_id == BROADCAST else [motor_id]
            for target in targets:
                if target in by_id:
                    self._reply(target)
        elif instruction == READ and motor_id in by_id:
            address, size = params[0], params[1]
            self._reply(motor_id, bytes(by_id[motor_id].memory[address : address + size]))
        elif instruction == WRITE:
            address, data = params[0], params[1:]
            targets = sorted(by_id) if motor_id == BROADCAST else [motor_id]
            for target in targets:
                if target in by_id:
                    self._store(by_id[target], address, data, entry)
            if motor_id in by_id:
                self._reply(motor_id)
        elif instruction == SYNC_READ:
            address, size, ids = params[0], params[1], params[2:]
            for target in ids:
                if target in by_id:
                    self._reply(target, bytes(by_id[target].memory[address : address + size]))
        elif instruction == SYNC_WRITE:
            address, size, rest = params[0], params[1], params[2:]
            for offset in range(0, len(rest), size + 1):
                target, data = rest[offset], rest[offset + 1 : offset + 1 + size]
                if target in by_id:
                    self._store(by_id[target], address, data, entry)

    def _store(self, servo: Servo, address: int, data: bytes, entry: dict) -> None:
        entry["writes"].append((servo.id, address, list(data)))
        if ADDRESS_NAMES.get(address) not in servo.ignored:
            servo.memory[address : address + len(data)] = data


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
    """Run the calibrator's bus calls on ``bus_class`` against simulated servos."""

    def calibration_dict(cal) -> dict:
        return {key: int(getattr(cal, key)) for key in ("id", "drive_mode", "homing_offset", "range_min", "range_max")}

    result: dict = {}
    with chain() as sim:
        motors = {name: motor_class(motor_id, "sts3215", norm_mode.RANGE_M100_100) for name, motor_id in MOTORS.items()}
        bus = bus_class(port=sim.port, motors=motors)

        bus.connect()
        result["connect_writes"] = sim.writes()
        sim.clear_log()

        bus.disable_torque()
        result["disable_torque_writes"] = sim.writes()
        sim.clear_log()

        result["write_calibration"] = []
        for name, offset, low, high in WRITE_CASES:
            cal = calibration_class(id=MOTORS[name], drive_mode=0, homing_offset=offset, range_min=low, range_max=high)
            bus.write_calibration({name: cal}, cache=False)
            result["write_calibration"].append({"motor": name, "calibration": calibration_dict(cal), "writes": sim.writes()})
            sim.clear_log()
        everything = {
            name: calibration_class(id=MOTORS[name], drive_mode=0, homing_offset=offset, range_min=low, range_max=high)
            for name, offset, low, high in WRITE_CASES
        }
        bus.write_calibration(everything, cache=False)
        result["write_calibration_all_motors_writes"] = sim.writes()
        sim.clear_log()

        result["read_calibration"] = []
        for case in READ_CASES:
            for name, (offset, low, high) in case.items():
                servo = sim.servos[MOTORS[name]]
                servo.set("Homing_Offset", offset)
                servo.set("Min_Position_Limit", low)
                servo.set("Max_Position_Limit", high)
            read = bus.read_calibration()
            result["read_calibration"].append({
                "registers": {name: list(values) for name, values in case.items()},
                "result": {name: calibration_dict(read[name]) for name in MOTORS},
                "writes": sim.writes(),
            })
            sim.clear_log()

        result["read_present_position"] = []
        for raw in POSITION_CASES:
            for servo in sim.servos.values():
                servo.set("Present_Position", raw)
            values = {name: int(bus.read("Present_Position", name, normalize=False, num_retry=3)) for name in MOTORS}
            assert len(set(values.values())) == 1, values
            result["read_present_position"].append({"raw": raw, "result": values["joint_1"]})
        result["read_writes"] = sim.writes()
        sim.clear_log()

        bus.disconnect(disable_torque=False)
        result["disconnect_false_writes"] = sim.writes()
        sim.clear_log()

        bus.connect()
        sim.clear_log()
        bus.disconnect(disable_torque=True)
        result["disconnect_true_writes"] = sim.writes()
        # Give the simulator time to log the last packets before it stops.
        time.sleep(0.05)
    return result
