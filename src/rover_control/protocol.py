# Encode motor requests and decode the board's incoming telemetry stream.
"""Minimal Hiwonder Model A open-loop duty packet encoder."""

import math
import struct


# Calculate the checksum for the board protocol.
def crc8(data: bytes) -> int:
    # Reflected CRC-8 polynomial 0x8C, matching the board SDK lookup table.
    checksum = 0
    for byte in data:
        checksum ^= byte
        for _ in range(8):
            checksum = (checksum >> 1) ^ (0x8C if checksum & 1 else 0)
    return checksum


# Extract the voltage reading from a battery telemetry payload.
def battery_voltage(payload: bytes) -> float:
    if len(payload) < 3 or payload[0] != 4:
        raise ValueError("Expected a SYS battery report: subtype 4 and uint16 millivolts")
    millivolts = struct.unpack("<H", payload[1:3])[0]
    if millivolts == 0:
        raise ValueError("SYS battery report contains zero voltage")
    return millivolts / 1000.0


# Encode four driver channel duties into one serial frame.
def motor_duty_packet(duties: tuple[float, ...]) -> bytes:
    """Encode M1..M4 duty values; zero means stop (never speed PID)."""
    if len(duties) != 4 or not all(math.isfinite(v) and -100 <= v <= 100 for v in duties):
        raise ValueError("Expected four finite duty values in [-100, 100]")
    payload = bytes((5, 4)) + b"".join(
        struct.pack("<Bf", index, float(duty)) for index, duty in enumerate(duties)
    )
    body = bytes((3, len(payload))) + payload
    return b"\xaa\x55" + body + bytes((crc8(body),))


# Recover complete telemetry frames from arbitrary serial chunks.
class FrameParser:
    """Extract CRC-checked board reports from a potentially fragmented stream."""

    # Start with an empty input buffer.
    def __init__(self) -> None:
        self.buffer = bytearray()

    # Keep incomplete bytes for the next read and yield validated frames.
    def feed(self, data: bytes) -> list[tuple[int, bytes]]:
        self.buffer.extend(data)
        if len(self.buffer) > 4096:
            del self.buffer[:-512]
        frames = []
        while len(self.buffer) >= 5:
            start = self.buffer.find(b"\xaa\x55")
            if start < 0:
                self.buffer[:] = self.buffer[-1:]
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 5:
                break
            length = self.buffer[3]
            size = 5 + length
            if len(self.buffer) < size:
                break
            body = self.buffer[2:size - 1]
            if crc8(body) != self.buffer[size - 1]:
                del self.buffer[0]
                continue
            frames.append((self.buffer[2], bytes(self.buffer[4:size - 1])))
            del self.buffer[:size]
        return frames
