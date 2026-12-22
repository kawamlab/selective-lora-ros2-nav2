"""Synthetic E1-A/E2 payloads; preserve existing UART frame length and CRLF."""
from dataclasses import dataclass
from typing import Optional

CRLF = b'\r\n'
PATTERN = b'\x55\xaa' * 9
PAYLOADS = (0, 50, 100, 150, 170)


def make_packet(address, channel, payload):
    # Same 3-byte destination/channel header as the original lora.py.
    return address.to_bytes(2, 'big') + bytes([channel]) + payload + CRLF


def payload_for(direction, seq, dummy_bytes):
    if not 1 <= seq <= 9999:
        raise ValueError('sequence must be 1..9999')
    ident = f'{seq:04d}'.encode('ascii')
    if direction == 'up':
        return ident + PATTERN + bytes(dummy_bytes)
    if direction == 'down':
        return ident
    raise ValueError('unknown direction')


def decode(direction, data, dummy_bytes):
    length = 22 + dummy_bytes if direction == 'up' else 4
    if len(data) != length:
        return None, 'wrong_length'
    ident = data[:4]
    if not ident.isdigit() or int(ident) == 0:
        return None, 'bad_sequence'
    seq = int(ident)
    if data != payload_for(direction, seq, dummy_bytes):
        return None, 'pattern_mismatch'
    return seq, None


@dataclass(frozen=True)
class Frame:
    payload: bytes
    rssi: Optional[int]
    raw: bytes
    error: Optional[str] = None


class Parser:
    """CRLF delimiter, then consume exactly one RSSI byte if enabled.

    Handles fragmented UART reads and multiple frames. No claim of robust
    recovery for arbitrary binary payloads or lost UART bytes.
    """
    def __init__(self, rssi=True, max_buffer=4096):
        self.rssi = rssi
        self.max_buffer = max_buffer
        self.buffer = bytearray()

    def feed(self, chunk):
        self.buffer.extend(chunk)
        frames = []
        while True:
            i = self.buffer.find(CRLF)
            if i < 0 or len(self.buffer) < i + 2 + int(self.rssi):
                break
            end = i + 2 + int(self.rssi)
            raw = bytes(self.buffer[:end])
            frames.append(Frame(raw[:i], raw[-1] if self.rssi else None, raw))
            del self.buffer[:end]
        if len(self.buffer) > self.max_buffer:
            frames.append(Frame(b'', None, bytes(self.buffer), 'buffer_overflow'))
            self.buffer.clear()
        return frames

    def take_residual(self):
        data = bytes(self.buffer)
        self.buffer.clear()
        return data
