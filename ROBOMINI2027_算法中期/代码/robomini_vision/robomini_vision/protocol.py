"""Proposed PC/MCU wire protocol, version 1; both ends must implement it.

Little endian, magic A5 5A, version:u8, type:u8, length:u16, seq:u16,
payload, CRC16-Modbus:u16 over version through payload (not magic).
"""
import math
import struct
import time

MAGIC = b'\xa5\x5a'
COMMAND, FEEDBACK = 1, 2
CMD = struct.Struct('<B6f')
FB = struct.Struct('<B9fH')


def crc16(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xa001 if crc & 1 else 0)
    return crc


def encode(kind, sequence, payload):
    if kind not in (COMMAND, FEEDBACK) or len(payload) > 128:
        raise ValueError('Invalid frame')
    body = struct.pack('<BBHH', 1, kind, len(payload), sequence & 0xffff)+payload
    return MAGIC+body+struct.pack('<H', crc16(body))


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.errors = 0

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while len(self.buffer) >= 8:
            index = self.buffer.find(MAGIC)
            if index < 0:
                self.buffer[:] = self.buffer[-1:]
                break
            if index:
                del self.buffer[:index]
            if len(self.buffer)<8:
                break
            version, kind, length, sequence = struct.unpack_from('<BBHH', self.buffer, 2)
            expected = {COMMAND:CMD.size, FEEDBACK:FB.size}.get(kind)
            if version!=1 or length!=expected:
                del self.buffer[0]; self.errors+=1
                continue
            size=10+length
            if len(self.buffer)<size:
                break
            if crc16(self.buffer[2:size-2])!=struct.unpack_from('<H',self.buffer,size-2)[0]:
                del self.buffer[0]; self.errors+=1
                continue
            frames.append((kind,sequence,bytes(self.buffer[8:size-2])))
            del self.buffer[:size]
        return frames


def valid_feedback(values):
    mode,*numbers,count=values
    if mode not in (0,1) or not all(math.isfinite(v) for v in numbers):
        return False
    q=numbers[:4]
    return .7<sum(v*v for v in q)<1.3 and abs(numbers[4])<=math.pi and abs(numbers[6])<=math.pi/2 and max(abs(numbers[5]),abs(numbers[7]))<=20 and 0<=numbers[8]<=50


class CommandGate:
    """Motion opt-in, finite values, limits, fresh command AND fresh feedback."""
    def __init__(self, enable_motion=False, allow_fire=False, timeout=.12):
        self.enable_motion, self.allow_fire, self.timeout = enable_motion, allow_fire, timeout
        self.last_command = self.last_feedback = -math.inf
        self.command = (0, 0., 0., 0., 0., 0., 0.)
        self.fire_pending = False

    def update(self, values, now=None):
        now=time.monotonic() if now is None else now
        mode,*numbers=values
        if mode not in (0,1,2) or len(numbers)!=6 or not all(math.isfinite(v) for v in numbers):
            self.last_command=-math.inf
            return False
        yaw,yaw_v,yaw_a,pitch,pitch_v,pitch_a=numbers
        if abs(yaw)>math.pi/2 or not -.174533<=pitch<=.785398 or max(abs(yaw_v),abs(pitch_v))>4 or max(abs(yaw_a),abs(pitch_a))>30:
            self.last_command=-math.inf
            return False
        self.command=tuple(values)
        self.fire_pending=mode==2
        self.last_command=now
        return True

    def payload(self, now=None):
        now=time.monotonic() if now is None else now
        if not self.enable_motion or now-self.last_command>self.timeout or now-self.last_feedback>self.timeout:
            self.fire_pending=False
            return CMD.pack(0,0.,0.,0.,0.,0.,0.)
        mode,*numbers=self.command
        if mode==2:
            mode=2 if self.allow_fire and self.fire_pending else 1
        self.fire_pending=False
        return CMD.pack(mode,*numbers)
