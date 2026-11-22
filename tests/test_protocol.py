import math
import os
import pty
import struct
import unittest
import serial
from robomini_vision.protocol import *


class ProtocolTests(unittest.TestCase):
    def test_crc_and_fragmented_stream_recovery(self):
        self.assertEqual(crc16(b'123456789'),0x4b37)
        payload=FB.pack(1,1.,0.,0.,0.,.1,0.,.2,0.,12.,4)
        frame=encode(FEEDBACK,65535,payload)
        bad=bytearray(frame);bad[15]^=0x44
        stream=b'garbage\xa5'+bytes(bad)+frame
        parser=Parser();result=[]
        for byte in stream:result+=parser.feed(bytes([byte]))
        self.assertEqual(result,[(FEEDBACK,65535,payload)])
        self.assertGreater(parser.errors,0)
        self.assertTrue(valid_feedback(FB.unpack(payload)))

    def test_fire_is_single_pulse_and_watchdog_stops(self):
        gate=CommandGate(True,True)
        gate.last_feedback=1.
        gate.update((2,.1,0.,0.,.2,0.,0.),1.)
        self.assertEqual(CMD.unpack(gate.payload(1.01))[0],2)
        self.assertEqual(CMD.unpack(gate.payload(1.02))[0],1)
        self.assertEqual(CMD.unpack(gate.payload(1.2))[0],0)
        gate.update((2,.1,0.,0.,.2,0.,0.),1.21)
        self.assertEqual(CMD.unpack(gate.payload(1.22))[0],0) # stale feedback

    def test_defaults_nan_limits_and_firing_opt_in(self):
        gate=CommandGate();gate.last_feedback=1.
        gate.update((2,.1,0.,0.,.2,0.,0.),1.)
        self.assertEqual(CMD.unpack(gate.payload(1.01))[0],0)
        gate.enable_motion=True
        self.assertEqual(CMD.unpack(gate.payload(1.01))[0],1)
        for values in ((2,math.nan,0.,0.,.2,0.,0.),(2,2.,0.,0.,.2,0.,0.),(2,.1,0.,0.,1.,0.,0.)):
            self.assertFalse(gate.update(values,1.))
            self.assertEqual(CMD.unpack(gate.payload(1.01))[0],0)

    def test_pseudo_terminal_serial_roundtrip(self):
        master,slave=pty.openpty()
        try:
            port=serial.Serial(os.ttyname(slave),115200,timeout=.5)
            frame=encode(COMMAND,7,CMD.pack(1,.1,0.,0.,.2,0.,0.))
            port.write(frame)
            self.assertEqual(Parser().feed(os.read(master,1024))[0][1],7)
            feedback=encode(FEEDBACK,8,FB.pack(1,1.,0.,0.,0.,.1,0.,.2,0.,12.,4))
            os.write(master,feedback)
            self.assertEqual(Parser().feed(port.read(len(feedback)))[0][1],8)
            port.close()
        finally:os.close(master);os.close(slave)


if __name__=='__main__':unittest.main()
