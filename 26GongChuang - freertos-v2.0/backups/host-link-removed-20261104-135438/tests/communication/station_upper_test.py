"""电脑上位机握手测试：串口替身，不发送真实串口或控制实车。"""
import queue
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(sys.argv.pop(1)) if len(sys.argv) > 1 else Path('D:/桌面/smp')))
from protocol import Frame, Command, RunState, ChassisStatus, Result
import stm32


class FakePort:
    """只按本测试的工位上下文生成应答，不模拟电机执行或真实定位。"""
    def __init__(self):
        self.rx = queue.Queue()
        self.frames = []
        self.waiting = True
        self.station = 2
        self.waiting_state = RunState.STATION_WAIT
        self.search_frame = None

    def emit(self, frame):
        self.rx.put(frame.encode())

    def write(self, raw):
        from protocol import StreamDecoder
        f = StreamDecoder().feed(raw)[0]
        self.frames.append(f)
        if f.cmd == Command.GET_STATUS:
            state = self.waiting_state if self.waiting else RunState.WAIT
            self.emit(Frame(Command.STATUS, f.seq, 27, self.station if self.waiting else 0,
                            ChassisStatus(state=state).encode()))
        elif f.cmd == Command.RELEASE:
            if (f.run_id, f.station) == (27, self.station) and self.waiting:
                self.emit(Frame(Command.ACK, f.seq, 27, self.station, b'\x04\x00'))
                self.waiting = False
                self.emit(Frame(Command.DONE, f.seq, 27, self.station, b'\x04\x00'))
        elif f.cmd == Command.STATION_SEARCH:
            self.search_frame = f
            self.emit(Frame(Command.ACK, f.seq, 27, self.station, b'\x07\x00'))
        elif f.cmd == Command.STATION_HOLD:
            self.emit(Frame(Command.ACK, f.seq, 27, self.station, b'\x08\x00'))
            self.emit(Frame(Command.DONE, self.search_frame.seq, 27, self.station, b'\x07\x08'))
            self.emit(Frame(Command.DONE, f.seq, 27, self.station, b'\x08\x00'))
        return len(raw)

    def read(self):
        try:
            return self.rx.get(timeout=0.02)
        except queue.Empty:
            return b''

    def close(self):
        pass


class StationUpperTests(unittest.TestCase):
    def setUp(self):
        self.port = FakePort()
        self.controller = stm32.STM32Controller()
        with patch.object(stm32, 'SerialTransport', lambda _: self.port):
            self.controller.connect('COMPUTER_FAKE')

    def tearDown(self):
        self.controller.close()

    def receive(self, kind):
        """超时只约束电脑测试，正式通信没有业务倒计时。"""
        while True:
            e = self.controller.events.get(timeout=1)
            if e['kind'] == kind:
                return e

    def test_unsolicited_arrival(self):
        self.port.emit(Frame(Command.ARRIVED, 400, 27, 2, struct.pack('<BH', 2, 3)))
        event = self.receive('arrived')
        self.assertEqual((event['station'], event['step_index']), (2, 3))
        self.assertEqual(self.controller.station_context, (27, 2))

    def test_search_hold_preserves_cancelled_result_and_separate_sequences(self):
        self.port.station = 3
        search_seq = self.controller.request(Command.STATION_SEARCH,
                                              payload=struct.pack('<HH', 200, 300),
                                              run_id=27, station=3)
        self.assertEqual(self.receive('ack')['seq'], search_seq)
        hold_seq = self.controller.request(Command.STATION_HOLD, run_id=27, station=3)
        self.assertEqual(self.receive('ack')['seq'], hold_seq)
        search_done = self.receive('done')
        hold_done = self.receive('done')
        self.assertEqual(search_done['seq'], search_seq)
        self.assertFalse(search_done['success'])
        self.assertEqual(search_done['result'], Result.CANCELLED)
        self.assertEqual(hold_done['seq'], hold_seq)
        self.assertTrue(hold_done['success'])
        self.assertEqual(hold_done['result'], Result.OK)
        self.assertNotIn(Command.STOP, [frame.cmd for frame in self.port.frames])

    def test_status_restores_context_and_release(self):
        with self.assertRaises(ValueError):
            self.controller.release()
        self.controller.get_status()
        event = self.receive('status')
        self.assertEqual(event['status']['state_name'], 'STATION_WAIT')
        seq = self.controller.release()
        self.assertEqual(self.receive('ack')['seq'], seq)
        done = self.receive('done')
        self.assertEqual(done['seq'], seq)
        self.assertTrue(done['success'])
        f = self.port.frames[-1]
        self.assertEqual((f.cmd, f.run_id, f.station), (Command.RELEASE, 27, 2))
        self.assertIsNone(self.controller.station_context)
        self.controller.get_status()
        self.assertEqual(self.receive('status')['status']['state_name'], 'WAIT')

    def test_qr_search_status_restores_its_release_context(self):
        self.port.station = 1
        self.port.waiting_state = RunState.QR_SEARCH
        self.controller.get_status()
        event = self.receive('status')
        self.assertEqual(event['status']['state_name'], 'QR_SEARCH')
        self.assertEqual(self.controller.station_context, (27, 1))
        seq = self.controller.release()
        self.assertEqual(self.receive('ack')['seq'], seq)
        self.assertTrue(self.receive('done')['success'])

    def test_local_motion_states_keep_the_same_station_context(self):
        self.port.station = 3
        for state in (RunState.STATION_MOVE, RunState.STATION_RETURN):
            self.port.waiting_state = state
            self.controller.get_status()
            event = self.receive('status')
            self.assertEqual(event['status']['state'], state)
            self.assertEqual(self.controller.station_context, (27, 3))


if __name__ == '__main__':
    unittest.main(verbosity=2)
