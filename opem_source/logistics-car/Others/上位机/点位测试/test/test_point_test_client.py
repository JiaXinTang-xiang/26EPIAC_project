import unittest

from serial_client import PointTestSerialClient
from point_targets import DEFAULT_BAUDRATE, DEFAULT_PORT


class FakeSerial:
    is_open = True

    def __init__(self):
        self.data = bytearray()

    def write(self, payload):
        self.data.extend(payload)
        return len(payload)

    def close(self):
        self.is_open = False


class PointTestSerialClientTests(unittest.TestCase):
    def setUp(self):
        self.client = PointTestSerialClient("COM1")
        self.client._serial = FakeSerial()

    def test_sends_coordinate_and_debug_commands(self):
        self.client.send_base(165, 170, 0)
        self.client.send_go(235, 1200, -90)
        self.client.send_pose()
        self.client.send_qr_task("356+123+563+213")
        self.client.send_ready()
        self.client.send_do()
        self.assertEqual(
            bytes(self.client._serial.data),
            b"BASE,165,170,0\r\n"
            b"AREA,ROUGH,2,GO,235,1200,-90\r\n"
            b"POSE?\r\n"
            b"356+123+563+213\r\n"
            b"AREA,ROUGH,2,READY\r\n"
            b"AREA,ROUGH,2,DO,1\r\n",
        )

    def test_rejects_non_numeric_coordinates_and_invalid_qr_text(self):
        with self.assertRaises(ValueError):
            self.client.send_go("235", 1200, -90)
        with self.assertRaises(ValueError):
            self.client.send_qr_task("bad\ntext")

    def test_default_connection_uses_shared_config(self):
        client = PointTestSerialClient()
        self.assertEqual(client.port, DEFAULT_PORT)
        self.assertEqual(client.baudrate, DEFAULT_BAUDRATE)

    def test_sends_area_waiting_go_ready_command(self):
        self.client.send_area_waiting("ROUGH", (305, 1200), -90, 2)
        self.assertEqual(
            bytes(self.client._serial.data),
            b"AREA,ROUGH,2,GO_READY,305,1200,-90\r\n",
        )

    def test_sends_raw_area_waiting_go_command(self):
        self.client.send_area_waiting("RAW", (2080, 1200), 90, 0)
        self.assertEqual(
            bytes(self.client._serial.data),
            b"AREA,RAW,0,GO_READY,2080,1200,90\r\n",
        )

    def test_sends_qr_area_waiting_go_command(self):
        self.client.send_area_waiting("QR", (1200, 215), 0, 0)
        self.assertEqual(
            bytes(self.client._serial.data),
            b"AREA,QR,0,GO,1200,215,0\r\n",
        )

    def test_sends_do_for_the_selected_waiting_area(self):
        self.client.send_do("STORAGE", 2, 1)
        self.assertEqual(
            bytes(self.client._serial.data),
            b"AREA,STORAGE,2,DO,1\r\n",
        )


if __name__ == "__main__":
    unittest.main()
