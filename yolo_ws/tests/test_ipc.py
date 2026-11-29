# 核验大图像字节在分段传输时完整到达，并拒绝异常长度。
import importlib.util
from pathlib import Path
import socket
import struct
import threading
import unittest

module_file = Path(__file__).parents[1] / 'src/yolo_ws/yolo_ws/ipc.py'
spec = importlib.util.spec_from_file_location('ipc', module_file)
ipc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ipc)


class ProtocolTest(unittest.TestCase):
    def test_image_payload_and_header_survive_transport(self):
        left, right = socket.socketpair()
        payload = bytes(range(256)) * 3600
        header = {'kind': 'image', 'sequence': 19, 'height': 480, 'width': 640}
        sender = threading.Thread(target=ipc.send_packet, args=(left, header, payload))
        sender.start()
        try:
            actual, data = ipc.receive_packet(right)
            self.assertEqual(actual, header)
            self.assertEqual(data, payload)
            sender.join(timeout=2)
            self.assertFalse(sender.is_alive())
        finally:
            left.close()
            right.close()

    def test_invalid_length_is_rejected_before_reading_payload(self):
        left, right = socket.socketpair()
        try:
            left.sendall(struct.pack('!II', 12, 0xffffffff))
            with self.assertRaises(ValueError):
                ipc.receive_packet(right)
        finally:
            left.close()
            right.close()


if __name__ == '__main__':
    unittest.main()
