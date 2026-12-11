"""Local TCP device model; these tests never connect to a real hand."""

import socket
import socketserver
import struct
import threading
import unittest
from unittest.mock import patch

import client


def receive(sock, count):
    data = bytearray()
    while len(data) < count:
        chunk = sock.recv(count - len(data))
        if not chunk:
            raise EOFError
        data.extend(chunk)
    return bytes(data)


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        self.request.settimeout(2)
        model = self.server
        try:
            while True:
                header = receive(self.request, 7)
                tid, protocol, length, unit = struct.unpack(">HHHB", header)
                pdu = receive(self.request, length - 1)
                model.requests.append(header + pdu)
                function, address, count = struct.unpack(">BHH", pdu[:5])
                if function == 3:
                    if model.reject_read:
                        response = b"\x83\x02"
                    else:
                        values = [
                            int.from_bytes(model.memory[i:i + 2], "little")
                            for i in range(address, address + count * 2, 2)
                        ]
                        response = bytes([3, count * 2]) + struct.pack(">" + "H" * count, *values)
                elif function == 16:
                    if count * 2 != pdu[5] or len(pdu) != 6 + count * 2:
                        raise AssertionError("Invalid write request")
                    model.writes.append((address, pdu[6:]))
                    if address == 1005 and model.drop_save:
                        return
                    if address != 1700 or not model.ignore_ip_write:
                        values = struct.unpack(">" + "H" * count, pdu[6:])
                        for offset, value in enumerate(values):
                            start = address + 2 * offset
                            model.memory[start:start + 2] = value.to_bytes(2, "little")
                    response = pdu[:5]
                    if model.bad_echo:
                        response = b"\x10\x06\xa5\x00\x02"
                else:
                    raise AssertionError("Unexpected function")
                if model.truncate_data:
                    response = response[:-1]
                reply_header = [tid, protocol, len(response) + 1, unit]
                if model.bad_header is not None:
                    index, value = model.bad_header
                    reply_header[index] = value
                if model.wrong_function:
                    response = b"\x04" + response[1:]
                packet = struct.pack(">HHHB", *reply_header) + response
                if model.drop_tail:
                    self.request.sendall(packet[:-1])
                    # Keep the socket open until the client times out and closes.
                    self.request.recv(1)
                    return
                # Deliberately fragment MBAP and PDU across multiple sends.
                for offset in range(0, len(packet), 3):
                    self.request.sendall(packet[offset:offset + 3])
        except (EOFError, ConnectionError, socket.timeout):
            return
        except BaseException as error:
            model.errors.append(error)


class Device(socketserver.ThreadingTCPServer):
    daemon_threads = True

    def __init__(self):
        super().__init__(("127.0.0.1", 0), Handler)
        self.memory = bytearray(2000)
        self.memory[1700:1704] = bytes([192, 168, 11, 210])
        self.requests, self.writes, self.errors = [], [], []
        self.reject_read = self.ignore_ip_write = self.drop_save = False
        self.bad_echo = self.truncate_data = self.wrong_function = self.drop_tail = False
        self.bad_header = None
        self.thread = threading.Thread(target=self.serve_forever, kwargs={"poll_interval": 0.01})
        self.thread.start()

    def close(self):
        self.shutdown()
        self.server_close()
        self.thread.join()

    def endpoint(self, **kwargs):
        return client.Endpoint("127.0.0.1", self.server_address[1], **kwargs)


class ClientTests(unittest.TestCase):
    def setUp(self):
        self.device = Device()
        self.addCleanup(self.device.close)
        delay = patch.object(client, "SAVE_SETTLE_SECONDS", 0)
        delay.start()
        self.addCleanup(delay.stop)

    def tearDown(self):
        self.assertEqual(self.device.errors, [])

    def test_default_and_fragmented_read(self):
        self.assertEqual(client.Endpoint().host, "192.168.11.210")
        self.assertEqual(client.Endpoint().port, 6000)
        self.assertEqual(client.read_ip(self.device.endpoint()), "192.168.11.210")
        self.assertEqual(self.device.requests[0], bytes.fromhex("0001 0000 0006 01 03 06a4 0002"))
        self.assertEqual(self.device.writes, [])

    def test_change_exact_frames_and_byte_boundaries(self):
        self.device.memory[1699] = 0x5A
        self.device.memory[1704] = 0xA5
        previous = client.change_ip(self.device.endpoint(), "192.168.21.210")
        self.assertEqual(previous, "192.168.11.210")
        self.assertEqual(self.device.memory[1699:1705], bytes([0x5A, 192, 168, 21, 210, 0xA5]))
        self.assertEqual(self.device.writes, [(1700, b"\xa8\xc0\xd2\x15"), (1005, b"\x00\x01")])
        self.assertEqual(self.device.requests[1], bytes.fromhex("0002 0000 000b 01 10 06a4 0002 04 a8c0 d215"))
        self.assertEqual(self.device.requests[3], bytes.fromhex("0004 0000 0009 01 10 03ed 0001 02 0001"))
        self.assertEqual(len(self.device.requests), 5)

    def test_readback_mismatch_never_saves(self):
        self.device.ignore_ip_write = True
        with self.assertRaisesRegex(client.HandIPError, "回读为.*未发送保存"):
            client.change_ip(self.device.endpoint(), "192.168.21.210")
        self.assertEqual([w[0] for w in self.device.writes], [1700])

    def test_lost_save_ack_is_uncertain_not_retried(self):
        self.device.drop_save = True
        with self.assertRaisesRegex(client.HandIPError, "保存到 Flash失败.*未自动重试"):
            client.change_ip(self.device.endpoint(), "192.168.21.210")
        self.assertEqual([w[0] for w in self.device.writes], [1700, 1005])

    def test_same_ip_still_saves_after_previous_uncertain_save(self):
        client.change_ip(self.device.endpoint(), "192.168.11.210")
        self.assertEqual([w[0] for w in self.device.writes], [1700, 1005])

    def test_invalid_target_never_connects(self):
        for value in ("", "host", "192.168.11.256", "::1", "127.0.0.1", "0.0.0.0", "224.1.2.3", "255.255.255.255"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                client.change_ip(self.device.endpoint(), value)
        self.assertEqual(self.device.requests, [])

    def test_invalid_endpoint(self):
        for args in ({"port": 0}, {"port": 65536}, {"unit": -1}, {"unit": 256}, {"timeout": float("nan")}, {"timeout": 0}):
            with self.subTest(args=args), self.assertRaises(ValueError):
                client.Endpoint(**args)

    def test_preflight_rejection_never_writes(self):
        self.device.reject_read = True
        with self.assertRaisesRegex(client.HandIPError, "0x02.*尚未写入"):
            client.change_ip(self.device.endpoint(), "192.168.21.210")
        self.assertEqual(self.device.writes, [])

    def test_bad_mbap_never_writes(self):
        for header in ((0, 42), (1, 1), (2, 0), (2, 65535), (3, 7)):
            self.device.bad_header = header
            with self.subTest(header=header), self.assertRaisesRegex(client.HandIPError, "回复头"):
                client.change_ip(self.device.endpoint(), "192.168.21.210")
        self.assertEqual(self.device.writes, [])

    def test_short_data_and_wrong_function_never_write(self):
        for flag in ("truncate_data", "wrong_function"):
            setattr(self.device, flag, True)
            with self.subTest(flag=flag), self.assertRaises(client.HandIPError):
                client.change_ip(self.device.endpoint(), "192.168.21.210")
            setattr(self.device, flag, False)
        self.assertEqual(self.device.writes, [])

    def test_bad_write_echo_never_saves(self):
        self.device.bad_echo = True
        with self.assertRaisesRegex(client.HandIPError, "地址或数量不匹配"):
            client.change_ip(self.device.endpoint(), "192.168.21.210")
        self.assertEqual([w[0] for w in self.device.writes], [1700])

    def test_timeout_is_bounded(self):
        self.device.drop_tail = True
        with self.assertRaises(client.HandIPError):
            client.read_ip(self.device.endpoint(timeout=0.1))
        self.assertEqual(self.device.writes, [])

    def test_verify_uses_new_endpoint_and_checks_register(self):
        # Route only this test's socket to the local emulator; no external I/O.
        real_connect = socket.create_connection
        def connect(address, timeout):
            self.assertEqual(address, ("192.168.21.210", 6000))
            return real_connect(self.device.server_address, timeout)
        endpoint = client.Endpoint("192.168.21.210")
        with patch.object(client.socket, "create_connection", side_effect=connect):
            with self.assertRaisesRegex(client.HandIPError, "验证未通过"):
                client.verify_ip(endpoint)
            self.device.memory[1702] = 21
            self.assertEqual(client.verify_ip(endpoint), "192.168.21.210")
        self.assertEqual(self.device.writes, [])


if __name__ == "__main__":
    unittest.main()
