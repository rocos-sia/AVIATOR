import threading
import time
import unittest
from unittest.mock import patch

import client
import ui
from test_client import Device


class UITests(unittest.TestCase):
    def setUp(self):
        try:
            import tkinter as tk
            self.root = tk.Tk()
        except (ImportError, RuntimeError) as error:
            self.skipTest(str(error))
        except tk.TclError as error:
            self.skipTest(f"No desktop display: {error}")
        self.root.withdraw()
        self.window = ui.Window(self.root, client.Endpoint())

    def tearDown(self):
        if self.window.future:
            self.finish()
        if not self.window.closing:
            self.window.close()

    def finish(self):
        deadline = time.monotonic() + 5
        while self.window.future is not None and time.monotonic() < deadline:
            self.root.update()
            time.sleep(0.01)
        self.assertIsNone(self.window.future)

    def test_defaults_and_read_does_not_write(self):
        self.assertEqual(self.window.host.get(), "192.168.11.210")
        self.assertEqual(self.window.port.get(), "6000")
        self.assertEqual(self.window.new_ip.get(), "")
        with patch.object(ui, "read_ip", return_value="192.168.11.210") as read:
            read.assert_not_called()
            self.window.buttons["read"].invoke()
            self.finish()
            self.assertIn("读取成功", self.window.status.get())
            read.assert_called_once_with(client.Endpoint())

    def test_invalid_input_no_worker_request(self):
        with patch.object(ui, "change_ip") as change:
            self.window.new_ip.set("999.1.2.3")
            self.window.buttons["write"].invoke()
            change.assert_not_called()
            self.assertIsNone(self.window.future)

    def test_local_tcp_write_flow_and_verify_target(self):
        device = Device()
        self.addCleanup(device.close)
        self.window.host.set("127.0.0.1")
        self.window.port.set(str(device.server_address[1]))
        self.window.new_ip.set("192.168.21.210")
        with patch.object(client, "SAVE_SETTLE_SECONDS", 0):
            self.window.buttons["write"].invoke()
            self.finish()
        self.assertIn("待重新上电", self.window.stored.get())
        self.assertEqual(self.window.host.get(), "127.0.0.1")
        self.assertEqual([w[0] for w in device.writes], [1700, 1005])
        with patch.object(ui, "verify_ip", return_value="192.168.21.210") as verify:
            self.window.buttons["verify"].invoke()
            self.finish()
            self.assertEqual(verify.call_args.args[0].host, "192.168.21.210")
            self.assertEqual(self.window.host.get(), "192.168.21.210")

    def test_failure_preserves_current_endpoint(self):
        self.window.new_ip.set("192.168.21.210")
        with patch.object(ui, "change_ip", side_effect=client.HandIPError("保存状态未知")):
            self.window.buttons["write"].invoke()
            self.finish()
        self.assertEqual(self.window.host.get(), "192.168.11.210")
        self.assertIn("未确认", self.window.status.get())
        self.assertIn("保存状态未知", self.window.log.get("1.0", "end"))
        self.assertEqual(str(self.window.buttons["write"]["state"]), "normal")

    def test_close_waits_for_inflight_write_no_double_submit(self):
        done = threading.Event()
        self.addCleanup(done.set)
        self.window.new_ip.set("192.168.21.210")
        with patch.object(ui, "change_ip", side_effect=lambda *_: (done.wait(2), "192.168.11.210")[1]) as change:
            self.window.start("write")
            self.window.start("write")
            self.window.close()
            self.root.update()
            self.assertTrue(self.window.closing)
            self.assertEqual(str(self.window.buttons["write"]["state"]), "disabled")
            done.set()
            self.finish()
            change.assert_called_once()


if __name__ == "__main__":
    unittest.main()
