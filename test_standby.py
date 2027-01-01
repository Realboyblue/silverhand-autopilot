# SPDX-License-Identifier: MIT
import os
import tempfile
import time
from unittest import TestCase, main
from unittest.mock import patch, Mock
from pathlib import Path
import standby


class Standby(TestCase):
    def test_windows(self):
        self.assertEqual((11, None), standby.windows('0xb', False))
        self.assertEqual((11, 22), standby.windows('0xb 22', True))
        for text in ('', '11', '1 -2', '0 4', '12 12 12', '1 4294967296'):
            with self.assertRaises(ValueError):
                standby.windows(text, True)

    def test_request(self):
        with tempfile.TemporaryDirectory() as tmp:
            req = Path(tmp)/'request'
            req.write_text('OFF\r\n')
            now = req.stat().st_mtime_ns
            standby.idle(req, now)
            with self.assertRaises(ValueError):
                standby.idle(req, now + 1)
            req.write_text('GO')
            with self.assertRaises(ValueError):
                standby.idle(req, 0)

    @patch('standby.signal.setitimer')
    @patch('standby.signal.signal')
    @patch('standby.subprocess.Popen')
    @patch('builtins.input', return_value='0x23')
    def test_exit_and_device_identity(self, prompt, process, signals, timer):
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ), patch('os.chdir'):
            host, pad, device = Mock(), Mock(), Mock()
            pad.FRAME = Path(tmp)/'frame'
            host.ROOT = Path(tmp)
            host.prepare.return_value = {'SILVERHAND_UNTIL':str(time.time()+2)}
            proc = process.return_value
            proc.poll.return_value = None
            cfg = {'work':Path(tmp)}
            with self.assertRaises(FileNotFoundError):
                standby.supervise(host, cfg, pad, device, 0)
            process.assert_not_called()
            (Path(tmp)/'request').write_text('OFF')
            pad.main.side_effect = KeyboardInterrupt
            with self.assertRaises(KeyboardInterrupt):
                standby.supervise(host, cfg, pad, device, 0)
            host.prepare.assert_called_with(cfg, 35, None, prepared=device)
            pad.main.assert_called_once_with(device, ['35','35','--trip-window'])
            device.emit.assert_called_once_with()
            proc.terminate.assert_called_once_with()
            proc.wait.assert_called_once_with(timeout=3)
            timer.assert_called_with(standby.signal.ITIMER_REAL, 0)


if __name__=='__main__':
    main()
