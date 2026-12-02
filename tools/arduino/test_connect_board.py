"""Tests for connect_board: parsing and per-OS command construction (dry run, no network)."""

import contextlib
import io
import os
import tempfile
import unittest
import xml.etree.ElementTree as ET
from unittest import mock

import connect_board as cb

PASS = 'p@ss"word\\1&<x>'   # quote, backslash and XML-special characters on purpose


def dry(fn, *args):
    """Run a connect/disconnect function in dry-run mode and return the printed commands."""
    runner = cb.Runner(True, PASS)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf), mock.patch("shutil.which", return_value="/bin/x"):
        fn(runner, *args)
    return buf.getvalue()


class TestSecrets(unittest.TestCase):
    def _write(self, text):
        fd, path = tempfile.mkstemp(suffix=".h")
        with os.fdopen(fd, "w") as f:
            f.write(text)
        self.addCleanup(os.remove, path)
        return path

    def test_parse(self):
        path = self._write('#define WIFI_SSID "MY-SSID"\n#define WIFI_PASS "longpassphrase1"\n')
        self.assertEqual(cb.read_secrets(path), ("MY-SSID", "longpassphrase1"))

    def test_escaped_characters(self):
        path = self._write('#define WIFI_SSID "a b"\n#define WIFI_PASS "p@ss\\"word\\\\1"\n')
        self.assertEqual(cb.read_secrets(path), ("a b", 'p@ss"word\\1'))

    def test_commented_out_define_ignored(self):
        path = self._write('// #define WIFI_SSID "old"\n#define WIFI_SSID "new"\n'
                           '#define WIFI_PASS "longpassphrase1"\n')
        self.assertEqual(cb.read_secrets(path)[0], "new")

    def test_missing_file_exits(self):
        with self.assertRaises(SystemExit):
            cb.read_secrets("/nonexistent/secrets.h")

    def test_short_passphrase_exits(self):
        path = self._write('#define WIFI_SSID "x"\n#define WIFI_PASS "short"\n')
        with self.assertRaises(SystemExit):
            cb.read_secrets(path)

    def test_missing_value_exits(self):
        path = self._write('#define WIFI_SSID "x"\n')
        with self.assertRaises(SystemExit):
            cb.read_secrets(path)

    def test_hidden_flag(self):
        for text, expected in [("#define HIDE_SSID 1\n", True), ("#define HIDE_SSID 0\n", False),
                               ("// no define\n", False)]:
            path = self._write(text)
            self.assertEqual(cb.read_hidden(path), expected)
        self.assertFalse(cb.read_hidden("/nonexistent.ino"))

    def test_real_sketch_has_hide_flag(self):
        # The default sketch must keep a parseable HIDE_SSID define.
        self.assertFalse(cb.read_hidden(cb.SKETCH))


class TestLinux(unittest.TestCase):
    def test_static_visible(self):
        out = dry(cb.linux_connect, "SSID", PASS, False, True)
        self.assertIn("ipv4.method manual", out)
        self.assertIn("192.168.4.2/24", out)
        self.assertIn("802-11-wireless.hidden no", out)
        self.assertIn("connection up cdh-bridge", out)
        self.assertNotIn("ipv4.gateway", out)

    def test_hidden_dhcp(self):
        out = dry(cb.linux_connect, "SSID", PASS, True, False)
        self.assertIn("802-11-wireless.hidden yes", out)
        self.assertNotIn("ipv4.method manual", out)
        self.assertNotIn("rescan", out)   # a hidden SSID is not found by scanning

    def test_passphrase_masked(self):
        out = dry(cb.linux_connect, "SSID", PASS, False, True)
        self.assertNotIn(PASS, out)
        self.assertIn("********", out)


class TestMacos(unittest.TestCase):
    def test_connect_dhcp(self):
        out = dry(cb.macos_connect, "SSID", PASS, False, False)
        self.assertIn("-setairportnetwork en0 SSID", out)
        self.assertIn("-setdhcp Wi-Fi", out)
        self.assertNotIn(PASS, out)

    def test_connect_static(self):
        out = dry(cb.macos_connect, "SSID", PASS, False, True)
        self.assertIn("-setmanual Wi-Fi 192.168.4.2 255.255.255.0", out)


class TestWindows(unittest.TestCase):
    def test_profile_xml_is_valid_and_escaped(self):
        xml = cb.windows_profile_xml("A&B", PASS, True)
        root = ET.fromstring(xml)   # raises if escaping is wrong
        ns = {"w": "http://www.microsoft.com/networking/WLAN/profile/v1"}
        self.assertEqual(root.find("w:SSIDConfig/w:SSID/w:name", ns).text, "A&B")
        self.assertEqual(root.find("w:SSIDConfig/w:nonBroadcast", ns).text, "true")
        key = root.find(".//w:sharedKey/w:keyMaterial", ns).text
        self.assertEqual(key, PASS)

    def test_connect_commands(self):
        out = dry(cb.windows_connect, "SSID", PASS, False, False)
        self.assertIn("netsh wlan add profile", out)
        self.assertIn("netsh wlan connect name=cdh-bridge ssid=SSID", out)
        self.assertIn("dhcp", out)

    def test_temp_profile_file_removed(self):
        created = []
        real = tempfile.mkstemp

        def tracking(*a, **kw):
            fd, path = real(*a, **kw)
            created.append(path)
            return fd, path

        with mock.patch("tempfile.mkstemp", tracking):
            dry(cb.windows_connect, "SSID", PASS, False, False)
        self.assertEqual(len(created), 1)
        self.assertFalse(os.path.exists(created[0]))


if __name__ == "__main__":
    unittest.main()
