"""Join the laptop to the CDH bridge's Wi-Fi network using the values in cdh_bridge/secrets.h.

Works on Linux (NetworkManager / nmcli: Ubuntu, Arch, ...), macOS (networksetup) and Windows
(netsh). Standard library only.

    python connect_board.py                 # connect
    python connect_board.py disconnect      # leave the board's network
    python connect_board.py --dry-run       # show what would run, change nothing

By default the laptop gets the static address 192.168.4.2/24 on Linux (NetworkManager's DHCP
negotiation with the ESP32 was unreliable) and DHCP on macOS/Windows. Override with --static or
--dhcp. Note: while joined, the laptop loses internet over that Wi-Fi adapter.

Security note: nmcli and networksetup take the passphrase as a command-line argument, so it is
briefly visible to other local users in the process list. Fine for a bench setup.
"""

import argparse
import os
import platform
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from typing import List, Optional, Tuple
from xml.sax.saxutils import escape

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_SECRETS = os.path.join(HERE, "cdh_bridge", "secrets.h")
SKETCH = os.path.join(HERE, "cdh_bridge", "cdh_bridge.ino")

PROFILE_NAME = "cdh-bridge"
BOARD_IP = "192.168.4.1"
BOARD_PORT = 5000
LAPTOP_IP = "192.168.4.2"
NETMASK = "255.255.255.0"
PREFIX = 24


# ---- Reading the configuration ----------------------------------------------------------------

def _unescape(s: str) -> str:
    return re.sub(r"\\(.)", r"\1", s)


def _define_string(text: str, name: str) -> Optional[str]:
    m = re.search(r'^\s*#define\s+' + name + r'\s+"((?:[^"\\]|\\.)*)"', text, re.MULTILINE)
    return _unescape(m.group(1)) if m else None


def read_secrets(path: str) -> Tuple[str, str]:
    """Return (ssid, passphrase) parsed from a secrets.h file."""
    try:
        with open(path) as f:
            text = f.read()
    except FileNotFoundError:
        sys.exit(f"error: {path} not found. Copy secrets.h.example to secrets.h and fill it in.")
    ssid = _define_string(text, "WIFI_SSID")
    password = _define_string(text, "WIFI_PASS")
    if not ssid or not password:
        sys.exit(f"error: could not find WIFI_SSID / WIFI_PASS in {path}")
    if len(password) < 8:
        sys.exit("error: WPA2 passphrase must be at least 8 characters")
    return ssid, password


def read_hidden(sketch_path: str) -> bool:
    """Whether the sketch hides the SSID (#define HIDE_SSID 1)."""
    try:
        with open(sketch_path) as f:
            m = re.search(r"^\s*#define\s+HIDE_SSID\s+(\d+)", f.read(), re.MULTILINE)
    except FileNotFoundError:
        return False
    return bool(m and int(m.group(1)) != 0)


# ---- Command runner ---------------------------------------------------------------------------

class Runner:
    def __init__(self, dry_run: bool, secret: str):
        self.dry_run = dry_run
        self.secret = secret

    def _show(self, cmd: List[str]) -> str:
        return " ".join(f'"{c}"' if " " in c else c for c in cmd).replace(self.secret, "********")

    def run(self, cmd: List[str], check: bool = True) -> subprocess.CompletedProcess:
        print("+", self._show(cmd))
        if self.dry_run:
            return subprocess.CompletedProcess(cmd, 0, "", "")
        result = subprocess.run(cmd, capture_output=True, text=True)
        if check and result.returncode != 0:
            msg = (result.stderr or result.stdout).strip().replace(self.secret, "********")
            sys.exit(f"error: command failed ({result.returncode}): {msg}")
        return result


def need(tool: str) -> None:
    if shutil.which(tool) is None:
        sys.exit(f"error: '{tool}' not found. This script needs it on this OS.")


# ---- Linux (NetworkManager) -------------------------------------------------------------------

def linux_connect(r: Runner, ssid: str, password: str, hidden: bool, static: bool) -> None:
    need("nmcli")
    r.run(["nmcli", "connection", "delete", PROFILE_NAME], check=False)   # replace old profile
    cmd = ["nmcli", "connection", "add", "type", "wifi", "ifname", "*",
           "con-name", PROFILE_NAME, "ssid", ssid,
           "wifi-sec.key-mgmt", "wpa-psk", "wifi-sec.psk", password,
           "802-11-wireless.hidden", "yes" if hidden else "no",
           "ipv6.method", "disabled"]
    if static:
        cmd += ["ipv4.method", "manual", "ipv4.addresses", f"{LAPTOP_IP}/{PREFIX}"]
        # no gateway: the board has no internet and must not become the default route
    r.run(cmd)
    if not hidden:
        r.run(["nmcli", "device", "wifi", "rescan"], check=False)   # make sure the AP is seen
        time.sleep(0 if r.dry_run else 3)
    r.run(["nmcli", "connection", "up", PROFILE_NAME])


def linux_disconnect(r: Runner) -> None:
    need("nmcli")
    r.run(["nmcli", "connection", "down", PROFILE_NAME], check=False)


# ---- macOS ------------------------------------------------------------------------------------

def macos_wifi_port(r: Runner) -> Tuple[str, str]:
    """Return (hardware port name, device) for Wi-Fi, e.g. ('Wi-Fi', 'en0')."""
    if r.dry_run:
        return "Wi-Fi", "en0"
    out = subprocess.run(["networksetup", "-listallhardwareports"],
                         capture_output=True, text=True).stdout
    m = re.search(r"Hardware Port:\s*(Wi-Fi|AirPort)\s*\nDevice:\s*(\S+)", out)
    if not m:
        sys.exit("error: could not find a Wi-Fi interface (networksetup -listallhardwareports)")
    return m.group(1), m.group(2)


def macos_connect(r: Runner, ssid: str, password: str, hidden: bool, static: bool) -> None:
    need("networksetup")
    port, dev = macos_wifi_port(r)
    r.run(["networksetup", "-setairportpower", dev, "on"], check=False)
    # networksetup exits 0 even on failure; it reports problems on stdout, so check the text.
    result = r.run(["networksetup", "-setairportnetwork", dev, ssid, password], check=False)
    text = (result.stdout + result.stderr).strip()
    if text and not r.dry_run:
        sys.exit("error: " + text.replace(password, "********"))
    if static:
        r.run(["networksetup", "-setmanual", port, LAPTOP_IP, NETMASK])
    else:
        r.run(["networksetup", "-setdhcp", port])


def macos_disconnect(r: Runner) -> None:
    need("networksetup")
    port, dev = macos_wifi_port(r)
    r.run(["networksetup", "-setdhcp", port], check=False)   # undo any static address
    r.run(["networksetup", "-setairportpower", dev, "off"], check=False)
    r.run(["networksetup", "-setairportpower", dev, "on"], check=False)


# ---- Windows ----------------------------------------------------------------------------------

WINDOWS_PROFILE_XML = """<?xml version="1.0"?>
<WLANProfile xmlns="http://www.microsoft.com/networking/WLAN/profile/v1">
  <name>{name}</name>
  <SSIDConfig>
    <SSID><name>{ssid}</name></SSID>
    <nonBroadcast>{hidden}</nonBroadcast>
  </SSIDConfig>
  <connectionType>ESS</connectionType>
  <connectionMode>auto</connectionMode>
  <MSM>
    <security>
      <authEncryption>
        <authentication>WPA2PSK</authentication>
        <encryption>AES</encryption>
        <useOneX>false</useOneX>
      </authEncryption>
      <sharedKey>
        <keyType>passPhrase</keyType>
        <protected>false</protected>
        <keyMaterial>{password}</keyMaterial>
      </sharedKey>
    </security>
  </MSM>
</WLANProfile>
"""


def windows_profile_xml(ssid: str, password: str, hidden: bool) -> str:
    return WINDOWS_PROFILE_XML.format(
        name=escape(PROFILE_NAME), ssid=escape(ssid), password=escape(password),
        hidden="true" if hidden else "false")


def windows_interface(r: Runner) -> str:
    if r.dry_run:
        return "Wi-Fi"
    out = subprocess.run(["netsh", "wlan", "show", "interfaces"],
                         capture_output=True, text=True).stdout
    m = re.search(r"^\s*Name\s*:\s*(.+?)\s*$", out, re.MULTILINE)
    return m.group(1) if m else "Wi-Fi"


def windows_connect(r: Runner, ssid: str, password: str, hidden: bool, static: bool) -> None:
    need("netsh")
    xml = windows_profile_xml(ssid, password, hidden)
    fd, path = tempfile.mkstemp(suffix=".xml")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(xml)
        r.run(["netsh", "wlan", "add", "profile", f"filename={path}", "user=current"])
    finally:
        os.remove(path)   # the file holds the passphrase in plain text
    r.run(["netsh", "wlan", "connect", f"name={PROFILE_NAME}", f"ssid={ssid}"])
    iface = windows_interface(r)
    if static:
        print("note: setting a static IP on Windows needs an administrator terminal")
        r.run(["netsh", "interface", "ip", "set", "address", f"name={iface}", "static",
               LAPTOP_IP, NETMASK])
    else:
        r.run(["netsh", "interface", "ip", "set", "address", f"name={iface}", "dhcp"], check=False)


def windows_disconnect(r: Runner) -> None:
    need("netsh")
    r.run(["netsh", "wlan", "disconnect"], check=False)
    r.run(["netsh", "wlan", "delete", "profile", f"name={PROFILE_NAME}"], check=False)


# ---- Verification and CLI ---------------------------------------------------------------------

def wait_for_bridge(timeout_s: float = 20.0) -> bool:
    """Retry a TCP connect to the bridge until it answers or the time runs out."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            with socket.create_connection((BOARD_IP, BOARD_PORT), timeout=2.0):
                return True
        except OSError:
            time.sleep(1.0)
    return False


def detect_os() -> str:
    system = platform.system()
    if system == "Linux":
        return "linux"
    if system == "Darwin":
        return "macos"
    if system == "Windows":
        return "windows"
    sys.exit(f"error: unsupported OS: {system}")


def main() -> None:
    ap = argparse.ArgumentParser(description="Join the CDH bridge Wi-Fi network")
    ap.add_argument("action", nargs="?", choices=["connect", "disconnect"], default="connect")
    ap.add_argument("--secrets", default=DEFAULT_SECRETS, help="path to secrets.h")
    ap.add_argument("--hidden", action="store_true", default=None,
                    help="treat the SSID as hidden (default: read HIDE_SSID from the sketch)")
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--static", action="store_true", help=f"use static {LAPTOP_IP}/{PREFIX}")
    group.add_argument("--dhcp", action="store_true", help="use DHCP")
    ap.add_argument("--dry-run", action="store_true", help="print commands, change nothing")
    ap.add_argument("--no-verify", action="store_true", help="skip the TCP reachability check")
    args = ap.parse_args()

    os_name = detect_os()
    ssid, password = read_secrets(args.secrets)
    hidden = args.hidden if args.hidden is not None else read_hidden(SKETCH)
    static = args.static or (os_name == "linux" and not args.dhcp)
    r = Runner(args.dry_run, password)

    if args.action == "disconnect":
        {"linux": linux_disconnect, "macos": macos_disconnect,
         "windows": windows_disconnect}[os_name](r)
        print("disconnected")
        return

    print(f"Joining '{ssid}' on {os_name} (hidden={hidden}, "
          f"{'static ' + LAPTOP_IP if static else 'DHCP'})")
    {"linux": linux_connect, "macos": macos_connect,
     "windows": windows_connect}[os_name](r, ssid, password, hidden, static)

    if args.dry_run or args.no_verify:
        return
    print(f"Waiting for the bridge at {BOARD_IP}:{BOARD_PORT} ...")
    if wait_for_bridge():
        print("Connected. The bridge is reachable.")
    else:
        sys.exit("Joined Wi-Fi, but the bridge did not answer on "
                 f"{BOARD_IP}:{BOARD_PORT}. Is the cdh_bridge sketch running?")


if __name__ == "__main__":
    main()
