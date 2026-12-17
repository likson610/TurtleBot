import os
import re
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time

from wifi_msgs.msg import WiFiScan, WiFiNetwork

SYS_NET = '/sys/class/net'

ERR_PATTERNS = {
    'enobufs': re.compile(r'No buffer space available|\(-105\)'),
    'ebusy': re.compile(r'Device or resource busy|\(-16\)'),
    'enetdown': re.compile(r'Network is down|\(-100\)'),
    'nodev': re.compile(r'No such device|\(-19\)'),
    'eperm': re.compile(r'Operation not permitted|\(-1\)'),
}

def iface_driver(iface):
    link = os.path.join(SYS_NET, iface, 'device', 'driver')
    return os.path.basename(os.path.realpath(link)) if os.path.exists(link) else ''

def decode_iw_ssid(raw):
    try:
        data = re.sub(rb'\\x([0-9a-fA-F]{2})', lambda m: bytes([int(m.group(1), 16)]),
                      raw.encode('latin-1', errors='replace'))
        ssid = data.decode('utf-8', errors='replace')
    except Exception:
        ssid = raw
    return ssid.replace('\x00', '').strip()

def freq_to_channel(freq):
    if 2412 <= freq <= 2472:
        return int((freq - 2407) / 5)
    if freq == 2484:
        return 14
    if 5000 <= freq <= 5900:
        return int((freq - 5000) / 5)
    return 0

class WiFiScannerNode(Node):
    def __init__(self):
        super().__init__('wifi_scanner_node')

        self.declare_parameter('interface', '')
        self.declare_parameter('required_driver', 'ath9k_htc')
        self.declare_parameter('scan_frequencies', [2412, 2437, 2462])
        self.declare_parameter('frame_id', 'base_footprint')
        self.declare_parameter('scan_period', 1.0)
        self.declare_parameter('scan_timeout', 5.0)
        self.declare_parameter('stats_every', 30)
        self.declare_parameter('wait_for_map', True)
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('verbose', False)

        self.req_interface = self.get_parameter('interface').value.strip()
        self.required_driver = self.get_parameter('required_driver').value
        self.freqs = [int(f) for f in self.get_parameter('scan_frequencies').value]
        self.frame_id = self.get_parameter('frame_id').value
        self.scan_period = float(self.get_parameter('scan_period').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.stats_every = int(self.get_parameter('stats_every').value)
        self.wait_for_map = bool(self.get_parameter('wait_for_map').value)
        self.map_topic = self.get_parameter('map_topic').value
        self.verbose = bool(self.get_parameter('verbose').value)
        self.state = None

        self.publisher_ = self.create_publisher(WiFiScan, '/wifi/scan', 10)

        self.stats = {'ok': 0, 'enobufs': 0, 'ebusy': 0, 'enetdown': 0, 'eperm': 0, 'timeout': 0, 'other': 0}
        self.scan_durations = []
        self.backoff = 0.0
        self.active_iface = None
        self._stop = threading.Event()

        self._check_kernel_buffers()
        print(f"[START] wifi_scanner: required_driver={self.required_driver} "
              f"interface={self.req_interface or 'auto'} freqs={self.freqs} frame_id={self.frame_id}",
              flush=True)

        self.thread = threading.Thread(target=self._scan_loop, daemon=True)
        self.thread.start()

    def _check_kernel_buffers(self):
        try:
            with open('/proc/sys/net/core/rmem_default') as f:
                rmem = int(f.read())
            if rmem < 262144:
                print(f"[WARN] net.core.rmem_default={rmem} < 262144 - ryzyko ENOBUFS (-105). "
                      f"Uruchom na hoście: sudo ./host_setup.sh", flush=True)
        except OSError:
            pass

    def _resolve_iface(self):
        names = [self.req_interface] if self.req_interface else sorted(os.listdir(SYS_NET))
        for iface in names:
            if iface_driver(iface) == self.required_driver:
                return iface, f'interface={iface} driver={self.required_driver}'
        if self.req_interface:
            return None, (f'{self.req_interface}: sterownik {iface_driver(self.req_interface) or "brak"}, '
                          f'wymagany {self.required_driver}')
        return None, f'brak interfejsu ze sterownikiem {self.required_driver}'

    def _ensure_up(self, iface):
        try:
            with open(os.path.join(SYS_NET, iface, 'flags')) as f:
                flags = int(f.read(), 16)
            if not flags & 0x1:
                r = subprocess.run(['ip', 'link', 'set', iface, 'up'], capture_output=True,
                                   text=True, timeout=5)
                if r.returncode == 0:
                    print(f"[INFO] Podniesiono interfejs {iface}", flush=True)
                    time.sleep(1.0)
                else:
                    print(f"[INFO] {iface} jest wyłączony i nie mam uprawnień do `ip link set up` "
                          f"({r.stderr.strip()}). Uruchom sudo ./host_setup.sh (reguła udev).", flush=True)
        except Exception as ex:
            print(f"[WARN] Nie udało się sprawdzić/podnieść {iface}: {ex}", flush=True)

    def _set_state(self, state, text):
        if state != self.state:
            self.state = state
            print(f"[{state}] {text}", flush=True)

    def _mapping_active(self):
        try:
            return self.count_publishers(self.map_topic) > 0
        except Exception:
            return True

    def _scan_loop(self):
        while not self._stop.is_set() and rclpy.ok():
            try:
                self._scan_step()
            except Exception as ex:
                print(f"[WARN] Nieoczekiwany wyjątek w pętli skanera: {ex}", flush=True)
                self._stop.wait(5.0)

    def _scan_step(self):
        iface, desc = self._resolve_iface()
        if iface is None:
            self._set_state('NO_CARD', f"Brak karty zewnętrznej ({self.required_driver}): {desc}. " f"Skanowanie WiFi wyłączone - sprawdzam co 5 s.")
            self.active_iface = None
            self._stop.wait(5.0)
            return
        if iface != self.active_iface:
            print(f"[IFACE] Karta zewnętrzna: {desc}", flush=True)
            self.active_iface = iface
            self._ensure_up(iface)
        if self.wait_for_map and not self._mapping_active():
            self._set_state('WAIT_MAP', f"Karta gotowa, czekam na start mapowania " f"(brak wydawcy {self.map_topic}).")
            self._stop.wait(2.0)
            return
        self._set_state('SCANNING', f"Skanowanie WiFi na {iface} (kanały {self.freqs}).")
        t0 = time.monotonic()
        self._scan_once(iface)
        elapsed = time.monotonic() - t0
        self._stop.wait(max(0.0, self.scan_period - elapsed) + self.backoff)

    def _scan_once(self, iface):
        cmd = ['iw', 'dev', iface, 'scan', 'flush']
        if self.freqs:
            cmd += ['freq'] + [str(f) for f in self.freqs]

        t_start = self.get_clock().now()
        m_start = time.monotonic()
        try:
            result = subprocess.run(cmd, capture_output=True, text=True, errors='replace', timeout=self.scan_timeout)
        except subprocess.TimeoutExpired:
            self._register_error('timeout', f'iw scan przekroczył {self.scan_timeout}s')
            return
        except OSError as ex:
            self._register_error('other', f'nie można uruchomić iw: {ex}')
            return
        t_end = self.get_clock().now()
        duration = time.monotonic() - m_start

        if result.returncode != 0:
            stderr = (result.stderr or '').strip()
            kind = 'other'
            for name, pat in ERR_PATTERNS.items():
                if pat.search(stderr):
                    kind = name
                    break
            if not os.path.exists(os.path.join(SYS_NET, iface)) or kind == 'nodev':
                # Karta odłączona w trakcie skanu - to nie błąd, przejście do NO_CARD
                self.active_iface = None
                return
            if kind == 'enetdown':
                self._ensure_up(iface)
            if kind == 'eperm':
                self._register_error(kind, f"{stderr} - brak uprawnień do skanowania. " f"Uruchom: sudo ./host_setup.sh (setcap cap_net_admin na iw)")
                self.backoff = 30.0
                return
            self._register_error(kind, stderr)
            return

        networks = self._parse_iw_scan(result.stdout)
        mid_ns = t_start.nanoseconds + (t_end.nanoseconds - t_start.nanoseconds) // 2

        scan_msg = WiFiScan()
        scan_msg.header.stamp = Time(nanoseconds=mid_ns, clock_type=t_start.clock_type).to_msg()
        scan_msg.header.frame_id = self.frame_id
        scan_msg.networks = networks
        self.publisher_.publish(scan_msg)

        self.backoff = 0.0
        self.stats['ok'] += 1
        self.scan_durations.append(duration)
        best = max(networks, key=lambda n: n.rssi_dbm) if networks else None
        best_txt = f" | najsilniejsza: '{best.ssid}' {best.rssi_dbm:.0f} dBm" if best else ''
        if self.verbose:
            print(f"[SCAN] {len(networks)} stacji, skan {duration:.2f}s na {iface}{best_txt}", flush=True)
        if self.stats['ok'] % self.stats_every == 0:
            self._print_stats()

    def _register_error(self, kind, text):
        self.stats[kind] += 1
        self.backoff = min(4.0, max(0.5, self.backoff * 2))
        print(f"[WARN iw:{kind}] {text} -> ponowienie za {self.backoff:.1f}s", flush=True)

    def _print_stats(self):
        d = self.scan_durations[-self.stats_every:]
        avg = sum(d) / len(d) if d else 0.0
        errs = ' '.join(f'{k}={v}' for k, v in self.stats.items() if k != 'ok')
        print(f"[STATS] ok={self.stats['ok']} {errs} | śr. czas skanu {avg:.2f}s", flush=True)

    def _parse_iw_scan(self, raw_output):
        networks = []
        current_net = None

        for line in raw_output.splitlines():
            line = line.strip()

            bss_match = re.match(r'^BSS\s+([0-9a-fA-F:]{17})', line)
            if bss_match:
                if current_net:
                    networks.append(current_net)
                current_net = WiFiNetwork()
                current_net.bssid = bss_match.group(1).lower()
                current_net.ssid = ''
                current_net.rssi_dbm = -100.0
                current_net.frequency_mhz = 0.0
                current_net.channel = 0
                continue

            if not current_net:
                continue

            freq_match = re.match(r'^freq:\s+(\d+)', line)
            if freq_match:
                freq = int(freq_match.group(1))
                current_net.frequency_mhz = float(freq)
                current_net.channel = freq_to_channel(freq)
                continue

            signal_match = re.match(r'^signal:\s+([-\d.]+)\s*dBm', line)
            if signal_match:
                current_net.rssi_dbm = float(signal_match.group(1))
                continue

            ssid_match = re.match(r'^SSID:\s?(.*)$', line)
            if ssid_match and not current_net.ssid:
                current_net.ssid = decode_iw_ssid(ssid_match.group(1))

        if current_net:
            networks.append(current_net)

        return networks

    def destroy_node(self):
        self._stop.set()
        self._print_stats()
        return super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = WiFiScannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
