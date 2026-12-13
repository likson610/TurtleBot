import csv
import math
import os
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from rcl_interfaces.msg import SetParametersResult

import tf2_ros
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA, Float32

from wifi_msgs.msg import WiFiScan

from wifi_mapping import heatmap_core as core

CSV_NAME = 'wifi_measurements.csv'
CSV_FIELDS = ['scan_id', 'stamp', 'x', 'y', 'yaw', 'ssid', 'bssid',
              'channel', 'frequency_mhz', 'rssi_dbm']


class WiFiHeatmapNode(Node):
    def __init__(self):
        super().__init__('wifi_heatmap_node')

        # Parametry
        self.declare_parameter('target_ssid', '')
        self.declare_parameter('target_bssid', '')
        self.declare_parameter('resolution', 0.2)
        self.declare_parameter('min_rssi', -90.0)
        self.declare_parameter('max_rssi', -40.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', '')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('use_latest_tf_fallback', False)
        self.declare_parameter('max_tf_wait', 2.0)
        self.declare_parameter('mask_radius', 1.5)
        self.declare_parameter('mask_unknown_map', True)
        self.declare_parameter('min_points', 4)
        self.declare_parameter('publish_period', 3.0)
        self.declare_parameter('rbf_function', 'linear')
        self.declare_parameter('rbf_smooth', 0.5)
        self.declare_parameter('color_scale', 'auto')
        self.declare_parameter('color_min_span', 6.0)
        self.declare_parameter('max_points', 400)
        self.declare_parameter('dedup_distance', 0.25)
        self.declare_parameter('clip_to_measured', True)
        self.declare_parameter('log_dir', '~/wifi_results')
        self.declare_parameter('verbose', False)

        gp = lambda n: self.get_parameter(n).value
        self.target_ssid = gp('target_ssid')
        self.target_bssid = gp('target_bssid').lower()
        self.resolution = float(gp('resolution'))
        self.min_rssi = float(gp('min_rssi'))
        self.max_rssi = float(gp('max_rssi'))
        self.map_frame = gp('map_frame')
        self.base_frame = gp('base_frame')
        self.use_latest_fallback = bool(gp('use_latest_tf_fallback'))
        self.max_tf_wait = float(gp('max_tf_wait'))
        self.mask_radius = float(gp('mask_radius'))
        self.mask_unknown_map = bool(gp('mask_unknown_map'))
        self.min_points = int(gp('min_points'))
        self.rbf_function = gp('rbf_function')
        self.rbf_smooth = float(gp('rbf_smooth'))
        self.dedup = float(gp('dedup_distance'))
        self.clip_to_measured = bool(gp('clip_to_measured'))
        self.log_dir = os.path.expanduser(gp('log_dir')) if gp('log_dir') else ''
        self.max_points = int(gp('max_points'))
        self.color_scale = gp('color_scale')
        self.color_min_span = float(gp('color_min_span'))
        self.dirty = True
        self.verbose = bool(gp('verbose'))
        self.pose_ok = None
        self.publish_count = 0

        self.locked_bssid = None
        self.rec = {'scan_id': [], 'x': [], 'y': [], 'ssid': [], 'bssid': [], 'rssi': []}
        self.scan_counter = 0
        self._no_target_warned = False
        self.pending = []
        self.map_msg = None
        self.stats = {'scans': 0, 'tf_ok': 0, 'tf_fallback': 0, 'tf_drop': 0}

        self.csv_file = None
        self.csv_writer = None
        self.csv_path = None

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=True)

        map_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sub_scan = self.create_subscription(WiFiScan, '/wifi/scan', self.scan_callback, 10)
        self.sub_map = self.create_subscription(OccupancyGrid, gp('map_topic'), self.map_callback, map_qos)
        self.pub_grid = self.create_publisher(OccupancyGrid, '/wifi/heatmap', map_qos)
        self.pub_markers = self.create_publisher(MarkerArray, '/wifi/measurements', 1)
        self.pub_color = self.create_publisher(PointCloud2, '/wifi/heatmap_color', map_qos)
        self.pub_legend = self.create_publisher(MarkerArray, '/wifi/heatmap_legend', map_qos)
        self.pub_rssi = self.create_publisher(Float32, '/wifi/rssi', 10)
        self.add_on_set_parameters_callback(self.on_params)

        self.create_timer(0.2, self.process_pending)
        self.create_timer(float(gp('publish_period')), self.generate_heatmap)

        print(f"[START] wifi_heatmap: cel={self._target_desc()}, map_frame={self.map_frame}, "
              f"resolution={self.resolution}, "
              f"CSV={os.path.join(self.log_dir, CSV_NAME) if self.log_dir else 'wyłączony'}",
              flush=True)

    def _target_desc(self):
        if self.target_bssid:
            return f"BSSID={self.target_bssid}"
        if self.target_ssid:
            return f"SSID='{self.target_ssid}'"
        if self.locked_bssid:
            return f"BSSID={self.locked_bssid} (auto)"
        return 'najsilniejszy BSSID z pierwszego skanu'

    def _csv_row(self, row):
        if not self.log_dir:
            return
        try:
            if self.csv_writer is None:
                os.makedirs(self.log_dir, exist_ok=True)
                self.csv_path = os.path.join(self.log_dir, CSV_NAME)
                self.csv_file = open(self.csv_path, 'w', newline='', encoding='utf-8')   # nadpisuje poprzedni
                self.csv_writer = csv.writer(self.csv_file)
                self.csv_writer.writerow(CSV_FIELDS)
                print(f"[CSV] Zapis pomiarów do {self.csv_path} (poprzedni plik nadpisany)", flush=True)
            self.csv_writer.writerow(row)
        except OSError as ex:
            print(f"[WARN] Zapis CSV wyłączony ({ex}); heatmapa działa dalej", flush=True)
            self.log_dir = ''

    def _set_pose_ok(self, ok, detail=''):
        if ok == self.pose_ok:
            return
        self.pose_ok = ok
        if ok:
            print(f"[SLAM] Pozycja robota dostępna ({self.map_frame}->{self.base_frame}) - "
                  f"pomiary nanoszone na mapę", flush=True)
        else:
            print(f"[SLAM] Brak pozycji z SLAM ({self.map_frame}->{self.base_frame}) - skany pomijane "
                  f"do czasu startu mapowania. {detail}", flush=True)

    def on_params(self, params):
        changed = False
        for p in params:
            if p.name == 'target_ssid':
                self.target_ssid = p.value
                changed = True
            elif p.name == 'target_bssid':
                self.target_bssid = p.value.lower()
                changed = True
        if changed:
            self.dirty = True
            self._no_target_warned = False
            print(f"[TARGET] Zmiana celu: {self._target_desc()} - heatmapa przeliczona "
                  f"z zapisanych pomiarów", flush=True)
        return SetParametersResult(successful=True)

    def map_callback(self, msg: OccupancyGrid):
        first = self.map_msg is None
        self.map_msg = msg
        self.dirty = True
        if first:
            i = msg.info
            print(f"[MAP] Otrzymano /map {i.width}x{i.height} @ {i.resolution:.3f} m, "
                  f"origin=({i.origin.position.x:.2f}, {i.origin.position.y:.2f})", flush=True)

    def scan_callback(self, msg: WiFiScan):
        self.stats['scans'] += 1
        if not msg.networks:
            return
        if not self.base_frame:
            self.base_frame = msg.header.frame_id or 'base_footprint'
        stamp = Time.from_msg(msg.header.stamp, clock_type=self.get_clock().clock_type)
        nets = [(n.ssid, n.bssid.lower(), int(n.channel), float(n.frequency_mhz), float(n.rssi_dbm))
                for n in msg.networks]
        self.pending.append((stamp, nets, time.monotonic()))

    def process_pending(self):
        if not self.pending:
            return
        now_mono = time.monotonic()
        still = []
        for stamp, nets, recv_mono in self.pending:
            try:
                tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, stamp)
                self.stats['tf_ok'] += 1
                self._set_pose_ok(True)
                self._add_scan(tf, stamp, nets, 'TF@stamp')
                continue
            except tf2_ros.TransformException as ex:
                err = ex
            waited = now_mono - recv_mono
            if waited < self.max_tf_wait:
                still.append((stamp, nets, recv_mono))
                continue
            if self.use_latest_fallback:
                try:
                    tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
                    self.stats['tf_fallback'] += 1
                    self._add_scan(tf, stamp, nets, 'TF latest')
                    continue
                except tf2_ros.TransformException as ex2:
                    err = ex2
            self.stats['tf_drop'] += 1
            msg = str(err).splitlines()[0][:160]
            if not self.tf_buffer.can_transform(self.map_frame, self.base_frame, Time()):
                self._set_pose_ok(False, msg)
            elif self.verbose:
                print(f"[WARN TF] Odrzucono skan po {waited:.1f}s: {msg}", flush=True)
        self.pending = still

    def _add_scan(self, tf, stamp, nets, src):
        t = tf.transform
        x, y = t.translation.x, t.translation.y
        q = t.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.scan_counter += 1
        sid = self.scan_counter

        if not self.target_ssid and not self.target_bssid and self.locked_bssid is None:
            best = max(nets, key=lambda n: n[4])
            self.locked_bssid = best[1]
            print(f"[TARGET] Brak target_ssid/target_bssid - heatmapa dla '{best[0]}' "
                  f"({best[1]}, {best[4]:.0f} dBm)", flush=True)

        self.dirty = True
        for ssid, bssid, ch, freq, rssi in nets:
            self.rec['scan_id'].append(sid)
            self.rec['x'].append(x)
            self.rec['y'].append(y)
            self.rec['ssid'].append(ssid)
            self.rec['bssid'].append(bssid)
            self.rec['rssi'].append(rssi)
            self._csv_row([sid, f"{stamp.nanoseconds / 1e9:.3f}", f"{x:.3f}", f"{y:.3f}",
                           f"{yaw:.3f}", ssid, bssid, ch, f"{freq:.0f}", f"{rssi:.1f}"])
        if self.csv_file:
            try:
                self.csv_file.flush()
            except OSError:
                pass

        tr = [n[4] for n in nets if self._is_target(n[0], n[1])]
        if tr:
            self.pub_rssi.publish(Float32(data=float(max(tr))))
        tgt = f"cel {max(tr):.0f} dBm" if tr else "celu brak w skanie"
        if self.verbose:
            print(f"[MAP] Skan #{sid} ({src}): x={x:.2f} y={y:.2f} | sieci: {len(nets)}, {tgt}", flush=True)

    def _is_target(self, ssid, bssid):
        if self.target_bssid:
            return bssid == self.target_bssid
        if self.target_ssid:
            return ssid == self.target_ssid
        return bssid == self.locked_bssid

    def _map_info(self):
        if self.map_msg is None or self.map_msg.header.frame_id not in ('', self.map_frame):
            return None, None
        i = self.map_msg.info
        info = {'ox': i.origin.position.x, 'oy': i.origin.position.y, 'res': i.resolution,
                'width': i.width, 'height': i.height}
        grid = np.asarray(self.map_msg.data, dtype=np.int8).reshape(i.height, i.width)
        return info, grid

    def _warn_no_target(self):
        if self._no_target_warned or self.scan_counter < 5:
            return
        self._no_target_warned = True
        best = {}
        for ssid, rssi in zip(self.rec['ssid'], self.rec['rssi']):
            if ssid and (ssid not in best or rssi > best[ssid]):
                best[ssid] = rssi
        top = sorted(best.items(), key=lambda kv: -kv[1])[:8]
        lst = ', '.join(f"'{k}' ({v:.0f} dBm)" for k, v in top) or '(brak sieci z nazwą)'
        print(f"[TARGET] Cel {self._target_desc()} nie występuje w {self.scan_counter} skanach - "
              f"heatmapa pusta (pomiary wszystkich sieci dalej trafiają do CSV). Widoczne: {lst}. "
              f"Zmiana w locie: ros2 param set /wifi_heatmap_node target_ssid \"<SSID>\"", flush=True)

    def generate_heatmap(self):
        if not self.rec['rssi'] or not self.dirty:
            return
        self.dirty = False
        info, grid = self._map_info()

        keep = core.select_target(self.rec['scan_id'], self.rec['ssid'], self.rec['bssid'], self.rec['rssi'], self.target_ssid, self.target_bssid or self.locked_bssid or '')
        if not keep.any():
            self._warn_no_target()
            return
        xs = np.asarray(self.rec['x'])[keep]
        ys = np.asarray(self.rec['y'])[keep]
        rs = np.asarray(self.rec['rssi'])[keep]
        xs, ys, rs, cell = core.limit_points(xs, ys, rs, self.dedup, self.max_points)
        if len(xs) < self.min_points:
            return

        try:
            data, (x0, y0, res, width, height), n_valid, dbm = core.compute_heatmap(
                xs, ys, rs, resolution=self.resolution, min_rssi=self.min_rssi,
                max_rssi=self.max_rssi, mask_radius=self.mask_radius, map_info=info,
                map_grid=grid, mask_unknown_map=self.mask_unknown_map,
                rbf_function=self.rbf_function, rbf_smooth=self.rbf_smooth,
                clip_to_measured=self.clip_to_measured)
        except Exception as e:
            print(f"[ERROR RBF] Błąd interpolacji: {e}", flush=True)
            return

        grid_msg = OccupancyGrid()
        grid_msg.header.stamp = self.get_clock().now().to_msg()
        grid_msg.header.frame_id = self.map_frame
        grid_msg.info.map_load_time = grid_msg.header.stamp
        grid_msg.info.resolution = float(res)
        grid_msg.info.width = width
        grid_msg.info.height = height
        grid_msg.info.origin.position.x = float(x0)
        grid_msg.info.origin.position.y = float(y0)
        grid_msg.info.origin.orientation.w = 1.0
        grid_msg.data = data.tolist()
        self.pub_grid.publish(grid_msg)
        self._publish_markers(xs, ys, rs)
        self._publish_color(dbm, x0, y0, res, width, height, rs)

        self.publish_count += 1
        if not self.verbose and self.publish_count % 10 != 1:
            return
        s = self.stats
        n_nets = len(set(self.rec['bssid']))
        print(f"[HEATMAP] cel={self._target_desc()} {width}x{height} @ {res:.2f} m, punktów={len(xs)}, "
              f"komórek={n_valid}, RSSI {rs.min():.0f}..{rs.max():.0f} dBm | zapisane: "
              f"{len(self.rec['rssi'])} pomiarów, {n_nets} BSSID | skany={s['scans']} "
              f"tf_ok={s['tf_ok']} fallback={s['tf_fallback']} drop={s['tf_drop']}", flush=True)

    def _publish_color(self, dbm, x0, y0, res, width, height, rs):
        lo, hi = core.color_range(rs, self.color_scale, self.min_rssi, self.max_rssi, self.color_min_span)
        stamp = self.get_clock().now().to_msg()
        idx = np.flatnonzero(np.isfinite(dbm))
        px = x0 + (idx % width + 0.5) * res
        py = y0 + (idx // width + 0.5) * res
        rgb = core.heat_colors((dbm[idx] - lo) / (hi - lo))

        bar_x = x0 + width * res + 2 * res
        bar_h = max(2.0, min(height * res, 6.0))
        n = max(2, int(round(bar_h / res)))
        bar_y0 = y0 + (height * res - n * res) / 2
        by = bar_y0 + (np.arange(n) + 0.5) * res
        bar_rgb = core.heat_colors((np.arange(n) + 0.5) / n)
        px = np.concatenate([px, np.full(n, bar_x), np.full(n, bar_x + res)])
        py = np.concatenate([py, by, by])
        rgb = np.concatenate([rgb, bar_rgb, bar_rgb])

        cloud = np.zeros(len(px), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
        cloud['x'], cloud['y'], cloud['z'] = px, py, 0.02
        c8 = np.clip(np.rint(rgb * 255), 0, 255).astype(np.uint32)
        cloud['rgb'] = (c8[:, 0] << 16) | (c8[:, 1] << 8) | c8[:, 2]
        msg = PointCloud2()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = stamp
        msg.height, msg.width = 1, len(cloud)
        msg.fields = [PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                      PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                      PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                      PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1)]
        msg.is_bigendian = False
        msg.point_step, msg.row_step = 16, 16 * len(cloud)
        msg.is_dense = True
        msg.data = cloud.tobytes()
        self.pub_color.publish(msg)

        texts = []
        for mid, (y, txt) in enumerate([(bar_y0 - 0.2, f'{lo:.0f} dBm'),
                                        (bar_y0 + n * res + 0.2, f'{hi:.0f} dBm'),
                                        (bar_y0 + n * res + 0.5, self._target_desc())]):
            t = Marker()
            t.header.frame_id = self.map_frame
            t.header.stamp = stamp
            t.ns, t.id = 'wifi_heatmap_legend', mid
            t.type, t.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            t.pose.position.x, t.pose.position.y, t.pose.position.z = bar_x + res / 2, y, 0.1
            t.pose.orientation.w = 1.0
            t.scale.z = 0.2
            t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            t.text = txt
            texts.append(t)
        self.pub_legend.publish(MarkerArray(markers=texts))

    def _publish_markers(self, xs, ys, rssis):
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'wifi_measurements'
        m.id = 0
        m.type = Marker.SPHERE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.07
        m.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.9)   # białe kropki - miejsca pomiarów
        for x, y in zip(xs, ys):
            m.points.append(Point(x=float(x), y=float(y), z=0.05))
        self.pub_markers.publish(MarkerArray(markers=[m]))

    def destroy_node(self):
        if self.csv_file:
            self.csv_file.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WiFiHeatmapNode()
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
