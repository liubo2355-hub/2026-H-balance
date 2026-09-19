"""Local read-only serial telemetry monitor. No web/CDN dependencies."""
from __future__ import annotations

import argparse
import csv
from collections import deque
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
from pathlib import Path
import re
import threading
import time
from urllib.parse import urlparse, parse_qs
import uuid
import webbrowser

import serial
from serial.tools import list_ports
from diagnostic import decode_diagnostic, DIAG_FIELDS

ROOT = Path(__file__).resolve().parent
FIELDS = "angle target_angle ball_pos ball_vel ball_target confidence active motor_busy ctrl_target pos_err p_out i_out d_out pid_raw pid_out ff_out pre_out angle_raw angle_err kp_used ki_used kd_used kff_used kff2_used motor_dir motor_freq mode phase pid_valid new_data rx_timeout saturated vision_status profile_velocity profile_reference stopping_distance braking settled stuck_active stuck_elapsed_ms stuck_range_mm t_ms ctrl_dt ctrl_max data_age task_stable_ms task_elapsed_ms tracking_error tracking_max_error tracking_target_velocity tracking_samples tracking_violations bias_deg cycle_mean_error bias_cycles bias_blocked".split()
LEGACY_FIELD_COUNT = 52
BAUDS = [9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600]
MAX_IMPORT = 20 * 1024 * 1024


class FrameParser:
    """Recognizes ';', CR or LF; handles arbitrary serial chunk boundaries."""
    def __init__(self):
        self.buffer = bytearray()
        self.discarding = False

    def feed(self, data):
        frames, bad = [], 0
        for byte in data:
            if byte in (10, 13, 59):
                if self.discarding:
                    self.discarding = False
                elif self.buffer:
                    try:
                        line = self.buffer.decode("utf-8-sig").strip()
                        if line.startswith('D3,'):
                            frames.append((line, decode_diagnostic(line)))
                            self.buffer.clear()
                            continue
                        if line:
                            parts = [x.strip() for x in line.split(',')]
                            if len(parts) not in (LEGACY_FIELD_COUNT, len(FIELDS)):
                                raise ValueError('Unexpected telemetry field count')
                            values = [float(x) for x in parts[:LEGACY_FIELD_COUNT]]
                            tail = parts[LEGACY_FIELD_COUNT:]
                            # Missing new channels in old logs remain null/blank, not measured zero.
                            if tail and any(tail):
                                extension = [float(x) for x in tail]
                                if not all(math.isfinite(x) for x in extension):
                                    raise ValueError('Nonfinite bias telemetry')
                            else:
                                extension = [None] * (len(FIELDS) - LEGACY_FIELD_COUNT)
                            if not all(math.isfinite(x) for x in values):
                                raise ValueError('Nonfinite telemetry')
                            values.extend(extension)
                            frames.append((line, values))
                    except (ValueError, UnicodeDecodeError):
                        bad += 1
                self.buffer.clear()
            elif not self.discarding:
                self.buffer.append(byte)
                if len(self.buffer) > 16384:
                    self.buffer.clear()
                    self.discarding = True
                    bad += 1
        return frames, bad


class Monitor:
    def __init__(self, recordings=ROOT / 'recordings'):
        self.recordings = Path(recordings)
        self.lock = threading.RLock()
        self.operation = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = None
        self.port = None
        self.csv_file = self.raw_file = self.diag_file = None
        self.session = None
        self.rows = deque(maxlen=20000)
        self.state = 'idle'
        self.error = ''
        self.reset_stats()

    def reset_stats(self):
        self.count = self.invalid = self.byte_count = 0
        self.errors = self.sum_abs = self.sum_sq = self.peak = 0
        self.exceed10 = self.exceed15 = 0
        self.controller_samples = self.controller_violations = 0
        self.last_counters = None
        self.last_tick = None
        self.elapsed = 0.0
        self.resets = 0
        self.latest_received = None
        self.diag_count = self.diag_missing = 0
        self.diag_recent = deque(maxlen=100)
        self.diag_last = None

    def new_session(self, source, label):
        self.close_files()
        self.recordings.mkdir(parents=True, exist_ok=True)
        ident = datetime.now().strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:6]
        self.session = dict(id=ident, source=source, label=label,
                            started=datetime.now().astimezone().isoformat(timespec='seconds'))
        self.csv_path = self.recordings / (ident + '.csv')
        self.raw_path = self.recordings / (ident + '.txt')
        self.diag_path = self.recordings / (ident + '_diagnostic.csv')
        self.csv_file = self.csv_path.open('w', encoding='utf-8-sig', newline='')
        self.raw_file = self.raw_path.open('w', encoding='utf-8', newline='')
        self.diag_file = self.diag_path.open('w', encoding='utf-8-sig', newline='')
        self.diag_writer = csv.writer(self.diag_file)
        self.diag_writer.writerow(['received_at','diagnostic_index',*DIAG_FIELDS,'wire_frame'])
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(['received_at', 'sample_index', 'plot_time_s', *FIELDS])
        (self.recordings / (ident + '.json')).write_text(json.dumps(self.session, ensure_ascii=False, indent=2), encoding='utf-8')
        self.rows.clear()
        self.reset_stats()
        self.error = ''

    def close_files(self):
        for f in (self.csv_file, self.raw_file, self.diag_file):
            if f:
                f.close()
        self.csv_file = self.raw_file = self.diag_file = None

    def append(self, raw, v):
        if isinstance(v, dict):
            self.append_diagnostic(raw, v)
            return
        tick = v[41]
        if self.last_tick is not None:
            delta = tick - self.last_tick
            if delta < 0 and self.last_tick > 0xf0000000 and tick < 0x10000000:
                delta += 2**32
            if delta < 0:
                self.resets += 1
                delta = .1 * 1000
            self.elapsed += delta / 1000
        self.last_tick = tick
        self.count += 1
        now = datetime.now(timezone.utc).isoformat(timespec='milliseconds')
        row = dict(seq=self.count, t=self.elapsed, v=v)
        self.rows.append(row)
        self.latest_received = time.monotonic()
        self.writer.writerow([now, self.count, f'{self.elapsed:.6f}', *v])
        self.raw_file.write(raw + ';\n')
        good = bool(v[6] and v[28] and not v[30])
        if v[26] == 5:
            counters = (v[46], v[50], v[51])
            if self.last_counters is not None:
                old = self.last_counters
                time_forward = counters[0] >= old[0] or (old[0] > 0xf0000000 and counters[0] < 0x10000000)
                if time_forward and counters[1] >= old[1] and counters[2] >= old[2]:
                    dn, dv = counters[1]-old[1], counters[2]-old[2]
                    if 0 <= dv <= dn:
                        self.controller_samples += dn
                        self.controller_violations += dv
                good = good and counters[1] != old[1]
            self.last_counters = counters
            good = good and v[27] == 1
            err = v[47]
        else:
            self.last_counters = None
            err = v[8] - v[2]
        if good:
            self.errors += 1
            self.sum_abs += abs(err)
            self.sum_sq += err * err
            self.peak = max(self.peak, abs(err))
            self.exceed10 += abs(err) > 10
            self.exceed15 += abs(err) > 15

    def append_diagnostic(self, raw, values):
        previous = self.diag_last
        if previous:
            # Derive task start in MCU time, including uint32 wrap. Distinct
            # starts/reboots must not be counted as a giant missing interval.
            start = (values['receive_ms']-values['task_elapsed_ms']) & 0xffffffff
            old_start = (previous['receive_ms']-previous['task_elapsed_ms']) & 0xffffffff
            if start == old_start and values['tracking_samples'] > previous['tracking_samples']:
                self.diag_missing += values['tracking_samples']-previous['tracking_samples']-1
            else:
                self.diag_recent.clear()
        self.diag_count += 1
        self.diag_last = values
        self.diag_recent.append(values['capture_ms'])
        now = datetime.now(timezone.utc).isoformat(timespec='milliseconds')
        self.diag_writer.writerow([now,self.diag_count,*[values[k] for k in DIAG_FIELDS],raw])
        self.raw_file.write(raw+';\n')

    def ingest(self, data, parser):
        frames, bad = parser.feed(data)
        with self.lock:
            self.invalid += bad
            self.byte_count += len(data)
            for raw, values in frames:
                self.append(raw, values)
            if frames:
                self.csv_file.flush()
                self.raw_file.flush()
                self.diag_file.flush()

    def status(self):
        with self.lock:
            n = self.errors
            span = ((self.diag_recent[-1]-self.diag_recent[0]) & 0xffffffff) if len(self.diag_recent)>1 else 0
            diag_rate = (len(self.diag_recent)-1)*1000/span if span else None
            return dict(state=self.state, error=self.error, session=self.session,
                        diagnostic=dict(count=self.diag_count, missing=self.diag_missing,
                                        rate_hz=diag_rate, latest=self.diag_last),
                        count=self.count, invalid=self.invalid, bytes=self.byte_count,
                        resets=self.resets, duration=self.elapsed,
                        age=None if self.latest_received is None else time.monotonic()-self.latest_received,
                        latest=self.rows[-1] if self.rows else None,
                        stats=dict(n=n, mae=self.sum_abs/n if n else None,
                                   rmse=math.sqrt(self.sum_sq/n) if n else None,
                                   peak=self.peak if n else None,
                                   over10=self.exceed10/n if n else None,
                                   over15=self.exceed15/n if n else None,
                                   controller_n=self.controller_samples,
                                   controller_over15=self.controller_violations/self.controller_samples if self.controller_samples else None))

    def stop(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join(3)
            if self.thread.is_alive():
                raise RuntimeError('串口线程仍在退出，请稍后重试')
        with self.lock:
            if self.port:
                self.port.close()
                self.port = None
            self.thread = None
            if self.state != 'error':
                self.state = 'stopped' if self.session else 'idle'
            self.close_files()

    def connect(self, name, baud):
        available = {p.device for p in list_ports.comports()}
        if name not in available:
            raise ValueError('串口不存在，请刷新列表后选择')
        if baud not in BAUDS:
            raise ValueError('不支持的波特率')
        self.stop()
        # Do not write to the device or deliberately pulse DTR/RTS.
        port = serial.Serial(port=None, baudrate=baud, timeout=.2, write_timeout=.2)
        try:
            port.dtr = False
            port.rts = False
            port.port = name
            port.open()
            with self.lock:
                self.new_session('serial', f'{name} · {baud} baud')
                self.port = port
                self.state = 'connected'
        except Exception:
            port.close()
            raise
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.read_serial, daemon=True)
        self.thread.start()

    def read_serial(self):
        parser = FrameParser()
        try:
            while not self.stop_event.is_set():
                chunk = self.port.read(max(1, min(self.port.in_waiting, 8192)))
                if chunk:
                    self.ingest(chunk, parser)
        except Exception as exc:
            with self.lock:
                self.state, self.error = 'error', f'串口读取中断：{exc}'
        finally:
            with self.lock:
                if self.port:
                    self.port.close()
                self.close_files()

    def demo(self):
        self.stop()
        with self.lock:
            self.new_session('demo', '演示数据 · 非硬件实测')
            self.state = 'demo'
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.run_demo, daemon=True)
        self.thread.start()

    def run_demo(self):
        started = time.monotonic()
        i = 0
        peak = 0
        violations = 0
        try:
            while not self.stop_event.is_set():
                t = time.monotonic()-started
                ref = 80*math.sin(math.pi*t/2)
                pos = 84*math.sin(math.pi*(t-.04)/2)-2
                err = ref-pos
                peak = max(peak, abs(err))
                violations += 5 * (abs(err)>15)
                v = [0.0]*len(FIELDS)
                v[0],v[1] = 39.2+10*math.sin(math.pi*t/2-.1),39.2+10*math.sin(math.pi*t/2)
                v[2],v[3],v[4],v[8],v[9] = pos,132*math.cos(math.pi*(t-.04)/2),ref,ref,err
                v[5],v[6],v[7],v[18] = 80,1,1,v[1]-v[0]
                v[19],v[21],v[22] = .1,.1,.012
                v[25],v[26],v[27],v[28],v[29],v[32] = 200,5,1,1,1,7
                v[33],v[41],v[42],v[43],v[44],v[46] = v[3],int(t*1000),20,20,8,int(t*1000)
                v[47],v[48],v[49],v[50],v[51] = err,peak,125.6637*math.cos(math.pi*t/2),i*5+1,violations
                with self.lock:
                    self.append(','.join(f'{x:.4f}' for x in v),v)
                    self.csv_file.flush(); self.raw_file.flush()
                i += 1
                self.stop_event.wait(.1)
        except Exception as exc:
            with self.lock:
                self.state,self.error = 'error',f'演示记录失败：{exc}'
        finally:
            with self.lock:
                self.close_files()

    def import_data(self, data):
        # Validate before replacing the current view. Supports exported CSV or raw logs.
        decoded = data.decode('utf-8-sig')
        if decoded.lstrip().startswith('received_at,'):
            reader = csv.DictReader(io.StringIO(decoded))
            names = reader.fieldnames or []
            if 'wire_frame' in names and all(name in names for name in DIAG_FIELDS):
                # Revalidate the CRC-protected source rather than trusting edited
                # derived columns; engineering values are reconstructed on import.
                data = '\n'.join(row['wire_frame']+';' for row in reader).encode('utf-8')
                return self.import_data(data)
            if not all(name in names for name in FIELDS[:LEGACY_FIELD_COUNT]):
                raise ValueError('CSV 缺少必需遥测通道')
            extras = [name in names for name in FIELDS[LEGACY_FIELD_COUNT:]]
            if any(extras) and not all(extras):
                raise ValueError('CSV 的偏置遥测通道不完整')
            selected = FIELDS if all(extras) else FIELDS[:LEGACY_FIELD_COUNT]
            chunks = []
            for row in reader:
                chunks.append(','.join(row[name] or '' for name in selected)+';')
            data = '\n'.join(chunks).encode('utf-8')
        parser = FrameParser()
        frames,bad = parser.feed(data+b'\n')
        if not frames:
            raise ValueError(f'未找到有效数据：支持旧版 52 通道或新版 {len(FIELDS)} 通道，以逗号分隔、分号或换行结尾')
        self.stop()
        with self.lock:
            self.new_session('import', '导入历史日志')
            try:
                for raw,v in frames:
                    self.append(raw,v)
                self.invalid,self.byte_count = bad,len(data)
                self.state = 'imported'
            finally:
                self.close_files()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    @property
    def monitor(self):
        return self.server.monitor

    def allowed(self):
        host = self.headers.get('Host','')
        expected = {f'127.0.0.1:{self.server.server_port}', f'localhost:{self.server.server_port}'}
        origin = self.headers.get('Origin')
        return host in expected and (not origin or origin in {f'http://{h}' for h in expected})

    def send_data(self, data, content='application/json; charset=utf-8', status=200, name=None):
        self.send_response(status)
        self.send_header('Content-Type', content)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        if name:
            self.send_header('Content-Disposition',f'attachment; filename="{name}"')
        self.end_headers()
        self.wfile.write(data)

    def json(self, value, status=200):
        self.send_data(json.dumps(value,ensure_ascii=False,allow_nan=False).encode('utf-8'), status=status)

    def do_GET(self):
        if not self.allowed():
            return self.json({'error':'仅允许本机同源访问'},403)
        url = urlparse(self.path)
        try:
            if url.path == '/api/ports':
                return self.json({'ports':[{'device':p.device,'description':p.description} for p in list_ports.comports()]})
            if url.path == '/api/frames':
                since = max(0,int(parse_qs(url.query).get('since',['0'])[0]))
                with self.monitor.lock:
                    status = self.monitor.status()
                    status['rows'] = [r for r in self.monitor.rows if r['seq']>since]
                    status['first_seq'] = self.monitor.rows[0]['seq'] if self.monitor.rows else 0
                return self.json(status)
            if url.path == '/api/config':
                return self.json({'fields':FIELDS,'bauds':BAUDS,'diagnostic_protocol':'D3-v1'})
            if url.path in ('/api/export/csv','/api/export/raw','/api/export/diagnostic'):
                with self.monitor.lock:
                    if not self.monitor.session:
                        return self.json({'error':'尚无记录'},400)
                    for f in (self.monitor.csv_file,self.monitor.raw_file,self.monitor.diag_file):
                        if f: f.flush()
                    path = (self.monitor.diag_path if url.path.endswith('diagnostic') else
                            self.monitor.csv_path if url.path.endswith('csv') else self.monitor.raw_path)
                    stream = path.open('rb')
                    size = path.stat().st_size
                with stream:
                    self.send_response(200)
                    self.send_header('Content-Type','text/csv; charset=utf-8' if path.suffix=='.csv' else 'text/plain; charset=utf-8')
                    self.send_header('Content-Length',str(size))
                    self.send_header('Content-Disposition',f'attachment; filename="{path.name}"')
                    self.end_headers()
                    while size:
                        chunk=stream.read(min(size,65536))
                        if not chunk: break
                        self.wfile.write(chunk);size-=len(chunk)
                return
            files = {'/':('index.html','text/html; charset=utf-8'),'/app.js':('app.js','text/javascript; charset=utf-8'),'/style.css':('style.css','text/css; charset=utf-8')}
            if url.path in files:
                name,kind=files[url.path]
                return self.send_data((ROOT/'static'/name).read_bytes(),kind)
            self.json({'error':'Not found'},404)
        except (BrokenPipeError,ConnectionResetError):
            pass
        except Exception as exc:
            self.json({'error':str(exc)},400)

    def do_POST(self):
        if not self.allowed():
            return self.json({'error':'仅允许本机同源访问'},403)
        try:
            size=int(self.headers.get('Content-Length','0'))
            if not 0<=size<=MAX_IMPORT:
                return self.json({'error':'文件大小不得超过 20 MB'},413)
            body=self.rfile.read(size)
            with self.monitor.operation:
                if self.path=='/api/connect':
                    args=json.loads(body)
                    self.monitor.connect(args['port'],int(args['baud']))
                elif self.path=='/api/disconnect':
                    self.monitor.stop()
                elif self.path=='/api/demo':
                    self.monitor.demo()
                elif self.path=='/api/import':
                    self.monitor.import_data(body)
                else:
                    return self.json({'error':'Not found'},404)
                result=self.monitor.status()
            self.json(result)
        except Exception as exc:
            self.json({'error':str(exc)},400)


def main():
    args=argparse.ArgumentParser()
    args.add_argument('--port',type=int,default=8765)
    args.add_argument('--no-browser',action='store_true')
    options=args.parse_args()
    monitor=Monitor()
    try:
        server=ThreadingHTTPServer(('127.0.0.1',options.port),Handler)
    except OSError as exc:
        raise SystemExit(f'本地端口 {options.port} 无法启动：{exc}。可用 --port 8766 换端口。')
    server.monitor=monitor
    url=f'http://127.0.0.1:{server.server_port}'
    print(f'Serial monitor: {url}\nRecordings: {monitor.recordings}\nCtrl+C to exit',flush=True)
    if not options.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        monitor.stop()
        server.server_close()


if __name__=='__main__':
    main()
