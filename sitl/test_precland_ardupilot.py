#!/usr/bin/env python3
"""Real ArduCopter SITL precision landing using the Z1-Mini's AprilTag detector.

Run inside the Linux SITL container with pymavlink and the terrain renderer's
dependencies installed. Ports 5760/5762 must be free. No host-side detections or
synthetic LANDING_TARGET messages are used. Baseline-only runs report results
but exit nonzero: they cannot establish the precision-landing acceptance gate.
"""
import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time

os.environ['MAVLINK20'] = '1'

REPO = Path(__file__).resolve().parents[1]
HOME = (-35.363261, 149.165230)
ALT = 584
METRES_PER_DEGREE = 111319.5  # Same local projection as landingpad_scene.py.
PAD = (HOME[0] + 3 / METRES_PER_DEGREE,
       HOME[1] - 3 / (METRES_PER_DEGREE * math.cos(math.radians(HOME[0]))))


def distance(position, origin):
    return math.hypot((position[0] - origin[0]) * METRES_PER_DEGREE,
                      (position[1] - origin[1]) * METRES_PER_DEGREE
                      * math.cos(math.radians(origin[0])))


def free_ports(count):
    # Reserve all choices together so no two services get the same port.
    with ExitStack() as stack:
        sockets = [stack.enter_context(socket.socket()) for _ in range(count)]
        for sock in sockets:
            sock.bind(('127.0.0.1', 0))
        return [sock.getsockname()[1] for sock in sockets]


def connect(port, stop, timeout=60):
    deadline = time.monotonic() + timeout
    while not stop.is_set() and time.monotonic() < deadline:
        try:
            return socket.create_connection(('127.0.0.1', port), timeout=1)
        except OSError:
            stop.wait(.1)
    raise TimeoutError(f'TCP port {port} did not become available')


def wait_ready(path, process, timeout=60):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f'{path.name}: process exited ({process.returncode}); see logs')
        if path.exists():
            return
        time.sleep(.1)
    raise TimeoutError(f'Timed out waiting for {path}')


def terminate(process):
    # Camera terrain encoders are children too; each subprocess owns a session.
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    process.wait()


def relay(camera_port, stop, stats, errors, mavutil):
    """Forward untouched wire bytes, counting only camera -> FC targets."""
    parser = mavutil.mavlink.MAVLink(None)
    parser.robust_parsing = True
    try:
        with connect(camera_port, stop) as camera, connect(5762, stop) as fc:
            peers = {camera: fc, fc: camera}
            pending = {camera: bytearray(), fc: bytearray()}
            for sock in peers:
                sock.setblocking(False)
            while not stop.is_set():
                readable, writable, _ = select.select(
                    list(peers), [s for s in peers if pending[s]], [], .1)
                for sock in readable:
                    try:
                        data = sock.recv(65536)
                    except BlockingIOError:
                        continue
                    if not data:
                        raise ConnectionError('MAVLink relay peer disconnected')
                    pending[peers[sock]].extend(data)
                    if len(pending[peers[sock]]) > 4 * 1024 * 1024:
                        raise RuntimeError('MAVLink relay peer stopped consuming data')
                    key = 'camera_to_fc_bytes' if sock is camera else 'fc_to_camera_bytes'
                    stats[key] += len(data)
                    if sock is camera:
                        for message in parser.parse_buffer(data) or []:
                            if message.get_type() == 'LANDING_TARGET':
                                stats['landing_target_count'] += 1
                                stats['last_target'] = message.to_dict()
                for sock in writable:
                    try:
                        sent = sock.send(pending[sock])
                    except BlockingIOError:
                        continue
                    if sent == 0:
                        raise ConnectionError('MAVLink relay write closed')
                    del pending[sock][:sent]
    except Exception as exc:
        if not stop.is_set():
            errors.append(f'relay: {exc}')


def hold_down(camera_port, stop, attitude, errors, mavutil):
    """Own one camera client; send attitude commands at 10 Hz and drain replies."""
    link = None
    M = mavutil.mavlink
    try:
        link = mavutil.mavlink_connection(f'tcp:127.0.0.1:{camera_port}',
                                          source_system=254, source_component=191)
        quaternion = [math.sqrt(.5), 0, -math.sqrt(.5), 0]
        next_send = 0
        while not stop.is_set():
            now = time.monotonic()
            if now >= next_send:
                link.mav.gimbal_device_set_attitude_send(
                    1, M.MAV_COMP_ID_GIMBAL, M.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME,
                    quaternion, math.nan, math.nan, math.nan)
                next_send = now + .1
            message = link.recv_match(blocking=True, timeout=.02)
            if message and message.get_type() == 'GIMBAL_DEVICE_ATTITUDE_STATUS':
                q = message.q
                attitude['pitch_deg'] = math.degrees(math.asin(
                    max(-1, min(1, 2 * (q[0] * q[2] - q[3] * q[1])))))
                attitude['received_at'] = time.monotonic()
    except Exception as exc:
        if not stop.is_set():
            errors.append(f'gimbal control: {exc}')
    finally:
        if link:
            link.close()


class Flight:
    def __init__(self, link, processes, errors, result, mavutil):
        self.link, self.processes, self.errors = link, processes, errors
        self.result, self.M = result, mavutil.mavlink
        self.messages = {}
        self.next_heartbeat = 0

    def poll(self):
        if self.errors:
            raise RuntimeError('; '.join(self.errors))
        for name, process in self.processes:
            if process.poll() is not None:
                raise RuntimeError(f'{name} exited ({process.returncode}); see logs')
        if time.monotonic() >= self.next_heartbeat:
            self.link.mav.heartbeat_send(self.M.MAV_TYPE_GCS,
                                         self.M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self.next_heartbeat = time.monotonic() + 1
        message = self.link.recv_match(blocking=True, timeout=.1)
        if message is None or message.get_srcSystem() != 1 or message.get_srcComponent() != 1:
            return
        kind = message.get_type()
        self.messages[kind] = message
        if kind == 'STATUSTEXT':
            text = message.text
            if isinstance(text, bytes):
                text = text.decode('utf-8', 'replace')
            if any(word in text.lower() for word in ('precland', 'plnd', 'landing')):
                if text not in self.result['status_texts']:
                    self.result['status_texts'].append(text)
                    print(f'  {text}', flush=True)
        elif kind == 'COMMAND_ACK':
            self.result['command_acks'].append(message.to_dict())

    def wait(self, description, predicate, timeout):
        print(f'  {description}', flush=True)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.poll()
            if predicate():
                return
        raise TimeoutError(f'{description} timed out after {timeout}s')

    def hover(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.poll()

    def command(self, command, *params):
        self.link.mav.command_long_send(1, 1, command, 0,
                                        *(list(params) + [0] * (7 - len(params))))

    def mode(self, name):
        mode = self.link.mode_mapping()[name]
        self.messages.pop('HEARTBEAT', None)
        self.link.mav.set_mode_send(1, self.M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)
        self.wait(f'mode {name}', lambda: 'HEARTBEAT' in self.messages
                  and self.messages['HEARTBEAT'].custom_mode == mode, 15)

    def armed(self):
        heartbeat = self.messages.get('HEARTBEAT')
        return bool(heartbeat and heartbeat.base_mode & self.M.MAV_MODE_FLAG_SAFETY_ARMED)


def run_case(name, root, camera_build, arducopter, defaults, mavutil):
    # Unique even if --output is reused; no old EEPROM, ready files or logs.
    work = Path(tempfile.mkdtemp(prefix=name + '-', dir=root))
    print(f'{name}: {work}', flush=True)
    result = dict(case=name, directory=str(work), error=None, pad_distance_m=None,
                  home_distance_m=None, final_position=None, status_texts=[], command_acks=[])
    stats = dict(landing_target_count=0, last_target=None,
                 camera_to_fc_bytes=0, fc_to_camera_bytes=0)
    stop, errors, attitude = threading.Event(), [], {}
    processes, threads = [], []
    gcs = None
    with ExitStack() as stack:
        def start(argv, label, env=None):
            log = stack.enter_context((work / f'{label}.log').open('w'))
            process = subprocess.Popen(argv, cwd=work, env=env, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            processes.append((label, process))
            return process

        try:
            # Master supports type 100 and MIN/MAX in metres. SR1 feeds the
            # actual vehicle pose to the renderer even without a GCS on SERIAL1.
            params = dict(PLND_ENABLED=int(name == 'plnd_on'), PLND_TYPE=1,
                          PLND_EST_TYPE=1, RNGFND1_TYPE=100, RNGFND1_MIN=0,
                          RNGFND1_MAX=40, RNGFND1_ORIENT=25, SERIAL1_PROTOCOL=2,
                          SERIAL1_BAUD=921, SR1_POSITION=10, SR1_EXTRA1=10,
                          SR1_EXTRA3=5, LAND_SPEED=50, ARMING_CHECK=0)
            extra = work / 'extra.parm'
            extra.write_text(''.join(f'{key} {value}\n' for key, value in params.items()))
            config = work / 'camera.ini'
            config.write_text((REPO / 'packaging/z1mini/camera.ini').read_text()
                              + '\n[landing]\nenabled=1\ntag_id=-1\nrate_hz=10\n')
            vendor_port, camera_port, rtsp_port, raw_port, live_port = free_ports(5)
            env = dict(os.environ, CAMERA_APP_BACKEND='z1mini',
                       CAMERA_APP_PORT=str(vendor_port), CAMERA_APP_RTSP_PORT=str(rtsp_port),
                       MT11_WEB_LIVE_PORT=str(live_port), CAMERA_APP_RAW_THERMAL_PORT=str(raw_port),
                       CAMERA_APP_MAVLINK_TCP_PORT=str(camera_port), CAMERA_APP_MAVLINK_UDP_PORT='0',
                       CAMERA_APP_CONFIG=str(config), CAMERA_APP_READY_PATH=str(work / 'camera.ready'),
                       CAMERA_APP_RECORD_STATE=str(work / 'recording.state'),
                       CAMERA_APP_RECORD_ROOT=str(work / 'record'),
                       CAMERA_APP_CAPTURE_ROOT=str(work / 'capture'), CAMERA_APP_LOG_ROOT=str(work / 'logs'),
                       CAMERA_APP_SITL_TERRAIN=str(REPO / 'sitl/terrain_video.py'),
                       CAMERA_GIMBAL_SITL_PYTHON=sys.executable,
                       CAMERA_GIMBAL_SITL_SCENE='landingpad',
                       CAMERA_GIMBAL_SITL_PAD_LAT=str(PAD[0]), CAMERA_GIMBAL_SITL_PAD_LON=str(PAD[1]),
                       CAMERA_GIMBAL_SITL_PAD_ALT=str(ALT), CAMERA_GIMBAL_SITL_TAG_M='1.0',
                       CAMERA_GIMBAL_SITL_PAD_M='2.0')
            env.pop('CAMERA_GIMBAL_SITL_OPTICAL_ERROR', None)
            gimbal = start([sys.executable, str(REPO / 'sitl/gimbal_sim.py'),
                            '--backend', 'z1mini', '--orientation', 'upright', '--port', '0',
                            '--ready-file', str(work / 'gimbal.ready')], 'gimbal')
            wait_ready(work / 'gimbal.ready', gimbal, 15)
            env['CAMERA_APP_UART'] = 'udp://' + (work / 'gimbal.ready').read_text().strip()
            camera = start([str(camera_build / 'camera-app')], 'camera', env)
            wait_ready(work / 'camera.ready', camera)
            argv = [str(arducopter), '--model', '+', '--speedup', '1', '-w',
                    '--defaults', f'{defaults},{extra}',
                    '--home', f'{HOME[0]},{HOME[1]},{ALT},0', '-I0',
                    '--serial0', 'tcp:5760', '--serial1', 'tcp:5762']
            (work / 'launch.json').write_text(json.dumps(dict(argv=argv, params=params,
                                                            home=HOME, pad=PAD), indent=2))
            start(argv, 'arducopter')
            thread = threading.Thread(target=relay, args=(camera_port, stop, stats, errors, mavutil),
                                      daemon=True, name='mavlink-relay')
            threads.append(thread)
            thread.start()
            # Connect SERIAL0 before waiting for a heartbeat: SITL may block on
            # its first console connection. A probe alone must not consume it.
            deadline = time.monotonic() + 60
            while gcs is None:
                if errors:
                    raise RuntimeError('; '.join(errors))
                try:
                    gcs = mavutil.mavlink_connection('tcp:127.0.0.1:5760',
                                                     source_system=255, source_component=190)
                except OSError:
                    if time.monotonic() >= deadline:
                        raise TimeoutError('ArduCopter SERIAL0 never opened')
                    time.sleep(.1)
            flight = Flight(gcs, processes, errors, result, mavutil)
            flight.wait('autopilot heartbeat', lambda: 'HEARTBEAT' in flight.messages, 60)
            gcs.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
            thread = threading.Thread(target=hold_down,
                                      args=(camera_port, stop, attitude, errors, mavutil),
                                      daemon=True, name='gimbal-control')
            threads.append(thread)
            thread.start()

            def navigation_ready():
                pos = flight.messages.get('GLOBAL_POSITION_INT')
                gps = flight.messages.get('GPS_RAW_INT')
                ekf = flight.messages.get('EKF_STATUS_REPORT')
                # Attitude, horizontal velocity, absolute horizontal position.
                return (pos is not None and pos.lat != 0 and gps is not None
                        and gps.fix_type >= 3 and ekf is not None and (ekf.flags & 19) == 19)

            flight.wait('GPS / EKF position ready', navigation_ready, 90)
            flight.hover(5)
            flight.wait('gimbal pitch -90 +/- 2 degrees',
                        lambda: abs(attitude.get('pitch_deg', 0) + 90) <= 2
                        and time.monotonic() - attitude.get('received_at', 0) < 2, 30)
            flight.mode('GUIDED')
            flight.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1, 21196)
            flight.wait('armed', flight.armed, 20)
            flight.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 12)
            flight.wait('takeoff to 12 m', lambda: flight.messages['GLOBAL_POSITION_INT'].relative_alt >= 11000, 90)
            flight.hover(5)
            flight.mode('LAND')
            flight.wait('landed and disarmed', lambda: not flight.armed(), 120)
            # Require a fresh position after disarm, not a cached airborne fix.
            flight.messages.pop('GLOBAL_POSITION_INT', None)
            flight.wait('final position', lambda: 'GLOBAL_POSITION_INT' in flight.messages, 5)
            pos = flight.messages['GLOBAL_POSITION_INT']
            final = (pos.lat / 1e7, pos.lon / 1e7)
            result.update(final_position=pos.to_dict(), pad_distance_m=distance(final, PAD),
                          home_distance_m=distance(final, HOME))
        except Exception as exc:
            result['error'] = f'{type(exc).__name__}: {exc}'
            print(f'FAIL {name}: {result["error"]}', flush=True)
        finally:
            stop.set()
            if gcs:
                gcs.close()
            for thread in threads:
                thread.join(timeout=3)
            for _, process in reversed(processes):
                terminate(process)
            result['worker_errors'] = errors
            result['gimbal'] = attitude
            result.update(stats)
            (work / 'relay.json').write_text(json.dumps(stats, indent=2))
            (work / 'result.json').write_text(json.dumps(result, indent=2))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=('plnd_on', 'baseline', 'all'), default='all')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--camera-build', type=Path, default=REPO / 'build/z1mini-sitl')
    parser.add_argument('--arducopter', type=Path,
                        default=REPO / 'build/ardupilot/build/sitl/bin/arducopter')
    args = parser.parse_args()
    root = args.output.resolve() if args.output else Path(tempfile.mkdtemp(prefix='precland-sitl-'))
    root.mkdir(parents=True, exist_ok=True)
    print(f'Artifacts: {root}', flush=True)
    camera_build, arducopter = args.camera_build.resolve(), args.arducopter.resolve()
    defaults = REPO / 'build/ardupilot/Tools/autotest/default_params/copter.parm'
    for path in (camera_build / 'camera-app', arducopter, defaults):
        if not path.is_file():
            print(f'FAIL: required file missing: {path}', file=sys.stderr)
            return 1
    # Fail before starting anything if another SITL already owns either port.
    try:
        with ExitStack() as stack:
            for port in (5760, 5762):
                sock = stack.enter_context(socket.socket())
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind(('127.0.0.1', port))
        from pymavlink import mavutil
    except (OSError, ImportError) as exc:
        print(f'FAIL: {exc}', file=sys.stderr)
        return 1
    cases = ('plnd_on', 'baseline') if args.case == 'all' else (args.case,)
    results = [run_case(case, root, camera_build, arducopter, defaults, mavutil) for case in cases]
    (root / 'summary.json').write_text(json.dumps(results, indent=2))
    print('\ncase       | pad (m) | home (m) | LANDING_TARGET | last angles x,y (deg) | status texts')
    for result in results:
        target = result['last_target']
        angles = (f'{math.degrees(target["angle_x"]):.2f}, {math.degrees(target["angle_y"]):.2f}'
                  if target else 'n/a')
        pad = f'{result["pad_distance_m"]:.3f}' if result['pad_distance_m'] is not None else 'n/a'
        home = f'{result["home_distance_m"]:.3f}' if result['home_distance_m'] is not None else 'n/a'
        status = '; '.join(result['status_texts']) or '(none)'
        print(f'{result["case"]:10} | {pad:>7} | {home:>8} | {result["landing_target_count"]:14} | {angles} | {status}')
        if result['error']:
            print(f'  ERROR: {result["error"]}')
    precision = next((r for r in results if r['case'] == 'plnd_on'), None)
    passed = bool(precision and not any(r['error'] or r['worker_errors'] for r in results)
                  and precision['pad_distance_m'] is not None
                  and precision['pad_distance_m'] <= .5 and precision['landing_target_count'] > 20)
    print('PASS' if passed else 'FAIL: requires a completed plnd_on landing within 0.5 m '
          'of the pad, >20 LANDING_TARGET messages, and no case/worker errors.')
    print(f'Artifacts: {root}')
    return 0 if passed else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print('\nInterrupted; subprocess cleanup requested.', file=sys.stderr)
        sys.exit(130)
