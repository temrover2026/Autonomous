#!/usr/bin/env python3
"""Live IMU plug test: a PNG on the laptop that shows ON / OFF while the rover IMU is plugged and unplugged.

The ICM-20948 hangs off the LattePanda's I2C bus 1 (address 0x68). This script runs in two halves:
    --probe   on the LattePanda: 10 times a second, read WHO_AM_I (0xEA = an ICM-20948) and the accelerometer,
              gyro and temperature over I2C, and print one JSON line per reading (no ROS needed)
    default   on the laptop: start the probe over SSH (the script sends itself), redraw a PNG twice a second
              and open it in the image viewer, which reloads it as it changes

    python3 experiments/imu_plug_monitor.py                       # Ctrl+C to stop
    python3 experiments/imu_plug_monitor.py --host tem-rover@10.100.239.126 --bus 1 --address 0x68

Output: ~/imu_data/imu_plug_test/<date_time>/ live.png (redrawn), events.csv (every plug / unplug), samples.csv.
Nothing else may use the IMU meanwhile (start the rover with imu:=false). Plugging I2C wires in while powered can
hang the bus; if it stays OFF with the IMU plugged in, power-cycle the IMU (its 3V3 wire) once.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

WHO_AM_I_ICM20948 = 0xEA


def probe(bus_number, address, rate):
    """LattePanda side: one JSON line per reading, {"on": false, "error": ...} when the IMU does not answer."""
    from smbus2 import SMBus
    period = 1.0 / rate
    bus, awake = None, False
    while True:
        start = time.time()
        out = {'t': round(start, 3), 'on': False}
        try:
            if bus is None:
                bus = SMBus(bus_number)
            bus.write_byte_data(address, 0x7F, 0x00)                 # register bank 0
            who = bus.read_byte_data(address, 0x00)
            out['who'] = who
            if who == WHO_AM_I_ICM20948:
                if not awake or bus.read_byte_data(address, 0x06) & 0x40:
                    bus.write_byte_data(address, 0x06, 0x01)         # wake, best clock
                    time.sleep(0.03)
                    awake = True
                raw = bus.read_i2c_block_data(address, 0x2D, 14)    # accel xyz, gyro xyz, temperature
                v = [int.from_bytes(bytes(raw[i:i + 2]), 'big', signed=True) for i in range(0, 14, 2)]
                out.update(on=True, accel=[round(x / 16384.0 * 9.80665, 3) for x in v[0:3]],   # +-2 g default
                           gyro=[round(x / 131.0, 2) for x in v[3:6]],                         # +-250 deg/s default
                           temp=round((v[6] - 21) / 333.87 + 21.0, 1))
            else:
                out['error'] = f'WHO_AM_I 0x{who:02X}, expected 0xEA'
        except OSError as error:
            out['error'] = f'{type(error).__name__}: {error}'
            awake = False
            if bus is not None:
                try:
                    bus.close()
                except OSError:
                    pass
            bus = None
        print(json.dumps(out), flush=True)
        time.sleep(max(0.0, period - (time.time() - start)))


def open_image(path):
    """Open in the desktop viewer with a clean environment (a snap VS Code's library paths crash eog)."""
    uid = os.getuid()
    env = {'HOME': os.path.expanduser('~'), 'PATH': '/usr/bin:/bin', 'DISPLAY': os.environ.get('DISPLAY', ':0'),
           'XDG_RUNTIME_DIR': f'/run/user/{uid}', 'DBUS_SESSION_BUS_ADDRESS': f'unix:path=/run/user/{uid}/bus'}
    for key in ('WAYLAND_DISPLAY', 'XDG_SESSION_TYPE', 'USER'):
        if os.environ.get(key):
            env[key] = os.environ[key]
    subprocess.Popen(['eog', path], env=env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                     stderr=subprocess.DEVNULL, start_new_session=True)


def monitor(args):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import select

    folder = os.path.join(os.path.expanduser(args.out), time.strftime('%Y%m%d_%H%M%S'))
    os.makedirs(folder, exist_ok=True)
    live = os.path.join(folder, 'live.png')
    events_file = open(os.path.join(folder, 'events.csv'), 'w')
    events_file.write('time,event,detail\n')
    samples_file = open(os.path.join(folder, 'samples.csv'), 'w')
    samples_file.write('time,on,ax,ay,az,gx,gy,gz,temp,error\n')

    with open(os.path.abspath(__file__)) as source:
        script = source.read()
    command = ['ssh', '-o', 'BatchMode=yes', '-o', 'ServerAliveInterval=5', args.host, 'python3', '-u', '-',
               '--probe', '--bus', str(args.bus), '--address', hex(args.address), '--rate', str(args.rate)]
    link = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                            text=True, bufsize=1)
    link.stdin.write(script)
    link.stdin.close()

    samples, events = [], []          # samples: (t, on, accel|None, gyro|None); events: (t, text, on)
    state, state_since, last_seen, last_error, last = None, time.time(), 0.0, '', {}
    reads = errors = plugs = 0
    started = time.time()
    fig = plt.figure(figsize=(11, 7.2))
    opened, next_draw = False, 0.0
    print(f'Live PNG: {live}\nPlug and unplug the IMU; Ctrl+C to stop.', flush=True)
    try:
        while True:
            ready, _, _ = select.select([link.stdout], [], [], 0.1)
            if ready:
                line = link.stdout.readline()
                if not line:
                    raise RuntimeError('the SSH link to the LattePanda ended')
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                now, on = r['t'], r['on']
                last_seen, last = time.time(), r
                reads += 1
                if not on:
                    errors += 1
                    last_error = r.get('error', '')
                samples.append((now, on, r.get('accel'), r.get('gyro')))
                values = [*(r.get('accel') or [''] * 3), *(r.get('gyro') or [''] * 3), r.get('temp', '')]
                error_text = '"' + r.get('error', '').replace('"', "'") + '"'
                samples_file.write(','.join([f'{now:.3f}', str(int(on)), *map(str, values), error_text]) + '\n')
                if on != state:
                    if state is None:
                        text = 'ON at start' if on else 'OFF at start'
                    elif on:
                        plugs += 1
                        text = 'plugged in: ON'
                    else:
                        text = 'unplugged: OFF'
                    events.append((now, text, on))
                    events_file.write(f'{now:.3f},{text},"{r.get("error", "")}"\n')
                    events_file.flush()
                    print(f'{time.strftime("%H:%M:%S", time.localtime(now))}  {text}', flush=True)
                    state, state_since = on, now
                samples = [s for s in samples if s[0] > now - args.window]
            if time.time() >= next_draw:
                next_draw = time.time() + 0.5
                draw(fig, live, samples, events, state, state_since, last_seen, last_error, last, reads, errors,
                     plugs, started, args)
                if not opened:
                    open_image(live)
                    opened = True
    except KeyboardInterrupt:
        pass
    finally:
        link.terminate()
        events_file.close()
        samples_file.close()
        draw(fig, live, samples, events, state, state_since, last_seen, last_error, last, reads, errors, plugs,
             started, args)
        print(f'Saved in {folder}')


def draw(fig, path, samples, events, state, since, last_seen, last_error, last, reads, errors, plugs, started, args):
    import matplotlib.pyplot as plt
    now = time.time()
    stale = now - last_seen > 3.0
    fig.clf()
    grid = fig.add_gridspec(3, 2, height_ratios=[1.25, 0.35, 1.6], width_ratios=[1.6, 1], hspace=0.55, wspace=0.18,
                            left=0.07, right=0.97, top=0.95, bottom=0.08)
    # Status banner
    ax = fig.add_subplot(grid[0, :])
    ax.axis('off')
    if stale:
        colour, word, detail = '#9aa0a6', 'NO DATA', 'no readings from the LattePanda (SSH link or probe stopped)'
    elif state:
        colour, word = '#1a7f37', 'IMU ON'
        detail = (f'ICM-20948 answering on I2C bus {args.bus}, address 0x{args.address:02X} (WHO_AM_I 0xEA)  ·  '
                  f'{last.get("temp", "?")} °C')
    else:
        colour, word = '#cf222e', 'IMU OFF'
        detail = f'not answering on I2C bus {args.bus}, address 0x{args.address:02X}  ·  {last_error[:70]}'
    ax.add_patch(plt.Rectangle((0, 0), 1, 1, transform=ax.transAxes, color=colour, zorder=0))
    ax.text(0.03, 0.62, word, transform=ax.transAxes, fontsize=44, fontweight='bold', color='white', va='center')
    held = now - since if state is not None else 0
    ax.text(0.97, 0.62, f'for {held:.0f} s' if not stale else '', transform=ax.transAxes, fontsize=20, color='white',
            ha='right', va='center')
    ax.text(0.03, 0.2, detail, transform=ax.transAxes, fontsize=11, color='white', va='center')
    ax.text(0.97, 0.2, time.strftime('%H:%M:%S'), transform=ax.transAxes, fontsize=11, color='white', ha='right',
            va='center')

    # ON/OFF timeline over the window
    ax = fig.add_subplot(grid[1, :])
    for (t0, on, _, _), nxt in zip(samples, samples[1:] + [(now, None, None, None)]):
        ax.axvspan(t0 - now, min(nxt[0], t0 + 0.5) - now, color='#2da44e' if on else '#e5534b', lw=0)
    ax.set_xlim(-args.window, 0)
    ax.set_yticks([])
    ax.set_xlabel('seconds ago')
    ax.set_title('On (green) / off (red), last %d s' % args.window, fontsize=10, loc='left')

    # Live readings
    ax = fig.add_subplot(grid[2, 0])
    ts = [s[0] - now for s in samples]
    acc = [math.sqrt(sum(a * a for a in s[2])) if s[2] else math.nan for s in samples]
    gyr = [math.sqrt(sum(g * g for g in s[3])) if s[3] else math.nan for s in samples]
    ax.plot(ts, acc, color='#1f77b4', lw=1.5, label='|accel| (m/s², 9.8 at rest)')
    ax2 = ax.twinx()
    ax2.plot(ts, gyr, color='#ff7f0e', lw=1.2, label='|gyro| (°/s)')
    ax.set_xlim(-args.window, 0)
    ax.set_ylim(0, max(12, max([a for a in acc if a == a] or [0]) * 1.1))
    ax2.set_ylim(0, max(5, max([g for g in gyr if g == g] or [0]) * 1.2))
    ax.set_xlabel('seconds ago')
    ax.set_ylabel('accel (m/s²)', color='#1f77b4')
    ax2.set_ylabel('gyro (°/s)', color='#ff7f0e')
    ax.grid(True, color='#e1e0d9')
    lines = ax.get_legend_handles_labels()
    lines2 = ax2.get_legend_handles_labels()
    ax.legend(lines[0] + lines2[0], lines[1] + lines2[1], loc='lower left', fontsize=8)
    ax.set_title('Live readings (gaps = off)', fontsize=10, loc='left')

    # Counts and event log
    ax = fig.add_subplot(grid[2, 1])
    ax.axis('off')
    running = now - started
    text = [f'Running {running:.0f} s  ·  {reads} readings ({reads / max(running, 1):.1f}/s)',
            f'Plugged in {plugs} time(s)  ·  {errors} failed reads', '', 'Events (newest first):']
    for t, label, on in reversed(events[-12:]):
        text.append(f'  {time.strftime("%H:%M:%S", time.localtime(t))}  {label}')
    if last.get('accel'):
        a, g = last['accel'], last['gyro']
        text += ['', f'accel {a[0]:+.2f} {a[1]:+.2f} {a[2]:+.2f} m/s²',
                 f'gyro  {g[0]:+.2f} {g[1]:+.2f} {g[2]:+.2f} °/s']
    ax.text(0, 1, '\n'.join(text), transform=ax.transAxes, va='top', family='monospace', fontsize=9)
    fig.savefig(path, dpi=85)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--probe', action='store_true', help='run the I2C probe here (the LattePanda side)')
    parser.add_argument('--host', default='tem-rover@temrover-lattepanda-3-delta')
    parser.add_argument('--bus', type=int, default=1)
    parser.add_argument('--address', type=lambda v: int(v, 0), default=0x68)
    parser.add_argument('--rate', type=float, default=10.0)
    parser.add_argument('--window', type=int, default=60, help='seconds shown on the plots')
    parser.add_argument('--out', default='~/imu_data/imu_plug_test')
    args = parser.parse_args()
    if args.probe:
        try:
            probe(args.bus, args.address, args.rate)
        except (KeyboardInterrupt, BrokenPipeError):
            pass
    else:
        monitor(args)


if __name__ == '__main__':
    sys.exit(main())
