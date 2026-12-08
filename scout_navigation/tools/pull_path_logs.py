#!/usr/bin/env python3
"""Copy the rover's path logs from the LattePanda to this laptop: ~/Downloads/<date_time>/ per rover run.

Every few seconds it asks the LattePanda which files in ~/temrover_path_logs changed and copies them with rsync,
so the folder fills while the rover drives, and the summary and plot from the dashboard's "Save summary and plot
now" button appear a few seconds after the press. It tries Tailscale first, then the Ethernet cable (the only
way in while the LattePanda's Wi-Fi is on the GS18). Runs found from --since on (default: today).

    python3 tools/pull_path_logs.py                  # run in a terminal (Ctrl+C stops)
    bash tools/install_pull_path_logs.sh             # or as a background service that starts with the laptop

Needs SSH keys for tem-rover (ssh-copy-id), as nothing here can type a password.
"""
import argparse
import datetime
import os
import subprocess
import sys
import tempfile
import time


def ssh_options(host):
    # One shared connection per host, so the frequent checks do not open a new SSH session each time
    path = os.path.expanduser(f'~/.ssh/cm-pathlogs-{host.replace("@", "_")}')
    return ['-o', 'BatchMode=yes', '-o', 'ConnectTimeout=4', '-o', 'ServerAliveInterval=5',
            '-o', 'ControlMaster=auto', '-o', f'ControlPath={path}', '-o', 'ControlPersist=120']


def run(command, timeout):
    try:
        return subprocess.run(command, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return None


def changed_files(host, remote_dir, since):
    """Run-folder/file paths changed on the LattePanda since `since` (epoch s); None when it cannot be reached."""
    listing = (f'cd {remote_dir} 2>/dev/null || exit 0; '
               f'find . -mindepth 2 -maxdepth 2 -type f -newermt @{int(since)} -printf "%P\\n"')
    done = run(['ssh', *ssh_options(host), host, listing], timeout=15)
    if done is None or done.returncode != 0:
        return None
    return [line for line in done.stdout.splitlines() if line.strip()]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--hosts', default='tem-rover@temrover-lattepanda-3-delta,tem-rover@10.100.239.126',
                        help='tried in this order: Tailscale, then the Ethernet cable')
    parser.add_argument('--remote-dir', default='temrover_path_logs', help='on the LattePanda, from its home')
    parser.add_argument('--dest', default='~/Downloads', help='each run lands in <dest>/<date_time>/')
    parser.add_argument('--since', default='today', help='"today", "all", or YYYY-MM-DD: runs changed from then')
    parser.add_argument('--period', type=float, default=5.0, help='seconds between checks')
    args = parser.parse_args()

    dest = os.path.expanduser(args.dest)
    os.makedirs(dest, exist_ok=True)
    if args.since == 'all':
        since = 0.0
    elif args.since == 'today':
        since = datetime.datetime.combine(datetime.date.today(), datetime.time()).timestamp()
    else:
        since = datetime.datetime.strptime(args.since, '%Y-%m-%d').timestamp()
    hosts = [h.strip() for h in args.hosts.split(',') if h.strip()]
    print(f'Copying {args.remote_dir}/<run>/ from the LattePanda to {dest}/<run>/ every {args.period:g} s', flush=True)
    known, last_host, reported_offline = set(), None, False
    while True:
        started = time.time()
        files, host = None, None
        for candidate in ([last_host] if last_host else []) + [h for h in hosts if h != last_host]:
            files = changed_files(candidate, args.remote_dir, since)
            if files is not None:
                host = candidate
                break
        if host is None:
            if not reported_offline:
                print('LattePanda not reachable (Tailscale or cable); retrying', flush=True)
                reported_offline = True
            time.sleep(args.period)
            continue
        if host != last_host or reported_offline:
            print(f'Connected through {host}', flush=True)
        last_host, reported_offline = host, False
        if files:
            with tempfile.NamedTemporaryFile('w', delete=False) as listing:
                listing.write('\n'.join(files) + '\n')
            remote_shell = 'ssh ' + ' '.join(ssh_options(host))
            done = run(['rsync', '-a', '--files-from', listing.name, '-e', remote_shell,
                        f'{host}:{args.remote_dir}/', dest + '/'], timeout=120)
            os.unlink(listing.name)
            if done is not None and done.returncode == 0:
                since = started - 15.0              # next time only what changed since (with a margin)
                for run_name in sorted({f.split('/', 1)[0] for f in files}):
                    if run_name not in known:
                        known.add(run_name)
                        print(f'Run {run_name} -> {os.path.join(dest, run_name)}', flush=True)
                saved = [f for f in files if f.endswith('summary.txt')]
                for f in saved:
                    print(f'Summary and plot saved: {os.path.join(dest, os.path.dirname(f))}', flush=True)
            else:
                message = (done.stderr.strip().splitlines() or ['timed out'])[-1] if done else 'timed out'
                print(f'rsync from {host} failed: {message}', flush=True)
        else:
            since = started - 15.0
        time.sleep(max(0.5, args.period - (time.time() - started)))


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
