#!/bin/bash
# Install (or reinstall) the temrover-path-logs systemd user service on this laptop. No sudo needed.
# It copies the rover's path logs from the LattePanda to ~/Downloads/<date_time>/ (tools/pull_path_logs.py).
#   bash tools/install_pull_path_logs.sh            install and start
#   bash tools/install_pull_path_logs.sh remove     stop and remove
#   journalctl --user -u temrover-path-logs -f      watch what it copies
set -e
UNIT=~/.config/systemd/user/temrover-path-logs.service
if [ "$1" = "remove" ]; then
    systemctl --user disable --now temrover-path-logs.service 2>/dev/null || true
    rm -f "$UNIT"; systemctl --user daemon-reload; echo "removed"; exit 0
fi
DIR="$(cd "$(dirname "$0")" && pwd)"
mkdir -p ~/.config/systemd/user
cat > "$UNIT" <<UNITEOF
[Unit]
Description=Copy the TEMRover path logs from the LattePanda to ~/Downloads/<date_time>
After=network-online.target

[Service]
ExecStart=/usr/bin/python3 $DIR/pull_path_logs.py
Restart=always
RestartSec=5
Environment=PATH=/usr/local/bin:/usr/bin:/bin
Environment=PYTHONUNBUFFERED=1

[Install]
WantedBy=default.target
UNITEOF
systemctl --user daemon-reload
systemctl --user enable --now temrover-path-logs.service
systemctl --user --no-pager status temrover-path-logs.service | head -5
