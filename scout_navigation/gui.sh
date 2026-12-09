#!/usr/bin/env bash
# TEMRover GUI on the LattePanda: the dashboard with the rover software, started on UniWireless with the UniMelb
# (VicPos) RTK base; the GS18 is one button away (under the RTK pill on the dashboard).
#
#   ./gui.sh start [name:=value ...]   Wi-Fi to UniWireless, CAN bus up, then the rover software and dashboard in
#                                      the background (log: ~/temrover_gui.log). Defaults below; any launch
#                                      argument overrides them, e.g. site:=south_lawn.yaml imu:=false
#   ./gui.sh preview [site:=...]       the dashboard and the line planner only, no hardware
#   ./gui.sh stop                      stop it all (rover software or preview); Wi-Fi back to UniWireless
#   ./gui.sh status                    what is running, Wi-Fi, CAN bus, dashboard address
#   ./gui.sh setup                     once per LattePanda: let the dashboard move the Wi-Fi to the GS18 and back
HERE=$(cd "$(dirname "$0")" && pwd)
export ROS_WS=${ROS_WS:-$HOME/workspace}
LOG=$HOME/temrover_gui.log
WIFI_DEVICE=wlo1
WIFI_HOME=UniWireless
RULE=/etc/sudoers.d/temrover-rtk-wifi
DEFAULT_SITE=$HOME/gnss_tools/south_lawn_north_3lines.yaml
[[ -f $DEFAULT_SITE ]] || DEFAULT_SITE=survey.yaml
# Rover alone, IMU and LiDAR on (both can be switched on the dashboard), no ROS bag (the disk is small)
DEFAULTS=(rtk:=vicpos imu:=true lidar:=true camera:=false record:=false payload:=survey.yaml "site:=$DEFAULT_SITE")

source /opt/ros/humble/setup.bash
source "$ROS_WS/install/setup.bash"
CONFIG="$(ros2 pkg prefix scout_navigation)/share/scout_navigation/config"

running() { pgrep -f '[/]ros2 launch scout_navigation (field|dashboard)\.launch\.py' > /dev/null; }
wifi_now() { nmcli -t -f NAME,DEVICE connection show --active | awk -F: -v d="$WIFI_DEVICE" '$2 == d { print $1 }'; }
urls() {
    echo "  Dashboard over Tailscale: http://$(hostname | tr 'A-Z' 'a-z'):8000  or  http://$(tailscale ip -4 2> /dev/null | head -1):8000"
    echo "  Dashboard over the cable: http://10.100.239.126:8000"
}
wifi_home() {
    [[ $(wifi_now) == "$WIFI_HOME" ]] && return 0
    echo "Wi-Fi: moving to $WIFI_HOME (internet, Tailscale, UniMelb RTK)"
    if [[ -f $RULE ]]; then
        sudo -n /usr/bin/nmcli connection up "$WIFI_HOME" > /dev/null
    else
        sudo /usr/bin/nmcli connection up "$WIFI_HOME" > /dev/null
    fi
}
# Launch arguments: the defaults, then the user's (a later name:= wins); bare site/payload names from config
arguments() {
    declare -A seen
    local out=() argument name
    for argument in "$@"; do
        name=${argument%%:=*}
        if [[ $argument =~ ^(site|payload):=[^/]+$ ]]; then
            argument="$name:=$CONFIG/${argument#*:=}"
        fi
        seen[$name]=$argument
    done
    for name in "${!seen[@]}"; do out+=("${seen[$name]}"); done
    printf '%s\n' "${out[@]}"
}
start_background() {
    local launch=$1; shift
    mapfile -t args < <(arguments "$@")
    echo "Starting: ros2 launch scout_navigation $launch ${args[*]}" | tee "$LOG"
    nohup ros2 launch scout_navigation "$launch" "${args[@]}" >> "$LOG" 2>&1 < /dev/null &
    for _ in $(seq 40); do
        ss -ltn | grep -q ':8000 ' && ss -ltn | grep -q ':9090 ' && break
        sleep 1
    done
    if ! ss -ltn | grep -q ':9090 '; then
        echo "The dashboard did not come up: see $LOG"
        exit 1
    fi
}

case "$1" in
    start)
        shift
        if running; then echo "Already running: ./gui.sh stop first"; exit 1; fi
        wifi_home || echo "WARNING: could not move the Wi-Fi to $WIFI_HOME; the UniMelb RTK needs the internet"
        if ip link show can0 > /dev/null 2>&1; then
            if ! ip link show can0 | grep -q "state UP"; then
                echo "CAN bus: bringing can0 up (500 kbit/s)"
                sudo ip link set can0 up type can bitrate 500000
            fi
        else
            echo "WARNING: no CAN adapter (can0): the dashboard starts, but the rover will not move (Rover pill grey)"
        fi
        start_background field.launch.py "${DEFAULTS[@]}" "$@"
        echo "GUI started on $WIFI_HOME with the UniMelb (VicPos) base; the GS18 button is under the RTK pill."
        urls
        [[ -f $RULE ]] || echo "  The GS18 button needs a one-time ./gui.sh setup first."
        echo "  Stop: ./gui.sh stop    Log: $LOG"
        ;;
    preview)
        shift
        if running; then echo "Already running: ./gui.sh stop first"; exit 1; fi
        start_background dashboard.launch.py planner:=true payload:=survey.yaml "site:=$DEFAULT_SITE" "$@"
        echo "Preview started (dashboard and line planner, no hardware)."
        urls
        echo "  Stop: ./gui.sh stop"
        ;;
    stop)
        "$HERE/run.sh" stop
        if [[ $(wifi_now) != "$WIFI_HOME" ]]; then
            wifi_home || echo "WARNING: the Wi-Fi is still on $(wifi_now); move it with: sudo nmcli connection up $WIFI_HOME"
        fi
        echo "GUI stopped; Wi-Fi on $(wifi_now)."
        ;;
    status)
        if running; then
            pgrep -af '[/]ros2 launch scout_navigation (field|dashboard)\.launch\.py' | grep -q field \
                && echo "Running: rover software and dashboard" || echo "Running: preview (no hardware)"
            urls
        else
            echo "Not running (start: ./gui.sh start)"
        fi
        echo "Wi-Fi: $(wifi_now)"
        ip -br link show can0 2> /dev/null | awk '{print "CAN bus: " $2}' || echo "CAN bus: no adapter"
        [[ -f $RULE ]] && echo "GS18 button: allowed" || echo "GS18 button: needs ./gui.sh setup"
        ;;
    setup)
        echo "Allowing exactly two commands without a password: Wi-Fi up gs18, Wi-Fi up $WIFI_HOME"
        echo "tem-rover ALL=(root) NOPASSWD: /usr/bin/nmcli connection up gs18, /usr/bin/nmcli connection up $WIFI_HOME" \
            | sudo tee "$RULE" > /dev/null
        sudo chmod 440 "$RULE"
        if sudo visudo -cf "$RULE"; then
            echo "Done: the dashboard can now switch between UniMelb and the GS18."
        else
            sudo rm -f "$RULE"
            echo "The rule did not check out and was removed; nothing changed."
            exit 1
        fi
        ;;
    *)
        sed -n '2,11p' "$0"
        exit 1
        ;;
esac
