#!/usr/bin/env bash
# Connect the EM Loupe instrument to the LattePanda over Ethernet, so its web dashboard can be opened.
# Run once on the LattePanda, with the Loupe cabled to its Ethernet port (directly or through the switch):
#
#   sudo ./loupe_setup.sh                  find the Loupe's address (plug its cable in or power it up when asked)
#   sudo ./loupe_setup.sh 10.1.1.50        the Loupe's address is already known
#   sudo ./loupe_setup.sh --port 8080 10.1.1.50   its dashboard is on another port (default: tries 80, 443, 8080, ...)
#   sudo ./loupe_setup.sh --remove         undo: take the LattePanda's extra address off again
#
# What it does:
#   1. Finds the Loupe's address, unless given: first by name over mDNS (it announces itself as
#      loupe-<serial>.local), else by listening on the Ethernet port (tcpdump) for 40 s.
#      Without a DHCP server on the cable the Loupe gives itself a link-local address (169.254.x.x).
#   2. If the Loupe is on a different network from the LattePanda's Ethernet address (e.g. Loupe 10.1.1.50,
#      LattePanda 10.0.0.2), adds a second address on the Loupe's network (10.1.1.250/24) to the same
#      Ethernet connection. The existing address stays, so the laptop and Pico links keep working and SSH
#      over the cable does not drop. Never a default route: the Loupe can't take over the internet link.
#      For a link-local Loupe the extra address is 169.254.<x>.250/16 on the Ethernet, which takes 169.254.x.x
#      off the Wi-Fi (where Ubuntu routes it by default).
#   3. Checks the Loupe answers and which port its dashboard is on.
#   4. Writes ~/.config/tem-rover/loupe.conf, which loupe_link (started by ./run.sh field) reads to forward
#      http://<lattepanda>:8090/ to the Loupe's dashboard; the rover dashboard's Loupe pill links there.
set -e
[[ $EUID -eq 0 ]] || { echo "Run it with sudo: sudo $0 $*"; exit 1; }

OWNER=${SUDO_USER:-$USER}
HOME_DIR=$(getent passwd "$OWNER" | cut -d: -f6)
CONF="$HOME_DIR/.config/tem-rover/loupe.conf"
PORTS="80 443 8080 8000 5000 8888 8443"
# The laptop and Pico addresses of the Ethernet plan (PicoLattePandaLink): the Loupe must not use these
RESERVED="10.0.0.1 10.0.0.2 10.0.0.10 10.0.0.11 10.0.0.12"

remove=false
loupe=""
port=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --remove) remove=true ;;
        --port) port="$2"; shift ;;
        -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
        *) loupe="$1" ;;
    esac
    shift
done

# The Ethernet port and its NetworkManager connection ("Wired connection 1" on the LattePanda)
DEV=${LOUPE_DEV:-$(nmcli -t -f DEVICE,TYPE device | awk -F: '$2 == "ethernet" { print $1; exit }')}
[[ -n $DEV ]] || { echo "No Ethernet port found"; exit 1; }
CON=$(nmcli -g GENERAL.CONNECTION device show "$DEV" 2> /dev/null || true)
if [[ -z $CON || $CON == "--" ]]; then
    # Cable unplugged: the device has no active connection; use the Ethernet profile for it
    CON=$(nmcli -t -f NAME,TYPE,DEVICE connection show | awk -F: -v d="$DEV" '$2 == "802-3-ethernet" && ($3 == d || $3 == "") { print $1; exit }')
fi
[[ -n $CON ]] || { echo "No NetworkManager connection for $DEV"; exit 1; }
own_addresses() { ip -4 -o addr show dev "$DEV" | awk '{ print $4 }' | cut -d/ -f1; }

if $remove; then
    if [[ -f $CONF ]]; then
        local_address=$(sed -n 's/^LOUPE_LOCAL_ADDRESS=//p' "$CONF")
        if [[ -n $local_address ]]; then
            ip addr del "$local_address" dev "$DEV" 2> /dev/null || true
            nmcli connection modify "$CON" -ipv4.addresses "$local_address" || true
            echo "Removed $local_address from $DEV ($CON)"
        fi
        rm -f "$CONF"
        echo "Removed $CONF"
    else
        echo "Nothing to remove: $CONF does not exist"
    fi
    exit 0
fi

echo "Ethernet: $DEV, connection \"$CON\", addresses: $(own_addresses | tr '\n' ' ')"

name=""
if [[ -z $loupe ]] && command -v avahi-browse > /dev/null; then
    echo "Looking for the Loupe by name (mDNS) on $DEV..."
    # Resolved lines: =;interface;IPv4;service name;type;domain;host name;address;port;txt
    found_line=$(timeout 10 avahi-browse -arpt 2> /dev/null | awk -F';' -v d="$DEV" \
        '$1 == "=" && $2 == d && $3 == "IPv4" && tolower($7) ~ /loupe/ { print $7 ";" $8; exit }')
    if [[ -n $found_line ]]; then
        name=${found_line%%;*}
        loupe=${found_line#*;}
        echo "Found $name at $loupe"
    fi
fi
if [[ -z $loupe ]]; then
    command -v tcpdump > /dev/null || { echo "tcpdump is needed: sudo apt install tcpdump"; exit 1; }
    echo
    echo "Listening on $DEV for 40 s for the Loupe."
    echo ">>> Plug the Loupe's Ethernet cable in now, or switch the Loupe off and on. <<<"
    capture=$(mktemp)
    timeout 40 tcpdump -i "$DEV" -nn -l -q -c 400 'arp or ip' > "$capture" 2> /dev/null || true
    # Senders heard: ARP "tell X" / "Reply X is-at", and IP sources. Ours, the laptop's and the Picos' are left out.
    loupe=$(python3 - "$capture" $(own_addresses) $RESERVED <<'EOF'
import collections, ipaddress, re, sys
lines = open(sys.argv[1], errors='ignore').read().splitlines()
skip = set(sys.argv[2:])
heard = collections.Counter()
for line in lines:
    for pattern in (r'tell (\d+\.\d+\.\d+\.\d+)', r'Reply (\d+\.\d+\.\d+\.\d+) is-at', r' IP (\d+\.\d+\.\d+\.\d+)(?:\.\d+)? >'):
        for address in re.findall(pattern, line):
            ip = ipaddress.ip_address(address)
            if address not in skip and ip.is_private and not ip.is_multicast and not address.endswith('.255') \
                    and address != '0.0.0.0':
                heard[address] += 1
for address, count in heard.most_common():
    print(f'  heard {address} ({count} packets)', file=sys.stderr)
print(heard.most_common(1)[0][0] if heard else '')
EOF
)
    rm -f "$capture"
    if [[ -z $loupe ]]; then
        echo "Heard nothing from another device on $DEV."
        echo "Check the cable and that the Loupe is on, or give its address: sudo $0 10.x.x.x"
        echo "(The address is usually shown in the Loupe's settings or on its own Wi-Fi dashboard.)"
        exit 1
    fi
    echo "The Loupe seems to be $loupe"
fi

[[ $loupe =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo "Not an IPv4 address: $loupe"; exit 1; }
if own_addresses | grep -qx "$loupe"; then
    echo "$loupe is the LattePanda's own address on $DEV: change one of them"; exit 1
fi
for reserved in $RESERVED; do
    [[ $loupe == "$reserved" ]] && echo "WARNING: $loupe is reserved for the laptop or a Pico in the Ethernet plan (PicoLattePandaLink). Change the Loupe's or theirs."
done

# Is one of the addresses SAVED in the Ethernet connection on the Loupe's network? A route alone is not enough
# (after a reboot the link-local route moved to the Ethernet with no 169.254 address on it, and the Loupe could
# not answer: 9 Dec), and an address added by hand with `ip addr add` is gone after a reboot or a replug.
covers() {
    python3 - "$loupe" "$@" << 'PYEOF'
import ipaddress, sys
loupe = ipaddress.ip_address(sys.argv[1])
print(any(loupe in ipaddress.ip_interface(a.strip()).network for a in sys.argv[2:] if a.strip()))
PYEOF
}
saved=$(nmcli -g ipv4.addresses connection show "$CON" | tr ',' ' ')
local_address=""
if [[ $(covers $saved) == True ]]; then
    echo "The Ethernet connection already has an address on the Loupe's network: $saved"
    for address in $saved; do ip addr add "$address" dev "$DEV" 2> /dev/null || true; done
else
    # A second address on the Loupe's network: .250 (.249 if the Loupe is .250) in its /24, or for a
    # link-local Loupe in 169.254.0.0/16, so the whole link-local range goes out of the Ethernet
    prefix=${loupe%.*}
    host=250
    [[ ${loupe##*.} == 250 ]] && host=249
    if [[ $loupe == 169.254.* ]]; then
        local_address="$prefix.$host/16"
    else
        local_address="$prefix.$host/24"
    fi
    echo "Adding $local_address to $DEV (\"$CON\"), next to its current address; no default route"
    ip addr add "$local_address" dev "$DEV" 2> /dev/null || true
    # Saved in the connection too, so it comes back after a reboot or a replug
    if ! nmcli -g ipv4.addresses connection show "$CON" | tr ',' '\n' | sed 's/ //g' | grep -qx "$local_address"; then
        nmcli connection modify "$CON" +ipv4.addresses "$local_address"
    fi
    if [[ $(nmcli -g ipv4.method connection show "$CON") == manual ]]; then
        nmcli connection modify "$CON" ipv4.never-default yes
    fi
fi

echo
if ping -c 2 -W 1 "$loupe" > /dev/null 2>&1; then
    echo "The Loupe answers ping at $loupe"
else
    echo "No ping reply from $loupe (it may just ignore ping); checking its ports"
fi
found=""
for p in ${port:-$PORTS}; do
    if timeout 2 bash -c "exec 3<> /dev/tcp/$loupe/$p" 2> /dev/null; then
        found=$p
        break
    fi
done
if [[ -z $found ]]; then
    echo "No web page answers on ports ${port:-$PORTS} at $loupe."
    if timeout 2 bash -c "exec 3<> /dev/tcp/$loupe/30431" 2> /dev/null; then
        echo "Its iiod data service (port 30431) does answer: the instrument is reachable, but it serves no web"
        echo "dashboard on the cable. Its dashboard may be only on its own Wi-Fi (loupe-xxxxx)."
    fi
    echo "Give the port if you know it: sudo $0 --port <port> $loupe"
    found=${port:-80}
fi
scheme=http
[[ $found == 443 || $found == 8443 ]] && scheme=https
# The Loupe's page opens its live connections (websockets) on port 50800: forward that too when it is open
# Always forwarded: the Loupe's page needs it, and it may simply not have answered yet (a rerun wrote it empty: 9 Dec)
extra=50800
if ! timeout 2 bash -c "exec 3<> /dev/tcp/$loupe/50800" 2> /dev/null; then
    echo "Note: port 50800 (the page's live connections) does not answer yet; it is forwarded anyway"
fi

# Save the mDNS name only when the system's own lookup resolves it (then a new link-local address after a
# Loupe restart still works); otherwise the address
if [[ -n $name ]] && ! getent hosts "$name" > /dev/null; then
    name=""
fi
mkdir -p "$(dirname "$CONF")"
cat > "$CONF" << EOF
# Written by loupe_setup.sh on $(date '+%Y-%m-%d %H:%M'). Read by loupe_link (./run.sh field).
LOUPE_HOST=${name:-$loupe}
LOUPE_ADDRESS=$loupe
LOUPE_PORT=$found
LOUPE_SCHEME=$scheme
LOUPE_EXTRA_PORTS=$extra
LOUPE_DEVICE=$DEV
LOUPE_LOCAL_ADDRESS=$local_address
EOF
chown -R "$OWNER:" "$(dirname "$CONF")"

echo
echo "Saved $CONF"
echo "Loupe dashboard:"
echo "  on the LattePanda:   $scheme://${name:-$loupe}:$found/"
echo "  from the laptop:     $scheme://<lattepanda address>:8090/   (also forwards port ${extra:-none}; while ./run.sh field runs, or:"
echo "                       ros2 run scout_navigation loupe_link)  - or click the Loupe pill on the rover dashboard"
