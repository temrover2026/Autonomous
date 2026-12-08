"""The RTK correction chains: the commands that feed the GNSS receiver its corrections and serve its NMEA.

Used by field.launch.py (started once at launch) and by rtk_switch (swapped from the dashboard), so both
run exactly the same commands.

    vicpos: VicPos network RTK (the UniMelb base) over the internet, through the team's bridge (its own VicPos
            account, ~/ros2_ws/rtk_gps_bridge.py) behind the NTRIP 1.0 proxy
    gs18:   the team's Leica GS18 I base through scout_navigation.rtk_gps_bridge; gs18_link wlan (its NTRIP caster
            over its own Wi-Fi, login from rtk_env), radio (UHF radio modem) or tcp (raw RTCM over TCP)
Every chain serves the receiver's NMEA on nmea_port for the gnss driver.
"""


def chain_commands(system, link, value):
    """[(name, command)] for one chain; `value(name)` returns a setting as a string. Raises on a bad choice."""
    if system == 'vicpos':
        return [
            # The bridge's NTRIP 2.0 request gets chunked replies it writes to the receiver unframed;
            # through this proxy the caster answers NTRIP 1.0 with plain RTCM
            ('ntrip_proxy', ['python3', '-m', 'scout_navigation.ntrip_proxy',
                             '--listen-port', value('ntrip_proxy_port')]),
            ('rtk_bridge', ['python3', value('rtk_bridge'), '--tcp-port', value('nmea_port'),
                            '--mount', value('ntrip_mount'),
                            '--ntrip-host', '127.0.0.1', '--ntrip-port', value('ntrip_proxy_port')]),
        ]
    if system != 'gs18':
        raise RuntimeError(f'rtk:={system} is not known: use rtk:=vicpos (current) or rtk:=gs18 (GS18 base)')
    command = ['python3', '-m', 'scout_navigation.rtk_gps_bridge', '--tcp-port', value('nmea_port')]
    if link == 'wlan':
        command += ['--env-file', value('rtk_env'), '--ntrip-v1', '--ntrip-host', value('gs18_host'),
                    '--ntrip-port', value('gs18_port'), '--mount', value('gs18_mount')]
    elif link == 'radio':
        if not value('radio_port'):
            raise RuntimeError('gs18_link:=radio needs radio_port:=/dev/serial/by-id/<radio>')
        command += ['--source', 'serial', '--radio-port', value('radio_port'), '--radio-baud', value('radio_baud')]
    elif link == 'tcp':
        if not value('rtcm_host'):
            raise RuntimeError('gs18_link:=tcp needs rtcm_host:=<GS18 IP>')
        command += ['--source', 'tcp', '--rtcm-host', value('rtcm_host'), '--rtcm-port', value('rtcm_port')]
    else:
        raise RuntimeError(f'gs18_link:={link} is not known: use wlan, radio or tcp')
    return [('rtk_bridge', command)]
