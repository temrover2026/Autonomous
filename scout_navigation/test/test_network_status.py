"""The Tailscale pill's three states from `tailscale status --json`."""
from scout_navigation.network_status import tailscale_state

SELF = {'TailscaleIPs': ['100.64.0.10', 'fd7a::1'], 'DNSName': 'rover.example-tailnet.ts.net.'}


def test_online():
    assert tailscale_state({'BackendState': 'Running', 'Self': {**SELF, 'Online': True}}) == \
        ('online', '100.64.0.10', 'rover')


def test_running_without_internet_is_offline():
    assert tailscale_state({'BackendState': 'Running', 'Self': {**SELF, 'Online': False}})[0] == 'offline'


def test_stopped_logged_out_or_missing_is_off():
    assert tailscale_state({'BackendState': 'Stopped', 'Self': SELF})[0] == 'off'
    assert tailscale_state({'BackendState': 'NeedsLogin'})[0] == 'off'
    assert tailscale_state(None) == ('off', '', '')
