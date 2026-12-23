# SPDX-License-Identifier: BSD-2-Clause-Patent
"""The main process of the installer on the tablet. It starts the touch interface, drives it with one JSON
message a line (the interface holds every text; this side sends identifiers and numbers), joins Wi-Fi with erhai-net and
runs the transaction chosen (tablet.TabletInstaller). The log is kept in memory and copied to
EFI/erhai-installer/install.log once the ESP can be written. An HTTP proxy typed on the Wi-Fi screen carries
every request of the session."""
import contextlib
import io
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
import threading
import time
import traceback
import urllib.request

import tablet
from layout import GIB, LAYOUT_SYSTEMS, LAYOUTS, MACOS_NAME, need, plan

RELEASE = Path('/opt/erhai/release.json')
UI = '/bin/erhai-installer-ui'
# Init returns the tablet to fastboot after a while without a mark: each user action and progress update makes one.
MARK = '/bin/installer-mark'
# installer-server leaves this once a computer has run a command in this session.
HOST = '/run/installer-host'
STEPS = {
    'install': ('check', 'partition', 'download', 'assemble', 'boot'),
    'reinstall-macos': ('check', 'partition', 'download', 'assemble', 'boot'),
    'update': ('check', 'download', 'boot'),
    'restore-android': ('check', 'boot', 'partition'),
}
# Nominal sizes and rates until the steps report their own: the progress bar weighs each step by its bytes.
NOMINAL_BYTES = dict(check=64 << 20, partition=1 << 30, download=13 * GIB, assemble=24 * GIB, boot=256 << 20)
UPDATE_DOWNLOAD_BYTES = 2 * GIB
WRITE_RATE = 300e6
DOWNLOAD_RATE = 20e6
# A 25 KB/s link (#428) delivers one of _get's 256 KiB reads in about 10 s: a shorter window reads 0 between them.
RATE_WINDOW = 10
# Under 2 s a step's span is mostly its first request's setup (name, TCP, TLS, then again after the redirect).
RATE_MIN_SPAN = 2
REBOOT_SECONDS = 10
# host:port, the host a name, an IPv4 address or a bracketed IPv6 one.
PROXY = re.compile(r'(?:http://)?([A-Za-z0-9.-]+|\[[0-9A-Fa-f:.]+\]):([0-9]{1,5})')
# Linux sends a SYN at 0, 1 and 3 s (initial RTO 1 s, RFC 6298 2.1, doubled each time): three tries.
PROXY_TIMEOUT = 5


class Log(io.TextIOBase):
    """Everything the transactions print, kept in memory."""

    def __init__(self):
        self.lines = []
        self.lock = threading.Lock()

    def write(self, text):
        with self.lock:
            self.lines.append(text)
        return len(text)

    def text(self):
        with self.lock:
            return ''.join(self.lines)


def nominal_rate(name):
    return DOWNLOAD_RATE if name == 'download' else WRITE_RATE


class Progress:
    """Step states, byte counts and the remaining time of one transaction."""

    def __init__(self, steps, totals):
        self.steps = list(steps)
        self.state = {name: 'pending' for name in self.steps}
        self.done = {name: 0 for name in self.steps}
        self.total = {name: totals.get(name, NOMINAL_BYTES.get(name, 1 << 20)) for name in self.steps}
        self.started = {}
        self.samples = {}
        self.shown = 0

    def activate(self, name):
        if name not in self.state:
            return
        index = self.steps.index(name)
        for earlier in self.steps[:index]:
            if self.state[earlier] != 'done':
                self.state[earlier] = 'done'
                self.done[earlier] = self.total[earlier]
        self.state[name] = 'active'
        if name not in self.started:
            self.started[name] = (time.monotonic(), self.done[name])
            self.samples[name] = [self.started[name]]

    def update(self, name, done, total):
        if name not in self.state:
            return
        if self.state[name] == 'pending':
            self.activate(name)
        if total:
            self.total[name] = total
        self.done[name] = min(done, self.total[name])
        now = time.monotonic()
        samples = self.samples[name]
        samples.append((now, self.done[name]))
        # The first sample kept is the count at the start of any window rate() can still ask for.
        while len(samples) > 1 and samples[1][0] <= now - RATE_WINDOW:
            samples.pop(0)

    def finish(self):
        for name in self.steps:
            self.state[name] = 'done'
            self.done[name] = self.total[name]

    def rate(self, name):
        """Bytes a second of a running step. The download's over the last RATE_WINDOW seconds up to now (or since it
        began), so a stall or a slower network shows at once. The local steps report in a few coarse stages, minutes
        apart: their average since they began, the nominal rate until they first move."""
        if name not in self.started:
            return None
        now = time.monotonic()
        began, at_start = self.started[name]
        elapsed = now - began
        if name != 'download':
            return (self.done[name] - at_start) / elapsed if elapsed > 0 and self.done[name] > at_start else nominal_rate(name)
        if elapsed < RATE_MIN_SPAN:
            return None
        start = max(now - RATE_WINDOW, began)
        base = [done for at, done in self.samples[name] if at <= start][-1]
        return (self.done[name] - base) / (now - start)

    def message(self):
        total = sum(self.total.values())
        # Totals become known as steps report them; what was shown is not taken back.
        self.shown = percent = max(self.shown, int(100 * sum(self.done.values()) / total) if total else 0)
        eta = 0
        steps = []
        for name in self.steps:
            state = self.state[name]
            step = dict(id=name, state=state)
            if state != 'done':
                # The running step at its measured rate, those not started at their nominal ones.
                rate = self.rate(name) if state == 'active' else nominal_rate(name)
                eta = eta + (self.total[name] - self.done[name]) / rate if eta is not None and rate else None
            if name == 'download' and state == 'active':
                step.update(done_bytes=self.done[name], total_bytes=self.total[name],
                            rate_bps=None if rate is None else int(rate))
            steps.append(step)
        return dict(screen='progress', percent=percent, eta_s=None if eta is None else int(eta), steps=steps)


class Server(tablet.Events):
    def __init__(self, send, installer=tablet.TabletInstaller, net='erhai-net', release=None, reboot=None,
                 installer_options=None, mark=None):
        self.send_line = send
        self.make = installer
        self.options = installer_options or {}
        self.net = net
        self.release = release or {}
        self.reboot_command = reboot or (lambda action: subprocess.run(['sh', '-c', f'sync; {action} -f']))
        self.log = Log()
        self.lock = threading.Lock()
        self.history = []
        self.mode = self.layout = None
        self.region = 'zh_CN'
        self.lang = 'zh'
        self.worker = None
        self.progress = None
        self.last_sent = 0.0
        self.esp_ready = False
        self.probe = None
        self.stopping = False
        self.mark = mark or (lambda: subprocess.run([MARK]))

    # Messages.

    def send(self, message, remember=True):
        with self.lock:
            self.send_line(json.dumps(message, separators=(',', ':')))
        if remember and message['screen'] not in ('progress', 'error'):
            if not self.history or self.history[-1]['screen'] != message['screen']:
                self.history.append(message)
            else:
                self.history[-1] = message

    def current(self):
        return self.history[-1] if self.history else None

    def resend(self):
        if self.current():
            self.send(self.current())

    def report(self, text):
        self.log.write(time.strftime('%H:%M:%S ') + text + '\n')

    # The tablet.

    def start(self):
        with contextlib.redirect_stdout(self.log):
            try:
                self.probe = self.make('install', **self.options)
                self.probe.connect()
                self.esp = self.probe.read_esp()
                self.esp_ready = bool(self.esp)
                self.send(self.welcome())
            except Exception as error:
                self.fail('check', error)

    def welcome(self):
        probe = self.probe
        battery, charging = probe.power()
        layout = probe.installed_layout()
        systems = list(LAYOUT_SYSTEMS[layout]) if layout else ['android'] + (
            ['linux'] if probe.existing == 'linux' else [])
        version = (self.esp.get('version') or {}).get('version') if layout else None
        modes = probe.modes(self.esp)
        meminfo = probe.path('/proc/meminfo')
        ram = int(meminfo.read_text().split()[1]) * 1024 if meminfo.is_file() else 0
        disk = probe.table.sectors * 4096
        device = dict(model=probe.model['name'].upper(), ram_gb=round(ram / 1e9 / 4) * 4,
                      disk_gb=min((128, 256, 512, 1024), key=lambda size: abs(size * 1e9 - disk)), battery=battery,
                      charging=charging, unlocked=probe.fb.variable('unlocked') == 'yes', systems=systems)
        return dict(screen='welcome', device=device, version=self.release.get('version'),
                    macos=self.release.get('macos'),
                    installed=dict(version=version, layout=layout) if layout else None, modes=modes)

    def layouts(self):
        probe = self.probe
        gib = lambda size: size // GIB
        options = []
        names = [probe.installed_layout()] if self.mode == 'reinstall-macos' else list(LAYOUTS)
        for name in names:
            table = probe.table if self.mode == 'reinstall-macos' else plan(probe.table, name, 0)
            parts = []
            if 'android' in LAYOUT_SYSTEMS[name]:
                parts.append(['android', gib(table.part('userdata').size)])
            if 'linux' in LAYOUT_SYSTEMS[name]:
                parts.append(['linux', gib(table.part('linux_rootfs').size + table.part('linux_data').size)])
            parts.append(['macos', gib(table.part(MACOS_NAME).size)])
            options.append(dict(id=name, parts=parts))
        selected = self.layout if self.layout in names else names[0]
        return dict(screen='layouts', disk_gb=probe.table.sectors * 4096 // GIB, options=options, selected=selected,
                    region=self.region, regions=list(tablet.REGIONS))

    def download_bytes(self):
        return UPDATE_DOWNLOAD_BYTES if self.mode == 'update' else NOMINAL_BYTES['download']

    def wifi(self, networks=None, connecting=None, error=None):
        previous = self.current() if self.current() and self.current()['screen'] == 'wifi' else {}
        return dict(screen='wifi', networks=networks if networks is not None else previous.get('networks', []),
                    connecting=connecting, error=error, download_gib=round(self.download_bytes() / GIB, 1))

    def online(self):
        try:
            status = json.loads(self.erhai_net('status'))
            return status.get('state') == 'COMPLETED' and bool(status.get('ip'))
        except (RuntimeError, ValueError, AttributeError):
            return False

    def erhai_net(self, *args):
        result = subprocess.run([self.net, *args], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=120)
        self.report(f'erhai-net {args[0]}: exit {result.returncode}')
        if result.returncode:
            raise RuntimeError(result.stdout.strip())
        return result.stdout

    def scan(self):
        networks = []
        try:
            for line in self.erhai_net('scan').splitlines():
                if line.strip():
                    item = json.loads(line)
                    networks.append(dict(ssid=item['ssid'], signal=item.get('signal', 0), secure=item.get('secure', True)))
        except (RuntimeError, ValueError, KeyError) as error:
            self.report(f'Wi-Fi scan failed: {error}')
        return networks

    def connect(self, ssid, psk, proxy):
        typed, proxy = proxy.strip(), PROXY.fullmatch(proxy.strip())
        if typed and not (proxy and 1 <= int(proxy[2]) <= 65535):
            self.send(self.wifi(error='proxy'))
            return
        self.use_proxy(f'http://{proxy[1]}:{int(proxy[2])}' if typed else None)
        self.send(self.wifi(connecting=ssid))
        try:
            self.erhai_net('connect', ssid, psk)
        except RuntimeError as error:
            reason = str(error).split()[0] if str(error).split() else 'timeout'
            self.send(self.wifi(error=reason if reason in ('auth', 'dhcp', 'dns', 'timeout') else 'timeout'))
            return
        except subprocess.TimeoutExpired:
            self.send(self.wifi(error='timeout'))
            return
        if typed:
            try:
                socket.create_connection((proxy[1].strip('[]'), int(proxy[2])), timeout=PROXY_TIMEOUT).close()
            except OSError as error:
                self.report(f'HTTP proxy: {error}')
                self.send(self.wifi(error='proxy'))
                return
        # Back from the next screen shows the list, not the connection that has finished.
        self.history[-1] = self.wifi()
        self.send(self.confirm())

    def use_proxy(self, url):
        """Requests of this process and of the programs it starts go through URL, or straight out when it is None."""
        for name in ('http_proxy', 'https_proxy', 'HTTP_PROXY', 'HTTPS_PROXY'):
            if url:
                os.environ[name] = url
            else:
                os.environ.pop(name, None)
        # urlopen keeps the opener, and with it the proxies, it built at its first call.
        urllib.request.install_opener(None)
        self.report(f'HTTP proxy: {url or "none"}')

    def confirm(self):
        probe = self.probe
        installed = probe.installed_layout()
        had = set(LAYOUT_SYSTEMS[installed]) if installed else {'android'} | (
            {'linux'} if probe.existing == 'linux' else set())
        layout = self.layout or installed
        keep, erase = [], []
        if self.mode == 'install':
            erase = ['android_data'] + [f'{s}_data' for s in ('linux', 'macos') if s in had]
            keep = ['android_system'] if 'android' in LAYOUT_SYSTEMS[layout] else []
            table = plan(probe.table, layout, 0)
        elif self.mode == 'reinstall-macos':
            erase = ['macos_data']
            keep = [k for s, k in (('android', 'android_data'), ('android', 'android_system'), ('linux', 'linux_data'))
                    if s in had]
            table = probe.table
        elif self.mode == 'update':
            keep = [k for s, k in (('android', 'android_data'), ('android', 'android_system'), ('linux', 'linux_data'),
                                   ('macos', 'macos_data')) if s in had]
            table = probe.table
        else:
            erase, keep, layout, table = ['all'], ['android_system'], None, None
        sizes = []
        if table is not None:
            for system, name in (('macos', MACOS_NAME), ('linux', 'linux_data'), ('android', 'userdata')):
                if system in LAYOUT_SYSTEMS[layout]:
                    size = table.part(name).size + (table.part('linux_rootfs').size if system == 'linux' else 0)
                    sizes.append([system, size // GIB])
        progress = self.new_progress()
        seconds = sum(progress.total[n] / nominal_rate(n) for n in progress.steps)
        return dict(screen='confirm', erase=erase, keep=keep, sizes=sizes, minutes=max(1, round(seconds / 60)),
                    reserved=self.reserved(layout))

    def reserved(self, layout):
        """The systems whose partitions an installation creates empty, for their own projects to install."""
        return ['linux'] if self.mode == 'install' and 'linux' in LAYOUT_SYSTEMS[layout] else []

    def new_progress(self):
        totals = dict(download=self.download_bytes())
        if self.mode == 'restore-android':
            totals['boot'] = 200 << 20
        return Progress(STEPS[self.mode], totals)

    # Events from the transaction (tablet.Events).

    def step(self, name):
        self.report('STEP ' + name)
        self.progress.activate(name)
        self.mark()
        self.flush_log()
        self.send(self.progress.message())

    def transferred(self, name, done, total):
        name = name if name == 'download' else ('assemble' if self.mode != 'update' else 'download')
        if name == 'assemble' and total:
            # The assembly counts its stages, not bytes: weigh them as the step's nominal bytes.
            done, total = NOMINAL_BYTES['assemble'] * done // total, NOMINAL_BYTES['assemble']
        self.progress.update(name, done, total)
        now = time.monotonic()
        if now - self.last_sent >= 0.5:
            self.last_sent = now
            self.mark()
            self.send(self.progress.message())

    def flush_log(self):
        """Copy the log to the ESP once it holds the installer's directory."""
        installer = getattr(self, 'installer', None)
        if installer is None or not installer.has_esp():
            return
        state = getattr(installer, 'state', None) or {}
        if not (state.get('esp') or self.esp_ready):
            return
        try:
            with installer.esp(write=True) as root:
                if (root / tablet.DIR).is_dir():
                    installer.put_bytes(root, tablet.LOG, self.log.text().encode())
                    self.esp_ready = True
        except Exception as error:
            self.report(f'Log not copied to the ESP: {error}')

    # The transaction.

    def run(self):
        self.progress = self.new_progress()
        self.send(self.progress.message())
        try:
            need(not self.probe.path(HOST).exists(), 'A computer is working on this tablet over USB (tools/install). '
                 'Finish there, or restart the tablet to install here')
            with contextlib.redirect_stdout(self.log):
                options = dict(self.options, events=self)
                options['layout'] = self.layout
                options['region'] = self.region
                self.installer = self.make(self.mode, **options)
                self.installer.run()
        except Exception as error:
            self.fail(self.active_step(), error)
            return
        self.progress.finish()
        self.send(self.progress.message())
        self.flush_log()
        # The interface sends reboot when its countdown ends or the button is pressed.
        self.send(dict(screen='done', reboot_in=REBOOT_SECONDS, reserved=self.reserved(self.installer.args.layout)))

    def active_step(self):
        if self.progress is None:
            return 'check'
        active = [n for n in self.progress.steps if self.progress.state[n] == 'active']
        return active[-1] if active else self.progress.steps[0]

    def fail(self, step, error):
        self.report('ERROR ' + ''.join(traceback.format_exception(error)))
        self.flush_log()
        detail = ' '.join(str(error).split())[:300] or type(error).__name__
        self.send(dict(screen='error', step=step, detail=detail, log=tablet.LOG if self.esp_ready else None))

    # Actions from the interface.

    def handle(self, action):
        # A fault in any action ends on the error screen, not a frozen one with the interface gone.
        try:
            self.dispatch(action)
        except Exception as error:
            self.fail(self.active_step(), error)

    def dispatch(self, action):
        self.mark()
        kind = action.get('action')
        self.report('ACTION ' + kind)
        if self.worker and self.worker.is_alive() and kind not in ('lang',):
            return
        screen = (self.current() or {}).get('screen')
        if kind == 'lang':
            # The interface switches by itself; the language goes into the log only.
            self.lang = action.get('value', self.lang)
        elif kind == 'mode':
            self.mode = action['value']
            self.layout = None
            if self.mode in ('install', 'reinstall-macos'):
                self.send(self.layouts())
            elif self.mode == 'update':
                self.layout = self.probe.installed_layout()
                self.send(self.wifi(networks=self.scan()) if not self.online() else self.confirm())
            else:
                self.send(self.confirm())
        elif kind == 'layout':
            self.layout = action['id']
            self.region = action.get('region', self.region)
            self.send(self.wifi(networks=self.scan()) if not self.online() else self.confirm())
        elif kind == 'wifi_scan':
            self.send(self.wifi(networks=self.scan()))
        elif kind == 'wifi_connect':
            self.connect(action['ssid'], action.get('psk', ''), action.get('proxy', ''))
        elif kind == 'confirm' and screen == 'confirm':
            self.worker = threading.Thread(target=self.run, daemon=True)
            self.worker.start()
        elif kind in ('back', 'retry'):
            self.back()
        elif kind in ('reboot', 'poweroff') and not self.stopping:
            # The countdown and the button may both send it: the first one counts.
            self.stopping = True
            self.flush_log()
            self.reboot_command(kind)

    def back(self):
        """From an error, the screen before it; elsewhere, the screen before this one."""
        if not self.history:
            self.start()
            return
        if self.history and self.history[-1]['screen'] in ('confirm',) and self.progress is not None:
            self.progress = None
            if self.needs_network() and not self.online():
                self.send(self.wifi(networks=self.scan()))
            else:
                self.send(self.confirm())
            return
        if len(self.history) > 1:
            self.history.pop()
        self.resend()

    def needs_network(self):
        return self.mode != 'restore-android'


def main():
    release = json.loads(RELEASE.read_text()) if RELEASE.is_file() else {}
    ui = subprocess.Popen([UI], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    def send(line):
        ui.stdin.write(line + '\n')
        ui.stdin.flush()

    server = Server(send, release=release)
    server.start()
    for line in ui.stdout:
        try:
            action = json.loads(line)
        except json.JSONDecodeError:
            server.report('Unreadable message from the interface: ' + line.strip())
            continue
        server.handle(action)
    sys.exit(ui.wait())


if __name__ == '__main__':
    main()
