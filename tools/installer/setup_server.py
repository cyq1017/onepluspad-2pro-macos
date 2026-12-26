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
from layout import GIB, LAYOUT_SYSTEMS, LAYOUTS, LEAST_GIB, plan, shares
import seed_settings  # in image/, which main puts on the path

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
    'new-macos': ('check', 'download', 'assemble', 'boot'),   # an update whose macOS is not the installed one
    'update-installer': ('check', 'download'),
    'restore-android': ('check', 'boot', 'partition'),
}
# Nominal sizes and rates until the steps report their own: the progress bar weighs each step by its bytes.
NOMINAL_BYTES = dict(check=64 << 20, partition=1 << 30, download=13 * GIB, assemble=24 * GIB, boot=256 << 20)
INSTALLER_DOWNLOAD_BYTES = 96 << 20   # installer.img, sealed to boot_a's size
WRITE_RATE = 300e6
DOWNLOAD_RATE = 20e6
# On the tablet the assembly's 24 GiB take 11 minutes.
ASSEMBLE_RATE = 40e6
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
    return dict(download=DOWNLOAD_RATE, assemble=ASSEMBLE_RATE).get(name, WRITE_RATE)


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
                 installer_options=None, mark=None, latest_release=None):
        self.send_line = send
        self.make = installer
        self.options = installer_options or {}
        self.net = net
        self.release = release or {}
        self.reboot_command = reboot or (lambda action: subprocess.run(['sh', '-c', f'sync; {action} -f']))
        self.latest_release = latest_release or tablet.latest_release
        self.log = Log()
        self.lock = threading.Lock()
        self.turn = threading.Lock()   # one action, or one release check's result, at a time
        self.history = []
        self.mode = self.layout = None
        self.sizes = {}   # GiB by system, of the layout chosen
        self.change = None   # what an update does to macOS (TabletInstaller.new_macos)
        self.checking = None   # the thread of the release check the welcome screen waits for
        self.target_release = None
        self.region = 'zh_CN'
        self.account = {}
        self.lang = 'zh'
        self.worker = None
        self.network_change = threading.Event()   # the user wants the download ended to choose another network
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

    # A computer that drives the session over USB.

    def yield_to_host(self):
        """Show that a computer works on the tablet, without a button that could end that, and whether it is shown: not while
        this side works, nor over its result, whose restart starts what it installed."""
        if not Path(HOST).exists() or (self.worker and self.worker.is_alive()) or (self.current() or {}).get('screen') == 'done':
            return False
        self.checking = None   # what a release check still finds is not shown
        self.send(dict(screen='host_busy'), remember=False)
        return True

    def watch_host(self):
        while not Path(HOST).exists():
            time.sleep(1)
        self.guarded(self.yield_to_host)

    # The tablet.

    def start(self):
        with contextlib.redirect_stdout(self.log):
            try:
                self.probe = self.make('install', **self.options)
                self.probe.connect()
                self.esp = self.probe.read_esp()
                self.esp_ready = bool(self.esp)
                self.stopped = self.esp.get('state') or {}
                self.region = self.stopped.get('region', self.region)
                self.send(self.welcome())
            except Exception as error:
                self.fail('check', error)

    def welcome(self):
        probe = self.probe
        battery, charging = probe.power()
        layout = self.present_layout()
        systems = list(LAYOUT_SYSTEMS[layout]) if layout else ['android'] + (
            ['linux'] if probe.existing == 'linux' else [])
        version = (self.esp.get('version') or {}).get('version') if layout else None
        modes = probe.modes(self.esp)
        meminfo = probe.path('/proc/meminfo')
        ram = int(meminfo.read_text().split()[1]) * 1024 if meminfo.is_file() else 0
        disk = probe.table.sectors * 4096
        device = dict(model=probe.model['name'].upper(), ram_gb=round(ram / 1e9 / 4) * 4,
                      disk_gb=min((128, 256, 512, 1024), key=lambda size: abs(size * 1e9 - disk)), battery=battery,
                      charging=charging, systems=systems)
        return dict(screen='welcome', device=device, version=self.release.get('version'),
                    macos=self.release.get('macos'),
                    installed=dict(version=version, layout=layout, finished=not self.stopped) if layout else None, modes=modes,
                    change=probe.macos_change(self.esp['version'])[1] if 'update' in modes and
                    self.esp['version'].get('macos') != self.release.get('macos') else None,
                    update_check=None)

    def show_check(self, state, version=None, detail=None):
        """The welcome screen with a release check's state; Back to it later shows it without."""
        welcome = self.welcome()
        self.history = [welcome]
        self.send(dict(welcome, update_check=dict(state=state, version=version, detail=detail)), remember=False)

    def check_for_update(self):
        self.show_check('checking')
        self.checking = threading.Thread(target=self.find_release, daemon=True)
        self.checking.start()

    def find_release(self):
        """The release check, in a thread of its own: the buttons work while the network takes its time."""
        latest = failure = None
        try:
            latest = self.latest_release()
        except Exception as error:
            self.report(f'Release check failed: {error}')
            failure = ' '.join(str(error).split())[:300] or type(error).__name__
        self.guarded(self.checked, latest, failure)

    def checked(self, latest, failure):
        if self.checking is not threading.current_thread():   # the user has gone on
            return
        self.checking = None
        own = self.release.get('version')
        if failure:
            self.show_check('error', detail=failure)
        elif latest and tablet.parse_version(latest['version']) > (tablet.parse_version(own) or ()):
            self.history = [self.welcome()]
            self.mode, self.target_release = 'update-installer', latest
            self.send(self.confirm())
        else:
            self.show_check('up_to_date', version=own)

    def present_layout(self):
        """The layout the tablet has, also when boot_a does not hold it yet."""
        installed = self.probe.installed_layout()
        return installed and (self.stopped.get('layout') or installed)

    def planned(self, layout, sizes):
        return plan(self.probe.table, layout, 0, android_gib=sizes.get('android'), linux_gib=sizes.get('linux'))

    def sizes_with(self, layout):
        """The GiB of Android and Linux with LAYOUT: chosen, the ones they have now, or the default."""
        if layout == self.layout and self.sizes:
            return self.sizes
        if layout == self.present_layout():
            now = shares(self.probe.table, layout)
            if all(gib >= LEAST_GIB[system] for system, gib in now.items()):
                return now
        return shares(self.planned(layout, {}), layout)

    def layouts(self):
        """The layouts to choose from; each part is a system, its GiB and the least it can be given, None where the
        partitions stay as they are."""
        probe = self.probe
        if self.mode == 'reinstall-macos':
            name = probe.installed_layout()
            options = [dict(id=name, parts=[[system, gib, None] for system, gib in shares(probe.table, name).items()])]
        else:
            options = [dict(id=name, parts=[[system, gib, LEAST_GIB[system]] for system, gib in
                                            shares(self.planned(name, self.sizes_with(name)), name).items()])
                       for name in LAYOUTS]
        names = [option['id'] for option in options]
        selected = next(name for name in (self.layout, self.stopped.get('layout'), names[0]) if name in names)
        return dict(screen='layouts', disk_gb=probe.table.sectors * 4096 // GIB, options=options, selected=selected,
                    region=self.region, regions=list(tablet.REGIONS))

    def download_bytes(self):
        if self.mode in ('check-update', 'update-installer'):
            return INSTALLER_DOWNLOAD_BYTES
        if self.mode == 'update' and not self.change:
            return self.probe.assembly()['update_bytes']() + (0 if self.esp.get('environment') else INSTALLER_DOWNLOAD_BYTES)
        return NOMINAL_BYTES['download']

    def wifi(self, networks=None, connecting=None, error=None):
        previous = self.current() if self.current() and self.current()['screen'] == 'wifi' else {}
        return dict(screen='wifi', networks=networks if networks is not None else previous.get('networks', []),
                    connecting=connecting, error=error, download_mib=self.download_bytes() >> 20)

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
        except (RuntimeError, ValueError, KeyError, OSError, subprocess.TimeoutExpired) as error:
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
            self.erhai_net('connect', '--', ssid, psk)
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
        if self.mode == 'check-update':
            self.check_for_update()
            return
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
            table = self.planned(layout, self.sizes)
        elif self.mode == 'reinstall-macos':
            erase = ['macos_data']
            keep = [k for s, k in (('android', 'android_data'), ('android', 'android_system'), ('linux', 'linux_data'))
                    if s in had]
            table = probe.table
        elif self.mode in ('update', 'update-installer'):
            keep = [k for s, k in (('android', 'android_data'), ('android', 'android_system'), ('linux', 'linux_data'),
                                   ('macos', 'macos_data')) if s in had]
            table = probe.table if self.mode == 'update' else None
        else:
            erase, keep, layout, table = ['all'], ['android_system'], None, None
        sizes = [] if table is None else [[system, gib] for system, gib in reversed(shares(table, layout).items())]
        progress = self.new_progress()
        seconds = sum(progress.total[n] / nominal_rate(n) for n in progress.steps)
        return dict(screen='confirm', mode=self.mode, erase=erase, keep=keep, sizes=sizes, minutes=max(1, round(seconds / 60)),
                    reserved=self.reserved(layout), change=self.shown_change(),
                    target_version=self.target_release['version'] if self.target_release else None)

    def shown_change(self):
        return self.change and {key: self.change[key] for key in ('from', 'to', 'gib')}

    def reserved(self, layout):
        """The systems whose partitions an installation creates empty, for their own projects to install."""
        return ['linux'] if self.mode == 'install' and 'linux' in LAYOUT_SYSTEMS[layout] else []

    def new_progress(self):
        totals = dict(download=self.download_bytes())
        if self.mode == 'restore-android':
            totals['boot'] = 200 << 20
        return Progress(STEPS['new-macos' if self.change else self.mode], totals)

    def show_progress(self):
        battery, charging = self.probe.power()
        self.send(dict(self.progress.message(), mode=self.mode, battery=battery, charging=charging))

    # Events from the transaction (tablet.Events).

    def step(self, name):
        self.report('STEP ' + name)
        self.progress.activate(name)
        self.mark()
        self.flush_log()
        self.show_progress()

    def transferred(self, name, done, total):
        if name == 'download' and self.network_change.is_set():
            return False   # ends the download
        if name == 'assemble' and total:
            # The assembly counts its stages, not bytes: weigh them as the step's nominal bytes.
            done, total = NOMINAL_BYTES['assemble'] * done // total, NOMINAL_BYTES['assemble']
        self.progress.update(name, done, total)
        now = time.monotonic()
        if now - self.last_sent >= 0.5:
            self.last_sent = now
            self.mark()
            self.show_progress()

    def flush_log(self, propagate_ro=False):
        """Copy the log to the ESP once it holds the installer's directory. Returns its path there, None when it was not copied."""
        installer = getattr(self, 'installer', None)
        if installer is None or not installer.has_esp():
            return None
        state = getattr(installer, 'state', None) or {}
        if not (state.get('esp') or self.esp_ready):
            return None
        try:
            with installer.esp(write=True) as root:
                if (root / tablet.DIR).is_dir():
                    installer.put_bytes(root, tablet.LOG, self.log.text().encode())
                    self.esp_ready = True
                    return tablet.LOG
        except tablet.RestoreReadOnlyError as error:
            if propagate_ro:
                raise
            self.report(f'Could not restore read-only after copying the log: {error}')
        except Exception as error:
            self.report(f'Log not copied to the ESP: {error}')
        return None

    # The transaction.

    def run(self):
        self.progress = self.new_progress()
        self.show_progress()
        try:
            with contextlib.redirect_stdout(self.log):
                options = dict(self.options, events=self)
                options['layout'] = self.layout
                options['sizes'] = self.sizes
                options['region'] = self.region
                if self.account:
                    options['account'] = self.account
                if self.target_release:
                    options['target_release'] = self.target_release
                self.installer = self.make(self.mode, **options)
                self.installer.run()
        except InterruptedError:   # the download ended for change_network, and the disk is read-only again
            self.progress = None
            self.history.pop()   # the confirmation, which follows the Wi-Fi screen
            self.send(self.wifi(networks=self.scan()))
            return
        except Exception as error:
            self.fail(self.active_step(), error)
            return
        self.progress.finish()
        self.show_progress()
        try:
            self.flush_log(propagate_ro=True)
        except tablet.RestoreReadOnlyError as error:
            self.fail(self.progress.steps[-1], error, flush=False)
            return
        # The interface sends reboot when its countdown ends or the button is pressed; no countdown over a note to read.
        unmarked = self.installer.boot_unmarked
        self.send(dict(screen='done', mode=self.mode,
                       reboot_in=0 if (unmarked or self.mode == 'update-installer') else REBOOT_SECONDS,
                       reserved=self.reserved(self.installer.args.layout), unmarked=unmarked))

    def active_step(self):
        if self.progress is None:
            return 'check'
        active = [n for n in self.progress.steps if self.progress.state[n] == 'active']
        return active[-1] if active else self.progress.steps[0]

    def fail(self, step, error, flush=True):
        self.report('ERROR ' + ''.join(traceback.format_exception(error)))
        log = self.flush_log() if flush else None
        detail = ' '.join(str(error).split())[:300] or type(error).__name__
        self.send(dict(screen='error', step=step, detail=detail, log=log))

    # Actions from the interface.

    def handle(self, action):
        self.guarded(self.dispatch, action)

    def guarded(self, act, *args):
        # A fault in any action ends on the error screen, not a frozen one with the interface gone.
        with self.turn:
            try:
                act(*args)
            except Exception as error:
                self.fail(self.active_step(), error)

    def dispatch(self, action):
        self.mark()
        kind = action.get('action')
        self.report('ACTION ' + kind)
        if self.worker and self.worker.is_alive() and kind not in ('lang',):
            if kind == 'change_network' and self.active_step() == 'download':
                self.network_change.set()
            return
        screen = (self.current() or {}).get('screen')
        if kind == 'lang':
            # The interface switches by itself; the language goes into the log only.
            self.lang = action.get('value', self.lang)
            return
        if self.yield_to_host():
            return
        self.checking = None   # any other action leaves the welcome screen, or asks anew
        if kind == 'check_update':
            self.mode = 'check-update'
            self.change = self.target_release = None
            if self.online():
                self.check_for_update()
            else:
                self.send(self.wifi(networks=self.scan()))
        elif kind == 'mode':
            self.mode = action['value']
            self.change = self.target_release = None
            self.account = {}
            self.layout, self.sizes = None, {}
            if self.mode in ('install', 'reinstall-macos'):
                self.send(self.layouts())
            elif self.mode == 'update':
                self.change = self.probe.new_macos()
                self.layout = self.probe.installed_layout()
                self.send(self.wifi(networks=self.scan()) if not self.online() else self.confirm())
            else:
                self.send(self.confirm())
        elif kind == 'layout' and screen == 'layouts':
            self.layout, self.sizes = action['id'], action.get('sizes') or {}
            self.region = action.get('region', self.region)
            self.history[-1] = self.layouts()   # what Back shows
            self.send(dict(screen='account', error=None))
        elif kind in ('account', 'default_account') and screen == 'account':
            self.account = {}
            if kind == 'account':
                user, password = action['user'], action['password']
                fault = seed_settings.account_fault(user, password) or (password != action['confirm'] and 'password')
                if fault:
                    self.send(dict(screen='account', error=fault))
                    return
                self.account = dict(user=user, password=password)
            # Back from the next screen shows the fields, not a fault that has been corrected.
            self.history[-1] = dict(screen='account', error=None)
            self.send(self.wifi(networks=self.scan()) if not self.online() else self.confirm())
        elif kind == 'wifi_scan':
            self.send(self.wifi(networks=self.scan()))
        elif kind == 'wifi_connect':
            self.connect(action['ssid'], action.get('psk', ''), action.get('proxy', ''))
        elif kind == 'confirm' and screen == 'confirm':
            self.network_change.clear()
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
            if self.mode == 'update':
                self.change = self.probe.new_macos()   # none is left once the new system was committed
                self.esp = self.probe.read_esp()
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
    threading.Thread(target=server.watch_host, daemon=True).start()
    for line in ui.stdout:
        try:
            action = json.loads(line)
        except json.JSONDecodeError:
            server.report('Unreadable message from the interface')
            continue
        server.handle(action)
    sys.exit(ui.wait())


if __name__ == '__main__':
    main()
