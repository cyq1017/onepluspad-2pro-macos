# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Fail fast when a download hostname resolves only to local addresses without a proxy."""
import ipaddress
import socket
import urllib.parse
import urllib.request


class LoopbackAddressError(ValueError):
    """A hostname resolved only to loopback or unspecified addresses with no proxy."""


def check_host(url, *, allow_mirrors=True):
    parts = urllib.parse.urlsplit(str(url))
    scheme, host = parts.scheme, parts.hostname
    if scheme not in ('http', 'https') or not host:
        return
    try:
        ipaddress.ip_address(host)
        return
    except ValueError:
        pass
    try:
        port = parts.port or (443 if scheme == 'https' else 80)
    except ValueError:
        return
    proxies = urllib.request.getproxies()
    # ProxyHandler passes req.host (which may include :port) to proxy_bypass().
    if scheme in proxies and not (urllib.request.proxy_bypass(host) or urllib.request.proxy_bypass(f'{host}:{port}')):
        return
    try:
        infos = socket.getaddrinfo(host, port, type=socket.SOCK_STREAM)
    except socket.gaierror:
        return
    addrs = []
    parsed = []
    for info in infos:
        raw = info[4][0]
        try:
            ip = ipaddress.ip_address(raw)
        except ValueError:
            return
        if raw not in addrs:
            addrs.append(raw)
            parsed.append(ip)
    if parsed and all(ip.is_loopback or ip.is_unspecified for ip in parsed):
        advice = 'change network, set an HTTP proxy, or allow mirrors' if allow_mirrors else 'change network or set an HTTP proxy'
        shown = addrs[0] if len(addrs) == 1 else f'{addrs[0]}, ...'
        raise LoopbackAddressError(f'{host} resolved only to local address ({shown}); {advice}')


class _RedirectHandler(urllib.request.HTTPRedirectHandler):
    def __init__(self, allow_mirrors=True):
        self.allow_mirrors = allow_mirrors

    def redirect_request(self, req, fp, code, msg, headers, newurl):
        next_req = super().redirect_request(req, fp, code, msg, headers, newurl)
        try:
            check_host(newurl, allow_mirrors=self.allow_mirrors)
        except LoopbackAddressError:
            if fp is not None:
                fp.close()
            raise
        return next_req


def open_url(request, timeout, *, allow_mirrors=True):
    url = request.full_url if hasattr(request, 'full_url') else str(request)
    check_host(url, allow_mirrors=allow_mirrors)
    return urllib.request.build_opener(_RedirectHandler(allow_mirrors=allow_mirrors)).open(request, timeout=timeout)
