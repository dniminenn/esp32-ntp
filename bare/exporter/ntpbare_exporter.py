#!/usr/bin/env python3
# SPDX-License-Identifier: Unlicense
"""Prometheus exporter for the bare firmware.

The clock has no HTTP server. On each scrape this asks it for its statistics
over UDP and serves them as metrics, under the names the ESP-IDF firmware used
where there is an equivalent and as ntpbare_<key> for everything.
"""
import argparse
import socket
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGES = (b"s", b"t")

# old name: (statistics key, scale)
COMPAT = {
    "ntp_uptime_seconds": ("up_s", 1),
    "ntp_frequency_ppm": ("clk_freq_ppt", 1e-6),
    "ntp_gps_lock": ("locked", 1),
    "ntp_gps_fit_valid": ("clk_valid", 1),
    "ntp_requests_total": ("req", 1),
    "ntp_interleaved_served_total": ("interleaved", 1),
    "ntp_pps_count": ("pps", 1),
    "ntp_pps_rejects_total": ("pps_rejects", 1),
    "ntp_nmea_mispair_total": ("pps_mislabels", 1),
    "ntp_pps_jitter_seconds": ("clk_rms_ps", 1e-12),
    "ntp_root_dispersion_seconds": ("root_disp_us", 1e-6),
    "ntp_tcxo_valid": ("tcxo_valid", 1),
    "ntp_tcxo_err_ppm": ("tcxo_err_ppt", 1e-6),
    "ntp_tcxo_residual_ppm": ("tcxo_resid_ppt", 1e-6),
    "ntp_rtc_temp_celsius": ("rtc_temp_mc", 1e-3),
}


def query(addr, timeout):
    """Returns the clock's statistics as a dict, empty if it does not answer."""
    out = {}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(timeout)
        for page in PAGES:
            try:
                s.sendto(page, addr)
                text = s.recv(2048).decode("ascii", "replace")
            except OSError:
                continue
            for line in text.splitlines():
                key, _, val = line.partition(" ")
                if key and val:
                    out[key] = val
    return out


def render(stats):
    lines = ["ntpbare_up %d" % (1 if stats else 0)]
    if not stats:
        return "\n".join(lines) + "\n"
    if "version" in stats:
        lines.append('ntpbare_info{version="%s"} 1' % stats["version"].replace('"', ""))
    num = {}
    for key, val in stats.items():
        parts = val.split()
        if len(parts) == 1:
            try:
                num[key] = float(parts[0])
            except ValueError:
                continue
            lines.append("ntpbare_%s %s" % (key, parts[0]))
        elif key.endswith("_hist"):
            for i, v in enumerate(parts):
                lines.append('ntpbare_%s{bin="%d"} %s' % (key, i, v))
    if "locked" not in num and "clk_valid" in num:
        num["locked"] = num["clk_valid"]
    for name, (key, scale) in COMPAT.items():
        if key in num:
            lines.append("%s %.12g" % (name, num[key] * scale))
    if "locked" in num:
        lines.append("ntp_stratum %d" % (1 if num["locked"] else 16))
    return "\n".join(lines) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--clock", default="192.168.1.123:9123")
    ap.add_argument("--listen", default="127.0.0.1:9204")
    ap.add_argument("--timeout", type=float, default=1.0)
    a = ap.parse_args()
    host, port = a.clock.rsplit(":", 1)
    clock = (host, int(port))

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            body = render(query(clock, a.timeout)).encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; version=0.0.4")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    lhost, lport = a.listen.rsplit(":", 1)
    ThreadingHTTPServer((lhost, int(lport)), Handler).serve_forever()


if __name__ == "__main__":
    main()
