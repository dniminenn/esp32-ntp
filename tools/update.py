#!/usr/bin/env python3
# SPDX-License-Identifier: Unlicense
"""Sends a new image to a board over the network.

  update.py HOST status
  update.py HOST push build/bare.bin [--no-confirm]
  update.py HOST confirm | abort | restart

push writes the slot that is not running, restarts into it and confirms it once
the clock is valid again. An image that is not confirmed is given up at the
next restart. The key is CFG_UPDATE_KEY in config.local.h, or $ESP32NTP_KEY.
"""
import hashlib
import hmac
import os
import re
import socket
import sys
import time

PORT = 9123
CHUNK = 1024
PHASES = ["idle", "erasing", "receiving", "verifying", "ready", "selecting", "confirming"]
ERRORS = ["", "the code does not match (wrong key?)", "not possible in this phase", "bad size",
          "bad offset", "the flash did not take the data", "the slot does not hold the image",
          "the running image is on trial: confirm it first", "neither slot holds the running image",
          "the transfer timed out"]


def key():
    k = os.environ.get("ESP32NTP_KEY")
    if not k:
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config.local.h")
        try:
            m = re.search(r'^\s*#define\s+CFG_UPDATE_KEY\s+"([0-9a-f]{64})"', open(path).read(), re.M)
        except OSError:
            m = None
        if not m:
            sys.exit("no key: set CFG_UPDATE_KEY in config.local.h or ESP32NTP_KEY")
        k = m.group(1)
    return bytes.fromhex(k)


class Board:
    def __init__(self, host):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.connect((host, PORT))
        self.key = None

    def ask(self, payload, wait=0.5, tries=6):
        for _ in range(tries):
            self.s.settimeout(0)
            try:
                while True:
                    self.s.recv(2000)
            except OSError:
                pass
            self.s.settimeout(wait)
            try:
                self.s.send(payload)
                return self.s.recv(2000)
            except OSError:
                continue
        return None

    def page(self, payload, wait=0.5, tries=6):
        d = self.ask(payload, wait, tries)
        if d is None:
            return None
        out = {}
        for line in d.decode(errors="replace").splitlines():
            k, _, v = line.partition(" ")
            out[k] = v
        return out

    def status(self, payload=b"U?", **kw):
        st = self.page(payload, **kw)
        if st is None:
            sys.exit("the board does not answer")
        if st.get("upd_ok") != "1":
            sys.exit("this firmware takes no updates (built without CFG_UPDATE_KEY, or the flash is not usable)")
        return {k: (v if k == "upd_nonce" else int(v)) for k, v in st.items() if k.startswith("upd_")}

    def signed(self, letter, name, extra=b"", text=b""):
        if self.key is None:
            self.key = key()
        st = self.status()
        code = hmac.new(self.key, name.encode() + bytes.fromhex(st["upd_nonce"]) + extra, "sha256").hexdigest()
        return self.status(b"U" + letter + text + b" " + code.encode())


def fail(st, what):
    sys.exit("%s: %s" % (what, ERRORS[st["upd_err"]] or PHASES[st["upd_phase"]]))


def show(st):
    print("running slot %d, %s; transfer %s%s" % (
        st["upd_slot"], "on trial" if st["upd_pending"] else "confirmed", PHASES[st["upd_phase"]],
        ", last error: " + ERRORS[st["upd_err"]] if st["upd_err"] else ""))


def wait_for(b, done, seconds, what):
    end = time.time() + seconds
    while time.time() < end:
        st = b.status()
        if done(st):
            return st
        if st["upd_phase"] == 0 and st["upd_err"]:
            fail(st, what)
        time.sleep(0.02)
    sys.exit("%s: no progress in %d s" % (what, seconds))


def push(b, path, confirm):
    img = open(path, "rb").read()
    if img[:1] != b"\xe9":
        sys.exit("%s is not an ESP32 image" % path)
    sha = hashlib.sha256(img).digest()
    st = b.status()
    if st["upd_pending"]:
        sys.exit("the running image is on trial: confirm it or restart first")
    if st["upd_phase"] != 0:
        b.signed(b"a", "abort")
    before = b.page(b"s") or {}
    slot = st["upd_slot"]
    st = b.signed(b"b", "begin", len(img).to_bytes(4, "big") + sha,
                  b" %d %s" % (len(img), sha.hex().encode()))
    if st["upd_err"] or st["upd_phase"] == 0:
        fail(st, "begin")
    wait_for(b, lambda s: s["upd_phase"] == 2, 60, "erase")
    off = 0
    while off < len(img):
        part = img[off:off + CHUNK]
        st = b.status(b"Ud %d %d\n" % (off, len(part)) + part)
        st = wait_for(b, lambda s: s["upd_next"] != off or s["upd_phase"] != 2 or not s["upd_busy"], 10, "write")
        if st["upd_next"] == off + len(part):
            off += len(part)
        elif st["upd_next"] != off:
            sys.exit("the board is at %d, not %d" % (st["upd_next"], off))
        if sys.stdout.isatty():
            sys.stdout.write("\r%d of %d bytes" % (off, len(img)))
            sys.stdout.flush()
    print("\r%d bytes written" % len(img))
    wait_for(b, lambda s: s["upd_phase"] == 4, 60, "verify")
    st = b.signed(b"c", "commit", sha)
    if st["upd_err"]:
        fail(st, "select")
    print("slot %d holds the image; restarting into it" % (1 - slot))
    time.sleep(2)
    end = time.time() + 90
    st = None
    while time.time() < end:
        p = b.page(b"s", wait=1, tries=1)
        if p and int(p.get("up_s", "999999")) < 80:
            st = b.status()
            break
        time.sleep(0.5)
    if st is None:
        sys.exit("the board did not come back in 90 s")
    now = b.page(b"s") or {}
    print("version %s -> %s" % (before.get("version", "?"), now.get("version", "?")))
    if st["upd_slot"] != 1 - slot or not st["upd_pending"]:
        show(st)
        sys.exit("the new image did not start: the bootloader went back to the old one")
    if not confirm:
        print("left on trial: confirm it, or it is given up at the next restart")
        return
    print("waiting for the clock to be valid")
    end = time.time() + 600
    while time.time() < end:
        p = b.page(b"s") or {}
        if p.get("clk_valid") == "1":
            break
        time.sleep(2)
    else:
        sys.exit("the clock is not valid after 600 s: not confirmed, restart to go back")
    st = b.signed(b"k", "confirm")
    st = wait_for(b, lambda s: s["upd_phase"] == 0, 20, "confirm")
    if st["upd_pending"]:
        fail(st, "confirm")
    show(st)


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    b = Board(sys.argv[1])
    what = sys.argv[2]
    if what == "status":
        show(b.status())
    elif what == "push":
        push(b, sys.argv[3], "--no-confirm" not in sys.argv)
    elif what == "confirm":
        b.signed(b"k", "confirm")
        show(wait_for(b, lambda s: s["upd_phase"] == 0, 20, "confirm"))
    elif what == "abort":
        show(b.signed(b"a", "abort"))
    elif what == "restart":
        st = b.signed(b"r", "restart")
        if st["upd_err"]:
            fail(st, "restart")
        print("restarting")
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
