#!/usr/bin/env python3
"""Game controller (Xbox / PlayStation / generic) through the Linux joystick device /dev/input/js*. No extra packages.

  python sim/gamepad.py            # test: prints the controller name and every button / stick as you press it

Button names used by the rest of the code (Xbox names; PlayStation in brackets):
  A (Cross)  B (Circle)  X (Square)  Y (Triangle)  LB (L1)  RB (R1)  BACK (Share/View)  START (Options/Menu)
Axes: LX LY RX RY in -1..1 (up = +1), LT RT in 0..1, DPX DPY in -1/0/1 (up / right = +1).
If a button does the wrong thing, run this file, press it, and fix the numbers in PROFILES.
"""
import glob
import os
import struct
import sys
import threading
import time

JS_EVENT = struct.Struct("IhBB")       # time (ms), value, type, number
BUTTON, AXIS, INIT = 0x01, 0x02, 0x80

# Linux driver numbering. xpad = Xbox 360/One/Series (and most PC pads in X-input mode); hid-playstation = PS4/PS5.
PROFILES = {
    "xbox": {"axes": {0: "LX", 1: "LY", 2: "LT", 3: "RX", 4: "RY", 5: "RT", 6: "DPX", 7: "DPY"},
             "buttons": {0: "A", 1: "B", 2: "X", 3: "Y", 4: "LB", 5: "RB", 6: "BACK", 7: "START", 8: "GUIDE",
                         9: "LS", 10: "RS"}},
    "playstation": {"axes": {0: "LX", 1: "LY", 2: "LT", 3: "RX", 4: "RY", 5: "RT", 6: "DPX", 7: "DPY"},
                    "buttons": {0: "A", 1: "B", 2: "Y", 3: "X", 4: "LB", 5: "RB", 6: "LT_BTN", 7: "RT_BTN",
                                8: "BACK", 9: "START", 10: "GUIDE", 11: "LS", 12: "RS"}},
}
INVERT = {"LY", "RY", "DPY"}           # the driver reports up as negative; we use up = +1
TRIGGERS = {"LT", "RT"}                # driver -1 (released) .. +1 (pulled) -> 0..1


def profile_for(name):
    n = name.lower()
    if any(k in n for k in ("sony", "playstation", "dualsense", "dualshock", "wireless controller")):
        return "playstation"
    return "xbox"


class Gamepad:
    """Reads the controller in a background thread. state() -> (axes dict, buttons dict, age of last event in s).
    pressed(name) is True once per press (rising edge)."""

    def __init__(self, device=None, deadzone=0.12):
        devs = [device] if device else sorted(glob.glob("/dev/input/js*"))
        if not devs:
            raise RuntimeError("no game controller found (/dev/input/js*). Plug it in (USB or Bluetooth) and retry; "
                               "`ls /dev/input/js*` must list it")
        self.path = devs[0]
        try:
            self.fd = os.open(self.path, os.O_RDONLY)
        except PermissionError:
            raise RuntimeError(f"no permission to read {self.path}: run `sudo chmod a+r {self.path}` once")
        self.name = self._name()
        self.profile_name = profile_for(self.name)
        self.profile = PROFILES[self.profile_name]
        self.deadzone = deadzone
        self.axes = {n: 0.0 for n in self.profile["axes"].values()}
        self.buttons = {n: False for n in self.profile["buttons"].values()}
        self.raw = {}
        self._edges = set()
        self.last_event = time.time()
        self.lock = threading.Lock()
        self.alive = True
        threading.Thread(target=self._run, daemon=True).start()

    def _name(self):
        try:
            import fcntl
            buf = bytearray(128)
            fcntl.ioctl(self.fd, 0x80806a13, buf)          # JSIOCGNAME(128)
            return buf.split(b"\0", 1)[0].decode(errors="replace")
        except Exception:
            return "unknown controller"

    def _run(self):
        while self.alive:
            try:
                data = os.read(self.fd, JS_EVENT.size)
            except OSError:
                self.alive = False          # unplugged
                break
            if len(data) != JS_EVENT.size:
                continue
            _, value, etype, num = JS_EVENT.unpack(data)
            kind = etype & ~INIT
            with self.lock:
                self.last_event = time.time()
                self.raw[("a" if kind == AXIS else "b", num)] = value
                if kind == AXIS and num in self.profile["axes"]:
                    n = self.profile["axes"][num]
                    v = value / 32767.0
                    if n in TRIGGERS:
                        v = (v + 1.0) / 2.0
                    elif n in INVERT:
                        v = -v
                    self.axes[n] = max(-1.0, min(1.0, v))
                elif kind == BUTTON and num in self.profile["buttons"]:
                    n = self.profile["buttons"][num]
                    if value and not self.buttons[n] and not (etype & INIT):
                        self._edges.add(n)
                    self.buttons[n] = bool(value)

    def stick(self, name):
        """Stick axis with dead zone, rescaled so full deflection is still 1."""
        with self.lock:
            v = self.axes.get(name, 0.0)
        dz = self.deadzone
        if abs(v) < dz:
            return 0.0
        return (abs(v) - dz) / (1 - dz) * (1 if v > 0 else -1)

    def axis(self, name):
        with self.lock:
            return self.axes.get(name, 0.0)

    def held(self, name):
        with self.lock:
            return self.buttons.get(name, False)

    def pressed(self, name):
        with self.lock:
            if name in self._edges:
                self._edges.discard(name)
                return True
            return False

    def connected(self):
        return self.alive

    def close(self):
        self.alive = False
        try:
            os.close(self.fd)
        except OSError:
            pass


if __name__ == "__main__":
    try:
        gp = Gamepad(sys.argv[1] if len(sys.argv) > 1 else None)
    except RuntimeError as e:
        sys.exit(str(e))
    print(f"{gp.path}: {gp.name!r} -> profile {gp.profile_name}. Press buttons / move sticks (Ctrl+C to quit).")
    last = {}
    while gp.connected():
        with gp.lock:
            raw = dict(gp.raw)
            axes, buttons = dict(gp.axes), dict(gp.buttons)
        for k, v in raw.items():
            if last.get(k) != v and (k[0] == "b" or abs(v - last.get(k, 0)) > 3000):
                kind, num = k
                name = gp.profile["axes" if kind == "a" else "buttons"].get(num, "?")
                print(f"  {'axis' if kind == 'a' else 'button'} {num:2d} = {v:6d}   -> {name}"
                      f"{'' if name == '?' else f' = {axes.get(name, buttons.get(name))}'}")
                last[k] = v
        time.sleep(0.02)
    print("controller disconnected")


class ScriptedPad:
    """Stand-in for Gamepad in tests: a list of (seconds, {axis/button: value}) steps played once."""

    def __init__(self, steps):
        self.steps, self.t0, self.name, self.profile_name = steps, None, "scripted test pad", "test"
        self._done = set()

    def _now(self):
        if self.t0 is None:
            return -1, {}
        t, acc = time.time() - self.t0, 0.0
        for i, (dur, vals) in enumerate(self.steps):
            if t < acc + dur:
                return i, vals
            acc += dur
        return len(self.steps), {}

    def stick(self, name):          # first called when the twin starts steering: the script starts then
        if self.t0 is None:
            self.t0 = time.time()
        return float(self._now()[1].get(name, 0.0))

    def axis(self, name):
        return float(self._now()[1].get(name, 0.0))

    def held(self, name):
        return bool(self._now()[1].get(name, False))

    def pressed(self, name):
        i, vals = self._now()
        if vals.get(name) and (i, name) not in self._done:
            self._done.add((i, name))
            return True
        return False

    def connected(self):
        return True

    def close(self):
        pass
