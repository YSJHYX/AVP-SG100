"""Ubuntu single-station motion interlock. Hardware entry points use STATION only.

An entry point that offers it may let its operator waive the interlock for that one run
(``waive_station_lock``); every other caller gets the lease.
"""
import fcntl
import json
import os
from pathlib import Path
import secrets
import time

STATION = Path("/var/lib/biyi-motion/station-v1")
BOOT = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
_active = None


def identity():
    return f"{os.getpid()}:{Path('/proc/self/stat').read_text().rsplit(')', 1)[1].split()[19]}"


class StationLease:
    """One stable flock inode plus durable state. Missing/corrupt state blocks use."""

    def __init__(self, root, role, *, ticket=None):
        if role not in ("inference", "avp", "maintenance"):
            raise ValueError("unknown motion role")
        self.root = Path(root)
        self.owner = identity()
        self.role = role
        self.fd = os.open(self.root / "lock", os.O_RDWR | os.O_NOFOLLOW | os.O_CLOEXEC)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            record = self.read()
            if record.get("boot") != BOOT:
                raise RuntimeError("station rebooted; physical recovery required")
            if ticket is None:
                if record["state"] != "idle":
                    raise RuntimeError("station unavailable; release evidence or recovery required")
            elif not (role == "avp" and record["state"] == "offered"
                      and record["recipient"] == self.owner and record["ticket"] == ticket
                      and 0 <= time.monotonic_ns() - record["issued"] <= 5_000_000_000):
                raise RuntimeError("invalid or stale takeover credential")
            self.write("active")
        except BaseException:
            self.close()
            raise

    def read(self):
        return json.loads((self.root / "state.json").read_text())

    def write(self, state, **fields):
        temporary = self.root / ("pending-" + secrets.token_hex(8))
        with temporary.open("x") as stream:
            json.dump(dict(state=state, role=self.role, owner=self.owner, boot=BOOT, **fields), stream)
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(self.root / "state.json")
        directory = os.open(self.root, os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)

    def check(self, stage="active"):
        if self.fd is None or self.owner != identity():
            raise RuntimeError("process has no live motion lease")
        record = self.read()
        if (record["state"], record["owner"], record["role"], record["boot"]) != (stage, self.owner, self.role, BOOT):
            raise RuntimeError("station authority lost")

    def begin_release(self, **evidence):
        """End this process's motion authority; the state says ``draining`` from here.

        ``evidence`` is kept with the state for whoever recovers the station: what the devices'
        stop and release said, as the ending process saw it. It is that process's own report, not a
        standstill measurement. Nothing here writes ``idle``: that stays with the recovery.
        """
        self.check()
        self.write("draining", **({"evidence": evidence} if evidence else {}))

    def handoff(self, recipient, device):
        """Called by the current sender thread with its private device adapter.
        No HTTP payload can supply observations. Any exception leaves draining.
        """
        if self.role != "inference":
            raise RuntimeError("only inference may offer control")
        self.begin_release()
        if self.root.resolve() == STATION.resolve():
            raise RuntimeError("physical stop/standstill/release adapter has not been validated")
        if device.close_ingress() is not True:
            raise RuntimeError("motion ingress still open")
        if device.stop_sender_and_discard() is not True:
            raise RuntimeError("sender or queue not quiescent")
        if device.request_stop() is not True:
            raise RuntimeError("stop request unconfirmed")
        if device.confirm_fresh_standstill() is not True:
            raise RuntimeError("missing standstill evidence")
        if device.release_and_confirm() is not True:
            raise RuntimeError("missing release evidence")
        self.check("draining")
        ticket = secrets.token_urlsafe(32)
        self.write("offered", recipient=recipient, ticket=ticket, issued=time.monotonic_ns())
        self.close()
        return ticket

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None


class WaivedLease:
    """No interlock. Only an entry point started with an explicit opt-out installs one, before any
    device is opened: nothing then checks for another sender, a reboot or a released hand."""

    role = "waived"

    def check(self, stage="active"):
        pass

    def begin_release(self, **evidence):
        pass

    def handoff(self, recipient, device):
        raise RuntimeError("the station lock is waived in this process; handoff needs it")

    def close(self):
        pass


def waive_station_lock():
    """Run this process without the interlock: the station owner's explicit choice, made per run."""
    global _active
    if _active is not None and not isinstance(_active, WaivedLease):
        raise RuntimeError("motion lease already taken")
    _active = WaivedLease()


def require_motion(role=None):
    """Single lease per process, including direct native-driver entry points."""
    global _active
    if _active is None:
        _active = StationLease(STATION, role or "maintenance")
    elif isinstance(_active, WaivedLease):
        return _active
    elif role is not None and _active.role != role:
        raise RuntimeError("conflicting motion role")
    _active.check()
    return _active
