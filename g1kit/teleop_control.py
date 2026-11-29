"""Control a running teleop (started with ``--ipc``) without a keyboard.

Replaces the ``r`` / ``s`` / ``q`` key presses of the original script:

    start_tracking()     == r   robot arms/hands begin following the Quest controllers
    toggle_recording()   == s   start a recording, or save it if one is running
    stop()               == q   shut the teleop down cleanly (arms go home); a recording in
                                progress is saved first, so no episode is lost
"""
from __future__ import annotations

import sys
import time
from typing import Any

from g1kit import settings

_HEARTBEAT_WAIT_S = 1.0  # the client needs a moment to receive the first heartbeat
_SAVE_WAIT_S = 3.0       # time allowed for an episode to be written before shutting down


class TeleopOffline(RuntimeError):
    """No teleop heartbeat was received (not running, or started without --ipc)."""


class TeleopController:
    def __init__(self) -> None:
        # The IPC client ships with xr_teleoperate (teleop/utils/ipc.py).
        sys.path.insert(0, str(settings.XR_TELEOP_DIR / "teleop"))
        from utils.ipc import IPC_Client  # noqa: E402  (path set just above)

        self._client = IPC_Client()
        time.sleep(_HEARTBEAT_WAIT_S)

    def status(self) -> dict[str, Any]:
        """Latest heartbeat: START, STOP, READY, RECORD_RUNNING."""
        if not self._client.is_online():
            raise TeleopOffline("No teleop heartbeat. Is it running with --ipc?")
        return self._client.latest_state()

    def _send(self, command: str) -> dict[str, Any]:
        self.status()  # raises TeleopOffline if there is nothing to talk to
        reply = self._client.send_data(command)
        if reply.get("status") != "ok":
            raise RuntimeError(f"{command} failed: {reply.get('msg')}")
        return reply

    def start_tracking(self) -> None:
        self._send("CMD_START")

    def toggle_recording(self) -> None:
        self._send("CMD_RECORD_TOGGLE")

    def stop(self) -> None:
        if self.status().get("RECORD_RUNNING"):
            self.toggle_recording()      # saves the running episode
            time.sleep(_SAVE_WAIT_S)
        self._send("CMD_STOP")

    def close(self) -> None:
        self._client.stop()
