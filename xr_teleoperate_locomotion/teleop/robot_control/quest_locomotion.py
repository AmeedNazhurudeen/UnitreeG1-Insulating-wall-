"""Opt-in Quest walking requests. No SDK import or robot connection on import."""
import logging
import copy
from collections import deque
import math
import threading
import time
import logging_mp

logger_mp = logging_mp.getLogger(__name__)

ZERO = (0.0, 0.0, 0.0)
MAX_SPEED = 0.15  # metres/second (raised from 0.05; 0.05 may be below the 802 running-gait deadband), combined forward/sideways magnitude
MAX_YAW = 0.20   # radians/second (raised from 0.15)
DEAD_ZONE = 0.2
INPUT_TIMEOUT = 0.2
COMMAND_DURATION = 0.25  # firmware support/expiry needs hardware verification


class VelocityRPCError(RuntimeError):
    def __init__(self, code):
        self.code = code
        super().__init__(f'G1 SetVelocity returned {code}; walking disabled until restart')


class QuestWalkingGate:
    """Require release, then both grips held with neutral sticks before moving."""
    def __init__(self):
        self.released = False
        self.engaged = False

    def command(self, data, allowed):
        try:
            axes = [float(x) for x in data.left_ctrl_thumbstickValue] + [float(x) for x in data.right_ctrl_thumbstickValue]
            grips = [float(data.left_ctrl_squeezeValue), float(data.right_ctrl_squeezeValue)]
            valid = (len(data.left_ctrl_thumbstickValue) == 2 and len(data.right_ctrl_thumbstickValue) == 2
                     and all(math.isfinite(x) and -1 <= x <= 1 for x in axes)
                     and all(math.isfinite(x) and 0 <= x <= 1 for x in grips))
        except (AttributeError, TypeError, ValueError, OverflowError):
            valid = False
        if not allowed or not valid:
            self.released = self.engaged = False
            return ZERO
        held = all(x >= .8 for x in grips)
        if not held:
            self.released = True
            self.engaged = False
            return ZERO
        if not self.released:
            return ZERO
        if not self.engaged:
            self.engaged = all(abs(x) <= DEAD_ZONE for x in axes)
            return ZERO

        def axis(x):
            return math.copysign(max(0, abs(x) - DEAD_ZONE) / (1 - DEAD_ZONE), x)
        # Same signs as upstream xr_teleoperate's joystick mapping.
        vx, vy = -axis(axes[1]), -axis(axes[0])
        scale = max(1, math.hypot(vx, vy))
        return (vx / scale * MAX_SPEED, vy / scale * MAX_SPEED,
                -axis(axes[2]) * MAX_YAW)


class QuestLocomotion:
    """Independent timeout worker; idle sends no continuous zero override."""
    def __init__(self, send, source_clock, period=.05):
        self.send = send
        self.source_clock = source_clock
        self.period = period
        self.gate = QuestWalkingGate()
        self.lock = threading.Lock()
        self.target = ZERO
        self.updated = 0.0
        self.last_sent = ZERO
        self.fault = None
        self.quit = threading.Event()
        self.thread = None
        self.events = deque(maxlen=512)
        self.event_id = 0
        self.record_cursor = 0
        self.inflight = None
        self.requested = None

    @classmethod
    def live(cls, source_clock):
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
        client = LocoClient()
        client.SetTimeout(.1)
        client.Init()
        def send(vx, vy, yaw):
            code = client.SetVelocity(vx, vy, yaw, duration=COMMAND_DURATION)
            if code != 0:
                raise VelocityRPCError(code)
            return code
        return cls(send, source_clock)

    def update(self, data, allowed):
        with self.lock:
            before = (self.gate.released, self.gate.engaged)
            self.target = self.gate.command(data, allowed and self.fault is None)
            self.updated = time.monotonic()
            after = (self.gate.released, self.gate.engaged)
            if before != after:
                logger_mp.warning("[WALK] gate released=%s engaged=%s allowed=%s", after[0], after[1], allowed)
            self.requested = {'monotonic_s': self.updated, 'velocity': list(self.target),
                              'allowed': bool(allowed), 'grips_engaged': self.gate.engaged}

    def _transmit(self, target):
        event = {'submitted_monotonic_s': time.monotonic(), 'velocity': list(target),
                 'duration_s': COMMAND_DURATION, 'api': 'SetVelocity'}
        with self.lock:
            self.event_id += 1
            event['id'] = self.event_id
            self.inflight = dict(event)
        try:
            result = self.send(*target)
            event.update(status='success' if result == 0 else 'returned_no_code',
                         api_result=result)
            return result
        except Exception as exc:
            event.update(status='error', api_result=getattr(exc, 'code', None), error=str(exc))
            raise
        finally:
            event['completed_monotonic_s'] = time.monotonic()
            with self.lock:
                self.events.append(event)
                self.inflight = None

    def begin_recording(self):
        with self.lock:
            self.record_cursor = self.events[-1]['id'] if self.events else 0

    def recording_snapshot(self):
        """Own copies; RPC results acknowledge the API, not physical velocity."""
        with self.lock:
            events = [event for event in self.events if event['id'] > self.record_cursor]
            truncated = bool(events and events[0]['id'] > self.record_cursor + 1)
            if events:
                self.record_cursor = events[-1]['id']
            return copy.deepcopy({'sample_monotonic_s': time.monotonic(),
                                  'clock': 'laptop_monotonic_seconds',
                                  'velocity_order': ['vx_m_s', 'vy_m_s', 'yaw_rad_s'],
                                  'requested': self.requested,
                                  'effective_watchdog_target': list(self.target),
                                  'rpc_events': events, 'rpc_events_truncated': truncated,
                                  'rpc_inflight': self.inflight, 'fault': self.fault,
                                  'last_submitted_or_attempted_velocity': list(self.last_sent),
                                  'measured_base_velocity': None})

    def tick(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            source = self.source_clock()
            fresh = (0 <= now - self.updated < INPUT_TIMEOUT
                     and 0 <= now - source < INPUT_TIMEOUT)
            if not fresh or self.fault:
                if self.gate.released or self.gate.engaged:
                    if now - getattr(self, '_stale_log_t', 0) > 0.5:
                        self._stale_log_t = now
                        logger_mp.warning("[WALK] gate RESET: stale input; main_loop_age=%.3fs controller_event_age=%.3fs fault=%s",
                                          now - self.updated, now - source, self.fault)
                self.target = ZERO
                self.gate.released = self.gate.engaged = False
            target = self.target
            if target == ZERO and self.last_sent == ZERO:
                return
            # Mark an attempted nonzero request before sending: even an RPC timeout
            # may mean the robot received it, so a stop must still be attempted.
            if target != ZERO:
                self.last_sent = target
        try:
            self._transmit(target)
            now_log = time.monotonic()
            if (target != ZERO and now_log - getattr(self, '_walk_log_t', 0) > 1.0) or \
               (target == ZERO) != (getattr(self, '_walk_log_zero', True)):
                self._walk_log_t = now_log
                logger_mp.warning("[WALK] SetVelocity sent vx=%.3f vy=%.3f yaw=%.3f -> ok", *target)
            self._walk_log_zero = (target == ZERO)
            with self.lock:
                self.last_sent = target
        except Exception as exc:
            with self.lock:
                first_fault = self.fault is None
                self.fault = str(exc)
                self.target = ZERO
                self.gate.released = self.gate.engaged = False
            if first_fault:
                logging.getLogger(__name__).error('LOCOMOTION FAULT: %s. Stop requests will be retried.', exc)

    def is_stopped(self):
        """Command bookkeeping only; not proof of physically stationary legs."""
        with self.lock:
            return self.target == ZERO and self.last_sent == ZERO

    def start(self):
        self.thread = threading.Thread(target=self._run, name='quest-walking-watchdog', daemon=True)
        self.thread.start()

    def _run(self):
        while not self.quit.is_set():
            self.tick()
            self.quit.wait(self.period)
        # Last stop attempt on the same worker (no concurrent SDK calls).
        if self.last_sent != ZERO:
            try:
                self._transmit(ZERO)
                self.last_sent = ZERO
            except Exception as exc:
                logging.getLogger(__name__).error('Final walking stop request failed: %s', exc)

    def close(self):
        self.quit.set()
        if self.thread is not None:
            self.thread.join(timeout=1)
            if self.thread.is_alive():
                logging.getLogger(__name__).error('Walking worker did not exit; use physical stop if needed')
