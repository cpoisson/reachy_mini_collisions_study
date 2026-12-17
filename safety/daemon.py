"""Reachy Mini daemon 1.15.1 transport. All writes are gated at this boundary."""

import asyncio
import json
import logging
from urllib.parse import urlsplit
from uuid import UUID

import aiohttp

STALE_S = 0.100
TELEMETRY_HZ = 60  # Oversample transport to attain >=50 Hz including overhead.
TARGET_HZ = 50     # Nominal hardware loop rate.
CANCEL_ATTEMPTS = 3
CANCEL_ATTEMPT_S = 0.16
STATE_QUERY = ("use_pose_matrix=true&with_head_joints=true&with_target_head_joints=true"
               "&with_target_head_pose=true&with_target_body_yaw=true&with_target_antenna_positions=true")
STATE = f"/api/state/full?{STATE_QUERY}"
STREAM = f"/api/state/ws/full?frequency={TELEMETRY_HZ}&{STATE_QUERY}"


class ProtocolError(RuntimeError):
    pass


class Daemon:
    def __init__(self, base_url, *, execute=False, min_timeout=0.0):
        """``min_timeout`` raises every request/cancel timeout to at least that many seconds (for links where a
        new connection costs ~100 ms); the default keeps the strict A7 timeouts."""
        url = urlsplit(base_url)
        if url.scheme not in ("http", "https") or not url.hostname or url.path not in ("", "/") or any(
                (url.query, url.fragment, url.username, url.password)):
            raise ValueError("--url must be an HTTP(S) daemon origin")
        self.base = base_url.rstrip("/")
        self.execute = execute
        self.min_timeout = float(min_timeout)

    def _t(self, seconds):
        return max(seconds, self.min_timeout)

    async def __aenter__(self):
        self.session = aiohttp.ClientSession(trust_env=False)
        return self

    async def __aexit__(self, *exc):
        await self.session.close()

    async def request(self, method, path, body=None, *, timeout=0.25):
        if method != "GET" and not self.execute:
            raise ProtocolError("writes require --execute")
        timeout = self._t(timeout)
        try:
            async with asyncio.timeout(timeout):
                async with self.session.request(method, self.base + path, json=body, allow_redirects=False) as response:
                    if not 200 <= response.status < 300:
                        response.raise_for_status()
                        raise ProtocolError(f"{method} {path}: unexpected HTTP {response.status}")
                    return await response.json()
        except TimeoutError as e:
            raise TimeoutError(f"{method} {path.split('?')[0]}: no reply within {timeout * 1e3:.0f} ms") from e

    async def states(self):
        """Use WS; only an explicit 'route absent' handshake allows HTTP polling."""
        try:
            async with asyncio.timeout(self._t(STALE_S)):
                ws = await self.session.ws_connect(self.base + STREAM, max_msg_size=65536,
                                                   timeout=aiohttp.ClientWSTimeout(ws_close=0.1))
        except aiohttp.WSServerHandshakeError as e:
            if e.status not in (404, 405, 501):
                raise
            loop = asyncio.get_running_loop()
            while True:
                start = loop.time()
                yield await self.request("GET", STATE, timeout=0.05)
                await asyncio.sleep(max(0, start + 1 / TELEMETRY_HZ - loop.time()))
        else:
            async with ws:
                while True:
                    msg = await ws.receive()
                    if msg.type != aiohttp.WSMsgType.TEXT:
                        raise ProtocolError(f"state WS ended ({msg.type.name}): {ws.exception() or msg.data}")
                    yield json.loads(msg.data)

    async def running(self):
        moves = await self.request("GET", "/api/move/running", timeout=0.1)
        if not isinstance(moves, list):
            raise ProtocolError("expected a move UUID list")
        return [str(UUID(row["uuid"])) for row in moves]

    async def preflight(self):
        status = await self.request("GET", "/api/daemon/status")
        state, version = status["state"], status["version"]
        app = await self.request("GET", "/api/apps/current-app-status")
        moves = await self.running()
        mode = None
        problems = []
        if version != "1.15.1":
            problems.append(f"untested daemon version: {version}")
        if state != "running":
            problems.append(f"daemon is {state}; motor mode unavailable")
        else:
            mode = (await self.request("GET", "/api/motors/status"))["mode"]
            if mode != "enabled":
                problems.append(f"motor mode is {mode}, expected enabled")
        if app is not None and app["state"] not in ("done", "error"):
            problems.append(f"app state is {app['state']}; stop the app first")
        if moves:
            problems.append(f"REST moves are running: {moves}")
        return {"version": version, "daemon_state": state, "motor_mode": mode, "app_state": app,
                "running_moves": moves, "tracking_wobble": "unverified (no read-only status)",
                "ready_except_tracking_wobble": not problems, "problems": problems}

    async def disable_tracking(self):
        tracking = await self.request("POST", "/api/media/tracking/disable")
        if tracking.get("status") != "ok" or tracking.get("enabled") is not False:
            raise ProtocolError(f"tracking disable not confirmed: {tracking}")

    async def disable_wobble(self):
        wobble = await self.request("POST", "/api/media/wobbling/disable")
        if wobble.get("status") != "ok":
            raise ProtocolError(f"wobble disable not confirmed: {wobble}")

    async def cancel(self):
        """Try both stop protocols, up to three times within roughly half a second."""
        if not self.execute:
            raise ProtocolError("cancellation requires --execute")
        errors = []
        for attempt in range(CANCEL_ATTEMPTS):
            try:
                async with asyncio.timeout(max(CANCEL_ATTEMPT_S, 2 * self.min_timeout)):
                    await self._cancel_once()
            except Exception as e:
                errors.append(e)
                if attempt + 1 < CANCEL_ATTEMPTS:
                    logging.getLogger(__name__).warning("cancel attempt %d failed (%r); retrying", attempt + 1, e)
            else:
                return
        raise ExceptionGroup("move cancellation failed after three attempts", errors)

    async def _cancel_once(self):
        errors = []
        try:
            async with asyncio.timeout(self._t(0.100)):
                moves = await self.running()
                for move_id in moves:
                    try:
                        await self.request("POST", "/api/move/stop", {"uuid": move_id}, timeout=0.06)
                    except Exception as e:
                        errors.append(e)
                if moves and await self.running():
                    raise ProtocolError("REST moves still running after cancellation")
        except Exception as e:
            errors.append(e)
        try:
            async with asyncio.timeout(self._t(0.055)):
                async with await self.session.ws_connect(self.base + "/ws/sdk",
                        timeout=aiohttp.ClientWSTimeout(ws_close=0.02)) as ws:
                    await ws.send_json({"type": "stop_move"})
                    # No wire acknowledgement in 1.15.1; REST hold must check for move_running.
        except Exception as e:
            errors.append(e)
        if errors:
            raise ExceptionGroup("move cancellation attempt failed", errors)

    # Wi-Fi acks are usually 7-10 ms but spike past 50 ms (seen on the robot); every target sent
    # was already checked offline, so a late ack is not unsafe. Beyond 150 ms the write is
    # treated as ambiguous and the run stops.
    async def set_target(self, target, *, timeout=0.15):
        response = await self.request("POST", "/api/move/set_target",
                                      {"target_head_pose": {"m": target.head.ravel().tolist()},
                                       "target_body_yaw": target.body_yaw, "target_antennas": target.antennas},
                                      timeout=timeout)
        if response.get("status") != "ok":
            raise ProtocolError(f"target was not stored: {response}")
        return response

    async def goto(self, target, duration):
        data = await self.request("POST", "/api/move/goto", {"head_pose": {"m": target.head.ravel().tolist()},
                                  "body_yaw": target.body_yaw, "antennas": target.antennas,
                                  "duration": duration, "interpolation": "minjerk"}, timeout=0.1)
        return str(UUID(data["uuid"]))

    async def set_safe_mode(self, mode):
        if mode not in ("disabled", "gravity_compensation"):
            raise ValueError("not an allowed stop mode")
        await self.request("POST", f"/api/motors/set_mode/{mode}")
        actual = (await self.request("GET", "/api/motors/status"))["mode"]
        if actual != mode:
            raise ProtocolError(f"expected motor mode {mode}, got {actual}")
