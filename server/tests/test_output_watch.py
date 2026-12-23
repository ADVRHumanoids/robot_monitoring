"""Process output recovery at the launcher / GUI boundary."""

import asyncio
from contextlib import suppress
from datetime import datetime, timezone
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

from aiohttp.test_utils import TestClient, TestServer

SERVER_SRC = Path(__file__).parents[1] / "src"
sys.path[:0] = [str(SERVER_SRC), str(SERVER_SRC / "xbot2_gui_server" / "proto")]

from concert_launcher import CursorExpired, LogEntry
from xbot2_gui_server.launcher import ConcertLauncher, Launcher
from xbot2_gui_server.proto import generic_pb2
from xbot2_gui_server.server import Xbot2WebServer


class OutputWatchTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.gui = Launcher.__new__(Launcher)
        self.gui.cfg = {"context": {"session": "watch-test"}, "core": {"cmd": "unused"}}
        self.gui.srv = Xbot2WebServer()
        self.gui.proc_stdout_max_kbps = 1000
        self.gui.proc_stdout_watch_retry_delay = 0.01

    async def simulate(self, watch):
        with mock.patch.object(ConcertLauncher, "watch", side_effect=watch), \
                mock.patch("xbot2_gui_server.launcher.asyncio.sleep", new=mock.AsyncMock()) as sleep:
            with self.assertRaises(asyncio.CancelledError):
                await self.gui.watch_process_output("core", history_lines=3)
        await asyncio.gather(*self.gui.srv._tasks)
        return [call.args[0] for call in sleep.await_args_list]

    async def test_disconnect_resume_expiry_and_backoff(self):
        calls = []

        async def watch(name, *, history_lines, resume_from, on_entry, on_ready):
            calls.append((name, history_lines, resume_from))
            if len(calls) == 1:
                on_ready()
                await on_entry(LogEntry("one\n", None, "opaque-one"))
                return  # unexpected EOF
            if len(calls) == 2:
                raise OSError("offline")
            if len(calls) == 3:
                raise CursorExpired("retention")
            if len(calls) == 4:
                await on_entry(LogEntry("recent\n", None, "opaque-two", True))
                on_ready()
                await on_entry(LogEntry("live\n", None, "opaque-three"))
            raise asyncio.CancelledError

        delays = await self.simulate(watch)
        self.assertEqual(delays, [0.01, 0.02])
        self.assertEqual(calls, [("core", 3, c) for c in (None, "opaque-one", "opaque-one", None)])
        notes = self.gui.srv.notifications
        self.assertEqual([n["key"] for n in notes], ["watch:core", "watch-gap:core", "watch:core"])
        self.assertEqual([n["severity"] for n in notes], [1, 1, 0])
        self.assertIn("resumed", notes[-1]["txt"])

    async def test_five_failed_follows_raise_one_alert_even_with_history(self):
        attempts = 0

        async def watch(name, *, on_ready, on_entry, **kwargs):
            nonlocal attempts
            attempts += 1
            on_ready()
            if attempts > 5:
                raise asyncio.CancelledError
            await on_entry(LogEntry("old\n", None, str(attempts), True))
            raise OSError("follow failed")

        loop = asyncio.get_running_loop()
        with mock.patch.object(loop, "call_later") as schedule:
            delays = await self.simulate(watch)
        self.assertEqual(delays, [0.01, 0.02, 0.04, 0.08, 0.16])
        self.assertEqual(len(self.gui.srv.notifications), 1)
        self.assertIn("failed", self.gui.srv.notifications[0]["txt"])
        # No timer on the initial attempt. Four failed retries and a
        # cancelled watch must all disarm their pending recovery callbacks.
        self.assertEqual(schedule.call_count, 5)
        self.assertEqual(schedule.return_value.cancel.call_count, 5)

    async def test_quiet_watch_recovers_once_and_rearms_alerts(self):
        attempts = 0
        loop = asyncio.get_running_loop()

        async def watch(name, *, on_ready, on_entry, **kwargs):
            nonlocal attempts
            attempts += 1
            if attempts < 3:
                raise OSError("offline")
            if attempts == 3:
                on_ready()
                # Fire the quiet-stream timer without sleeping in the test.
                schedule.call_args.args[1]()
                await asyncio.gather(*self.gui.srv._tasks)
                await on_entry(LogEntry("live\n", None, "one"))
                raise OSError("another outage")
            raise asyncio.CancelledError

        with mock.patch.object(loop, "call_later") as schedule:
            delays = await self.simulate(watch)
        schedule.assert_called_once_with(5.0, mock.ANY)
        self.assertEqual(delays, [0.01, 0.02, 0.01])
        self.assertEqual([n["severity"] for n in self.gui.srv.notifications], [2, 0, 2])

    async def test_failed_output_handler_does_not_consume_entry(self):
        cursors = []

        async def watch(name, *, resume_from, on_entry, **kwargs):
            cursors.append(resume_from)
            if len(cursors) == 1:
                await on_entry(LogEntry("one\n", None, "first"))
                await on_entry(LogEntry("two\n", None, "second"))
            raise asyncio.CancelledError

        async def send(msg):
            if isinstance(msg, generic_pb2.Message) and msg.process_output.out == "two":
                raise OSError("broadcast failed")

        with mock.patch.object(self.gui.srv, "ws_send_to_all", side_effect=send):
            await self.simulate(watch)
        self.assertEqual(cursors, [None, "first"])

    async def test_intentionally_throttled_entries_advance_the_cursor(self):
        self.gui.proc_stdout_max_kbps = 0.1
        cursors = []

        async def watch(name, *, resume_from, on_entry, **kwargs):
            cursors.append(resume_from)
            if len(cursors) == 1:
                await on_entry(LogEntry("one\n", None, "first"))
                await on_entry(LogEntry("two\n", None, "second"))
                return
            raise asyncio.CancelledError

        with mock.patch.object(self.gui.srv, "ws_send_to_all") as send:
            await self.simulate(watch)
        self.assertEqual(cursors, [None, "second"])
        outputs = [c.args[0].process_output.out for c in send.await_args_list
                   if isinstance(c.args[0], generic_pb2.Message)]
        self.assertEqual(len(outputs), 1)
        self.assertIn("exceeding", outputs[0])

    async def test_journal_times_survive_history_and_live_delivery(self):
        times = [datetime(2020, 1, 2, 3, 4, second, 123456, tzinfo=timezone.utc)
                 for second in (5, 6)]

        async def watch(name, *, on_entry, **kwargs):
            for i, stamp in enumerate(times):
                await on_entry(LogEntry("\033[32mready\033[0m\n", stamp, str(i), i == 0))
            raise asyncio.CancelledError

        async with TestClient(TestServer(self.gui.srv.app)) as client:
            async with client.ws_connect("/ws") as ws:
                await ws.receive_bytes(timeout=3)
                await self.simulate(watch)
                for stamp in times:
                    frame = generic_pb2.Message.FromString(await ws.receive_bytes(timeout=3))
                    self.assertEqual(frame.process_output.timestamp, stamp.timestamp())
                    self.assertEqual(frame.process_output.out, "ready")

    async def test_file_history_and_live_output_over_websocket(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.gui.cfg["context"].update(scripts_dir=tmp, logs_dir=tmp)
            path = Path(tmp) / "core.stdout"
            path.write_text("skip\n\033[32mready\033[0m\n")
            async with TestClient(TestServer(self.gui.srv.app)) as client:
                async with client.ws_connect("/ws") as ws:
                    await ws.receive_bytes(timeout=3)  # connection notification
                    task = asyncio.create_task(self.gui.watch_process_output("core", 1))
                    try:
                        for expected in ("ready", "live"):
                            if expected == "live":
                                with path.open("a") as out:
                                    out.write("live\n")
                            frame = generic_pb2.Message.FromString(await ws.receive_bytes(timeout=5))
                            self.assertEqual(frame.process_output.name, "core")
                            self.assertEqual(frame.process_output.out, expected)
                            self.assertEqual(frame.process_output.timestamp, 0)
                    finally:
                        task.cancel()
                        with suppress(asyncio.CancelledError):
                            await task
