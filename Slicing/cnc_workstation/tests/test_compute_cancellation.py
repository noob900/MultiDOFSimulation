from __future__ import annotations

import http.client
import json
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from unittest.mock import patch

from Slicing.cnc_workstation.server import (
    ComputationCancelled,
    ComputeRegistry,
    CncRobotSimulation,
    Handler,
    WorkpieceStore,
)


class ComputeCancellationTests(unittest.TestCase):
    def test_cancel_endpoint_is_idempotent_and_rejects_invalid_ids(self) -> None:
        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            connection = http.client.HTTPConnection(
                "127.0.0.1",
                server.server_address[1],
                timeout=3.0,
            )
            connection.request(
                "POST",
                "/cancel-compute",
                body=json.dumps({"computeId": "not-active"}),
                headers={"Content-Type": "application/json"},
            )
            response = connection.getresponse()
            payload = json.loads(response.read())
            self.assertEqual(response.status, 200)
            self.assertEqual(
                payload,
                {
                    "ok": True,
                    "found": False,
                    "stopped": True,
                    "stage": None,
                },
            )

            connection.request(
                "POST",
                "/cancel-compute",
                body=json.dumps({"computeId": ""}),
                headers={"Content-Type": "application/json"},
            )
            response = connection.getresponse()
            payload = json.loads(response.read())
            self.assertEqual(response.status, 400)
            self.assertFalse(payload["ok"])
            self.assertIn("computeId", payload["error"])
            connection.close()
        finally:
            server.shutdown()
            server.server_close()
            worker.join(2.0)

    def test_active_robot_solve_can_be_cancelled_and_releases_lock(self) -> None:
        registry = ComputeRegistry()
        simulation = CncRobotSimulation(WorkpieceStore())
        entered_solve = threading.Event()
        outcome: dict[str, object] = {}

        def cancellable_solve(*args, **_kwargs):
            cancellation = args[-1]
            entered_solve.set()
            while True:
                cancellation.checkpoint()
                time.sleep(0.005)

        def run_solve() -> None:
            try:
                with registry.stage("cancel-active-solve", "robot_ik") as cancellation:
                    simulation.solve(
                        [
                            [900.0, 0.0, 220.0, 0.0, 0.0, 0.0],
                            [910.0, 0.0, 220.0, 0.0, 0.0, 0.0],
                        ],
                        "metric",
                        mode="machining",
                        tcp_pose=[300.0, 0.0, 0.0, 0.0, -90.0, 0.0],
                        cancellation=cancellation,
                    )
            except BaseException as exc:  # captured for assertion in the test thread
                outcome["exception"] = exc

        with patch.object(
            simulation,
            "solve_configured",
            side_effect=cancellable_solve,
        ):
            worker = threading.Thread(target=run_solve, daemon=True)
            worker.start()
            self.assertTrue(entered_solve.wait(2.0))
            result = registry.cancel("cancel-active-solve", wait_seconds=2.0)
            worker.join(2.0)

        self.assertTrue(result["found"])
        self.assertTrue(result["stopped"])
        self.assertFalse(worker.is_alive())
        self.assertIsInstance(outcome.get("exception"), ComputationCancelled)
        self.assertEqual(registry.active_count(), 0)
        self.assertTrue(simulation.solve_lock.acquire(blocking=False))
        simulation.solve_lock.release()

    def test_http_stop_interrupts_an_active_compute_request(self) -> None:
        entered_solve = threading.Event()

        class BlockingSimulation:
            def solve(self, *_args):
                cancellation = _args[-1]
                entered_solve.set()
                while True:
                    cancellation.checkpoint()
                    time.sleep(0.005)

        original_simulation = Handler.simulation
        Handler.simulation = BlockingSimulation()
        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        server_thread = threading.Thread(target=server.serve_forever, daemon=True)
        server_thread.start()
        compute_result: dict[str, object] = {}
        compute_id = "http-active-cancellation-test"

        def request_compute() -> None:
            connection = http.client.HTTPConnection(
                "127.0.0.1",
                server.server_address[1],
                timeout=5.0,
            )
            try:
                connection.request(
                    "POST",
                    "/solve-robot-ik",
                    body=json.dumps(
                        {
                            "computeId": compute_id,
                            "unitMode": "metric",
                            "mode": "machining",
                            "poses": [
                                [900.0, 0.0, 220.0, 0.0, 0.0, 0.0],
                                [910.0, 0.0, 220.0, 0.0, 0.0, 0.0],
                            ],
                            "tcpPose": [300.0, 0.0, 0.0, 0.0, -90.0, 0.0],
                        }
                    ),
                    headers={"Content-Type": "application/json"},
                )
                response = connection.getresponse()
                compute_result["status"] = response.status
                compute_result["payload"] = json.loads(response.read())
            finally:
                connection.close()

        compute_thread = threading.Thread(target=request_compute, daemon=True)
        try:
            compute_thread.start()
            self.assertTrue(entered_solve.wait(2.0))
            stop_connection = http.client.HTTPConnection(
                "127.0.0.1",
                server.server_address[1],
                timeout=5.0,
            )
            stop_connection.request(
                "POST",
                "/cancel-compute",
                body=json.dumps({"computeId": compute_id}),
                headers={"Content-Type": "application/json"},
            )
            stop_response = stop_connection.getresponse()
            stop_payload = json.loads(stop_response.read())
            stop_connection.close()
            compute_thread.join(2.0)

            self.assertEqual(stop_response.status, 200)
            self.assertTrue(stop_payload["found"])
            self.assertTrue(stop_payload["stopped"])
            self.assertEqual(stop_payload["stage"], "robot_ik")
            self.assertFalse(compute_thread.is_alive())
            self.assertEqual(compute_result.get("status"), 409)
            self.assertTrue(compute_result["payload"]["cancelled"])
        finally:
            server.shutdown()
            server.server_close()
            server_thread.join(2.0)
            Handler.simulation = original_simulation

    def test_cancel_is_idempotent_for_completed_or_unknown_compute(self) -> None:
        registry = ComputeRegistry()
        self.assertEqual(
            registry.cancel("already-complete", wait_seconds=0.0),
            {"found": False, "stopped": True, "stage": None},
        )
        with self.assertRaises(ComputationCancelled):
            with registry.stage("already-complete", "robot_ik"):
                pass
        with registry.stage("short-stage", "cad_toolpath"):
            pass
        self.assertEqual(registry.active_count(), 0)
        completed = registry.cancel("short-stage", wait_seconds=0.0)
        self.assertFalse(completed["found"])
        self.assertTrue(completed["stopped"])
        with self.assertRaises(ComputationCancelled):
            with registry.stage("short-stage", "robot_ik"):
                pass

    def test_cancelled_cad_run_cannot_start_a_later_ik_stage(self) -> None:
        registry = ComputeRegistry()
        entered = threading.Event()
        outcome: dict[str, object] = {}

        def run_cad_stage() -> None:
            try:
                with registry.stage("two-stage-run", "cad_toolpath") as cancellation:
                    entered.set()
                    while True:
                        cancellation.checkpoint()
                        time.sleep(0.005)
            except BaseException as exc:
                outcome["exception"] = exc

        worker = threading.Thread(target=run_cad_stage, daemon=True)
        worker.start()
        self.assertTrue(entered.wait(2.0))
        result = registry.cancel("two-stage-run", wait_seconds=2.0)
        worker.join(2.0)

        self.assertTrue(result["found"])
        self.assertTrue(result["stopped"])
        self.assertIsInstance(outcome.get("exception"), ComputationCancelled)
        with self.assertRaises(ComputationCancelled):
            with registry.stage("two-stage-run", "robot_ik"):
                pass
        self.assertEqual(registry.active_count(), 0)

    def test_invalid_compute_ids_are_rejected_without_registry_leaks(self) -> None:
        registry = ComputeRegistry()
        for invalid_id in (None, "", "   ", 123, "x" * 129):
            with self.subTest(compute_id=invalid_id):
                with self.assertRaisesRegex(ValueError, "computeId"):
                    registry.cancel(invalid_id)
                with self.assertRaisesRegex(ValueError, "computeId"):
                    with registry.stage(invalid_id, "robot_ik"):
                        pass
        self.assertEqual(registry.active_count(), 0)


if __name__ == "__main__":
    unittest.main()
