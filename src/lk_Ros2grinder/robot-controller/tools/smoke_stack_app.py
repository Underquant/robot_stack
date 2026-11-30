"""Exercise the Android HTTP/WS contract against an actual robot_stack Gazebo session."""

import base64
from pathlib import Path
from tempfile import TemporaryDirectory
import time

from fastapi.testclient import TestClient

from local_stack_app import create_app


def check(response):
    response.raise_for_status()
    payload = response.json()
    assert payload["status"] == "success", payload
    return payload.get("data", {})


def wait_until(get, predicate, timeout=45):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = get()
        if predicate(value):
            return value
        time.sleep(0.25)
    raise AssertionError(f"Timed out after {timeout}s: {value}")


def main():
    with TemporaryDirectory(prefix="robot-stack-smoke-") as directory:
        scratch = Path(directory)
        app = create_app(scratch, nav_yaw=0.0, pose_hint=True)
        from sbkit import get_current_user

        app.dependency_overrides[get_current_user] = lambda: {"id": 0, "username": "local-test"}
        with TestClient(app) as client:
            slam = "/api/v1/slam"
            nav = "/api/v1/nav"
            status = lambda: check(client.get(f"{slam}/status"))
            assert not status()["is_mapping"]
            with client.websocket_connect("/ws") as ws:
                first = ws.receive_json()
                assert first["action"] == "ws_status" and not first["slam"]["is_mapping"], first

            check(client.post(f"{slam}/start"))
            wait_until(status, lambda value: value["is_mapping"] and value["server_online"])
            payload = wait_until(lambda: client.get(f"{slam}/map").json(), lambda p: p["status"] == "success")
            frame = payload["data"]
            assert len(base64.b64decode(frame["data"])) == frame["width"] * frame["height"]

            check(client.post(f"{slam}/stop", params={"save": True}))
            save_status = lambda: check(client.get(f"{slam}/save/status"))
            saved = wait_until(save_status, lambda value: value["saved"] or value["failed"])
            assert saved["saved"], saved
            assert not status()["is_mapping"]
            saved_dir = scratch / "maps" / saved["map_name"]
            assert all((saved_dir / name).is_file() for name in ("map.pcd", "map.yaml", "map.pgm"))
            print("PASS Android SLAM start, live grid, stop with save", flush=True)

            assert client.get(f"{slam}/scan").json()["data"]["reason"] == "scan_contract_pending"
            check(client.get(f"{slam}/map/select", params={"name": "factory"}))
            result = check(client.post(f"{slam}/origin", json={
                "map_name": "factory", "x": -2.0, "y": -7.0, "theta": 0.0,
            }))
            assert result["localized"] and abs(result["x"] + 2.0) < 0.3, result
            result = check(client.post(f"{slam}/origin", json={
                "map_name": "factory", "x": -2.0, "y": -7.0, "theta": 0.0,
            }))
            assert result["localized"], result
            print("PASS Android map switch and Gazebo pose hint", flush=True)

            def send_goal():
                return client.post(f"{nav}/goal", json={"x": -1.1, "y": -7.0}).json()

            wait_until(send_goal, lambda payload: payload["status"] == "success")
            assert check(client.get(f"{nav}/status"))["active"]
            check(client.post(f"{nav}/cancel"))
            assert not check(client.get(f"{nav}/status"))["active"]
            assert client.post("/api/v1/region/start").json()["status"] == "error"
            print("PASS Android Nav2 goal acceptance and cancellation", flush=True)

            check(client.post(f"{slam}/start"))
            wait_until(status, lambda value: value["server_online"])
            before = set((scratch / "maps").iterdir())
            check(client.post(f"{slam}/stop", params={"save": False}))
            assert not status()["is_mapping"]
            assert set((scratch / "maps").iterdir()) == before
            print("PASS Android SLAM stop without save", flush=True)


if __name__ == "__main__":
    main()
