#!/usr/bin/env python3
"""Exercise the camera bridge on loopback with a test-only TLS certificate and synthetic verdicts."""

from contextlib import ExitStack, closing, contextmanager
import hmac
from http.server import ThreadingHTTPServer
import itertools
import json
from pathlib import Path
import secrets
import ssl
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from urllib.error import HTTPError, URLError
from urllib.parse import urlparse
from urllib.request import Request, urlopen

from cam_face_stream_sim import StreamCamState, frame_generator_loop, make_http_handler, make_stream_handler

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from esp_cam_stream_client import EspCamStreamClient

HUB = "http://127.0.0.1:8080"
CAM = "http://127.0.0.1:8081"


def get(url):
    with urlopen(url, timeout=1) as response:
        return response.read()


def post(url):
    with urlopen(Request(url, method="POST"), timeout=2) as response:
        return json.load(response)


def wait_until(read, matches, timeout=5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            value = read()
        except (URLError, TimeoutError):
            pass
        else:
            if matches(value):
                return value
        time.sleep(0.05)
    raise AssertionError("The expected simulator state was not reached.")


@contextmanager
def serve(server):
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    try:
        yield server.server_address[1]
    finally:
        server.shutdown()
        server.server_close()
        worker.join(timeout=3)


class StreamIntegration(unittest.TestCase):
    def test_secured_bridge_and_actuators(self):
        with ExitStack() as stack:
            temp = Path(stack.enter_context(tempfile.TemporaryDirectory()))
            cert, key = temp / "localhost.pem", temp / "localhost-key.pem"
            subprocess.run(
                ["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1",
                 "-subj", "/CN=localhost", "-addext", "subjectAltName=IP:127.0.0.1",
                 "-keyout", str(key), "-out", str(cert)],
                check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
            bridge_key = secrets.token_hex(32)
            hub = subprocess.Popen([sys.executable, str(ROOT / "sim" / "hub_sim.py")], cwd=ROOT)

            def stop_hub():
                hub.terminate()
                hub.wait(timeout=5)

            stack.callback(stop_hub)
            cam = StreamCamState()
            api_handler, stream_handler = make_http_handler(cam), make_stream_handler(cam)

            class BridgeGateway(api_handler):
                def authorize(self, allowed):
                    path = urlparse(self.path).path
                    if path not in allowed:
                        self.send_error(404)
                        return False
                    if not hmac.compare_digest(self.headers.get("X-Bridge-Key", ""), bridge_key):
                        self.send_error(403)
                        return False
                    self.path = self.path.removeprefix("/bridge")
                    return True

                def do_GET(self):
                    if self.authorize({"/bridge/stream", "/bridge/api/status"}):
                        if self.path == "/stream":
                            stream_handler.do_GET(self)
                        else:
                            super().do_GET()

                def do_POST(self):
                    if self.authorize({"/bridge/api/recognition/result", "/bridge/api/laptop/enrolled",
                                       "/bridge/api/enroll/ack", "/bridge/api/command/ack"}):
                        super().do_POST()

            stop = threading.Event()
            worker = threading.Thread(target=frame_generator_loop, args=(cam, stop), daemon=True)
            worker.start()

            def stop_frames():
                stop.set()
                worker.join(timeout=3)

            stack.callback(stop_frames)
            stack.enter_context(serve(ThreadingHTTPServer(("127.0.0.1", 8081), api_handler)))
            gateway = ThreadingHTTPServer(("127.0.0.1", 0), BridgeGateway)
            tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            tls.load_cert_chain(cert, key)
            gateway.socket = tls.wrap_socket(gateway.socket, server_side=True)
            port = stack.enter_context(serve(gateway))
            address = f"https://127.0.0.1:{port}"
            client = EspCamStreamClient(address, bridge_key, str(cert))
            hub_status = lambda: json.loads(get(HUB + "/api/status"))
            wait_until(hub_status, lambda status: status["faceCam"]["online"])
            fixture = dict(result="recognized", match_id=0, name="Test Resident", confidence=0.96,
                           face_detected=True, face_quality="READY", box=[180, 90, 460, 370],
                           laptop_model="Fixture")

            with self.subTest("TLS and authentication"):
                with self.assertRaises(ValueError):
                    EspCamStreamClient("http://127.0.0.1", bridge_key)
                with self.assertRaises(URLError) as error:
                    EspCamStreamClient(address, bridge_key).get_status()
                self.assertIsInstance(error.exception.reason, ssl.SSLCertVerificationError)
                with self.assertRaises(HTTPError) as error:
                    EspCamStreamClient(address, secrets.token_hex(32), str(cert)).get_status()
                self.assertEqual(error.exception.code, 403)
                error.exception.close()

            with self.subTest("dashboard and authenticated MJPEG feed"):
                self.assertIn(b"laptop-badge", get(CAM + "/"))
                with closing(client.iter_mjpeg_frames()) as images:
                    frames = list(itertools.islice(images, 3))
                self.assertEqual(len(frames), 3)
                self.assertTrue(all(jpg.startswith(b"\xff\xd8") and jpg.endswith(b"\xff\xd9") for jpg in frames))
                self.assertTrue(get(HUB + "/api/cam/1/preview.jpg").startswith(b"\xff\xd8"))

            with self.subTest("liveness gates normal resident access"):
                self.assertFalse(client.send_result(**fixture)["hubDispatched"])
                self.assertFalse(hub_status()["doorOpen"])
                self.assertTrue(client.send_result(**fixture, liveness_verified=True)["hubDispatched"])
                wait_until(hub_status, lambda status: status["door3"] == 160 and status["doorOpen"])
                wait_until(hub_status, lambda status: status["door3"] == 0 and not status["doorOpen"], timeout=7)

            with self.subTest("unknown-face hysteresis and siren"):
                verdict = dict(result="unknown", face_detected=True, face_quality="READY")
                self.assertFalse(client.send_result(**verdict)["hubDispatched"])
                self.assertTrue(client.send_result(**verdict)["hubDispatched"])
                wait_until(hub_status, lambda status: status["camAlarm"] and status["sirenActive"])
                wait_until(hub_status, lambda status: not status["camAlarm"] and not status["sirenActive"], timeout=7)

            with self.subTest("enrollment and deletion"):
                self.assertTrue(client.sync_enrolled([{"id": 0, "name": "Test Resident"}])["ok"])
                post(CAM + "/api/enroll?name=TestGuest")
                self.assertTrue(client.get_status()["enrollPending"])
                ack = client.ack_enroll(True, 1, "TestGuest")
                self.assertTrue(ack["ok"])
                self.assertFalse(ack["hubDispatched"])
                self.assertFalse(hub_status()["doorOpen"])
                self.assertTrue(any(item["name"] == "TestGuest" for item in client.get_status()["enrolled"]))
                post(CAM + "/api/delete?id=1")
                status = client.get_status()
                self.assertTrue(client.ack_command(status["pendingActionSeq"])["ok"])
                self.assertFalse(any(item["id"] == 1 for item in client.get_status()["enrolled"]))

            with self.subTest("camera configuration"):
                post(CAM + "/api/config?res=1&qual=15")
                status = client.get_status()
                self.assertEqual((status["frameWidth"], status["frameHeight"]), (480, 320))
                self.assertEqual(status["cfg"]["jpegQuality"], 15)


if __name__ == "__main__":
    unittest.main(verbosity=2)
