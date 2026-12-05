"""HTTPS client for camera feedback and MJPEG streams."""

import json
import ssl
import urllib.request
from typing import List, Optional


class EspCamStreamClient:
    """HTTP control & MJPEG stream client for the cam_face_stream ESP32-CAM node."""

    def __init__(self, base_url: str, api_key: str, ca_file: Optional[str] = None):
        if not base_url.startswith("https://") or len(api_key) < 32:
            raise ValueError("The bridge requires an HTTPS gateway and a provisioned bridge key.")
        self.cam_ip = base_url
        self.base_url = base_url.rstrip("/") + "/bridge"
        self.stream_url = self.base_url + "/stream"
        self.headers = {"X-Bridge-Key": api_key}
        self.tls = ssl.create_default_context(cafile=ca_file)

    def _post_json(self, path: str, payload: Optional[dict] = None, timeout: float = 1.5) -> dict:
        data = json.dumps(payload or {}).encode("utf-8")
        req = urllib.request.Request(
            f"{self.base_url}{path}",
            data=data,
            headers={**self.headers, "Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=timeout, context=self.tls) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def get_status(self, timeout: float = 1.5) -> dict:
        req = urllib.request.Request(f"{self.base_url}/api/status", headers=self.headers)
        with urllib.request.urlopen(req, timeout=timeout, context=self.tls) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def send_result(
        self,
        result: str,
        match_id: int = -1,
        name: str = "---",
        confidence: float = 0.0,
        face_detected: bool = False,
        face_quality: str = "NO_FACE",
        box: Optional[List[int]] = None,
        inference_ms: int = 0,
        laptop_model: str = "Laptop-AI",
        trigger_hub: bool = True,
        liveness_verified: bool = False,
    ) -> dict:
        payload = {
            "result": result,
            "matchId": int(match_id),
            "name": name,
            "confidence": float(confidence),
            "faceDetected": bool(face_detected),
            "faceQuality": face_quality,
            "box": box or [0, 0, 0, 0],
            "inferenceMs": int(inference_ms),
            "laptopModel": laptop_model,
            "triggerHub": bool(trigger_hub),
            "livenessVerified": bool(liveness_verified),
        }
        return self._post_json("/api/recognition/result", payload)

    def sync_enrolled(self, enrolled: List[Dict[str, object]]) -> dict:
        return self._post_json("/api/laptop/enrolled", {"enrolled": enrolled})

    def ack_enroll(self, ok: bool, face_id: int, name: str, msg: str = "") -> dict:
        return self._post_json(
            "/api/enroll/ack",
            {"ok": bool(ok), "id": int(face_id), "name": name, "msg": msg},
        )

    def ack_command(self, seq: int) -> dict:
        return self._post_json("/api/command/ack", {"seq": int(seq)})

    def iter_mjpeg_frames(self, timeout: float = 5.0):
        """Yield raw JPEG byte buffers from the ESP32-CAM multipart MJPEG stream."""
        req = urllib.request.Request(self.stream_url, headers=self.headers)
        with urllib.request.urlopen(req, timeout=timeout, context=self.tls) as resp:
            buf = bytearray()
            while True:
                chunk = resp.read(8192)
                if not chunk:
                    break
                buf.extend(chunk)
                while True:
                    soi = buf.find(b"\xff\xd8")
                    if soi < 0:
                        if len(buf) > 65536:
                            del buf[:-2]
                        break
                    eoi = buf.find(b"\xff\xd9", soi + 2)
                    if eoi < 0:
                        if soi > 0:
                            del buf[:soi]
                        break
                    jpg = bytes(buf[soi : eoi + 2])
                    del buf[: eoi + 2]
                    yield jpg
