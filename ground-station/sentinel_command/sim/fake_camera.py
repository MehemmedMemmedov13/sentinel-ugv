"""Fake ESP32-CAM: MJPEG over HTTP exactly like the esp32-camera CameraWebServer.

    python -m sentinel_command.sim.fake_camera [--source pattern|webcam:0|file:<path>]
                                               [--port 81] [--control-port 80] [--drop-after 10]

GET /stream   multipart/x-mixed-replace; boundary=123456789000000000000987654321
GET /control  ?var=<name>&val=<n> -> 200 "OK" (logged). Also served on the stream
              port; on --control-port too when that port is free (80 like the board).

``--drop-after N`` closes each stream connection after N seconds, to test the
app's reconnect.
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from sentinel_command import settings
from sentinel_command.blocks.camera.sources import SourceError, cv2_module, make_source

PART_BOUNDARY = "123456789000000000000987654321"
STREAM_CONTENT_TYPE = f"multipart/x-mixed-replace;boundary={PART_BOUNDARY}"
STREAM_BOUNDARY = f"\r\n--{PART_BOUNDARY}\r\n".encode()
STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: {}\r\nX-Timestamp: {}.{:06d}\r\n\r\n"


class _FrameHub:
    """One producer thread grabs + encodes frames; clients send the newest."""

    def __init__(self, source_spec: str, quality: int = 80) -> None:
        self.source = make_source(source_spec)
        self.quality = quality
        self.cond = threading.Condition()
        self.jpeg: bytes | None = None
        self.frame_id = 0
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name="fake-cam-producer", daemon=True)

    def start(self) -> None:
        self.source.open()
        self.thread.start()

    def _run(self) -> None:
        cv2 = cv2_module()
        while not self.stop.is_set():
            try:
                frame = self.source.read()
            except SourceError:
                frame = None
            if frame is None:
                time.sleep(0.05)
                continue
            if frame.shape[1] != settings.CAMERA_WIDTH or frame.shape[0] != settings.CAMERA_HEIGHT:
                frame = cv2.resize(frame, (settings.CAMERA_WIDTH, settings.CAMERA_HEIGHT))
            ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if ok:
                with self.cond:
                    self.jpeg, self.frame_id = buf.tobytes(), self.frame_id + 1
                    self.cond.notify_all()
        self.source.close()

    def next_after(self, frame_id: int, timeout: float = 1.0) -> tuple[int, bytes | None]:
        with self.cond:
            self.cond.wait_for(lambda: self.frame_id > frame_id or self.stop.is_set(), timeout)
            return self.frame_id, self.jpeg


class FakeCamera:
    """Usable from tests: ``cam = FakeCamera(port=0); cam.start(); cam.port``."""

    def __init__(self, source: str = "pattern", host: str = "127.0.0.1",
                 port: int = settings.ESP32CAM_STREAM_PORT, control_port: int | None = None,
                 drop_after: float | None = None, verbose: bool = False) -> None:
        self.hub = _FrameHub(source)
        self.drop_after = drop_after
        self.verbose = verbose
        self.control_log: list[tuple[str, str]] = []
        self.connections = 0
        self.servers: list[ThreadingHTTPServer] = []
        self._threads: list[threading.Thread] = []
        handler = self._handler_class()
        self.server = ThreadingHTTPServer((host, port), handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        self.servers.append(self.server)
        self.control_port: int | None = None
        if control_port is not None and control_port != self.port:
            try:
                ctl = ThreadingHTTPServer((host, control_port), handler)
                ctl.daemon_threads = True
                self.servers.append(ctl)
                self.control_port = ctl.server_address[1]
            except OSError as e:
                self._say(f"control port {control_port} unavailable ({e}); /control is on :{self.port}")

    def _say(self, text: str) -> None:
        if self.verbose:
            print(text, flush=True)

    def _handler_class(self) -> type[BaseHTTPRequestHandler]:
        cam = self

        class Handler(BaseHTTPRequestHandler):
            # esp_http_server speaks HTTP/1.1 and httpd_resp_send_chunk() uses
            # chunked transfer encoding: one chunk per send_chunk call
            # (boundary, part header, JPEG). Mirror that exactly.
            protocol_version = "HTTP/1.1"

            def log_message(self, fmt: str, *args: object) -> None:
                cam._say(f"{self.address_string()} {fmt % args}")

            def do_GET(self) -> None:  # noqa: N802
                url = urlparse(self.path)
                if url.path == "/stream":
                    self._stream()
                elif url.path == "/control":
                    q = parse_qs(url.query)
                    var, val = q.get("var", [""])[0], q.get("val", [""])[0]
                    cam.control_log.append((var, val))
                    cam._say(f"control {var}={val}")
                    self._reply(200, b"OK", "text/plain")
                elif url.path in ("/", "/status"):
                    self._reply(200, b'{"framesize":8,"quality":12}', "application/json")
                else:
                    self._reply(404, b"not found", "text/plain")

            def _reply(self, code: int, body: bytes, ctype: str) -> None:
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(body)

            def _stream(self) -> None:
                cam.connections += 1
                self.send_response(200)
                self.send_header("Content-Type", STREAM_CONTENT_TYPE)
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("X-Framerate", "60")
                self.send_header("Transfer-Encoding", "chunked")
                self.end_headers()
                started = time.monotonic()
                last = 0
                try:
                    while not cam.hub.stop.is_set():
                        if cam.drop_after is not None and time.monotonic() - started > cam.drop_after:
                            cam._say("dropping the stream (--drop-after)")
                            break
                        last, jpeg = cam.hub.next_after(last)
                        if jpeg is None:
                            continue
                        now = time.time()
                        head = STREAM_PART.format(len(jpeg), int(now), int((now % 1) * 1e6)).encode()
                        for piece in (STREAM_BOUNDARY, head, jpeg):
                            self.wfile.write(b"%X\r\n%s\r\n" % (len(piece), piece))
                        self.wfile.flush()
                except (ConnectionError, OSError):
                    pass
                self.close_connection = True       # like the board: the stream just ends

        return Handler

    def start(self) -> FakeCamera:
        self.hub.start()
        for s in self.servers:
            t = threading.Thread(target=s.serve_forever, kwargs={"poll_interval": 0.1},
                                 name="fake-cam-http", daemon=True)
            t.start()
            self._threads.append(t)
        return self

    def stop(self) -> None:
        self.hub.stop.set()
        with self.hub.cond:
            self.hub.cond.notify_all()
        for s in self.servers:
            s.shutdown()
            s.server_close()
        self.hub.thread.join(timeout=1)


def main() -> int:
    ap = argparse.ArgumentParser(prog="python -m sentinel_command.sim.fake_camera", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", default="pattern", help="pattern | webcam:0 | file:<path>")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=settings.ESP32CAM_STREAM_PORT)
    ap.add_argument("--control-port", type=int, default=settings.ESP32CAM_CONTROL_PORT)
    ap.add_argument("--drop-after", type=float, default=None, help="close each stream after N seconds")
    args = ap.parse_args()
    try:
        cam = FakeCamera(args.source, args.host, args.port, args.control_port, args.drop_after, verbose=True)
        cam.start()
    except (OSError, SourceError) as e:
        print(f"fake camera failed to start: {e}", file=sys.stderr)
        return 1
    ctl = f", /control on :{cam.control_port}" if cam.control_port else ""
    print(f"Fake ESP32-CAM ({args.source}) streaming on http://{args.host}:{cam.port}/stream{ctl}. "
          f"In the app use source esp32cam:127.0.0.1. Ctrl+C to quit.", flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        cam.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
