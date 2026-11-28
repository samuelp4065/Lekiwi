#!/usr/bin/env python3
"""
Web page for watching the camera and choosing what the arm follows.

Open  http://<pi-ip>:8080  in a browser on the same network:
  - drag a box around an object to start tracking it
  - "Arm: ON/OFF" turns arm motion on or off (it starts OFF)
  - "Wheels: ON/OFF" lets the base turn and drive (needs the arm on; starts OFF)
  - "Add view" saves another snapshot of the tracked object (turn it between presses)
  - "Save object" / "Find": keep an object's views and search for it later
  - "Stop tracking" forgets the object

Uses only Python's built-in http.server. Used by arm_follow.py:

    web = WebView(port=8080).start()
    web.publish(frame, {"text": "...", "arm_enabled": False, ...})   # every loop
    for cmd in web.commands(): ...      # see WebView.commands()
    web.stop()

Run directly for a camera-only demo (no servos):  python web/web_view.py
"""
import json
import queue
import socket
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

PAGE = r"""<!doctype html>
<html lang="en"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Arm follow</title>
<style>
  :root { color-scheme: dark; }
  body { margin: 0; background: #111; color: #eee; font: 15px system-ui, sans-serif;
         display: flex; flex-direction: column; align-items: center; }
  h1 { font-size: 18px; font-weight: 600; margin: 12px 0 8px; }
  #wrap { position: relative; display: inline-block; max-width: 100vw; line-height: 0; }
  #video { display: block; max-width: 100vw; height: auto; user-select: none;
           -webkit-user-drag: none; background: #000; min-width: 320px; min-height: 240px; }
  #overlay { position: absolute; inset: 0; width: 100%; height: 100%;
             cursor: crosshair; touch-action: none; }
  .bar { display: flex; gap: 8px; margin: 10px; flex-wrap: wrap; justify-content: center; }
  button { font: inherit; padding: 8px 16px; border-radius: 6px; border: 1px solid #555;
           background: #222; color: #eee; cursor: pointer; }
  button:disabled { opacity: .4; cursor: default; }
  button.on { background: #1d6b3c; border-color: #2fa560; }
  #wheels.on { background: #8a5a00; border-color: #d18a00; }
  #stop { border-color: #a33; }
  #find.searching { background: #8b1e1e; border-color: #e04848; }
  select { font: inherit; padding: 7px; border-radius: 6px; background: #222; color: #eee;
           border: 1px solid #555; }
  #status { font: 14px ui-monospace, monospace; color: #ccc; min-height: 1.4em;
            text-align: center; padding: 0 8px; }
  .hint { color: #888; font-size: 13px; margin: 6px 0 16px; }
</style></head><body>
<h1>Object-following arm</h1>
<div id="wrap"><img id="video" src="/stream" alt="camera"><canvas id="overlay"></canvas></div>
<div class="bar">
  <button id="arm" disabled>Arm: OFF</button>
  <button id="wheels" disabled>Wheels: OFF</button>
  <button id="stop">Stop tracking</button>
</div>
<div class="bar">
  <button id="addview" disabled>Add view</button>
  <button id="save" disabled>Save object</button>
  <select id="objects"><option value="">saved objects…</option></select>
  <button id="find" disabled>Find</button>
</div>
<div id="status">connecting…</div>
<div class="hint">Drag a box around the object at the distance you want to keep.
Turn the arm on when the green box sits on it, then the wheels.<br>
For better recognition: turn the object and press "Add view" a few times.
Gripper closed = tracking, open = lost / searching.</div>
<script>
const img = document.getElementById('video');
const cv = document.getElementById('overlay');
const ctx = cv.getContext('2d');
const armBtn = document.getElementById('arm');
const wheelsBtn = document.getElementById('wheels');
const statusEl = document.getElementById('status');
let start = null, cur = null, armOn = false, wheelsOn = false, frameW = 640, frameH = 480;

function fit() { cv.width = img.clientWidth; cv.height = img.clientHeight; draw(); }
new ResizeObserver(fit).observe(img);

function pos(e) {
  const r = cv.getBoundingClientRect();
  return { x: Math.max(0, Math.min(r.width, e.clientX - r.left)),
           y: Math.max(0, Math.min(r.height, e.clientY - r.top)) };
}
function draw() {
  ctx.clearRect(0, 0, cv.width, cv.height);
  if (start && cur) {
    ctx.strokeStyle = '#ffd400'; ctx.lineWidth = 2; ctx.setLineDash([6, 4]);
    ctx.strokeRect(start.x, start.y, cur.x - start.x, cur.y - start.y);
  }
}
cv.addEventListener('pointerdown', e => { cv.setPointerCapture(e.pointerId); start = cur = pos(e); draw(); });
cv.addEventListener('pointermove', e => { if (start) { cur = pos(e); draw(); } });
cv.addEventListener('pointerup', e => {
  if (!start) return;
  const end = pos(e);
  // displayed size -> real image pixels
  const sx = (img.naturalWidth || frameW) / cv.width, sy = (img.naturalHeight || frameH) / cv.height;
  const box = { x: Math.round(Math.min(start.x, end.x) * sx), y: Math.round(Math.min(start.y, end.y) * sy),
                w: Math.round(Math.abs(end.x - start.x) * sx), h: Math.round(Math.abs(end.y - start.y) * sy) };
  start = cur = null; draw();
  if (box.w >= 8 && box.h >= 8) post('/select', box);
});

function post(path, body) {
  return fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json' },
                       body: JSON.stringify(body || {}) });
}
document.getElementById('stop').onclick = () => post('/stop');
armBtn.onclick = () => post('/arm', { enabled: !armOn });
wheelsBtn.onclick = () => post('/wheels', { enabled: !wheelsOn });
const addBtn = document.getElementById('addview'), saveBtn = document.getElementById('save');
const objSel = document.getElementById('objects'), findBtn = document.getElementById('find');
addBtn.onclick = () => post('/add_view');
saveBtn.onclick = () => {
  const name = prompt('Name for this object (letters, digits, - or _):');
  if (name) post('/save', { name });
};
let finding = null;                 // saved object being searched for (from the robot)
function renderFind() {             // "Find" <-> red "Stop search"
  findBtn.textContent = finding ? 'Stop search' : 'Find';
  findBtn.classList.toggle('searching', !!finding);
  findBtn.disabled = !finding && !objSel.value;
  findBtn.title = finding ? `searching for '${finding}' until you click` : '';
}
objSel.onchange = renderFind;
findBtn.onclick = () => {
  if (finding) { finding = null; post('/stop'); }
  else if (objSel.value) { finding = objSel.value; post('/load', { name: objSel.value }); }
  renderFind();                     // show it right away; the next status poll confirms
};
let knownObjects = '', wasDown = false;

async function poll() {
  try {
    const s = await (await fetch('/status', { cache: 'no-store' })).json();
    if (wasDown) { location.reload(); return; }   // arm_follow.py restarted: reconnect video too
    armOn = !!s.arm_enabled;
    frameW = s.width || frameW; frameH = s.height || frameH;
    armBtn.textContent = 'Arm: ' + (armOn ? 'ON' : 'OFF');
    armBtn.classList.toggle('on', armOn);
    armBtn.disabled = !s.arm_available;
    armBtn.title = s.arm_available ? '' : (s.arm_note || 'arm control not available');
    wheelsOn = !!s.wheels_enabled;
    wheelsBtn.textContent = 'Wheels: ' + (wheelsOn ? 'ON' : 'OFF');
    wheelsBtn.classList.toggle('on', wheelsOn);
    wheelsBtn.disabled = !s.wheels_available && !wheelsOn;
    wheelsBtn.title = s.wheels_available ? '' : (s.wheels_note || 'wheels not available');
    statusEl.textContent = s.text || '';
    addBtn.disabled = !s.tracking;
    addBtn.textContent = 'Add view' + (s.views ? ` (${s.views}/${s.max_views})` : '');
    saveBtn.disabled = !s.views;
    const list = (s.objects || []).join(',');
    if (list !== knownObjects) {               // refresh the dropdown only when it changes
      knownObjects = list;
      const keep = objSel.value;
      objSel.innerHTML = '<option value="">saved objects…</option>' +
        (s.objects || []).map(n => `<option>${n}</option>`).join('');
      objSel.value = keep;
    }
    finding = s.finding || null;
    renderFind();
  } catch (e) {
    wasDown = true;
    statusEl.textContent = 'disconnected - start arm_follow.py again; this page reconnects by itself';
  }
  setTimeout(poll, wasDown ? 1000 : 400);
}
poll();
</script>
</body></html>
"""


def local_ips():
    """IP addresses other computers can use to reach this Pi (best effort)."""
    ips = []
    try:   # UDP 'connect' sends no packets; it just picks the outgoing interface
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            ips.append(s.getsockname()[0])
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip not in ips and not ip.startswith("127."):
                ips.append(ip)
    except OSError:
        pass
    return ips or ["127.0.0.1"]


class WebView:
    def __init__(self, port=8080, host="0.0.0.0", jpeg_quality=70):
        self.port = port
        self.jpeg_quality = jpeg_quality
        self._cond = threading.Condition()
        self._jpeg = None
        self._jpeg_id = 0
        self._status = {}
        self._commands = queue.Queue()
        self._running = True
        self._server = ThreadingHTTPServer((host, port), self._handler_class())
        self._server.daemon_threads = True
        self._thread = None

    # ---- used by the main program -------------------------------------
    def start(self):
        self._thread = threading.Thread(target=self._server.serve_forever,
                                        name="web", daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._running = False
        with self._cond:
            self._cond.notify_all()
        self._server.shutdown()
        self._server.server_close()

    def urls(self):
        return [f"http://{ip}:{self.port}" for ip in local_ips()]

    def publish(self, frame, status=None):
        """Send a new frame (BGR image) and status dict to every open page."""
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if not ok:
            return
        with self._cond:
            self._jpeg = buf.tobytes()
            self._jpeg_id += 1
            if status is not None:
                self._status = dict(status)
            self._cond.notify_all()

    def commands(self):
        """Commands from the page since the last call, oldest first:
        {"type": "select", "box": (x, y, w, h)} | {"type": "stop"}
        | {"type": "arm", "enabled": bool} | {"type": "wheels", "enabled": bool}
        | {"type": "add_view"} | {"type": "save", "name": str} | {"type": "load", "name": str}
        """
        out = []
        while True:
            try:
                out.append(self._commands.get_nowait())
            except queue.Empty:
                return out

    # ---- HTTP side --------------------------------------------------------
    def _handler_class(self):
        view = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):      # keep the terminal quiet
                pass

            def _send(self, code, body, ctype):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def _json(self, obj, code=200):
                self._send(code, json.dumps(obj).encode(), "application/json")

            def do_GET(self):
                path = self.path.split("?")[0]
                try:
                    if path == "/":
                        self._send(200, PAGE.encode(), "text/html; charset=utf-8")
                    elif path == "/stream":
                        self._stream()
                    elif path == "/snapshot.jpg":
                        with view._cond:
                            jpeg = view._jpeg
                        if jpeg is None:
                            self._json({"error": "no frame yet"}, 503)
                        else:
                            self._send(200, jpeg, "image/jpeg")
                    elif path == "/status":
                        with view._cond:
                            status = dict(view._status)
                        self._json(status)
                    else:
                        self._json({"error": "not found"}, 404)
                except (BrokenPipeError, ConnectionResetError):
                    pass                       # browser closed the page

            def _stream(self):
                """MJPEG: an endless multipart response, one JPEG per part."""
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                seen = -1
                while view._running:
                    with view._cond:
                        view._cond.wait_for(
                            lambda: view._jpeg_id != seen or not view._running, timeout=1.0)
                        if not view._running:
                            return
                        if view._jpeg is None or view._jpeg_id == seen:
                            continue
                        jpeg, seen = view._jpeg, view._jpeg_id
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                     + f"Content-Length: {len(jpeg)}\r\n\r\n".encode()
                                     + jpeg + b"\r\n")

            def do_POST(self):
                path = self.path.split("?")[0]
                try:
                    length = min(int(self.headers.get("Content-Length") or 0), 10_000)
                    data = json.loads(self.rfile.read(length) or b"{}")
                    if path == "/select":
                        box = tuple(int(round(float(data[k]))) for k in ("x", "y", "w", "h"))
                        if box[2] < 8 or box[3] < 8:
                            raise ValueError("box too small")
                        view._commands.put({"type": "select", "box": box})
                    elif path == "/stop":
                        view._commands.put({"type": "stop"})
                    elif path == "/arm":
                        view._commands.put({"type": "arm", "enabled": bool(data.get("enabled"))})
                    elif path == "/wheels":
                        view._commands.put({"type": "wheels", "enabled": bool(data.get("enabled"))})
                    elif path == "/add_view":
                        view._commands.put({"type": "add_view"})
                    elif path in ("/save", "/load"):
                        name = str(data.get("name", "")).strip()
                        if not name or len(name) > 40 or not all(c.isalnum() or c in "-_" for c in name):
                            raise ValueError("name must be 1-40 letters, digits, - or _")
                        view._commands.put({"type": path[1:], "name": name})
                    else:
                        return self._json({"error": "not found"}, 404)
                    self._json({"ok": True})
                except (ValueError, KeyError, TypeError) as e:
                    self._json({"error": str(e)}, 400)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        return Handler


if __name__ == "__main__":
    # Camera-only demo: shows the video and draws the box you select. No servos.
    import os
    import sys
    import time
    if not __package__:   # started as a file (e.g. python tools/teleop.py): make the project importable
        sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from vision.tracker import Camera, ObjectTracker

    web = WebView().start()
    print("Open:", "  ".join(web.urls()), " (Ctrl+C to quit)")
    trk = ObjectTracker()
    with Camera() as cam:
        try:
            while True:
                frame = cam.read()
                if frame is None:
                    continue
                for cmd in web.commands():
                    print("command:", cmd)
                    if cmd["type"] == "select":
                        trk.start(frame, cmd["box"])
                    elif cmd["type"] == "stop":
                        trk.stop()
                box = trk.update(frame)
                if box:
                    x, y, w, h = box
                    cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                web.publish(frame, {"text": f"demo - camera {cam.fps:.0f} fps"
                                            + (" - tracking" if box else ""),
                                    "arm_available": False, "arm_note": "demo mode",
                                    "width": cam.width, "height": cam.height})
        except KeyboardInterrupt:
            pass
        finally:
            web.stop()
