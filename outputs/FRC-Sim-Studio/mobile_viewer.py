"""Private phone viewer for the local Bunnybots intake."""
import hmac
import json
import secrets
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import IPv4Address
from urllib.parse import urlsplit
from concurrent.futures import ThreadPoolExecutor

from web_server import LocalSimulation

PAGE = """<!doctype html><html><head><meta charset="utf-8"><meta name="viewport"
content="width=device-width, initial-scale=1"><title>Bunnybots intake</title>
<style>
body{background:#101a28;color:#eef6ff;font:16px system-ui;margin:0}main{max-width:760px;margin:auto;padding:18px}
h1{margin:.2em 0 .5em}img{display:block;width:100%;border-radius:12px;background:#070e17;aspect-ratio:4/3}
button{border:0;border-radius:8px;background:#71e6cd;color:#10261f;font:700 16px system-ui;padding:12px 16px;margin:14px 8px 8px 0;cursor:pointer}
#stats,#status{color:#b9cbe2}#status{min-height:1.3em}
</style></head><body><main><h1>Bunnybots intake</h1>
<img id="view" alt="Live MuJoCo intake simulation"><button id="replay">Replay pickup</button>
<button id="pause">Pause</button><p id="stats"></p><p id="status" role="status"></p>
</main><script>
const el = id => document.getElementById(id);
let frame;
async function action(name) {
  try {
    const result = await fetch(name, {method: "POST", headers: {"X-FRC-Mobile": "1"}});
    if (!result.ok) throw Error("The simulator did not accept that command.");
  } catch (error) { el("status").textContent = error.message; }
}
el("replay").onclick = () => action("replay");
el("pause").onclick = () => action("pause");
async function refresh() {
  try {
    const [response, info] = await Promise.all([fetch("frame"), fetch("state")]);
    if (!response.ok || !info.ok) throw Error("The simulator is unavailable.");
    const object = URL.createObjectURL(await response.blob());
    el("view").src = object;
    if (frame) URL.revokeObjectURL(frame);
    frame = object;
    const state = await info.json();
    const motor = state.controls.find(item => item.name === "Rollers_Kraken_3_V");
    el("stats").textContent = state.time.toFixed(2) + " s · " + motor.torque.toFixed(3) +
      " N·m · " + Math.round(motor.rpm) + " RPM · " + motor.amps.toFixed(1) + " A estimated";
    el("status").textContent = "";
  } catch (error) { el("status").textContent = error.message; }
  setTimeout(refresh, 105);
}
refresh();
</script></body></html>"""


class Viewer(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def route(self):
        if self.headers.get("Host") != self.server.expected_host:
            return None
        parts = urlsplit(self.path).path.split("/")
        if len(parts) != 3 or not hmac.compare_digest(parts[1], self.server.token):
            return None
        return parts[2]

    def reply(self, code, content, kind):
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(content)

    def call(self, name, *args):
        return self.server.worker.submit(getattr(self.server.sim, name), *args).result(timeout=20)

    def do_GET(self):
        route = self.route()
        try:
            if route == "":
                self.reply(200, PAGE.encode(), "text/html; charset=utf-8")
            elif route == "frame":
                self.reply(200, self.call("frame"), "image/png")
            elif route == "state":
                self.reply(200, json.dumps(self.call("state")).encode(), "application/json")
            else:
                self.reply(404, b"Not found", "text/plain")
        except Exception:
            self.reply(503, b"Simulator unavailable", "text/plain")

    def do_POST(self):
        route = self.route()
        if route not in ("replay", "pause") or self.headers.get("X-FRC-Mobile") != "1":
            self.reply(404, b"Not found", "text/plain")
            return
        self.call("action", {"action": route})
        self.reply(200, b"OK", "text/plain")


if __name__ == "__main__":
    host = str(IPv4Address(sys.argv[1]))
    if not IPv4Address(host).is_private:
        raise ValueError("Use only your PC's private Wi-Fi address.")
    port = 8766
    with ThreadPoolExecutor(max_workers=1) as worker:
        with ThreadingHTTPServer((host, port), Viewer) as server:
            server.worker = worker
            server.sim = worker.submit(LocalSimulation).result()
            server.expected_host = f"{host}:{port}"
            server.token = secrets.token_urlsafe(15)
            print(f"http://{server.expected_host}/{server.token}/", flush=True)
            server.serve_forever()
