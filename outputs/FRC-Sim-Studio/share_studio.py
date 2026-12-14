"""Share the full local Studio on private Wi-Fi behind an invitation link."""
from concurrent.futures import ThreadPoolExecutor
from http.cookies import SimpleCookie
from http.server import ThreadingHTTPServer
from ipaddress import IPv4Address
from urllib.parse import urlsplit
import hmac
import os
import secrets
import sys

from web_server import Handler, LocalSimulation

COOKIE = "frc_studio_invite"


class PrivateStudio(Handler):
    def authorized(self):
        if self.headers.get("Host") != self.server.expected_host:
            return False
        cookies = SimpleCookie()
        cookies.load(self.headers.get("Cookie", ""))
        cookie = cookies.get(COOKIE)
        return cookie is not None and hmac.compare_digest(cookie.value, self.server.session)

    def do_GET(self):
        path = urlsplit(self.path).path
        if path.startswith("/join/") and self.headers.get("Host") == self.server.expected_host:
            if hmac.compare_digest(path.removeprefix("/join/").strip("/"), self.server.invite):
                self.reply(303, b"", "text/plain",
                           {"Location": "/", "Referrer-Policy": "no-referrer",
                            "Set-Cookie": f"{COOKIE}={self.server.session}; Path=/; HttpOnly; SameSite=Strict"})
                return
        if not self.authorized():
            self.reply(403, b"Open the private invitation link to get to FRC Sim Studio.", "text/plain")
            return
        super().do_GET()

    def do_POST(self):
        origin = self.headers.get("Origin")
        if not self.authorized() or (origin and origin != f"http://{self.server.expected_host}"):
            self.json(403, {"error": "Open the private invitation link to get to FRC Sim Studio."})
            return
        super().do_POST()


if __name__ == "__main__":
    address = IPv4Address(sys.argv[1])
    if not address.is_private or address.is_loopback or address.is_unspecified or address.is_multicast:
        raise ValueError("Enter the PC's private Wi-Fi IPv4 address.")
    host, port = str(address), int(os.environ.get("FRC_SHARE_PORT", "8767"))
    with ThreadPoolExecutor(max_workers=1) as pool:
        with ThreadingHTTPServer((host, port), PrivateStudio) as server:
            server.worker = pool
            server.sim = pool.submit(LocalSimulation).result()
            server.expected_host = f"{host}:{port}"
            server.invite = secrets.token_urlsafe(20)
            server.session = secrets.token_urlsafe(32)
            print(f"http://{server.expected_host}/join/{server.invite}/", flush=True)
            server.serve_forever()
