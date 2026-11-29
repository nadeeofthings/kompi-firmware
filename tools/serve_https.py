#!/usr/bin/env python3
"""Minimal local HTTPS server for serving tools/kompi-debugger.html to phones over Wi-Fi."""

import functools
import http.server
import os
import socket
import ssl
import subprocess
import sys

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8443
TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
CERT_DIR = "/tmp/kompi-cert"
CERT_FILE = os.path.join(CERT_DIR, "cert.pem")
KEY_FILE = os.path.join(CERT_DIR, "key.pem")


def get_lan_ip() -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"


def ensure_cert(lan_ip: str) -> None:
    os.makedirs(CERT_DIR, exist_ok=True)
    if os.path.exists(CERT_FILE) and os.path.exists(KEY_FILE):
        return
    subprocess.run(
        [
            "openssl",
            "req",
            "-x509",
            "-newkey",
            "rsa:2048",
            "-keyout",
            KEY_FILE,
            "-out",
            CERT_FILE,
            "-days",
            "365",
            "-nodes",
            "-subj",
            f"/CN={lan_ip}",
            "-addext",
            f"subjectAltName=IP:{lan_ip},DNS:localhost",
        ],
        check=True,
    )


def main() -> None:
    lan_ip = get_lan_ip()
    ensure_cert(lan_ip)

    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=TOOLS_DIR)
    httpd = http.server.ThreadingHTTPServer(("0.0.0.0", PORT), handler)
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(certfile=CERT_FILE, keyfile=KEY_FILE)
    httpd.socket = ctx.wrap_socket(httpd.socket, server_side=True)

    print("Serving Kompi BLE Debugger over HTTPS:")
    print(f"  Phone (same Wi-Fi): https://{lan_ip}:{PORT}/kompi-debugger.html")
    print(f"  Localhost:          https://localhost:{PORT}/kompi-debugger.html")
    print("Note: Accept the self-signed certificate warning in your phone browser.")
    httpd.serve_forever()


if __name__ == "__main__":
    main()
