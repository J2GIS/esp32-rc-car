#!/usr/bin/env python3
"""RC Car Configurator — serial-to-WebSocket bridge.

Opens the ESP32 serial port, sends 'stream' to enable JSON telemetry,
and serves a web dashboard on http://localhost:8080.
Browser commands (sent as WebSocket text) are forwarded to the serial console.
"""

import asyncio
import json
import os
import sys
import threading

import serial
import websockets
from http.server import HTTPServer, SimpleHTTPRequestHandler

PORT_WS = 8081
PORT_HTTP = 8080
SERIAL_PORT = sys.argv[1] if len(sys.argv) > 1 else "COM6"
SERIAL_BAUD = 115200

clients: set = set()
ser: serial.Serial = None


async def ws_handler(websocket):
    clients.add(websocket)
    try:
        async for msg in websocket:
            if ser and ser.is_open:
                ser.write((msg.strip() + "\r\n").encode())
    finally:
        clients.discard(websocket)


def serial_reader():
    global ser
    import time
    ser = serial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=1)
    time.sleep(1)
    ser.read(ser.in_waiting)

    # ensure stream is ON: send 'stream', check response
    ser.write(b"stream\r\n")
    time.sleep(0.5)
    resp = ser.read(ser.in_waiting).decode("utf-8", errors="replace")
    if "OFF" in resp:
        # was on, toggled off — send again to turn on
        ser.write(b"stream\r\n")
        time.sleep(0.3)
        ser.read(ser.in_waiting)
    print("Stream enabled", flush=True)

    while True:
        try:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if not line or not line.startswith("{"):
                continue
            try:
                json.loads(line)
            except json.JSONDecodeError:
                continue
            for ws in list(clients):
                try:
                    asyncio.run_coroutine_threadsafe(ws.send(line), loop)
                except Exception:
                    clients.discard(ws)
        except Exception:
            pass


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *a, **kw):
        super().__init__(*a, directory=os.path.dirname(__file__), **kw)

    def log_message(self, fmt, *args):
        pass


def http_server():
    srv = HTTPServer(("", PORT_HTTP), Handler)
    srv.serve_forever()


async def main():
    global loop
    loop = asyncio.get_event_loop()

    threading.Thread(target=serial_reader, daemon=True).start()
    threading.Thread(target=http_server, daemon=True).start()

    print(f"Serial:    {SERIAL_PORT} @ {SERIAL_BAUD}")
    print(f"Dashboard: http://localhost:{PORT_HTTP}/configurator.html")
    print(f"WebSocket: ws://localhost:{PORT_WS}")
    print("Press Ctrl+C to stop")

    async with websockets.serve(ws_handler, "localhost", PORT_WS):
        await asyncio.Future()


if __name__ == "__main__":
    asyncio.run(main())
