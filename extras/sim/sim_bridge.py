#!/usr/bin/env python3
"""Try the Barkhan's Pathing web page without a robot.

    make sim_server            (in this folder)
    pip install aiohttp
    python3 sim_bridge.py      then open http://localhost:8080

Serves the web page from src/web/WebUi.h and connects its WebSocket to ./sim_server,
which runs the real Barkhan's Pathing core against a simulated robot.
"""
import asyncio
import pathlib

from aiohttp import web

HERE = pathlib.Path(__file__).resolve().parent
_SRC = (HERE.parent.parent / "src" / "web" / "WebUi.h").read_text(encoding="utf-8")
HTML = _SRC.split('R"BPHTML(', 1)[1].rsplit(')BPHTML"', 1)[0]
clients = set()


async def index(request):
    return web.Response(text=HTML, content_type="text/html")


async def ws_handler(request):
    ws = web.WebSocketResponse()
    await ws.prepare(request)
    clients.add(ws)
    proc = request.app["proc"]
    proc.stdin.write(b'{"t":"getConfig"}\n')
    async for msg in ws:
        if msg.type == web.WSMsgType.TEXT:
            proc.stdin.write(msg.data.encode() + b"\n")
    clients.discard(ws)
    return ws


async def pump(app):
    proc = app["proc"]
    while True:
        line = await proc.stdout.readline()
        if not line:
            break
        text = line.decode().strip()
        for c in list(clients):
            try:
                await c.send_str(text)
            except Exception:
                clients.discard(c)


async def start(app):
    app["proc"] = await asyncio.create_subprocess_exec(
        str(HERE / "sim_server"), stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE)
    app["pump"] = asyncio.create_task(pump(app))


async def stop(app):
    app["proc"].kill()


app = web.Application()
app.router.add_get("/", index)
app.router.add_get("/ws", ws_handler)
app.on_startup.append(start)
app.on_cleanup.append(stop)

if __name__ == "__main__":
    web.run_app(app, port=8080)
