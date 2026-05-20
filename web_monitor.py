"""
Wallaby Wrist Monitor — Web Dashboard
Serves a live BLE dashboard at http://localhost:8000

Install once:
    pip install "fastapi uvicorn[standard]" bleak

Run:
    python web_monitor.py
"""

import asyncio
import json
import struct
import time
from contextlib import asynccontextmanager
from pathlib import Path

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from bleak import BleakScanner, BleakClient

DEVICE_PREFIX = "TOF_SENSOR_"

# Characteristic numbers → discovered at runtime by UUID suffix (last 8 hex chars)
# 0x0001=angle, 0x0002=status, 0x0003=cmd(write), 0x0004=cal_status(notify)
_uuids: dict[str, str] = {}   # keys: "angle","status","cmd","cal"
_client: BleakClient | None = None

# ── WebSocket connection manager ──────────────────────────────────────────────
class ConnectionManager:
    def __init__(self):
        self._clients: list[WebSocket] = []

    async def connect(self, ws: WebSocket):
        await ws.accept()
        self._clients.append(ws)

    def disconnect(self, ws: WebSocket):
        if ws in self._clients:
            self._clients.remove(ws)

    async def broadcast(self, data: dict):
        if not self._clients:
            return
        msg = json.dumps(data)
        dead = []
        for ws in list(self._clients):
            try:
                await ws.send_text(msg)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.disconnect(ws)

manager    = ConnectionManager()
_queue     = None
_ble_state = {"device": "scanning...", "connected": False}

# ── UUID discovery ────────────────────────────────────────────────────────────
def _discover_uuids(client: BleakClient):
    found = {}
    suffix_map = {
        "00000001": "angle",
        "00000002": "status",
        "00000003": "cmd",
        "00000004": "cal",
    }
    for svc in client.services:
        for ch in svc.characteristics:
            suffix = ch.uuid.replace("-", "")[-8:]
            key = suffix_map.get(suffix)
            if key:
                found[key] = ch.uuid
    return found

# ── BLE notification callbacks ────────────────────────────────────────────────
def _on_angle(sender, data: bytearray):
    s, r = struct.unpack_from("<hh", data)
    _queue.put_nowait({
        "type":     "angle",
        "t":        time.monotonic(),
        "smoothed": round(s / 10.0, 1),
        "raw":      round(r / 10.0, 1),
    })

def _on_status(sender, data: bytearray):
    _queue.put_nowait({
        "type":      "status",
        "top_px":    data[0],
        "bot_px":    data[1],
        "flags":     data[2],
        "dominant":  data[3],
    })

def _on_cal(sender, data: bytearray):
    _queue.put_nowait({
        "type":    "cal_status",
        "state":   data[0],   # 0=idle,1=waiting,2=capturing,3=done
        "step":    data[1],   # 0-indexed (0-17)
        "total":   data[2],
        "angle":   int(struct.unpack_from("b", data, 3)[0]),  # signed int8
    })

# ── Broadcaster ───────────────────────────────────────────────────────────────
async def _broadcaster():
    while True:
        msg = await _queue.get()
        await manager.broadcast(msg)

# ── BLE loop ──────────────────────────────────────────────────────────────────
async def _ble_loop():
    global _ble_state, _uuids, _client
    while True:
        print(f"Scanning for {DEVICE_PREFIX}*...")
        _ble_state = {"device": "scanning...", "connected": False}
        await manager.broadcast({"type": "ble_state", **_ble_state})

        devices = await BleakScanner.discover(timeout=5.0)
        target  = next(
            (d for d in devices if d.name and d.name.startswith(DEVICE_PREFIX)),
            None,
        )
        if not target:
            print("  Not found, retrying in 3s...")
            await asyncio.sleep(3.0)
            continue

        _ble_state["device"] = target.name
        print(f"Found: {target.name}  ({target.address})")

        try:
            async with BleakClient(target.address) as client:
                _client = client
                _uuids  = _discover_uuids(client)
                print(f"  Characteristics found: {list(_uuids.keys())}")

                _ble_state["connected"] = True
                await manager.broadcast({"type": "ble_state", **_ble_state})
                print("Connected — streaming.")

                await client.start_notify(_uuids["angle"],  _on_angle)
                await client.start_notify(_uuids["status"], _on_status)
                if "cal" in _uuids:
                    await client.start_notify(_uuids["cal"], _on_cal)

                while client.is_connected:
                    await asyncio.sleep(0.5)

        except Exception as e:
            print(f"BLE error: {e}")
        finally:
            _client = None
            _uuids  = {}
            _ble_state = {"device": target.name, "connected": False}
            await manager.broadcast({"type": "ble_state", **_ble_state})
            print("Disconnected — retrying in 3s...")

        await asyncio.sleep(3.0)

# ── FastAPI app ───────────────────────────────────────────────────────────────
@asynccontextmanager
async def lifespan(app: FastAPI):
    global _queue
    _queue = asyncio.Queue()
    asyncio.create_task(_broadcaster())
    asyncio.create_task(_ble_loop())
    yield

app = FastAPI(lifespan=lifespan)

@app.get("/")
async def index():
    return FileResponse(Path(__file__).parent / "monitor.html")

@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await manager.connect(ws)
    await ws.send_text(json.dumps({"type": "ble_state", **_ble_state}))
    try:
        while True:
            raw = await ws.receive_text()
            msg = json.loads(raw)

            # Web → BLE command (start cal=0x01, capture=0x02)
            if msg.get("type") == "cal_cmd" and _client and "cmd" in _uuids:
                cmd_byte = msg.get("cmd", 0)
                try:
                    await _client.write_gatt_char(
                        _uuids["cmd"], bytes([cmd_byte]), response=False
                    )
                except Exception as e:
                    print(f"CMD write error: {e}")

    except WebSocketDisconnect:
        manager.disconnect(ws)

if __name__ == "__main__":
    print("Wallaby monitor running at http://localhost:8000")
    uvicorn.run(app, host="0.0.0.0", port=8000, log_level="warning")
