"""
Wallaby Wrist Monitor — Live BLE Display
Scans for TOF_SENSOR_XXXX, subscribes to ANGLE + STATUS notifications,
and plots smoothed/raw angle in a scrolling window.

Install dependencies once:
    pip install bleak matplotlib
"""

import asyncio
import struct
import threading
import time
from collections import deque

import matplotlib.pyplot as plt
import matplotlib.animation as animation
from bleak import BleakScanner, BleakClient

# ── BLE UUIDs ─────────────────────────────────────────────────────────────────
SERVICE_UUID  = "f3b2a1c4-e5d6-47a8-92b1-0f9e8d7c6b5a"
ANGLE_UUID    = "656c676e-612d-6867-6948-202000000001"
STATUS_UUID   = "000008fe-0000-0908-0000-091000000002"
DEVICE_PREFIX = "TOF_SENSOR_"

# ── Shared state (BLE thread writes, plot thread reads) ───────────────────────
MAX_POINTS = 300  # 30 s at 10 Hz
_times    = deque(maxlen=MAX_POINTS)
_smoothed = deque(maxlen=MAX_POINTS)
_raw      = deque(maxlen=MAX_POINTS)
_t0       = None

_status = {
    "top_px": 0, "bot_px": 0,
    "flags": 0,  "dominant": 0,
    "connected": False,
    "device": "scanning...",
}

# ── BLE notification callbacks ────────────────────────────────────────────────
def _on_angle(sender, data: bytearray):
    global _t0
    s_raw, r_raw = struct.unpack_from("<hh", data)
    now = time.monotonic()
    if _t0 is None:
        _t0 = now
    _times.append(now - _t0)
    _smoothed.append(s_raw / 10.0)
    _raw.append(r_raw / 10.0)

def _on_status(sender, data: bytearray):
    _status["top_px"]   = data[0]
    _status["bot_px"]   = data[1]
    _status["flags"]    = data[2]
    _status["dominant"] = data[3]

# ── BLE async loop (runs in background thread) ────────────────────────────────
async def _ble_loop():
    global _t0
    print(f"Scanning for {DEVICE_PREFIX}* ...")
    while True:
        devices = await BleakScanner.discover(timeout=5.0)
        target = next((d for d in devices if d.name and d.name.startswith(DEVICE_PREFIX)), None)
        if target:
            break
        print("  Not found yet, retrying...")

    _status["device"] = target.name
    print(f"Found: {target.name}  ({target.address})")

    while True:
        try:
            async with BleakClient(target.address) as client:
                _status["connected"] = True
                _t0 = None  # reset time axis on each reconnect
                print("Connected.")

                await client.start_notify(ANGLE_UUID,  _on_angle)
                await client.start_notify(STATUS_UUID, _on_status)

                while client.is_connected:
                    await asyncio.sleep(0.2)

        except Exception as e:
            print(f"Connection error: {e}")
        finally:
            _status["connected"] = False

        print("Disconnected — reconnecting in 3 s...")
        await asyncio.sleep(3.0)

def _run_ble():
    asyncio.run(_ble_loop())

# ── Matplotlib live plot ──────────────────────────────────────────────────────
BG       = "#1e1e1e"
GRID_CLR = "#333333"
DOM_LABEL = {0: "BAL", 1: "TOP (ext)", 2: "BOT (flex)"}
FLAG_BITS = [(0, "ready"), (1, "low_conf"), (2, "high_angle!"), (3, "settling")]

fig, ax = plt.subplots(figsize=(11, 5))
fig.patch.set_facecolor(BG)
ax.set_facecolor(BG)
for spine in ax.spines.values():
    spine.set_color("#555")
ax.tick_params(colors="#aaa")
ax.set_ylabel("Angle (°)", color="#aaa")
ax.set_xlabel("Time (s)",  color="#aaa")
ax.set_title("Wallaby — Wrist Angle Live", color="white", fontsize=12, pad=10)
ax.axhline(0,   color="#555", linewidth=0.8, linestyle="--")
ax.axhline( 60, color="#e57373", linewidth=0.6, linestyle=":")
ax.axhline(-60, color="#e57373", linewidth=0.6, linestyle=":")
ax.set_ylim(-80, 80)
ax.yaxis.set_major_locator(plt.MultipleLocator(20))
ax.grid(True, color=GRID_CLR, linewidth=0.5)

line_s, = ax.plot([], [], color="#4fc3f7", linewidth=2,   label="Smoothed", zorder=3)
line_r, = ax.plot([], [], color="#ff8a65", linewidth=1.2, label="Raw",      alpha=0.55, zorder=2)
ax.legend(facecolor="#2a2a2a", edgecolor="#555", labelcolor="white", loc="upper left")

info_box = ax.text(
    0.995, 0.97, "", transform=ax.transAxes,
    color="white", fontsize=9, ha="right", va="top", fontfamily="monospace",
    bbox=dict(facecolor="#252525", edgecolor="#555", boxstyle="round,pad=0.5"),
    zorder=5,
)

def _animate(_frame):
    if not _times:
        info_box.set_text(f"{'●' if _status['connected'] else '○'} {_status['device']}")
        return line_s, line_r, info_box

    xs = list(_times)
    ax.set_xlim(xs[-1] - 30.0, xs[-1] + 0.5)

    line_s.set_data(xs, list(_smoothed))
    line_r.set_data(xs, list(_raw))

    flags_str = ", ".join(name for bit, name in FLAG_BITS if _status["flags"] & (1 << bit)) or "—"
    dom       = DOM_LABEL.get(_status["dominant"], "?")
    angle_now = _smoothed[-1] if _smoothed else 0.0
    conn_dot  = "●" if _status["connected"] else "○"

    info_box.set_text(
        f"{conn_dot} {_status['device']}\n"
        f"Smoothed: {angle_now:+.1f}°\n"
        f"TopPx: {_status['top_px']}  BotPx: {_status['bot_px']}\n"
        f"Dom:   {dom}\n"
        f"Flags: {flags_str}"
    )
    return line_s, line_r, info_box

ani = animation.FuncAnimation(
    fig, _animate, interval=100, blit=False, cache_frame_data=False
)

# ── Entry point ───────────────────────────────────────────────────────────────
if __name__ == "__main__":
    ble_thread = threading.Thread(target=_run_ble, daemon=True)
    ble_thread.start()
    plt.tight_layout()
    plt.show()
