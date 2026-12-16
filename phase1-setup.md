# Waste Drone Boat — Simple Startup & Setup Guide

**Related Nodes:** [[00-PROJECT-BLUEPRINT]] | [[02-FSM-CONTROL-SPEC]] | [[03-PHASED-WORKFLOW-ROADMAP]] | [[04-OPERATIONAL-RULES-AND-RECOVERY]] | [[PROJECTS]]  
**Date:** 2026-12-10

> [!IMPORTANT]
> **Quick Connection Cheat Sheet**
> - **Pi 5 Wi-Fi Hotspot:** SSID `waste-boat-ap` | Password `wastedrone` | IP `192.168.50.1` (`ridzuanazam@192.168.50.1`)
> - **EV3 Brick (USB):** `10.42.0.2` (`robot@10.42.0.2` | Password `maker`)
> - **Web Cockpit URL:** **`http://192.168.50.1:8000`**

---

## 1. Push Updated Code (`scp`) — *Skip if No Code Edits*

First, switch your laptop Wi-Fi to **`waste-boat-ap`** (`wastedrone`). Do **not** copy `.venv/` or `tests/`.

> [!TIP]
> **Run in Windows PowerShell:**
> ```powershell
> # 1. Copy updated Pi 5 code
> scp -r "c:\Users\ASUS\ai-os\projects\waste-drone-boat\pi5" ridzuanazam@192.168.50.1:~/dev/drone_boat/
>
> # 2. Copy updated EV3 daemon to Pi 5, then onto the EV3 (password: maker)
> scp "c:\Users\ASUS\ai-os\projects\waste-drone-boat\ev3\ev3_daemon.py" ridzuanazam@192.168.50.1:~/dev/drone_boat/ev3/
> ssh ridzuanazam@192.168.50.1 "scp ~/dev/drone_boat/ev3/ev3_daemon.py robot@10.42.0.2:/home/robot/"
> ```

---

## 2. Start the Boat (Terminal 1 & Terminal 2)

1. Plug the USB cable between Pi 5 and EV3 (**keep Rail A and Rail B batteries separate**).
2. Power ON the **EV3** and **Pi 5**, and keep the boat **still for 2 seconds** (for the gyro drift check).
3. Make sure your laptop Wi-Fi is connected to **`waste-boat-ap`**.

### **Terminal 1 — Start EV3 Motor Daemon**
```powershell
# PowerShell Window 1: SSH into Pi 5, then EV3
ssh ridzuanazam@192.168.50.1
```
```bash
# Inside Pi 5 -> SSH into EV3 (password: maker)
ssh robot@10.42.0.2
```
```bash
# Inside EV3 -> Start 50 Hz motor daemon
python3 ev3_daemon.py --host 0.0.0.0 --port 5005
```
**Wait until you see:** `EV3 daemon listening on udp://0.0.0.0:5005` *(leave Terminal 1 open)*.

### **Terminal 2 — Start Pi 5 Web Cockpit**
```powershell
# PowerShell Window 2: SSH into Pi 5
ssh ridzuanazam@192.168.50.1
```
```bash
# Inside Pi 5 -> Start FastAPI server (CAMERA_ROTATION defaults to 180 for upside-down mount; pass CAMERA_ROTATION=0 if upright)
cd ~/dev/drone_boat
EV3_HOST=10.42.0.2 .venv/bin/python -m uvicorn pi5.server:app --host 0.0.0.0 --port 8000
```
**Wait until you see:** `Uvicorn running on http://0.0.0.0:8000` *(leave Terminal 2 open)*.

---

## 3. Laptop / Phone Actions (After Both Programs Are Running)

1. **Connect to Wi-Fi:** Connect your laptop or phone to **`waste-boat-ap`** (password: `wastedrone`).
   - *Phone tip:* Turn **Mobile Data OFF** (or tap *"Stay connected without internet"*) so your phone doesn't auto-switch off the offline boat Wi-Fi.
2. **Open the Cockpit:** Go to **`http://192.168.50.1:8000`** in your browser.
3. **Pre-Drive Check:**
   - Confirm **`EV3 LINKED`** badge is **green** and the live camera feed is upright (`CAMERA_ROTATION=180` is enabled by default for the upside-down IMX500 mount; set `CAMERA_ROTATION=0` if mounted upright later).
   - Point the boat straight, keep it still, and tap **Settings → `Zero Gyro`**.
4. **Drive & Control:**
   - **Steer:** Joystick or **`WASD`** keys (`W`/Up = Forward, `S`/Down = Reverse, `D`/Right = Turn Right, `A`/Left = Turn Left).
   - **Conveyor:** **`REV` / `OFF` / `FWD`** + **SPEED** slider (`20%–100%`).
   - **Mode:** Toggle **`MANUAL` ↔ `AUTO`**.
   - **Emergency Stop:** Hit **`E-STOP`** (or **`Spacebar`**) anytime to cut all motors immediately.
5. **Clean Shutdown (When Done):**
   - Hit **`E-STOP`** in the browser → press **`Ctrl + C`** in **Terminal 2** → press **`Ctrl + C`** in **Terminal 1**.
   - Switch laptop Wi-Fi back to **`Saye`** whenever you want internet/AI again.

---

## 4. EV3 Wiring Table

Keep the **Pi 5 battery (Rail A)** and **EV3 battery (Rail B)** completely separate — only the USB data cable connects them.

| EV3 Port | Hardware | Function |
| :--- | :--- | :--- |
| **`outA`** | Large Motor | **Left Hull** thrust (`LEFT_MOTOR_SIGN = 1`) |
| **`outD`** | Large Motor | **Right Hull** thrust (`RIGHT_MOTOR_SIGN = -1` inverted in `ev3_daemon.py`) |
| **`outB`** | Large Motor | **Central Conveyor** belt (speed adjustable `20%–100%`) |
| **`in1`** | Gyro Sensor | Boat heading & drift check |

> [!NOTE]
> `outD` (Right Hull) polarity is inverted in software (`RIGHT_MOTOR_SIGN = -1` in `ev3/ev3_daemon.py`) and keyboard `WASD` + yaw gain are scaled to `100%` so both WASD keys and joystick modes map consistently at full speed (`W`/Up = Forward, `S`/Down = Reverse, `D`/Right = Turn Right, `A`/Left = Turn Left).

---

## 5. One-Time Setup (Skip if Already Configured)

### A. EV3 Network (`ev3dev` Screen)
1. **Wireless and Networks → Tethering → Gadget:** set **OFF** *(otherwise USB uses `192.168.0.1` instead of `10.42.0.2`)*.
2. **All Network Connections → Wired (`usb0`) → IPv4 → Manual:**
   - **IP Address:** `10.42.0.2` | **Netmask:** `255.255.255.0` | **Gateway:** `10.42.0.1`
3. Click **Connect**.

### B. Pi 5 USB Link & Packages
Run on the Pi 5 (while connected to internet):
```bash
# 1. Configure usb0 for EV3 without hijacking Wi-Fi internet/DNS
sudo nmcli con delete ev3-usb 2>/dev/null || true
sudo nmcli con add type ethernet ifname usb0 con-name ev3-usb \
  ipv4.method manual ipv4.addresses 10.42.0.1/24 \
  ipv4.never-default yes ipv4.ignore-auto-dns yes \
  connection.autoconnect-priority 100
sudo nmcli con up ev3-usb
ping -c 3 10.42.0.2

# 2. Install Pi AI Camera (IMX500) OS packages & verify camera
sudo apt-get update
sudo apt-get install -y python3-picamera2 imx500-all network-manager dnsmasq-base
rpicam-hello --list-cameras

# 3. Create .venv with access to system picamera2 and install Python deps
cd ~/dev/drone_boat
python3 -m venv --system-site-packages .venv
.venv/bin/pip install fastapi "uvicorn[standard]" pillow websockets
```

### C. Pi 5 Offline Wi-Fi Hotspot (`192.168.50.1/24`, 2.4 GHz)
Uses `192.168.50.1/24` so it never collides with the EV3 `10.42.0.0/24` USB subnet, and forces 2.4 GHz (`band bg`) with power-save off for best range on water:
```bash
sudo nmcli con delete Hotspot 2>/dev/null || true
sudo nmcli con delete waste-boat-ap 2>/dev/null || true

sudo nmcli con add type wifi ifname wlan0 con-name waste-boat-ap \
  ssid "waste-boat-ap" \
  802-11-wireless.mode ap \
  802-11-wireless.band bg \
  802-11-wireless.channel 6 \
  wifi-sec.key-mgmt wpa-psk \
  wifi-sec.psk "wastedrone" \
  ipv4.method shared \
  ipv4.addresses 192.168.50.1/24 \
  802-11-wireless.powersave 2 \
  connection.autoconnect yes \
  connection.autoconnect-priority 1

sudo nmcli con up waste-boat-ap
```
*(Need internet back on the Pi 5 later for `apt`/`pip`? SSH to `192.168.50.1` and run `sudo nmcli con up Saye`.)*

---

## 6. Quick Troubleshooting

| Problem | Fix |
| :--- | :--- |
| `SyntaxError` on EV3 | Run **`python3`**, not `python` (`ev3dev` runs Python 3.5.3). |
| `ping 10.42.0.2` fails | Turn **Gadget Tethering OFF** on EV3, verify `Wired` shows **Connected** at `10.42.0.2`, and run `sudo nmcli con up ev3-usb` on Pi 5. |
| Can't SSH to `192.168.50.1` | Make sure laptop Wi-Fi is on `waste-boat-ap`, `dnsmasq-base` is installed on Pi 5, and old `Hotspot` (`10.42.0.1`) is deleted. |
| Phone keeps disconnecting from `waste-boat-ap` | Turn **Mobile Data OFF** on the phone while driving or accept *"Stay connected without internet"*. |
| Badge stays **`EV3 WAIT`** | Confirm `ev3_daemon.py` is running in Terminal 1 and `ping 10.42.0.2` works. |
| **`WATCHDOG HALT`** | Browser lost Wi-Fi or screen slept for `> 1.5 s` — keep browser screen awake while driving. |
