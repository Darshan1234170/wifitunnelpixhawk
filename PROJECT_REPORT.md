# Hexa4G — 4G Telemetry for Hexacopter (Project Report)

Date: 2026-08-03 · Status: **LIVE — drone side connected over 4G; Pixhawk hookup is the last step**

> NOTE: The WORKING project lives at `C:\Users\ACER\Hexa4G` — all scripts reference those
> paths. This folder is a documentation archive + snapshot (`Hexa4G-snapshot\`).
> The link is 4G/LTE (not WiFi) — the folder name is historical.

---

## 1. What this system is

Full MAVLink telemetry + mission planning for a hexacopter over the cellular network,
plus a live web dashboard:

```
Pixhawk 2.4.8 ──TELEM2 UART──> ESP32-S3 N16R8 ──UART/AT──> SIM7600G-H ──Ncell LTE──> internet
(115200, MAVLink1)             (bridge firmware)           (transparent TCP, dials OUT)
                                                                     |
                                                              bore.pub tunnel
                                                                     |
                              PC relay  <── TCP 5701 (auth token) ───┘
                              (server\relay.py)
                               ├── TCP 5760  -> Mission Planner (full bidirectional)
                               └── HTTP 8080 -> web dashboard (read-only live view)
```

Why this shape (research-verified):
- SIM7600 CANNOT auto-open TCP at power-on (no persisted profile in stock firmware) — an
  MCU must drive it with AT commands; the old Pixhawk (ArduCopter 3.5.x fork, no Lua)
  cannot. Hence the ESP32 bridge.
- The 4G SIM sits behind carrier CGNAT (modem got IP 10.225.x.x) — the drone must always
  dial OUT to a public endpoint.
- Home ISP is ALSO CGNAT (router WAN 10.16.175.240 vs public 203.9.210.62; UPnP disabled)
  — so the PC cannot accept inbound either. Solution: bore.pub TCP tunnel (PC dials out,
  drone dials the tunnel's public address).

## 2. Hardware inventory & identification (all probed live)

| Item | Identity | Notes |
|---|---|---|
| Flight controller | Radiolink Pixhawk 2.4.8 (FMUv2 class, ArduCopter ~3.5.x fork) | TELEM1 = second GPS (SERIAL1_PROTOCOL=5), TELEM2 free for telemetry |
| GPS | 2x SE100 (u-blox M8N) | Blending config from earlier session; blending may need Copter 3.6+ — fall back GPS_AUTO_SWITCH=1 |
| Bridge MCU | ESP32-S3 (QFN56 rev0.2), 16MB quad flash, 8MB octal PSRAM ("N16R8") | Native USB = COM27; MAC 74:4d:bd:76:0b:50 |
| Modem | SIMCom SIM7600G-H, fw LE20B04SIM7600G22 | USB AT port = COM46 (drivers: SIMCOM_Windows_USB_Drivers_V1.0.2.exe, kept in Downloads) |
| SIM | Ncell Nepal (MCC-MNC 429-02), APN `web` | Registered LTE Band 3 (and B8); CSQ 31/31 at desk |
| PC | Windows 11, Python 3.9.13 (pymavlink + aiohttp installed), Arduino IDE 2 (esp32 core 3.3.10) | bundled arduino-cli used for compiles |

## 3. Wiring (final)

ESP32-S3 <-> SIM7600 (4 wires + 2 optional):
- SIM TXD -> GPIO16 · SIM RXD -> GPIO15 · GND <-> GND
- SIM 5V <- dedicated 5V BEC >=3A (NEVER USB/Pixhawk/ESP32 pins — 2A LTE TX bursts
  brown-out weak supplies exactly at network registration, looks like a firmware bug)
- Optional: DTR -> GPIO8 (fast escape), PWRKEY -> GPIO9 (hard reset rung)

ESP32-S3 <-> Pixhawk TELEM2 (DF13 6-pin: 1=5V, 2=TX, 3=RX, 4=CTS, 5=RTS, 6=GND):
- pin2 (FC TX) -> GPIO18 · pin3 (FC RX) -> GPIO17 · pin6 -> GND · pin1 UNUSED

Power/RF rules: 470-1000uF low-ESR cap at modem 5V input; star ground at BEC; LTE antenna
>= 25-30 cm from both SE100 GPS masts (Ncell Band 3 uplink 1710-1785 MHz is the nearest
neighbor to GPS L1) and >= 15-20 cm from the 2.4 GHz RC RX; twist the modem power pair;
re-run compass calibration with the modem streaming.

Classic-ESP32 fallback pin map exists in `firmware\hexa4g_bridge\config.h` (auto-selected
at compile time).

## 4. Pixhawk parameters (SET THESE — the remaining step)

| Param | Value | Why |
|---|---|---|
| SERIAL2_PROTOCOL | 1 | MAVLink1 — safe on the Radiolink 3.5-era fork |
| SERIAL2_BAUD | 115 | Bridge runs 115200 (factory default 57 will NOT work) |
| BRD_SER2_RTSCTS | 0 | No flow-control wires |
| SR1_EXTRA1 / EXTRA2 | 4 / 4 | ATTITUDE / VFR_HUD |
| SR1_EXTRA3 | 1 | AHRS/battery extras |
| SR1_POSITION | 3 | GLOBAL_POSITION_INT |
| SR1_EXT_STAT | 2 | SYS_STATUS + both GPS messages |
| SR1_RAW_SENS / RC_CHAN | 1 / 1 | IMU/pressure, RC monitor |
| SR2_* | mirror SR1_* | **Gotcha:** SRx binds to MAVLink-port ORDER; with SERIAL1=GPS, TELEM2 is MAVLink port #1 -> SR1 governs it. Mirror both to be safe. |
| FS_GCS_ENABLE | 0 | RC is primary; 3.5 GCS failsafe only fires in GUIDED/RC-override anyway. Use 1 only for GUIDED-over-4G flights. |
| FS_THR_ENABLE | 1 | The real safety net — bench-verify FS_THR_VALUE vs receiver failsafe PWM |
| SYSID_MYGCS | 255 | Mission Planner default |

Also: Mission Planner Config > Planner > Telemetry Rates -> Attitude 4, Position 3,
Mode/Status 2, RC 1, Sensor 1 (MP overrides SRx on connect).

## 5. Ground station runbook (every session)

1. Start relay: `python C:\Users\ACER\Hexa4G\server\relay.py`
2. Start tunnel (user must run it, see §8):
   `powershell -ExecutionPolicy Bypass -File C:\Users\ACER\Hexa4G\tools\start_tunnel_bore.ps1`
3. Read assigned address from `C:\Users\ACER\Hexa4G\tunnel.log` (e.g. `bore.pub:22410`).
   IF THE PORT CHANGED: update the ESP32 over USB:
   `python C:\Users\ACER\Hexa4G\tools\esp32_cli.py COM27 "set host bore.pub" "set port NEW" "save" "reboot"`
4. Power the drone. LED: red -> yellow -> blue -> GREEN (= connected, ~30-60 s).
5. Dashboard: http://127.0.0.1:8080 · Mission Planner: TCP -> 127.0.0.1 -> 5760
   (first param download over 4G takes 30-90 s — do not reconnect-spam).

ESP32 status LED: red=modem init/SIM · yellow=registering · blue=connecting ·
green=connected · purple/pink=backoff-retry.

## 6. What has been PROVEN (live tests, 2026-08-03)

- Modem alone (USB AT): SIM OK, LTE registered, APN `web`, PDP up, TCP echo round-trip
  over Ncell (tcpbin.com) — payload came back intact.
- Relay + dashboard + MP path: automated e2e test 8/8 PASS three consecutive runs
  (`tools\test_e2e.py`) — telemetry down, COMMAND_LONG up, state API, drone-churn survival.
- Firmware: adversarially reviewed (3 real bugs fixed), compiles clean for both targets,
  FLASHED on the S3.
- Internet path: modem dialed bore.pub tunnel over LTE -> relay logged `auth OK`, parsed
  5 MAVLink heartbeats; modem received the relay's keepalive back (bidirectional).
- FULL AUTONOMOUS CONNECT: after wiring, the flashed ESP32 booted the modem, registered,
  dialed the tunnel and authenticated by itself — relay shows `drone=up`.

Not yet proven: Pixhawk -> dashboard live data (TELEM2 wiring/params pending at report
time), RF coexistence on the airframe (test in docs\MISSION_PLANNER.md), flight test.

## 7. Hard-won debugging knowledge (do not relearn the hard way)

- `+NETOPEN: 1` failures after changing APN: the modem auto-attached with a stale context
  at power-on; fix is AT+CGATT=0 then =1 (patched into the firmware retry path).
- SIM inserted while powered reads "SIM not inserted" until a modem reboot (AT+CFUN=1,1).
- SIM7600 survives USB power at idle and dies at first TX burst — always the BEC.
- 500 mA brownouts look like random modem reboots at registration, not like a power issue.
- pinggy/serveo free SSH tunnels: dead ends for unattended TCP (password prompt / TCP
  restricted). bore.pub works headless; address is random per restart.
- Windows `!` commands in Claude Code: backslash paths get eaten — use forward slashes.
- ArduPilot 3.5: SRx groups bind by MAVLink-port discovery order, NOT serial number.

## 8. Security / operational notes

- The relay's drone port requires the auth line `HEXA4G-KEY <token>` (token `hexa4g` —
  change it in BOTH `server\relay.py` (AUTH_TOKEN) and the ESP32 (`set token ...`,
  `save`) if the tunnel address becomes public knowledge).
- Tunnel/port/firewall actions must be run by the human (Claude's shell is policy-blocked
  for those) — the `!`-prefix one-liners in §5 are the handoff.
- bore.pub is a community server: fine for bench/dev, not guaranteed for daily ops.
  PERMANENT options (pick one soon): playit.gg free tier (persistent address, needs the
  user's Google login to claim) or a ~$5/mo VPS in Mumbai/Singapore (fixed IP forever,
  relay can run on the VPS itself — see docs\SETUP.md).
- Anti-goals: never joystick-fly over this link (RC stays primary); props off for all
  bench work.

## 9. File map (snapshot in Hexa4G-snapshot\, live copy in C:\Users\ACER\Hexa4G)

```
firmware\hexa4g_bridge\   ESP32 bridge: hexa4g_bridge.ino, sim7600.cpp/.h, config.h
server\relay.py           Relay: drone 5701 / MP 5760 / dashboard 8080, one file
server\www\               Dashboard (dark GCS theme, Leaflet map, HUD, dual-GPS panel)
tools\                    fake_drone, fake_esp32, test_e2e, modem_check, modem_data_test,
                          modem_apn_debug, modem_dial_relay, esp32_cli, upnp_forward,
                          start_tunnel_bore.ps1, bore.exe
docs\                     WIRING.md, SETUP.md, MISSION_PLANNER.md, AT_REFERENCE.md
```

Build/flash (reference): bundled arduino-cli, FQBN
`esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=cdc`, port COM27.
