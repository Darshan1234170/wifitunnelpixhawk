# wifitunnelpixhawk

Field record and archived build for the **Pixhawk 4G telemetry tunnel** — a long-range MAVLink link built from an ESP32 bridge, a SIM7600 4G modem and an outbound TCP relay.

> This repository is the historical record. The actively maintained project lives in the [`hexa4g`](https://github.com/Darshan1234170/hexa4g) repository.

## What is here

| Path | Contents |
|---|---|
| `PROJECT_REPORT.md` | Full system description, wiring, Pixhawk parameters, daily runbook, test results and debugging lessons |
| `Hexa4G-snapshot/` | Complete point-in-time copy of firmware, relay server, web dashboard, tools and docs from the day the aircraft first connected over 4G |

## System summary

```text
Pixhawk TELEM2 --UART--> ESP32 bridge --AT/TCP--> SIM7600 --CGNAT--> relay server --> Mission Planner
                                                                          |
                                                                          +--> read-only web dashboard
```

The aircraft dials **out** to a relay you control, so no inbound port forwarding is needed on the carrier network. Mission Planner connects to the relay over local TCP with full bidirectional control, including mission upload; the dashboard only reads telemetry.

## Reference configuration

- ESP32 bridge: COM27 · SIM7600 AT port: COM46
- SIM: Ncell, APN `web`
- Relay ports: `5701` drone dial-in, `5760` GCS, `8080` HTTP dashboard
- Tunnel: `bore.pub` (address changes on restart; re-point the ESP32 with `esp32_cli.py`)

## Using the archive

Start with `PROJECT_REPORT.md` for context and validated settings, then consult `Hexa4G-snapshot/docs/` for the original wiring and bring-up notes. For any new deployment, use the maintained `hexa4g` repository instead.

## Safety

Props off during bench and firmware work. Validate UART voltage levels and modem power before wiring. Always follow local regulations and visual-line-of-sight requirements for flight operations.
