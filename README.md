# module_RDA5807m

Опциональный модуль FM/RDS-приёмника RDA5807M (I2C) и источника времени по RDS для [EspModular-Core](https://github.com/Arcanum753/EspModular-Core).
/ Optional RDA5807M FM/RDS radio receiver (I2C) and RDS time source module for EspModular-Core.

> **Статус: FREEZE (решение 2026-11-19). Разработка заморожена; сейчас не работает.**
> I2C (`0x11`), chip ID `0x5804` и перестройка по каналам работают, но живой скан не находит станций: требуется проверка RF-тракта/антенны. Таблица станций и RDS-время на железе пока не подтверждены. Разморозка — только по отдельному решению.

## Features

- Low-level RDA5807M driver: power, tuning, channel scan, status and RDS blocks A/B/C/D.
- Scans FM range 87.5..108.0 MHz (band 0) with configurable step; keeps up to 12 strongest stations and collects PS names (0A/0B) and time/date (4A).
- Validates RDS 4A (RDSS, BLER, MJD 2020..2100, time, offset) and publishes UTC to `core_sys` as read-only time source `rda5807m` (priority 40).
- `auto`/`off` control: `off` stops scanning and powers down the chip; scan is non-blocking (~20 ms per tick).
- Web page with station table (frequency, RSSI, BLER, stereo, time, name) and scan/mode buttons.
- Default I2C pins: ESP32 SDA=21/SCL=22, ESP8266 SDA=4/SCL=5; fixed direct-access address `0x11` (`0x10` is not used to avoid conflict with VEML7700).
- Antenna is required (50–75 cm wire on ANT or headphone wire on module board); audio output is not used.
- Platforms: ESP8266 and ESP32.
- Environments: `esp32-rda5807m`, `esp8266-rda5807m`.

## Resources (`core_state`)

Namespace `rda5807m`:

| Resource | Type | Description |
|---|---|---|
| `rda5807m.mode` | ENUM (`auto`/`off`), rw | Operating mode |

Functions: `rda5807m.mode` (`->`), `rda5807m.save` (`->`), `rda5807m.save_mode` (`->`).

Telemetry (RSSI, stations, RDS time) is not published on the bus.

## Configuration

`/config_rda5807m.json`:

| Field | Description |
|---|---|
| `mode` | `0` = `auto`, `1` = `off` |
| `sda`, `scl` | I2C pins; `-1` = platform default |
| `minRssi` | Software RSSI threshold (0..127) |
| `band` | `0` 87.5..108, `1` 76..91, `2` 76..108, `3` 65..76 MHz |
| `stepKhz` | Tuning step: 100/50/200/25 kHz |
| `scanIntervalS` | Scheduled scan interval, 300..86400 s |
| `scanOnBoot` | Start scan 5 s after boot |

Scan results are RAM-only and lost after reboot. Saving is performed by the web Save handler or bus functions `rda5807m.save` / `rda5807m.save_mode`.

## Web & Terminal

Web page: `rda5807m.html` (`web/_menu.html`), refreshed every 2 s via `/rda/info`; station table up to 12 rows.

HTTP endpoints:

| Method | Endpoint | Purpose |
|---|---|---|
| GET | `/rda/info` | JSON: mode, scan phase/progress, counters, stations, last sync, source status, I2C error |
| POST | `/rda/scan` | `action=start` / `action=stop` (in `off` mode returns 409) |
| POST | `/rda/save` | `mode=0/1`, optional `minRssi`, `scanIntervalS`, `scanOnBoot`; apply and save |
| GET | `/rda/ver` | Module version |

Terminal: no dedicated commands.

## Installation

1. Clone this repository into `src/module_RDA5807m` (or run `python python/fetch_modules.py --env esp32-rda5807m`).
2. Add `+<module_RDA5807m/>` to the target env `src_filter`.
3. Add `src/module_RDA5807m/module_RDA5807m.ini` to `extra_configs` in `platformio.ini`.
4. Build the env; the module is registered via `[registry]`.

```bash
pio run -e esp32-rda5807m
pio run -e esp8266-rda5807m
```

See [`AGENTS.md`](AGENTS.md) for register details, time-source rules and limitations.

## License / Лицензия

[MIT License](LICENSE) — распространяется в виде **«как есть» (as-is)** без гарантий и ответственности автора. При использовании в производных проектах приветствуется ссылка на репозиторий и автора: **Фарсиев Ш. А. (псевдоним — Самуил Германович Арканум, [Arcanum753](https://github.com/Arcanum753))**.
