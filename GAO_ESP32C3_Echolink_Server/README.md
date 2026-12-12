# GAO_ESP32C3_Echolink_Server

An EchoLink repeater / link server (not a client) on an ESP32-C3 Super Mini, joined to a Baofeng UV-5R through its
Kenwood 2-pin K plug. One connection at a time, in or out, to a station or a conference. PTT is hardware, the squelch is
a VOX on the radio audio (the UV-5R has no carrier-detect pin; the level is the peak of a 20 ms frame, the same number as the RX meter) or an optional COS pin. No DTMF, no CTCSS. It is set up and
controlled from a web page on your phone. A MONITOR button on that page plays the live audio of the link (both
directions) on the phone.

The write-up with schematic, calculations, parts list and board picture is `echolink.html` on the site.

## Pins (ESP32-C3 Super Mini)
| GPIO | Function | Notes |
|------|----------|-------|
| 1 | Radio speaker to ADC | ADC1_CH1, DMA at 32 kHz averaged to 8 kHz, 1.65 V bias from 2 x 10k, audio divided by 3 |
| 5 | PWM to radio mic | 9-bit at 78.125 kHz; 47k / 1k divider, 47 nF low-pass, 1 uF coupling |
| 6 | PTT | 1k to the base of an NPN (BC547 / 2N3904), 10k base pull-down, collector = radio PTT |
| 7 | COS (optional) | internal pull-up, active-low. Only used when Squelch source = COS pin |
| 8 | LED | on-board, active-low (strapping pin, keep free) |
| 2, 9 | - | strapping pins, keep free |

## Radio (Kenwood K plug; check with a multimeter first)
3.5 mm tip = speaker, 3.5 mm sleeve = ground, 2.5 mm tip = mic, 2.5 mm sleeve = PTT (pull to ground), 2.5 mm ring not used.

## Flashing
`GAO_ESP32C3_Echolink_Server.bin` is one merged image. Write it at address 0x0, for example with the Spacehuhn
ESP Web Tool (esptool.spacehuhn.com): Connect, Erase, add the file at 0x0, Program. Erase also clears the saved settings.

## Building from source
`build.ps1` (arduino-cli) installs the ESP32 core, ESP Async WebServer, Async TCP, ArduinoJson and the GSM codec `libgsm`
from https://github.com/pschatzmann/codec-gsm (it removes that repository's `toast*` command-line sources, which do not
build on an ESP32). Board `esp32:esp32:esp32c3`, `CDCOnBoot=cdc`, `PartitionScheme=no_ota`.

## First start
Join the WiFi `ELSERVER-SETUP` (password `echolink73`), open `http://192.168.4.1`, log in with the password `echolink` (login page; scripts may also use HTTP Basic admin / echolink), tap the gear
and enter your WiFi, your callsign (`CALL-R` or `CALL-L`) and your EchoLink password. Save & reboot. For five minutes after
you change the WiFi the setup network stays up next to your WiFi, and the main page shows the address of the server.
Afterwards `http://gao-echolink.local/`. Change both default passwords.

LED: fast flash = no WiFi, double blink = WiFi up but the EchoLink login is not accepted, 1 Hz = online, solid = linked.

## Live audio monitor
Tap MONITOR on the main page to hear the link on the phone: the radio audio as it goes to EchoLink mixed with the
EchoLink audio as it goes to the radio. 8 kHz G.711 mu-law over the WebSocket `ws://<server>/mon` (same login as the
page), 40 ms per message, about 66 kbit/s, at most two listeners. The sender task runs below all audio and network tasks
and keeps at most 160 ms queued per phone (`WS_MAX_QUEUED_MESSAGES=4` in `build_opt.h`), so a slow phone only loses
monitor audio. Nothing is sent while no phone listens; WiFi power saving is off while one does.

## Source map
| File | Role |
|------|------|
| `GAO_ESP32C3_Echolink_Server.ino` | setup, WiFi supervision (power, sleep, setup window, mDNS), LED |
| `audio_io.cpp/.h`, `dsp.h` | ADC DMA (4x oversampled, stall watchdog), band-pass, noise gate, VOX, GSM encode, 8 kHz PWM playout with an adaptive 120-240 ms jitter buffer, audio health counters |
| `echolink.cpp/.h` | directory login, streamed station list and look-up, RTCP and RTP, packet-loss concealment, QSO state machine |
| `gsm_codec.cpp/.h` | libgsm wrapper |
| `repeater_fsm.cpp/.h` | PTT, time-out timer, hang, lockout, ping-pong protection |
| `settings.cpp/.h`, `shared.h`, `node_config.h` | saved settings, shared state, pins and constants |
| `webui.cpp/.h` | control page (with the MONITOR player), one-screen settings page, JSON API |
| `monitor.cpp/.h` | live audio monitor: mu-law encoder and WebSocket sender task |
| `tools/` | scripts and sources for the schematic, the board picture, the phone images and the web page |

## Status
Alpha.
