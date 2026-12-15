# GAO_ESP32C3_Echolink_Server

An EchoLink repeater / link server (not a client) on an ESP32-C3 Super Mini, joined to a Baofeng UV-5R through its
Kenwood 2-pin K plug. One connection at a time, in or out, to a station or a conference. PTT is hardware, the squelch is
a VOX on the radio audio (the UV-5R has no carrier-detect pin; the level is the peak of a 20 ms frame, the same number as the RX meter) or an optional COS pin. Because the UV-5R mutes its speaker while its own squelch is closed, this VOX only ever hears audio after the radio squelch has opened, so it behaves like a carrier-detect. No DTMF, no CTCSS decoding in the server (use the UV-5R's own RX CTCSS if the channel needs tone squelch). It is set up and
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

### UV-5R menu settings
Set these on the radio before using the VOX squelch; each one causes false opens, clipped starts or noise on the link if left on:

| Menu | Set to | Why |
|------|--------|-----|
| Dual watch / TDR | OFF | the radio hops between A and B and opens the squelch on the wrong channel |
| Battery save (SAVE) | OFF | the radio wakes up late and clips the start of every over |
| Beep (BEEP) | OFF | key beeps come out of the speaker line and open the VOX |
| Voice prompts (VOICE) | OFF | the same, spoken |

Also: set the radio squelch (SQL) to about 3-5 (level 0 or 1 passes noise and holds the VOX open until the time-out), use the radio's RX CTCSS if the channel has a tone, and set the volume once and leave it: the VOX level follows the volume knob. Check the live level on the settings page.

## Flashing
`GAO_ESP32C3_Echolink_Server.bin` is one merged image. Write it at address 0x0, for example with the Spacehuhn
ESP Web Tool (esptool.spacehuhn.com): Connect, Erase, add the file at 0x0, Program. Erase also clears the saved settings.

Serial log: open the USB port at 115200 baud to see the boot line (reset reason, callsign, WiFi, whether the EchoLink password is set),
WiFi events, modem sleep on/off and a status line every 5 s. Nothing is printed while no terminal has the port open.

Setup network while your WiFi cannot be joined (wrong password, out of range, 5 GHz only): while a phone is on `ELSERVER-SETUP`
the server stops its continuous reconnect scans (they make the setup page very slow) and tries your WiFi once every 30 s; the
main page then says why it failed ("wrong password", "network not found"). Normal auto-reconnect resumes when the phone leaves.

## Building from source
`build.ps1` (arduino-cli) installs the ESP32 core, ESP Async WebServer, Async TCP, ArduinoJson and the GSM codec `libgsm`
from https://github.com/pschatzmann/codec-gsm (it removes that repository's `toast*` command-line sources, which do not
build on an ESP32). Board `esp32:esp32:esp32c3`, `CDCOnBoot=cdc`, `PartitionScheme=no_ota`.

## First start
1. Join the WiFi `ELSERVER-SETUP` (password `echolink73`) and open `http://192.168.4.1/`. The setup network answers the phones'
   internet checks, so Android and Firefox do not treat it as offline, and any `http://` address typed there lands on the setup page.
2. The **setup wizard** opens (no login on the very first start). Pick your WiFi from the list (2.4 GHz only), type its password
   and tap **CONNECT**. The server joins it while the setup network stays up; the phone may drop off `ELSERVER-SETUP` for a moment.
3. The next screen shows the server's address on your WiFi in big print (for example `http://10.37.192.50/`) with a COPY button.
   **Write it down or take a screenshot**, tap **REBOOT**, switch the phone back to your WiFi and open that address.
   If the WiFi could not be joined the wizard says why (wrong password, not found). For a network that is not on the air yet
   (typically a phone that is itself the hotspot: it switches the hotspot off while it is on `ELSERVER-SETUP`) use **Network not
   on right now? Save it without testing** on the first screen (choose the network or "Other network" and type its name and
   password), or **Save it and wait for it to come on** on the failure screen. The server saves it without rebooting, keeps the
   setup network up and tries the network every 15 s; a phone that stays on `ELSERVER-SETUP` gets the address on the page as soon
   as the server has joined. A phone that leaves it to switch its hotspot on finds `GAOecholink` and its address in the hotspot's
   list of connected devices.
4. On the control page log in with the password `echolink`, tap the gear and enter your callsign (with `-L`) and your EchoLink
   password. Save & reboot. Change both default passwords.

The address can also be found as `GAOecholink` in the router's or hotspot's device list; on a PC, Mac or iPhone
`http://GAOecholink.local/` works too (Android browsers do not support `.local` names). Scripts may use HTTP Basic admin / echolink.
Whenever the saved WiFi cannot be reached the setup network comes back after 20 s, and the wizard (after login) can change it.

### Callsign: use -L
EchoLink identifies a radio link by its callsign suffix. **Enter your callsign with `-L`** (for example `VU3GAO-L`), which marks a simplex link, i.e. a UV-5R on a simplex frequency. Use `-R` only if the radio is tuned to a repeater's frequency pair or connected to it. A node with a -L / -R suffix runs in EchoLink "Sysop" mode, so the base callsign must be validated with EchoLink first. See EchoLink's help page on the modes and suffixes: https://echolink.org/help_ex/modes.htm and the validation page https://www.echolink.org/validation/callsign.jsp . The settings page repeats this hint with the link. If you type a callsign with no suffix the server appends `-R`, so type the `-L` yourself.

### Suggested settings (defaults after a flash / erase)
These are the values the server starts with when no settings are stored:

| Setting | Default | Notes |
|---------|---------|-------|
| Squelch source | VOX | the UV-5R has no COS pin |
| VOX level | 3 % | raise it if the live level on the settings page sits near it with the squelch closed |
| VOX hang | 500 ms | bridges pauses between words; shorter chops one over into several |
| Tail trim | 5 (x 20 ms = 100 ms) | drops the squelch crash at the end of an over; raise to 6 if you still hear it, 0 turns it off |
| TOT | 180 s | stuck-squelch protection |
| RX gain / TX gain | 100 % / 100 % | adjust with the sliders on the main page |
| Wi-Fi power | 9 dBm | lower = cooler SoC, raise only for a weak link |
| Auto-connect default | off | |
| Accept incoming | on | with a blank allow-list every station may connect |
| Web password / setup Wi-Fi password | `echolink` / `echolink73` | change both |
| Callsign / EchoLink password / Wi-Fi | empty | you must enter them; callsign with `-L` |
| Description | `Repeater` | up to 21 characters (the settings page counts down what is left); the directory shows it as `[GAO] <description>` |

The `[GAO]` prefix: EchoLink allows 27 characters for the station description. The server always sends `[GAO] ` in front of
the user's text (like SvxLink nodes carry `[Svx]`), so every GAO server is recognisable, and can be found with FIND, in the
EchoLink directory. The prefix is added at login only; it is not stored and not shown or editable on the web pages, which leaves
21 characters for the user. A description that was saved longer is shortened to 21 characters, and a `[GAO]` (or the older `GAO-`) typed
by the user is removed so it never appears twice.

Fixed in the firmware (not on the settings page): TX hang 300 ms, lockout after PTT 600 ms.

Tail trim: each 20 ms frame is tagged as speech (above the VOX level) or hang (VOX still open, below the level). When the squelch closes the last `Tail trim` speech frames and every waiting hang frame are discarded instead of being sent to EchoLink, so the radio's squelch crash and the hang time do not reach the far end. Pauses inside an over are kept (up to 200 ms each). Anything shorter than the trim is treated as a kerchunk and not sent.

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
