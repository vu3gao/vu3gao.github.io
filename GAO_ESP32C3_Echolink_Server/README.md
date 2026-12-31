# GAO_ESP32C3_Echolink_Server

An EchoLink repeater / link server (not a client) on an ESP32-C3 Super Mini, joined to a Baofeng UV-5R through its
Kenwood 2-pin K plug. One connection at a time, in or out, to a station or a conference. PTT is hardware, the squelch is
a VOX on the radio audio (the UV-5R has no carrier-detect pin; the level is the peak of a 20 ms frame, the same number as the RX meter) or an optional COS pin. Because the UV-5R mutes its speaker while its own squelch is closed, this VOX only ever hears audio after the radio squelch has opened, so it behaves like a carrier-detect. DTMF commands from the radio are decoded (see below); there is no CTCSS decoding in the server (use the UV-5R's own RX CTCSS if the channel needs tone squelch). It is set up and
controlled from a web page on your phone. A MONITOR button on that page plays the live audio of the link (both
directions) on the phone.

The write-up with schematic, calculations, parts list and board picture is `echolink.html` on the site. The firmware is distributed as the ready-to-flash `.bin` only.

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

## RF CW station identification
The server identifies itself in Morse code on the radio channel. It needs no setting.
- Callsign: taken from the EchoLink callsign in the settings, without the `-L` / `-R` suffix (`VU2XXX-L` is sent as `VU2XXX`).
- Sent at 15 WPM on a 750 Hz tone, on the local RF channel only. It is never sent to EchoLink, so connected stations and conferences do not hear it.
- While EchoLink audio is being transmitted, an ID is sent at most every 15 minutes, in the first 3 second pause after the transmission.
- One final ID is sent 15 minutes after the last transmission of a session, then the server stays silent: no beacons while it is not used, also not when linked to a quiet conference.
- If the radio channel is busy, or EchoLink audio arrives while the ID is starting, the ID waits (or is stopped) and is sent later. The web page shows `CW ID` while it is on the air.

## Spoken status prompts (local radio only)
The server says a few fixed words on the radio channel, so a UV-5R user with no screen knows what happened. The words follow the
"signals" of EchoLink's own Sysop mode and say what happened, never a callsign.

| Event | Spoken |
|-------|--------|
| a station connects (called or calling) | "Connected" |
| the link ends | "Disconnected" |
| the other station refused (busy, or not accepting calls) | "Not available" |
| no answer within 15 s | "Timeout" |
| the station is not in the EchoLink directory | "Not found" |
| the directory login came up (and again after a "Link down") | "Link ready" |
| the directory login has been gone for 15 s | "Link down" |

- **Local RF only.** The prompts go to the radio's microphone input and are never sent to EchoLink, so connected stations and conferences do not hear them.
- **Polite.** A prompt waits until the radio squelch and the network audio have been quiet for 0.8 s, and is dropped if it could not be sent within 8 s. Network audio that arrives while a prompt is on the air stops it at once. At most 8 prompts in any minute, and a 10 s dropout of the directory login says nothing.
- **Callsign needed.** Nothing is said until a callsign is set, because the CW ID must be able to follow. A prompt counts as a transmission: the CW ID is sent after it (15 minute rule, see above).
- **Setting.** Settings > ECHOLINK > "Voice prompts on the radio" (on by default). The level has the same peak as the CW ID tone and follows TX gain.
- **The voice.** Synthetic speech, made once on the PC with Piper (`en_US-ljspeech-medium`, trained on the public domain LJ Speech recordings) by `tools/gen_voice_prompts.py`. Nothing runs on the ESP32 except a G.711 decoder: the seven clips (about 39 KB, 0.6 to 0.8 s each) sit in flash as `voice_clips.h`. No cloud, no AI on the chip.
## DTMF control from the radio
The keypad of the UV-5R (or any radio on the channel) controls the link with the digit strings of SvxLink's EchoLink module,
each ending in `#`. As in SvxLink, `2#` first activates the module; the other commands only work while it is active
(60 s idle timeout, kept alive while a station is connected).

| Send | What happens | Reply (spoken, see above) |
|------|--------------|---------------------------|
| `2#` | EchoLink on, and the default station is dialled if nothing is connected (inside the module: dial it again, or the status if connected) | "Link ready", then the result of the call |
| `1#` | status | "Connected", "Disconnected" or "Link down" |
| `4#` | reconnect the station that was disconnected last | the result of the call |
| `#` | disconnect; a second `#` (nothing connected) leaves the module | "Disconnected" |

Everything else is ignored, in silence. Press PTT, wait half a second, then send the digits.

- **Foolproof decoding.** An integer Goertzel decoder looks for exactly one low and one high DTMF tone, which must carry at least 70 % of the energy of the 25.6 ms block, beat their neighbours by 9 dB and have a twist between -10 and +6 dB. A digit needs about 46 ms of stable tone, and the tone must be above the VOX level.
- **Only when it makes sense.** Nothing is decoded while the radio squelch is closed or while the server transmits (so DTMF sent over the Internet cannot command the node), the digits of one command must follow within 3 s, at most 8 digits, and the same command within a second counts once.
- **Muted towards EchoLink.** The tones are removed from the audio sent to the link, as EchoLink's Sysop "Auto Mute" does. About 40 ms of the first digit may still get through; with "Tail trim" at 0 the digits are not muted at all.
- **Setting.** Settings > ECHOLINK > "DTMF control from the radio" (on by default). There is no PIN: anyone on the channel with a DTMF keypad can use these four commands, as on any SvxLink repeater.
- **Serial log.** `voice prompt N` and `dtmf: ...` lines show what was said and which command was understood (logged from the main loop, never from the state-machine task). The 5 s status line ends with `dtmf-us`, the slowest decode of one 20 ms frame in that time.
- **Tested** on the PC with the real `dtmf.cpp`: 12 symbols at three levels, three twists and three noise levels, 50 to 200 ms long (all found, none wrong); 176 minutes of synthetic speech (7 minutes of Piper speech at three pitches, several levels, with noise) gave no digit and one near miss. Not yet tried with a real radio: the UV-5R's DTMF level and timing may need the thresholds adjusted.
## Quick connect
Right after the directory login the server looks up the default target and `*ECHOTEST*` once and keeps their addresses, so
connecting to them takes under a second instead of the 10-20 s a full directory search needs. `*ECHOTEST*` itself records
nothing for about the first 10 s after a connect: wait about 15 s after LINKED before sending the test tone.

## Behind CGNAT or a phone hotspot: EchoLink proxy (optional)
EchoLink audio travels as UDP on ports 5198 and 5199, and other stations must be able to reach the server on those ports.
On a phone hotspot, most mobile data networks (carrier-grade NAT, CGNAT), hotel and office WiFi that is not possible: the
directory login still works and the server shows ONLINE, but `*ECHOTEST*` stays silent and nobody can call in.

An EchoLink proxy solves that. It runs on a machine that has a public internet address, for example a small rented
virtual server, or a home PC behind a router with the port forwarded. Compatible proxies are the open-source OpenELP and the
official EchoLink Proxy. With the proxy switched on, the server opens one outbound TCP connection to it (default port 8100)
and sends the directory login and all EchoLink audio through that connection. Other stations then talk to the proxy's public
address, so the server works from any network that allows an outbound connection, and nothing has to be forwarded where the
server is.

- Settings page, group **ECHOLINK PROXY**: proxy host or IP, port, password, and **Use EchoLink proxy**. Off by default.
- The proxy logs in with the EchoLink callsign from the settings (for example `VU3GAO-L`); that callsign must be allowed on the proxy.
  A proxy serves one node at a time.
- The top bar of the main page shows `PROXY UP`, `PROXY ...` (connecting) or `PROXY ERR`; on a PC, hold the mouse over it for the
  reason (for example a wrong proxy password or a callsign the proxy does not allow).
- Through a proxy the audio shares one TCP connection, so a lost packet delays the audio for a moment instead of dropping it.
  The jitter buffer starts at 200 ms and grows up to 800 ms on an uneven link (direct: 120-240 ms), and PTT stays keyed while
  buffered audio is still playing.
- Looking up a station or checking an incoming caller through a standard proxy reads the full EchoLink station list through
  the same connection, which is only done while no QSO is running and takes 10-30 s.
- If the proxy connection drops, the server reconnects by itself and logs in to the directory again as soon as it is back. If it
  cannot reach the proxy for 5 minutes while WiFi is up, it restarts (PTT off first).
- The proxy password is stored on the server only and never shown on the web pages; the login sends only an MD5 hash of it
  (with a one-time challenge from the proxy), never the password itself.

## Flashing
`GAO_ESP32C3_Echolink_Server.bin` is one merged image. Write it at address 0x0, for example with the Spacehuhn
ESP Web Tool (esptool.spacehuhn.com): Connect, Erase, add the file at 0x0, Program. Erase also clears the saved settings.

Serial log: open the USB port at 115200 baud to see the boot line (reset reason, callsign, WiFi, whether the EchoLink password is set),
WiFi events, the proxy state and a status line every 5 s. Nothing is printed while no terminal has the port open.

Setup network while your WiFi cannot be joined (wrong password, out of range, 5 GHz only): while a phone is on `ELSERVER-SETUP`
the server stops its continuous reconnect scans (they make the setup page very slow) and tries your WiFi once every 30 s; the
main page then says why it failed ("wrong password", "network not found"). Normal auto-reconnect resumes when the phone leaves.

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
| Voice prompts on the radio | on | spoken status words on the radio only (see below); nothing is said until a callsign is set |
| DTMF control from the radio | on | the SvxLink EchoLink commands from the radio keypad (see below) |
| Use EchoLink proxy | off | turn it on only on a network that blocks incoming UDP 5198/5199 (see above) |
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
monitor audio. Nothing is sent while no phone listens. If the server runs short of memory (the proxy connection and the
WiFi driver need it first), the monitor pauses for a moment and resumes by itself.

## Reconnecting
After a link ends, either side may call again right away: a call from the same station is refused only for 5 s after the
disconnect (the same rule SvxLink uses), so late keep-alive packets of the old link are not taken as a new call.

WiFi power saving is off at all times: a sleeping receiver only wakes for the router's beacons, which delays incoming calls
and, through a proxy, every packet of the connection.

## Status
Alpha.
