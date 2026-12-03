import board
import pwmio
import digitalio
import time
import wifi
import socketpool
import os
import gc
from adafruit_httpserver import Server, Request, Response, POST

# --- 1. SETTINGS & CONSTANTS ---
# Load values from settings.toml (Standard practice for security/config)
CALL_SIGN = os.getenv("CALL_SIGN", "NOCALL")
WPM       = int(os.getenv("CW_WPM", 5))
MESSAGE    = os.getenv("CW_MSG", CALL_SIGN)

# HARDWARE CALIBRATION:
# ESP32-C3 crystals can be slightly "fast" or "slow".
RF_FREQUENCY_KHZ = 7022

# CW TIMING (Standard PARIS speed formula):
# One "Dot" duration (in seconds) = 1.2 / WPM.
# 5 WPM = 0.24s dot duration.
DOT_LENGTH = 1.2 / WPM

# --- 2. GLOBAL STATE ---
# Stores the current operational status of the device
app_state = {
    "is_transmitting": False, # Is the beacon engine active?
    "rf_on": False,           # Current state of the carrier (Key Down/Up)
    "last_rf_state": False    # Used to detect changes and reduce CPU load
}

# Tracks the progress of the Morse code sequence
morse_tracker = {
    "sequences": [],     # List of dots/dashes for each character
    "char_idx": 0,       # Which character of the message are we on?
    "sym_idx": 0,        # Which symbol (dot/dash) of the character?
    "next_event": 0,     # When should the next state change happen?
    "mode": "IDLE"       # Current mode: IDLE, SENDING, or GAP
}

# --- 3. HARDWARE INITIALIZATION ---
# Setup RF Output on GPIO Pin 4 (Pulse Width Modulation)
# We use 50% duty cycle (32768) to create a carrier wave.
rf_output = pwmio.PWMOut(
    board.IO4, 
    frequency=int(RF_FREQUENCY_KHZ * 1000), 
    duty_cycle=0, 
    variable_frequency=True
)

# Setup Indicator LED on GPIO Pin 8
# Inverted Logic: Pulling pin LOW turns the LED ON.
status_led = digitalio.DigitalInOut(board.IO8)
status_led.direction = digitalio.Direction.OUTPUT
status_led.value = True # Start with LED OFF

# International Morse Code Dictionary
MORSE_MAP = {
    'A':'.-','B':'-...','C':'-.-.','D':'-..','E':'.','F':'..-.','G':'--.','H':'....',
    'I':'..','J':'.---','K':'-.-','L':'.-..','M':'--','N':'-.','O':'---','P':'.--.',
    'Q':'--.-','R':'.-.','S':'...','T':'-','U':'..-','V':'...-','W':'.--','X':'-..-',
    'Y':'-.--','Z':'--..','1':'.----','2':'..---','3':'...--','4':'....-','5':'.....',
    '6':'-....','7':'--...','8':'---..','9':'----.','0':'-----',' ':'/','/':'/'
}

# --- 4. BEACON ENGINE LOGIC ---
def process_cw_engine():
    """Handles the timing and symbol generation for Morse code."""
    global morse_tracker
    now = time.monotonic()

    # If beacon is turned off via UI, reset and silence hardware
    if not app_state["is_transmitting"]:
        app_state["rf_on"] = False
        morse_tracker["mode"] = "IDLE"
        return

    # Wait until it is time for the next dot, dash, or gap
    if now < morse_tracker["next_event"]:
        return

    # Mode: IDLE - Initialize the message sequence
    if morse_tracker["mode"] == "IDLE":
        morse_tracker["sequences"] = [MORSE_MAP.get(c, "") for c in MESSAGE.upper()]
        morse_tracker["char_idx"] = 0
        morse_tracker["sym_idx"] = 0
        morse_tracker["mode"] = "SENDING"

    # Mode: SENDING - Handling the dots and dashes
    if morse_tracker["mode"] == "SENDING":
        if morse_tracker["char_idx"] < len(morse_tracker["sequences"]):
            symbols = morse_tracker["sequences"][morse_tracker["char_idx"]]
            
            # Handle Word Space (the '/' character)
            if symbols == "/":
                app_state["rf_on"] = False
                morse_tracker["char_idx"] += 1
                morse_tracker["next_event"] = now + (DOT_LENGTH * 7) # Standard word gap
                return

            if morse_tracker["sym_idx"] < len(symbols):
                app_state["rf_on"] = True # Key Down
                # Standard CW Weighting: Dash is 3x longer than Dot
                duration = DOT_LENGTH if symbols[morse_tracker["sym_idx"]] == "." else (DOT_LENGTH * 3)
                morse_tracker["next_event"] = now + duration
                morse_tracker["mode"] = "GAP"
            else:
                # End of a letter: Pause for 3 units total
                app_state["rf_on"] = False
                morse_tracker["char_idx"] += 1
                morse_tracker["sym_idx"] = 0
                morse_tracker["next_event"] = now + (DOT_LENGTH * 3)
        else:
            # End of full message: Wait 5 seconds before repeating
            app_state["rf_on"] = False
            morse_tracker["mode"] = "IDLE"
            morse_tracker["next_event"] = now + 5.0

    # Mode: GAP - The brief silence between dots and dashes within a letter
    elif morse_tracker["mode"] == "GAP":
        app_state["rf_on"] = False # Key Up
        morse_tracker["sym_idx"] += 1
        morse_tracker["next_event"] = now + DOT_LENGTH
        morse_tracker["mode"] = "SENDING"

# --- 5. WEB SERVER ---
# Create an Access Point (Hotspot) for the user to connect to
wifi.radio.start_ap("GAO_40m_CW_Beacon", "admin123")
server = Server(socketpool.SocketPool(wifi.radio))

@server.route("/", [POST, "GET"])
def handle_http_request(request: Request):
    """Generates the Web UI and handles Button Clicks."""
    if request.method == POST:
        if request.form_data.get("a") == "t": 
            app_state["is_transmitting"] = not app_state["is_transmitting"]

    # UI Theme Variables
    is_tx = app_state["is_transmitting"]
    header_color = "#2563eb" if is_tx else "#94a3b8"
    button_label = "STOP BEACON" if is_tx else "START BEACON"
    button_style = "background:#ef4444;" if is_tx else "background:#2563eb;"

    html = f"""<html><head><meta name="viewport" content="width=device-width,initial-scale=1">
    <style>
        body{{font-family:sans-serif; background:#f0f2f5; display:flex; justify-content:center; padding:20px}}
        .card{{background:#fff; width:320px; border-radius:15px; box-shadow:0 5px 15px rgba(0,0,0,0.1); text-align:center; overflow:hidden}}
        .hdr{{padding:12px; color:#fff; font-weight:bold; background:{header_color}}}
        .body-p{{padding:25px}}
        .msg-box{{background:#f8fafc; border:1px solid #e2e8f0; padding:15px; border-radius:8px; font-family:monospace; color:#1e293b; font-size:1.1em; margin-bottom:20px; word-break:break-all; line-height:1.4}}
        .btn{{width:100%; padding:18px; border:none; font-weight:bold; border-radius:10px; cursor:pointer; color:white; font-size:1em; {button_style}}}
    </style></head><body><div class="card"><div class="hdr">40m CW Beacon</div><div class="body-p">
    <form method="POST">
        <div style="font-size:1.4em; font-weight:bold; margin-bottom:15px">{CALL_SIGN} @ {WPM} WPM</div>
        <div class="msg-box">{MESSAGE}</div>
        <input type="hidden" name="a" value="t">
        <button type="submit" class="btn">{button_label}</button>
    </form>
    </div></div></body></html>"""
    return Response(request, html, content_type="text/html")

# --- 6. EXECUTION LOOP ---
server.start(str(wifi.radio.ipv4_address_ap))

while True:
    # 1. Check for web requests
    server.poll()
    
    # 2. Update Morse timing engine
    process_cw_engine()
    
    # 3. Synchronize Hardware (Only if state changed to save power/CPU)
    if app_state["rf_on"] != app_state["last_rf_state"]:
        # Key the RF Carrier
        rf_output.duty_cycle = 32768 if app_state["rf_on"] else 0
        
        # Sync Inverted LED: value False = LED ON
        status_led.value = not app_state["rf_on"]
        
        app_state["last_rf_state"] = app_state["rf_on"]
    
    # 4. Give the background Wi-Fi tasks a moment to breathe
    time.sleep(0.01)
    
    # 5. Occasional memory cleanup for stability
    if int(time.monotonic()) % 60 == 0:
        gc.collect()