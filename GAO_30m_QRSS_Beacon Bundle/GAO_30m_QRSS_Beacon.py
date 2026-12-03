import board
import pwmio
import time
import wifi
import socketpool
import os
import gc
from adafruit_httpserver import Server, Request, Response, POST

# --- 1. CONFIGURATION & SETTINGS ---
# Pulling settings from settings.toml or using default values
CALLSIGN = os.getenv("CALL_SIGN", "NOCALL")
raw_frequency = os.getenv("QRSS_FREQ", "10140.0")

try:
    START_FREQ = float(raw_frequency)
except:
    START_FREQ = 10140.0

# "state" tracks the web UI settings: current frequency and if the beacon is ON/OFF
state = {
    "frequency_khz": START_FREQ, 
    "is_active": False
}

# "tx_engine" tracks the internal progress of the Morse code transmission
tx_engine = {
    "message_list": [],      # The callsign converted to dots and dashes
    "char_index": 0,         # Which letter are we currently sending?
    "symbol_index": 0,       # Which dot/dash inside that letter?
    "next_step_time": 0,     # The timestamp for the next action
    "status": "IDLE"         # Current state: IDLE, SENDing, or in a GAP
}

# --- 2. HARDWARE SETUP ---
# Initialize the RF output on Pin IO4 (GPIO4)
# We use PWM (Pulse Width Modulation) to create the radio frequency carrier wave
rf_output = pwmio.PWMOut(
    board.IO4, 
    frequency=int(state["frequency_khz"] * 1000), 
    duty_cycle=0, 
    variable_frequency=True
)

# --- 3. MORSE CODE DICTIONARY ---
MORSE_MAP = {
    'A':'.-','B':'-...','C':'-.-.','D':'-..','E':'.','F':'..-.','G':'--.','H':'....',
    'I':'..','J':'.---','K':'-.-','L':'.-..','M':'--','N':'-.','O':'---','P':'.--.',
    'Q':'--.-','R':'.-.','S':'...','T':'-','U':'..-','V':'...-','W':'.--','X':'-..-',
    'Y':'-.--','Z':'--..','1':'.----','2':'..---','3':'...--','4':'....-','5':'.....',
    '6':'-....','7':'--...','8':'---..','9':'----.','0':'-----'
}

# --- 4. THE BEACON ENGINE ---
# This function handles the timing and frequency shifting for the QRSS signal
def run_beacon_logic():
    global tx_engine
    current_time = time.monotonic()
    
    # SAFETY SHUTDOWN: If the user turned the beacon OFF in the Web UI
    if not state["is_active"]:
        if rf_output.duty_cycle != 0:
            rf_output.duty_cycle = 0 # Turn off the transmitter
            tx_engine["status"] = "IDLE"
            tx_engine["char_index"] = 0
            tx_engine["symbol_index"] = 0
        return
    
    # Timing check: Only proceed if it is time for the next symbol
    if current_time < tx_engine["next_step_time"]:
        return

    base_hz = int(state["frequency_khz"] * 1000)
    
    # STARTING A NEW TRANSMISSION
    if tx_engine["status"] == "IDLE":
        # Convert callsign string into a list of Morse patterns
        tx_engine["message_list"] = [MORSE_MAP.get(char, "") for char in CALLSIGN.upper()]
        tx_engine["char_index"] = 0
        tx_engine["symbol_index"] = 0
        tx_engine["status"] = "SEND"
        rf_output.duty_cycle = 32768 # Turn RF ON (50% duty cycle)

    # SENDING DOTS AND DASHES (FSK Mode)
    if tx_engine["status"] == "SEND":
        if tx_engine["char_index"] < len(tx_engine["message_list"]):
            current_morse_char = tx_engine["message_list"][tx_engine["char_index"]]
            
            if tx_engine["symbol_index"] < len(current_morse_char):
                # Shift frequency UP by 5Hz to signal a Dot or Dash (Frequency Shift Keying)
                rf_output.frequency = base_hz + 5  
                
                # QRSS Timing: 3 seconds for a Dot, 9 seconds for a Dash
                if current_morse_char[tx_engine["symbol_index"]] == ".":
                    tx_engine["next_step_time"] = current_time + 3.0
                else:
                    tx_engine["next_step_time"] = current_time + 9.0
                
                tx_engine["status"] = "GAP" # Move to the silence between symbols
            else:
                # Finished a whole letter, wait 9 seconds before the next letter
                rf_output.frequency = base_hz
                tx_engine["char_index"] += 1
                tx_engine["symbol_index"] = 0
                tx_engine["next_step_time"] = current_time + 9.0 
        else:
            # Finished the whole callsign, wait 30 seconds before repeating
            tx_engine["status"] = "IDLE"
            tx_engine["next_step_time"] = current_time + 30.0

    # THE GAP: Brief silence between dots and dashes
    elif tx_engine["status"] == "GAP":
        rf_output.frequency = base_hz # Shift frequency back down
        tx_engine["symbol_index"] += 1
        tx_engine["next_step_time"] = current_time + 3.0 # 3 second gap
        tx_engine["status"] = "SEND"

# --- 5. WEB SERVER INTERFACE ---
# Create a local Wi-Fi hotspot
wifi.radio.start_ap("GAO_30m_QRSS_Beacon", "admin123")
server = Server(socketpool.SocketPool(wifi.radio))

@server.route("/", [POST, "GET"])
def web_interface(request: Request):
    # If the user clicks a button (sends a POST request)
    if request.method == POST:
        form = request.form_data
        
        # Update the frequency based on the hidden input field
        state["frequency_khz"] = float(form.get("f", state["frequency_khz"]))
        rf_output.frequency = int(state["frequency_khz"] * 1000)
        
        # Toggle Power: if action 'a' equals 't' (toggle)
        if form.get("a") == "t":
            state["is_active"] = not state["is_active"]

    # Dynamic styling colors based on whether we are transmitting or not
    header_color = "#2563eb" if state["is_active"] else "#94a3b8"
    button_color = "#ef4444" if state["is_active"] else "#2563eb"
    status_text = "TRANSMITTING" if state["is_active"] else "IDLE"
    action_text = "STOP BEACON" if state["is_active"] else "START BEACON"
    
    # The HTML page sent to the student's phone/computer
    html_content = f"""<html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<style>
    body{{font-family:sans-serif;background:#f0f2f5;display:flex;justify-content:center;padding:20px}}
    .card{{background:#fff;width:310px;border-radius:15px;box-shadow:0 8px 20px rgba(0,0,0,0.1);overflow:hidden}}
    .header{{padding:12px;color:#fff;text-align:center;font-weight:bold;background:{header_color}}}
    .content{{padding:18px;text-align:center}}
    .freq-box{{background:#f8fafc;padding:12px;border-radius:10px;margin-bottom:15px;border:1px solid #eee}}
    .grid{{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:10px}}
    button{{padding:10px;border-radius:6px;border:1px solid #ccc;background:#fff;font-weight:bold;cursor:pointer}}
    .main-btn{{width:100%;padding:15px;border:none;color:#fff;font-weight:bold;border-radius:6px;background:{button_color};cursor:pointer}}
    .footer{{font-size:0.7em;color:#94a3b8;margin-top:15px;border-top:1px solid #eee;padding-top:10px}}
</style></head>
<body>
    <div class="card">
        <div class="header">{status_text}</div>
        <div class="content">
            <div style="font-size:1.3em;font-weight:bold;margin-bottom:15px">{CALLSIGN}</div>
            <form method="POST">
                <div class="freq-box"><b id="display_freq">{state['frequency_khz']}</b> kHz
                    <div class="grid">
                        <button type="button" onclick="adjust(-0.1)">-100Hz</button>
                        <button type="button" onclick="adjust(0.1)">+100Hz</button>
                    </div>
                </div>
                <input type="hidden" name="f" id="freq_input" value="{state['frequency_khz']}">
                <input type="hidden" name="a" id="action_input" value="save">
                <button type="submit" class="main-btn" onclick="document.getElementById('action_input').value='t'">{action_text}</button>
                <button type="submit" style="background:none;border:none;color:#2563eb;text-decoration:underline;margin-top:10px;cursor:pointer;font-size:0.8em">Apply Frequency Only</button>
            </form>
            <div class="footer">Nitin William (VU3GAO)</div>
        </div>
    </div>
    <script>
        function adjust(delta){{
            let input = document.getElementById('freq_input');
            let val = parseFloat(input.value);
            val = Math.round((val + delta) * 10) / 10;
            if(val >= 10100 && val <= 10150){{
                input.value = val;
                document.getElementById('display_freq').innerText = val;
            }}
        }}
    </script>
</body></html>"""
    return Response(request, html_content, content_type="text/html")

# --- 6. THE MAIN LOOP ---
# Start the server and keep the beacon logic running forever
server.start(str(wifi.radio.ipv4_address_ap))

while True:
    server.poll()        # Look for web requests
    run_beacon_logic()    # Handle Morse code timing
    
    # Garbage collection: Clean up RAM every 60 seconds to prevent crashes
    if int(time.monotonic()) % 60 == 0: 
        gc.collect()