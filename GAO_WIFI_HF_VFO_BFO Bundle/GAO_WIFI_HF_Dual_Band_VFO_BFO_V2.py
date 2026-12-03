import board
import busio
import adafruit_si5351
import wifi
import socketpool
import gc
import supervisor
import time
import os
import digitalio
from adafruit_httpserver import Server, Request, Response, GET

# ==========================================
# --- RADIO CONFIGURATION (From .env) ---
# ==========================================
# Calibration for the Si5351 Crystal (Parts Per Billion)
CAL_PPB = os.getenv("SI_CAL_PPB", 0)
# The Intermediate Frequency of your radio hardware
IF_FREQ = os.getenv("IF_FREQ", 10000000)
# Specific BFO positions for different sidebands
BFO_USB_POS = os.getenv("BFO_USB_POS", 10001500)
BFO_LSB_POS = os.getenv("BFO_LSB_POS", 9998500)
# Physical crystal on the Si5351 board (usually 25MHz)
XTAL_FREQ = 25_000_000

# Global state: Starting at 7.000 MHz LSB
current_frequency = 7_000_000
current_mode = "LSB"

# ==========================================
# --- HARDWARE SETUP ---
# ==========================================
# Initialize I2C communication and the Si5351 Clock Generator
i2c_bus = busio.I2C(board.SCL, board.SDA)
si5351 = adafruit_si5351.SI5351(i2c_bus)

# PTT (Push To Talk) Pin: LOW means the radio is Transmitting (TX)
ptt_input = digitalio.DigitalInOut(board.IO7)
ptt_input.direction = digitalio.Direction.INPUT
ptt_input.pull = digitalio.Pull.UP

# Low Pass Filter Relay: Swaps filters between 40m and 20m bands
band_relay = digitalio.DigitalInOut(board.IO10)
band_relay.direction = digitalio.Direction.OUTPUT

def update_hardware():
    """Calculates and sets the correct frequencies on the Si5351 chip."""
    global si5351
    
    # Safety: Do not change frequencies while Transmitting
    if not ptt_input.value: 
        return 
    
    # Band Switching Logic
    is_40m_band = current_frequency < 10_000_000
    band_relay.value = not is_40m_band # True (High) for 20m, False (Low) for 40m
    
    # Superheterodyne Frequency Calculation
    if is_40m_band:
        # 40m uses High-Side Injection
        vfo_freq = float(current_frequency + IF_FREQ)
        # Flip BFO logic for high-side injection
        if current_mode == "USB":
            bfo_freq = float(BFO_LSB_POS)
        else:
            bfo_freq = float(BFO_USB_POS)
    else:
        # 20m uses Low-Side Injection
        vfo_freq = float(current_frequency - IF_FREQ)
        if current_mode == "USB":
            bfo_freq = float(BFO_USB_POS)
        else:
            bfo_freq = float(BFO_LSB_POS)
    
    try:
        # Apply crystal calibration
        calibrated_xtal = XTAL_FREQ * (1 + CAL_PPB / 1_000_000_000)
        
        # Configure Internal PLL (aiming for approx 900MHz internal clock)
        multiplier = 900_000_000 // int(calibrated_xtal)
        si5351.pll_a.configure_integer(int(multiplier))
        pll_clock = calibrated_xtal * multiplier
        
        # Calculate divisors for VFO (Clock 0) and BFO (Clock 1)
        vfo_divider = pll_clock / vfo_freq
        bfo_divider = pll_clock / bfo_freq
        
        # Apply fractional frequencies for high precision
        si5351.clock_0.configure_fractional(si5351.pll_a, int(vfo_divider), int((vfo_divider % 1) * 1_000_000), 1_000_000)
        si5351.clock_1.configure_fractional(si5351.pll_a, int(bfo_divider), int((bfo_divider % 1) * 1_000_000), 1_000_000)
        
        si5351.reset_plls()
        si5351.outputs_enabled = True
    except Exception as e:
        print("Hardware Error:", e)

# ==========================================
# --- WEB INTERFACE (HTML/JS) ---
# ==========================================
# This is the GUI that appears on your phone/computer
HTML_UI = b"""<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
    :root{--bg:#f4f7f6;--card:#fff;--primary:#2563eb;--tx-red:#dc2626;--display:#0f172a;--neon:#38bdf8}
    body{font-family:sans-serif;background:var(--bg);margin:0;display:flex;justify-content:center;padding-top:20px}
    .container{background:var(--card);padding:20px;border-radius:20px;width:300px;text-align:center;box-shadow:0 4px 6px -1px rgba(0,0,0,0.1)}
    .freq-display{background:var(--display);color:var(--neon);font-family:monospace;font-size:2.4em;padding:12px;border-radius:10px;margin-bottom:10px}
    .tx-active{color:var(--tx-red) !important}
    button{flex:1;border:none;border-radius:10px;padding:14px;font-weight:600;cursor:pointer;background:#f1f5f9}
    button:disabled{opacity:0.5;cursor:not-allowed}
    .blue-btn,.active{background:var(--primary) !important;color:#fff !important}
    .grid{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:10px}
    select{width:100%;padding:12px;border-radius:10px;margin-bottom:10px;border:1px solid #ddd}
</style>
<script>
    let freq=7000000, mode='LSB', isTransmitting=false, isBusy=false;
    
    async function updateRadio(action, value){
        if(isBusy || isTransmitting) return;
        isBusy = true;
        
        let step = parseInt(document.getElementById('step-select').value);
        let oldFreq = freq;
        
        if(action=='u') freq += step;
        else if(action=='d') freq -= step;
        else if(action=='f') freq = value;
        else if(action=='m') mode = value;

        // Band edge limiting (40m: 7.0-7.3MHz | 20m: 14.0-14.35MHz)
        if(action=='u' || action=='d'){
            if(oldFreq <= 7300000) freq = Math.max(7000000, Math.min(7300000, freq));
            else freq = Math.max(14000000, Math.min(14350000, freq));
        }

        document.getElementById('display').innerText = (freq/1000000).toFixed(6);
        
        // Update UI Button Styles
        document.querySelectorAll('.btn').forEach(b => {
            let label = b.innerText;
            if(label === mode) b.classList.add('active');
            else if (label === 'USB' || label === 'LSB') b.classList.remove('active');
            
            if(label === '40m') b.classList.toggle('active', freq < 10000000);
            if(label === '20m') b.classList.toggle('active', freq > 10000000);
        });

        try { await fetch(`/api?f=${freq}&m=${mode}`); } 
        finally { isBusy = false; }
    }

    // Background task to check if the Physical PTT button is pressed
    setInterval(async () => {
        if(isBusy) return;
        try {
            let r = await fetch('/status');
            let data = await r.json();
            if(data.tx != isTransmitting){
                isTransmitting = data.tx;
                document.getElementById('display').classList.toggle('tx-active', isTransmitting);
                document.querySelectorAll('button, select').forEach(el => el.disabled = isTransmitting);
            }
        } catch(e){}
    }, 400);
</script>
</head>
<body>
    <div class="container">
        <div class="freq-display" id="display">7.000000</div>
        <select id="step-select">
            <option value="10">10 Hz</option>
            <option value="1000" selected>1 kHz</option>
            <option value="10000">10 kHz</option>
            <option value="100000">100 kHz</option>
        </select>
        <div class="grid">
            <button class="blue-btn" onclick="updateRadio('u')">UP</button>
            <button class="blue-btn" onclick="updateRadio('d')">DOWN</button>
        </div>
        <div class="grid">
            <button class="btn active" onclick="updateRadio('f',7000000)">40m</button>
            <button class="btn" onclick="updateRadio('f',14000000)">20m</button>
        </div>
        <div class="grid">
            <button class="btn" onclick="updateRadio('m','USB')">USB</button>
            <button class="btn active" onclick="updateRadio('m','LSB')">LSB</button>
        </div>
    </div>
</body></html>"""

# ==========================================
# --- NETWORKING & SERVER ---
# ==========================================
# Start the ESP32-C3 as a Wi-Fi Access Point
wifi.radio.start_ap(os.getenv("WIFI_SSID"), os.getenv("WIFI_PASSWORD"))
http_server = Server(socketpool.SocketPool(wifi.radio))

@http_server.route("/api")
def api_handler(request: Request):
    """Handles frequency and mode changes from the Web UI."""
    global current_frequency, current_mode
    if not ptt_input.value: 
        return Response(request, "Hardware Locked for TX")
    
    new_f = request.query_params.get("f")
    new_m = request.query_params.get("m")
    
    if new_f: current_frequency = int(float(new_f))
    if new_m: current_mode = new_m
    
    update_hardware()
    return Response(request, "OK", headers={"Connection": "close"})

@http_server.route("/status")
def status_handler(request: Request):
    """Tells the Web UI if the radio is currently transmitting."""
    tx_status = "true" if not ptt_input.value else "false"
    return Response(request, '{"tx":%s}' % tx_status, content_type="application/json", headers={"Connection": "close"})

@http_server.route("/")
def main_page_handler(request: Request):
    """Serves the main GUI."""
    gc.collect() # Free up memory before sending large HTML
    return Response(request, HTML_UI, content_type="text/html", headers={"Connection": "close"})

# Initialize hardware and start the server
update_hardware()
http_server.start(str(wifi.radio.ipv4_address_ap))
print("VFO Server Started at:", wifi.radio.ipv4_address_ap)

# ==========================================
# --- MAIN LOOP ---
# ==========================================
while True:
    try:
        http_server.poll() # Listen for web requests
        time.sleep(0.01)   # Short sleep to prevent CPU overheating
        
        # Automatic Memory Management
        if gc.mem_free() < 15000: 
            gc.collect()
            
    except Exception as error:
        # If anything crashes, the supervisor will restart the code automatically
        print("Error encountered:", error)
        supervisor.reload()