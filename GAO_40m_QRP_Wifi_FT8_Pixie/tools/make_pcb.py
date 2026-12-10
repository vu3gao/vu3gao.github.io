# Builds the FT8 Pixie PCB illustration from the CW Pixie one.
# Both boards use the same Q1, a 2N2219A (TO-39 metal can) in a clip-on star heat sink,
# which is already drawn in the CW illustration.  The FT8 differences are:
#  - Cbp1 becomes 47 nF (marked 473), so the audio reaches 3 kHz
#  - FT8 title and description
# Usage: python tools/make_pcb.py
import io, os
here = os.path.dirname(os.path.abspath(__file__))
prj = os.path.dirname(here); root = os.path.dirname(prj)
src = os.path.join(root, "GAO_40m_QRP_Wifi_Pixie", "GAO_40m_QRP_Wifi_Pixie_pcb.svg")
dst = os.path.join(prj, "GAO_40m_QRP_Wifi_FT8_Pixie_pcb.svg")
t = io.open(src, encoding="utf-8").read()

def rep(o, n):
    global t
    assert t.count(o) == 1, (t.count(o), o[:80]); t = t.replace(o, n)

# ---- Q1 must already be the 2N2219A in its heat sink (CW drawing)
assert ">Q1 2N2219A</text>" in t and "id='hsk'" in t, "CW drawing does not show the 2N2219A + heat sink"

# ---- Cbp1: 100 nF -> 47 nF
rep(">104</text></g><circle cx='126'", ">473</text></g><circle cx='126'")
rep(">Cbp1 100n</text>", ">Cbp1 47n</text>")

# ---- title and description
rep("<text x='400' y='30' class='big' text-anchor='middle'>GAO 40m QRP WiFi PIXIE</text>",
    "<text x='432' y='30' class='big' text-anchor='middle' style='font-size:17px'>GAO 40m QRP WiFi FT8 PIXIE</text>")
rep("aria-label='Artist impression of the GAO 40m QRP WiFi Pixie on a 2 inch square PCB with components placed, Q1 a 2N2219A in a clip-on star heat sink'",
    "aria-label='Artist impression of the GAO 40m QRP WiFi FT8 Pixie on a 2 inch square PCB with components placed, Q1 a 2N2219A in a clip-on star heat sink'")
io.open(dst, "w", encoding="utf-8", newline="\n").write(t)
print("written", dst)
