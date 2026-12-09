# Builds the FT8 Pixie PCB illustration from the CW Pixie one:
#  - Q1 becomes an SL100 (TO-39 metal can) in a clip-on star heat sink
#  - Cbp1 becomes 47 nF (marked 473)
#  - FT8 title and description
# Usage: python tools/make_pcb.py
import io, math, os
here = os.path.dirname(os.path.abspath(__file__))
prj = os.path.dirname(here); root = os.path.dirname(prj)
src = os.path.join(root, "GAO_40m_QRP_Wifi_Pixie", "GAO_40m_QRP_Wifi_Pixie_pcb.svg")
dst = os.path.join(prj, "GAO_40m_QRP_Wifi_FT8_Pixie_pcb.svg")
t = io.open(src, encoding="utf-8").read()

def rep(o, n):
    global t
    assert t.count(o) == 1, (t.count(o), o[:80]); t = t.replace(o, n)

# ---- Q1: replace the TO-92 body with an SL100 in a star heat sink (same centre, same pads)
a = t.index("<g transform='translate(320,240)'>")
b = t.index("</g>", a) + 4
cx, cy = 320, 238
fins, ro, ri = 18, 26, 18.5
pts = []
for k in range(fins * 2):
    r = ro if k % 2 == 0 else ri
    ang = math.pi * k / fins - math.pi / 2
    pts.append("%.1f,%.1f" % (r * math.cos(ang), r * math.sin(ang)))
star = " ".join(pts)
q1 = ("<g transform='translate(%d,%d)' filter='url(#sh)'>" % (cx, cy) +
      # legs from under the can to the three pads at y = 274
      "<line x1='-10' y1='12' x2='-10' y2='36' stroke='#cfd3d6' stroke-width='2.4'/>"
      "<line x1='0' y1='14' x2='0' y2='36' stroke='#cfd3d6' stroke-width='2.4'/>"
      "<line x1='10' y1='12' x2='10' y2='36' stroke='#cfd3d6' stroke-width='2.4'/>"
      # clip-on star heat sink (black anodised)
      "<polygon points='%s' fill='url(#hsk)' stroke='#000' stroke-width='.8'/>" % star +
      "<circle r='16.5' fill='#1b1c20' stroke='#000' stroke-width='.6'/>"
      # TO-39 metal can with its tab (emitter side)
      "<path d='M 9.6 9.6 L 15.2 15.2 L 12.6 17.8 L 7 12.2 Z' fill='url(#can)' stroke='#555a60' stroke-width='.5'/>"
      "<circle r='13' fill='url(#can)' stroke='#5a5f66' stroke-width='.8'/>"
      "<circle r='10.2' fill='none' stroke='#ffffff' stroke-opacity='.35' stroke-width='1'/>"
      "<ellipse cx='-4' cy='-5' rx='5' ry='3' fill='#fff' opacity='.45'/>"
      "<text y='3' text-anchor='middle' font-size='6.4' font-family='Arial' font-weight='700' fill='#2a2d31'>SL100</text>"
      "</g>")
t = t[:a] + q1 + t[b:]
rep("<text x='316' y='206' class='sl' text-anchor='middle' >Q1 DET/PA</text>",
    "<text x='316' y='206' class='sl' text-anchor='middle' >Q1 SL100</text>")
# move the label above the heat sink
t = t.replace("<text x='316' y='206' class='sl' text-anchor='middle' >Q1 SL100</text>",
              "<text x='320' y='205' class='sl' text-anchor='middle' >Q1 SL100 + HS</text>")
# heat-sink and can gradients
rep("<filter id='sh'", "<radialGradient id='hsk' cx='.4' cy='.35' r='.9'><stop offset='0' stop-color='#4a4c52'/><stop offset='1' stop-color='#0c0c0e'/></radialGradient>\n"
    "<radialGradient id='can' cx='.35' cy='.3' r='.9'><stop offset='0' stop-color='#ffffff'/><stop offset='.45' stop-color='#c9ced3'/><stop offset='1' stop-color='#7d838a'/></radialGradient>\n<filter id='sh'")

# ---- Cbp1: 100 nF -> 47 nF
rep(">104</text></g><circle cx='126'", ">473</text></g><circle cx='126'")
rep(">Cbp1 100n</text>", ">Cbp1 47n</text>")

# ---- title and description
rep("<text x='400' y='30' class='big' text-anchor='middle'>GAO 40m QRP WiFi PIXIE</text>",
    "<text x='432' y='30' class='big' text-anchor='middle' style='font-size:17px'>GAO 40m QRP WiFi FT8 PIXIE</text>")
rep("aria-label='Artist impression of the GAO 40m QRP WiFi Pixie on a 2 inch square PCB with components placed'",
    "aria-label='Artist impression of the GAO 40m QRP WiFi FT8 Pixie on a 2 inch square PCB with components placed, Q1 an SL100 in a clip-on star heat sink'")
io.open(dst, "w", encoding="utf-8", newline="\n").write(t)
print("written", dst)
