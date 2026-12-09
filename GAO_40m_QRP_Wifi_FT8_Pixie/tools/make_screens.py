# Renders the phone screenshots for the project page from the page inside the sketch.
# Usage: python tools/make_screens.py   (needs Microsoft Edge and Pillow)
import io, os, json, subprocess, tempfile
here = os.path.dirname(os.path.abspath(__file__))
prj = os.path.dirname(here); root = os.path.dirname(prj)
out = os.path.join(tempfile.gettempdir(), "ft8_screens"); os.makedirs(out, exist_ok=True)
ino = io.open(os.path.join(prj, "GAO_40m_QRP_Wifi_FT8_Pixie.ino"), encoding="utf-8").read()
page = ino[ino.index('R"PAGE(') + 7: ino.index(')PAGE"')]
ONL = "function online(){return ws&&ws.readyState===1&&Date.now()-lastRx<6000}"
assert ONL in page and "setUI();conn();" in page
page = page.replace(ONL, "function online(){return true}")
T0 = 1796804040000
DEC = [[11,-7,3,1240,1,"CQ JA1ABC PM95"],[12,-12,2,640,1,"CQ HS0ZZZ OK03"],[13,3,1,1873,0,"VU2XYZ 4S7AB -09"],
       [14,-18,4,2210,0,"YB1ABC 9M2AAA R-14"],[15,-3,2,905,1,"CQ DX VU2PQR MK83"],[16,-21,5,1560,0,"BV2AB DU1XX RR73"],
       [17,5,1,2475,0,"VK6ABC JH2XYZ PM84"],[18,-15,3,415,1,"CQ A45ZZ LL93"],[19,-9,2,2660,0,"RA0ABC UA9XYZ 73"]]
DEC_TX = [[31,-11,3,1240,6,"VU3GAO JA1ABC -14"],[32,-6,2,640,1,"CQ HS0ZZZ OK03"],[33,2,1,1873,0,"4S7AB VU2XYZ R-07"],
          [34,-17,4,2210,0,"9M2AAA YB1ABC RR73"],[35,-4,2,905,0,"VU2PQR UN7ABC -12"],[36,-20,5,1560,1,"CQ DU1XX PK04"],
          [37,4,1,2475,0,"JH2XYZ VK6ABC R-03"]]
def make(name, tx):
    st = {"ty":"s","tok":1,"utc":0,"tx":1 if tx else 0,"st":"RRPT" if tx else "IDLE","dx":"JA1ABC" if tx else "","dg":"PM95",
          "msg":"JA1ABC VU3GAO R-07" if tx else "","par":1,"try":0,"my":"VU3GAO","gr":"MK82","fo":1500,"md":1,"gap":6.5,"serr":0.6,
          "sb":1492.5,"dms":1080,"nd":9,"nc":88,"dt":20,"clip":0,"lvl":-38,"heap":28000,"drop":0,"rxo":-45,"self":12}
    dec = {"ty":"d","sl":T0 // 15000 - 1,"ms":1080,"self":0,"d":DEC_TX if tx else DEC}
    sig = [(1240,1),(640,.8),(1873,1),(2210,.5),(905,.9),(1560,.4),(2475,1),(415,.7),(2660,.6)]
    txsig = "if(%s&&r<60){var c=Math.round((1500-200)/6.25);for(var j=0;j<8;j++){if(c+j<433)u[c+j]=Math.max(u[c+j],rnd()>.6?140:95)}}" % ("true" if tx else "false")
    js = ("var T0=%d+(%s);Date.now=function(){return T0+(performance.now()%%1)};"
          "(function(){var S=%s;for(var k in S)st[k]=S[k];st.utc=Date.now();haveOff=true;clkOff=0;"
          "renderDec(%s);var sg=%s,seed=7;function rnd(){seed=(seed*16807)%%2147483647;return seed/2147483647}"
          "for(var r=0;r<70;r++){var u=new Uint8Array(433);for(var i=0;i<433;i++)u[i]=78+rnd()*16;"
          "sg.forEach(function(s){var b=Math.round((s[0]-200)/6.25);var t=Math.floor(rnd()*8);if(r>8)for(var j=-1;j<2;j++){var x=b+t+j;if(x>=0&&x<433)u[x]=Math.max(u[x],(j?100:128)*s[1]+(1-s[1])*90)}});"
          "%s wfRow(u)}setUI();document.getElementById('ov').style.display='none'})();") % (
          T0, "6400" if tx else "13900", json.dumps(st), json.dumps(dec), json.dumps(sig), txsig)
    io.open(os.path.join(out, name), "w", encoding="utf-8").write(page.replace("setUI();conn();", js))
make("ui_rx.html", False); make("ui_tx.html", True)
WIFI = ("<svg width='20' height='15' viewBox='0 0 20 15'><path d='M10 14.2l2.6-2.9a3.8 3.8 0 0 0-5.2 0z' fill='#fff'/>"
        "<path d='M3.7 8.1a8.9 8.9 0 0 1 12.6 0l-1.7 1.9a6.4 6.4 0 0 0-9.2 0z' fill='#fff'/>"
        "<path d='M.6 4.7a13.2 13.2 0 0 1 18.8 0L17.7 6.6a10.7 10.7 0 0 0-15.4 0z' fill='#fff'/></svg>")
BATT = ("<svg width='28' height='14' viewBox='0 0 28 14'><rect x='.6' y='.6' width='23.6' height='12.8' rx='3.6' fill='none' stroke='#fff' stroke-opacity='.55'/>"
        "<rect x='2.4' y='2.4' width='17' height='9.2' rx='2' fill='#fff'/><path d='M25.4 4.6v4.8c1-.3 1.8-1.3 1.8-2.4s-.8-2.1-1.8-2.4z' fill='#fff' fill-opacity='.6'/></svg>")
SIG = ("<svg width='20' height='14' viewBox='0 0 20 14'><rect x='0' y='9' width='3.4' height='5' rx='1' fill='#fff'/><rect x='5.4' y='6' width='3.4' height='8' rx='1' fill='#fff'/>"
       "<rect x='10.8' y='3' width='3.4' height='11' rx='1' fill='#fff'/><rect x='16.2' y='0' width='3.4' height='14' rx='1' fill='#fff' fill-opacity='.4'/></svg>")
CSS = """*{box-sizing:border-box}
.ph{position:absolute;width:330px;height:666px}
.frame{position:absolute;inset:0;border-radius:56px;padding:4px;background:linear-gradient(145deg,#d9dde3 0%,#7d838c 18%,#2b2e34 45%,#8b9099 72%,#3a3d44 100%);box-shadow:0 50px 70px -10px rgba(0,0,0,.65),0 0 0 1px rgba(0,0,0,.6),0 0 60px rgba(66,165,245,.18)}
.body{width:100%;height:100%;border-radius:52px;background:#050608;padding:11px;box-shadow:inset 0 0 0 1.5px #1b1d22}
.screen{position:relative;width:100%;height:100%;border-radius:41px;overflow:hidden;background:#0a1628}
.sc{position:absolute;left:0;top:0;width:390px;height:827px;transform-origin:0 0;transform:scale(.7692)}
.sb{height:40px;background:#0a1628;display:flex;justify-content:space-between;align-items:center;padding:6px 34px 0 36px;color:#fff;font:600 17px -apple-system,'Segoe UI',Arial,sans-serif}
.sb .ic{display:flex;gap:7px;align-items:center}
iframe{display:block;border:0;width:390px;height:773px;background:#0a1628}
.home{position:absolute;left:50%;bottom:7px;width:140px;height:5px;margin-left:-70px;border-radius:3px;background:rgba(255,255,255,.85)}
.isl{position:absolute;left:50%;top:10px;width:92px;height:26px;margin-left:-46px;border-radius:14px;background:#000;box-shadow:0 0 0 1px #15171b}
.isl i{position:absolute;right:11px;top:7px;width:11px;height:11px;border-radius:50%;background:radial-gradient(circle at 35% 35%,#2b3b5f 0,#0b1220 55%,#000 100%)}
.glass{position:absolute;inset:0;border-radius:41px;pointer-events:none;background:linear-gradient(115deg,rgba(255,255,255,.16) 0%,rgba(255,255,255,.05) 22%,rgba(255,255,255,0) 38%)}
.btn{position:absolute;width:5px;border-radius:3px;background:linear-gradient(90deg,#4b4f57,#a9aeb6 60%,#5c6068)}
.l1{left:-3px;top:118px;height:30px}.l2{left:-3px;top:170px;height:56px}.l3{left:-3px;top:238px;height:56px}
.r1{right:-3px;top:200px;height:88px;background:linear-gradient(270deg,#4b4f57,#a9aeb6 60%,#5c6068)}"""
def phone(src, x, y, rot):
    return f"""<div class="ph" style="left:{x}px;top:{y}px;transform:rotate({rot}deg)"><i class="btn l1"></i><i class="btn l2"></i><i class="btn l3"></i><i class="btn r1"></i>
<div class="frame"><div class="body"><div class="screen"><div class="sc"><div class="sb"><span>8:14</span><span class="ic">{SIG}{WIFI}{BATT}</span></div>
<iframe src="{src}" width="390" height="773" scrolling="no"></iframe><div class="home"></div></div><div class="isl"><i></i></div><div class="glass"></div></div></div></div></div>"""
BG = "background:radial-gradient(900px 700px at 80% 55%,#1b4a86 0%,rgba(27,74,134,0) 65%),linear-gradient(135deg,#102a52 0%,#0a1628 70%)"
thumb = f"""<!DOCTYPE html><html><head><meta charset="utf-8"><style>{CSS}
html,body{{margin:0;width:1280px;height:720px;overflow:hidden}}
body{{position:relative;font-family:Consolas,'Courier New',monospace;color:#e6f0ff;{BG}}}
.pill{{position:absolute;left:64px;top:60px;background:linear-gradient(180deg,#9bd0ff,#5aaef5);color:#0a1e3a;font-weight:700;font-size:21px;letter-spacing:.12em;padding:14px 36px;border-radius:999px;box-shadow:0 6px 20px rgba(66,165,245,.35)}}
h1{{position:absolute;left:64px;top:128px;margin:0;font:400 62px/1.18 Georgia,'Palatino Linotype',serif;color:#fff}}
.t{{position:absolute;left:64px;font-size:25px;color:#cfe3ff}}.amb{{color:#ffc61a;font-weight:700}}
.brand{{position:absolute;left:64px;bottom:44px;font:700 25px Consolas,monospace;letter-spacing:.06em;color:#9bd0ff}}</style></head><body>
<div class="pill">ESP32-C3 PROJECT</div><h1>40m QRP<br>WiFi FT8 Pixie</h1>
<div class="t" style="top:318px">Decodes FT8 on the chip</div>
<div class="t" style="top:370px">No PC &middot; no Si5351</div>
<div class="t" style="top:422px">Tap a CQ &middot; auto QSO</div>
<div class="t amb" style="top:486px">7.074 MHz &middot; 200 mW</div>
<div class="t" style="top:532px;color:#9bd0ff">phone clock &middot; ADIF log</div>
<div class="brand">VU3GAO</div>
{phone("ui_rx.html", 552, 30, 2)}{phone("ui_tx.html", 930, 30, -2)}</body></html>"""
single = f"""<!DOCTYPE html><html><head><meta charset="utf-8"><style>{CSS}
html,body{{margin:0;width:400px;height:790px;overflow:hidden}}body{{position:relative;{BG}}}</style></head><body>{phone("ui_rx.html", 35, 62, 0)}</body></html>"""
io.open(os.path.join(out, "thumb.html"), "w", encoding="utf-8").write(thumb)
io.open(os.path.join(out, "single.html"), "w", encoding="utf-8").write(single)
edge = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
for name, w, h in (("thumb", 1280, 720), ("single", 400, 790)):
    subprocess.run([edge, "--headless", "--disable-gpu", "--hide-scrollbars", "--force-device-scale-factor=1",
                    "--window-size=%d,%d" % (w, h), "--virtual-time-budget=4000", "--user-data-dir=" + os.path.join(out, "edge_" + name),
                    "--screenshot=" + os.path.join(out, name + ".png"), "file:///" + os.path.join(out, name + ".html").replace("\\", "/")],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
from PIL import Image
Image.open(os.path.join(out, "single.png")).convert("RGB").save(os.path.join(prj, "GAO_40m_QRP_Wifi_FT8_Pixie_UI.png"), optimize=True)
Image.open(os.path.join(out, "thumb.png")).convert("RGB").save(os.path.join(root, "images", "thumbs", "qrpft8pixie.png"), optimize=True)
print("screens written to", prj, "and images/thumbs")
