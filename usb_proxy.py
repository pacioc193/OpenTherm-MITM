#!/usr/bin/env python3
"""
Local HTTP -> USB Serial proxy for OpenTherm-MITM (works with zero Wi-Fi!).
Requires: pip install pyserial
Usage:    python usb_proxy.py [COM_PORT] [HTTP_PORT]
Open:     http://localhost:8080
"""

import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import urlparse, parse_qs

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("Missing pyserial. Install it with:  pip install pyserial")
    sys.exit(1)

HTML_PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>OpenTherm-MITM USB Proxy</title>
<style>
body{background:#11151c;color:#e6edf3;font:13px/1.4 monospace;margin:14px}
h2{margin:0 0 8px;color:#58a6ff}
.bar{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-bottom:10px}
button{background:#21262d;color:#e6edf3;border:1px solid #30363d;padding:5px 10px;border-radius:4px;cursor:pointer;font:inherit}
button:hover{background:#30363d}
button.act{background:#1f6feb;border-color:#58a6ff}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:6px;margin-bottom:10px}
.card{background:#161b22;border:1px solid #30363d;padding:7px;border-radius:5px}
.k{color:#8b949e;font-size:11px}.v{font-size:15px;font-weight:bold}
table{width:100%;border-collapse:collapse;background:#161b22;margin-bottom:12px}
th,td{border:1px solid #262c36;padding:4px 6px;text-align:left}
th{background:#1f242d;color:#8b949e}
.d0{color:#f0c674}.d1{color:#ff7b72}.d2{color:#56d364}.d3{color:#79c0ff}.bad{color:#ff5555;font-weight:bold}
</style></head><body>
<h2>OpenTherm-MITM Live Debug (USB Proxy)</h2>
<div class="bar">
  <button id="bfake" onclick="setMode('fake')">Fake Boiler</button>
  <button id="bmirror" onclick="setMode('mirror')">Mirror</button>
  <button id="bmitm" onclick="setMode('mitm')">MITM</button>
  <button onclick="paused=!paused;this.textContent=paused?'Resume':'Pause'">Pause</button>
</div>
<div class="grid" id="cards"></div>
<h3>Data IDs Seen (Cache)</h3>
<table><thead><tr><th>ID</th><th>Name</th><th>Last Req</th><th>Last Reply</th><th>Count</th><th>Age</th></tr></thead><tbody id="ids"></tbody></table>
<h3>Live Packet Stream (last 32)</h3>
<table><thead><tr><th>#</th><th>Time</th><th>Dir</th><th>Type</th><th>ID</th><th>Name</th><th>Hex</th><th>Val (f8.8)</th><th>Parity</th></tr></thead><tbody id="log"></tbody></table>
<script>
let paused=false;
async function setMode(m){await fetch('/mode?set='+m,{method:'POST'});refresh();}
function dc(d){return d=='T->E'?'d0':d=='E->B'?'d1':d=='B->E'?'d2':'d3';}
async function refresh(){
  if(paused) return;
  try{
    const r=await fetch('/debug'); const j=await r.json();
    ['fake','mirror','mitm'].forEach(m=>document.getElementById('b'+m).className=(j.mode===m?'act':''));
    document.getElementById('cards').innerHTML=[
      ['Mode / Ver', j.mode+' ('+j.version+')'],
      ['Flame / CH / DHW', (j.flame?'ON':'off')+' / '+(j.ch?'1':'0')+' / '+(j.dhw?'1':'0')],
      ['TSet / Boiler', j.tset+' / '+j.boiler_t+' C'],
      ['Return / DHW', j.return_t+' / '+j.dhw_t+' C'],
      ['Mod / Press', j.mod+'% / '+j.bar+' bar'],
      ['Frames T / B', j.therm_frames+' / '+j.boil_frames],
      ['Edges T / B', j.therm_edges+' / '+j.boil_edges],
      ['Link / Up', 'USB / '+j.uptime_s+'s']
    ].map(x=>'<div class="card"><div class="k">'+x[0]+'</div><div class="v">'+x[1]+'</div></div>').join('');
    document.getElementById('ids').innerHTML=j.ids.map(x=>
      '<tr><td>'+x.id+'</td><td>'+x.name+'</td><td>'+x.req+'</td><td>'+x.rep+'</td><td>'+x.cnt+'</td><td>'+x.age_s+'s</td></tr>'
    ).join('');
    document.getElementById('log').innerHTML=j.log.map(x=>
      '<tr class="'+dc(x.dir)+'"><td>'+x.seq+'</td><td>'+x.ms+'</td><td>'+x.dir+(x.mod?'*':'')+'</td><td>'+x.type+'</td><td>'+x.id+'</td><td>'+x.name+'</td><td>'+x.raw+'</td><td>'+x.val+' ('+x.f88+')</td><td class="'+(x.ok?'':'bad')+'">'+(x.ok?'OK':'BAD')+'</td></tr>'
    ).join('');
  }catch(e){}
}
refresh(); setInterval(refresh,500);
</script></body></html>"""

ser = None
ser_lock = threading.Lock()
last_json = '{"mode":"connecting","version":"usb","uptime_s":0,"rssi":0,"ch":false,"dhw":false,"flame":false,"tset":0,"boiler_t":0,"return_t":0,"dhw_t":0,"mod":0,"bar":0,"therm_frames":0,"boil_frames":0,"therm_edges":0,"boil_edges":0,"ids":[],"log":[]}'
json_event = threading.Event()


def pick_port():
    if len(sys.argv) >= 2 and sys.argv[1]:
        return sys.argv[1]
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("No USB serial port found. Plug in the ESP32 and retry.")
        sys.exit(1)
    for p in ports:
        desc = (p.description or "").lower()
        if any(k in desc for k in ("cp210", "ch340", "ftdi", "usb", "uart", "jtag")):
            return p.device
    return ports[0].device


def reader_thread():
    global last_json
    while True:
        try:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if line.startswith("JSON:"):
                last_json = line[5:]
                json_event.set()
            elif line:
                print(line, flush=True)
        except Exception as exc:
            print(f"[USB] Read error: {exc}", flush=True)
            time.sleep(0.5)


def send_cmd(cmd):
    with ser_lock:
        ser.write((cmd + "\n").encode("ascii"))
        ser.flush()


class ProxyHandler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass  # Keep console clean for OpenTherm frame logs

    def send_reply(self, code, ctype, body):
        data = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path == "/":
            self.send_reply(200, "text/html; charset=utf-8", HTML_PAGE)
        elif parsed.path == "/debug":
            json_event.clear()
            send_cmd("DEBUG")
            json_event.wait(timeout=0.4)
            self.send_reply(200, "application/json", last_json)
        elif parsed.path == "/ot":
            q = parse_qs(parsed.query)
            ch = 1 if q.get("ch", ["0"])[0] in ("1", "true") else 0
            tset = float(q.get("tset", ["45.0"])[0])
            wd = int(q.get("wd", ["300"])[0])
            send_cmd(f"OT {ch} {tset:.1f} {wd}")
            self.send_reply(200, "application/json", '{"ok":true}')
        else:
            self.send_reply(404, "text/plain", "Not found")

    def do_POST(self):
        parsed = urlparse(self.path)
        if parsed.path == "/mode":
            m = parse_qs(parsed.query).get("set", [""])[0]
            if m in ("fake", "mirror", "mitm"):
                send_cmd(f"MODE {m}")
                self.send_reply(200, "application/json", f'{{"mode":"{m}"}}')
            else:
                self.send_reply(400, "application/json", '{"error":"use fake|mirror|mitm"}')
        elif parsed.path == "/reboot":
            send_cmd("REBOOT")
            self.send_reply(200, "application/json", '{"ok":true}')
        else:
            self.send_reply(404, "text/plain", "Not found")


def main():
    global ser
    port = pick_port()
    http_port = int(sys.argv[2]) if len(sys.argv) >= 3 else 8080
    print(f"[USB] Opening {port} @ 115200...")
    ser = serial.Serial(port, 115200, timeout=0.2)
    threading.Thread(target=reader_thread, daemon=True).start()
    print(f"[HTTP] OpenTherm-MITM USB Proxy ready at http://localhost:{http_port}")
    HTTPServer(("127.0.0.1", http_port), ProxyHandler).serve_forever()


if __name__ == "__main__":
    main()
