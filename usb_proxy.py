#!/usr/bin/env python3
"""
Local HTTP -> USB Serial proxy for OpenTherm-MITM (works with zero Wi-Fi!).
Requires: pip install pyserial
Usage:    python usb_proxy.py [COM_PORT] [HTTP_PORT]
Open:     http://localhost:8080
"""

import collections
import json
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("Missing pyserial. Install it with:  pip install pyserial")
    sys.exit(1)

HTML_PAGE = r"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>OpenTherm-MITM CAN-Style Monitor</title>
<style>
body{background:#11151c;color:#e6edf3;font:13px/1.45 monospace;margin:14px}
h2{margin:0 0 8px;color:#58a6ff}
h3{margin:14px 0 6px;color:#c9d1d9}
.bar{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-bottom:10px}
button{background:#21262d;color:#e6edf3;border:1px solid #30363d;padding:5px 10px;border-radius:4px;cursor:pointer;font:inherit}
button:hover{background:#30363d}
button.act{background:#1f6feb;border-color:#58a6ff}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:6px;margin-bottom:10px}
.card{background:#161b22;border:1px solid #30363d;padding:7px;border-radius:5px}
.k{color:#8b949e;font-size:11px}.v{font-size:15px;font-weight:bold}
.legend{background:#161b22;border:1px solid #30363d;border-radius:5px;padding:8px 10px;margin-bottom:10px;font-size:12px;color:#c9d1d9}
.legend summary{cursor:pointer;color:#58a6ff;font-weight:bold}
.legend-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:8px;margin-top:8px}
.inspector{background:#161b22;border:1px solid #58a6ff;border-radius:5px;padding:10px;margin-bottom:12px;display:none}
.inspector h4{margin:0 0 6px;color:#58a6ff}
.bits{display:flex;flex-wrap:wrap;gap:6px;margin:6px 0}
.bitbox{background:#0d1117;border:1px solid #30363d;border-radius:4px;padding:4px 8px}
.bitbox .bk{color:#8b949e;font-size:10px}.bitbox .bv{font-size:12px;font-weight:bold}
table{width:100%;border-collapse:collapse;background:#161b22;margin-bottom:12px}
th,td{border:1px solid #262c36;padding:5px 7px;text-align:left;vertical-align:middle}
th{background:#1f242d;color:#8b949e;font-size:12px}
tbody#can tr, tbody#log tr{cursor:pointer}
tbody#can tr:hover, tbody#log tr:hover{background:#1f2937}
tr.sel{outline:1px solid #58a6ff;background:#172235}
tr.stale{opacity:0.55}
.chg{background:#3b2e0a;color:#ffd866;border-radius:3px;padding:1px 4px;font-weight:bold}
.num{text-align:right;white-space:nowrap}
.d0{color:#f0c674}.d1{color:#ff7b72}.d2{color:#56d364}.d3{color:#79c0ff}.bad{color:#ff5555;font-weight:bold}
.exp{color:#e6edf3;font-family:system-ui,-apple-system,sans-serif;font-size:12.5px}
.muted{color:#8b949e}
details.rawlog{margin-top:10px}
details.rawlog summary{cursor:pointer;color:#8b949e;margin-bottom:6px}
</style></head><body>
<h2>OpenTherm-MITM Monitor (stile CAN-bus)</h2>
<div class="bar">
  <button id="bfake" onclick="setMode('fake')">Fake Boiler</button>
  <button id="bmirror" onclick="setMode('mirror')">Mirror</button>
  <button id="bmitm" onclick="setMode('mitm')">MITM</button>
  <button onclick="paused=!paused;this.textContent=paused?'Resume':'Pause'">Pause</button>
  <button onclick="resetCan()">Reset</button>
  <span class="muted">1 riga fissa per (ID + Direzione) &bull; Clicca una riga per ispezionare i 32 bit</span>
</div>

<details class="legend">
  <summary>Guida rapida OpenTherm (direzioni, tipi di messaggio e struttura frame 32-bit)</summary>
  <div class="legend-grid">
    <div>
      <b>Direzioni:</b><br>
      <span class="d0">T-&gt;E</span> Termostato &rarr; ESP32<br>
      <span class="d3">E-&gt;T</span> ESP32 &rarr; Termostato (Fake Boiler / risposta)<br>
      <span class="d1">E-&gt;B</span> ESP32 &rarr; Caldaia<br>
      <span class="d2">B-&gt;E</span> Caldaia &rarr; ESP32<br>
      <code>*</code> = frame modificato dal MITM
    </div>
    <div>
      <b>Tipi di messaggio (MsgType):</b><br>
      <code>READ</code> = chiede un dato | <code>READ_ACK</code> = risposta col dato<br>
      <code>WRITE</code> = imposta un valore | <code>WRITE_ACK</code> = conferma scrittura<br>
      <code>DATA_INV</code> = dato non valido | <code>UNK_ID</code> = ID non supportato
    </div>
    <div>
      <b>Frame OpenTherm (32 bit = 8 cifre hex):</b><br>
      <code>[P:1b][Type:3b][0000:4b][ID:8b][Data:16b]</code><br>
      <b>P</b> = parit&agrave; pari su tutti i 32 bit.<br>
      <b>f8.8</b> = numero con virgola: <code>valore_int16 / 256</code>.
    </div>
  </div>
</details>

<div class="grid" id="cards"></div>

<div class="inspector" id="inspector"></div>

<h3>Live Monitor (1 riga per ID / Direzione)</h3>
<table>
  <thead>
    <tr>
      <th>ID</th>
      <th>Dir</th>
      <th>Type</th>
      <th>Raw (32b)</th>
      <th>HB LB</th>
      <th>Spiegazione</th>
      <th class="num">Count</th>
      <th class="num">Cycle</th>
      <th class="num">Age</th>
      <th>Par</th>
    </tr>
  </thead>
  <tbody id="can"></tbody>
</table>

<details class="rawlog">
  <summary>Mostra stream cronologico grezzo (ultimi 32 pacchetti)</summary>
  <table>
    <thead><tr><th>#</th><th>Time</th><th>Dir</th><th>Type</th><th>ID</th><th>Hex</th><th>Val</th><th>Spiegazione</th><th>Par</th></tr></thead>
    <tbody id="log"></tbody>
  </table>
</details>

<script>
let paused=false;
let lastLog=[];
let lastSeq=0;
let selectedKey=null;
const canMap=new Map();

const DIR_ORDER={'T->E':0,'E->B':1,'B->E':2,'E->T':3};
const DIR_IT={
  'T->E':'Termostato &rarr; ESP32',
  'E->T':'ESP32 &rarr; Termostato',
  'E->B':'ESP32 &rarr; Caldaia',
  'B->E':'Caldaia &rarr; ESP32'
};

const ID_DESC={
  0:'Stato Master/Slave (bit di comando e stato caldaia)',
  1:'Temperatura di mandata richiesta (TSet)',
  2:'Configurazione Master (termostato) e Member ID',
  3:'Configurazione Slave (caldaia): capacit&agrave; e Member ID',
  4:'Comando remoto (es. reset blocco caldaia)',
  5:'Flag guasti caldaia + codice errore OEM',
  9:'Override setpoint remoto',
  14:'Livello massimo di modulazione consentito (%)',
  15:'Capacit&agrave; massima caldaia (kW) e modulazione minima (%)',
  16:'Temperatura ambiente desiderata (Setpoint stanza)',
  17:'Livello di modulazione attuale del bruciatore (%)',
  18:'Pressione acqua impianto riscaldamento (bar)',
  19:'Portata acqua calda sanitaria (L/min)',
  24:'Temperatura ambiente misurata dal termostato',
  25:'Temperatura acqua di mandata caldaia',
  26:'Temperatura acqua calda sanitaria (ACS)',
  27:'Temperatura esterna (sonda esterna)',
  28:'Temperatura acqua di ritorno impianto',
  48:'Limiti min/max temperatura ACS (HB=max, LB=min)',
  49:'Limiti min/max mandata riscaldamento (HB=max, LB=min)',
  56:'Setpoint temperatura acqua calda sanitaria (ACS)',
  57:'Setpoint massimo temperatura di mandata',
  116:'Contatore accensioni bruciatore',
  117:'Contatore avvii pompa riscaldamento',
  118:'Contatore avvii pompa/valvola ACS',
  119:'Contatore accensioni bruciatore in ACS',
  120:'Ore funzionamento bruciatore',
  121:'Ore funzionamento pompa riscaldamento',
  122:'Ore funzionamento pompa/valvola ACS',
  123:'Ore funzionamento bruciatore in ACS',
  124:'Versione protocollo OpenTherm del Master',
  125:'Versione protocollo OpenTherm dello Slave',
  126:'Versione prodotto Master (tipo.versione)',
  127:'Versione prodotto Slave (tipo.versione)'
};

function esc(s){return String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;');}
function parseHex16(h){return parseInt(h,16)&0xFFFF;}
function parseHex32(h){return (parseInt(h,16)>>>0);}
function f88Val(u16){const s=(u16&0x8000)?(u16-0x10000):u16;return (s/256).toFixed(2);}
function bin(n,w){return (n>>>0).toString(2).padStart(w,'0');}
function hex2(n){return (n&0xFF).toString(16).toUpperCase().padStart(2,'0');}

function resetCan(){
  canMap.clear();
  selectedKey=null;
  document.getElementById('inspector').style.display='none';
  document.getElementById('can').innerHTML='';
}

function decodeStatus(u16, isReply){
  const hb=(u16>>8)&0xFF, lb=u16&0xFF;
  const m=[];
  if(hb&1)m.push('CH=ON (Risc.)'); else m.push('CH=off');
  if(hb&2)m.push('DHW=ON (ACS)'); else m.push('DHW=off');
  if(hb&4)m.push('Cool=ON');
  if(hb&8)m.push('OTC=ON');
  if(hb&16)m.push('CH2=ON');
  if(!isReply) return 'Comandi termostato: '+m.join(', ');
  const s=[];
  if(lb&1)s.push('GUASTO!');
  if(lb&2)s.push('Risc. ATTIVO');
  if(lb&4)s.push('ACS ATTIVA');
  if(lb&8)s.push('FIAMMA ACCESA');
  if(lb&16)s.push('Cool attivo');
  if(lb&32)s.push('CH2 attivo');
  if(lb&64)s.push('Diagnostica');
  return 'Stato caldaia: '+(s.length?s.join(', '):'Standby (tutto spento)')+' | Echo: '+m.slice(0,2).join(', ');
}

function decodeSlaveCfg(u16){
  const hb=(u16>>8)&0xFF, lb=u16&0xFF;
  const caps=[];
  if(hb&1)caps.push('ACS presente');
  if(hb&2)caps.push('Controllo ON/OFF'); else caps.push('Controllo modulante');
  if(hb&4)caps.push('Cooling');
  if(hb&8)caps.push('Accumulo ACS');
  if(hb&16)caps.push('Master low-off');
  if(hb&32)caps.push('CH2 presente');
  return caps.join(', ')+' | MemberID='+lb;
}

function decodeFault(u16){
  const hb=(u16>>8)&0xFF, lb=u16&0xFF;
  const f=[];
  if(hb&1)f.push('Richiesta assistenza');
  if(hb&2)f.push('Blocco resettabile');
  if(hb&4)f.push('Pressione acqua bassa');
  if(hb&8)f.push('Guasto gas/fiamma');
  if(hb&16)f.push('Guasto aria/fumi');
  if(hb&32)f.push('Sovratemperatura');
  return (f.length?f.join(', '):'Nessun guasto')+' | Codice OEM='+lb;
}

function decodeValue(id, u16, isReply){
  const hb=(u16>>8)&0xFF, lb=u16&0xFF;
  switch(id){
    case 0: return decodeStatus(u16, isReply);
    case 1: return 'Mandata richiesta: '+f88Val(u16)+' &deg;C';
    case 2: return 'Master flags=0x'+hex2(hb)+', MemberID='+lb;
    case 3: return isReply ? decodeSlaveCfg(u16) : 'Richiesta configurazione/capacit&agrave; caldaia';
    case 5: return decodeFault(u16);
    case 9: return u16===0 ? 'Nessun override remoto' : 'Override: '+f88Val(u16)+' &deg;C';
    case 14: return 'Max modulazione: '+f88Val(u16)+' %';
    case 15: return 'Max='+hb+' kW, MinMod='+lb+' %';
    case 16: return 'Setpoint stanza: '+f88Val(u16)+' &deg;C';
    case 17: return 'Modulazione bruciatore: '+f88Val(u16)+' %';
    case 18: return 'Pressione impianto: '+f88Val(u16)+' bar';
    case 19: return 'Portata ACS: '+f88Val(u16)+' L/min';
    case 24: return 'Temp. ambiente: '+f88Val(u16)+' &deg;C';
    case 25: return 'Temp. mandata caldaia: '+f88Val(u16)+' &deg;C';
    case 26: return 'Temp. acqua sanitaria: '+f88Val(u16)+' &deg;C';
    case 27: return 'Temp. esterna: '+f88Val(u16)+' &deg;C';
    case 28: return 'Temp. ritorno: '+f88Val(u16)+' &deg;C';
    case 48: return 'Range ACS: min '+lb+' &deg;C &ndash; max '+hb+' &deg;C';
    case 49: return 'Range mandata: min '+lb+' &deg;C &ndash; max '+hb+' &deg;C';
    case 56: return 'Setpoint ACS: '+f88Val(u16)+' &deg;C';
    case 57: return 'Max mandata: '+f88Val(u16)+' &deg;C';
    case 116: case 117: case 118: case 119: return 'Contatore: '+u16+' cicli';
    case 120: case 121: case 122: case 123: return 'Durata: '+u16+' ore';
    case 124: case 125: return 'OpenTherm v'+f88Val(u16);
    case 126: case 127: return 'Tipo='+hb+', Versione='+lb;
    default: return 'HB='+hb+' (0x'+hex2(hb)+'), LB='+lb+' (0x'+hex2(lb)+'), f8.8='+f88Val(u16);
  }
}

function explainPacket(x){
  const u16=parseHex16(x.val);
  const isReply=(x.type==='READ_ACK'||x.type==='WRITE_ACK'||x.type==='DATA_INV'||x.type==='UNK_ID');
  const who = x.dir==='T->E' ? 'Termostato' : x.dir==='E->T' ? 'ESP32' : x.dir==='E->B' ? 'ESP32->Caldaia' : 'Caldaia';
  if(x.type==='UNK_ID') return who+': ID '+x.id+' non supportato';
  if(x.type==='DATA_INV') return who+': dato non valido per ID '+x.id;
  if(x.type==='READ' && x.id!==0){
    const d=ID_DESC[x.id]||('ID '+x.id);
    return who+' chiede: '+d;
  }
  const verb = x.type==='WRITE' ? 'imposta' : x.type==='WRITE_ACK' ? 'conferma' : isReply ? 'risponde' : 'invia';
  return who+' '+verb+' &rarr; '+decodeValue(x.id, u16, isReply)+(x.mod?' <b>[MODIFICATO]</b>':'');
}

function renderInspector(x){
  const raw=parseHex32(x.raw);
  const par=(raw>>>31)&1;
  const mtype=(raw>>>28)&7;
  const spare=(raw>>>24)&0xF;
  const did=(raw>>>16)&0xFF;
  const dval=raw&0xFFFF;
  const hb=(dval>>8)&0xFF, lb=dval&0xFF;
  const isReply=(x.type==='READ_ACK'||x.type==='WRITE_ACK'||x.type==='DATA_INV'||x.type==='UNK_ID');
  const el=document.getElementById('inspector');
  el.style.display='block';
  el.innerHTML=
    '<h4>Ispettore ID '+did+' ('+esc(x.name)+') &mdash; '+esc(x.raw)+' ('+(DIR_IT[x.dir]||x.dir)+')</h4>'+
    '<div class="exp" style="margin-bottom:8px"><b>In italiano:</b> '+explainPacket(x)+'</div>'+
    '<div class="bits">'+
      '<div class="bitbox"><div class="bk">Bit 31 (Parit&agrave;)</div><div class="bv">'+par+' ('+(x.ok?'OK':'ERRORE')+')</div></div>'+
      '<div class="bitbox"><div class="bk">Bit 30..28 (MsgType)</div><div class="bv">'+bin(mtype,3)+' = '+mtype+' ('+esc(x.type)+')</div></div>'+
      '<div class="bitbox"><div class="bk">Bit 27..24 (Spare)</div><div class="bv">'+bin(spare,4)+'</div></div>'+
      '<div class="bitbox"><div class="bk">Bit 23..16 (Data ID)</div><div class="bv">'+bin(did,8)+' = '+did+' ('+esc(x.name)+')</div></div>'+
      '<div class="bitbox"><div class="bk">Bit 15..8 (High Byte)</div><div class="bv">'+bin(hb,8)+' = '+hb+' (0x'+hex2(hb)+')</div></div>'+
      '<div class="bitbox"><div class="bk">Bit 7..0 (Low Byte)</div><div class="bv">'+bin(lb,8)+' = '+lb+' (0x'+hex2(lb)+')</div></div>'+
      '<div class="bitbox"><div class="bk">Valore 16-bit</div><div class="bv">u16='+dval+' | f8.8='+f88Val(dval)+'</div></div>'+
    '</div>'+
    '<div class="muted">Significato ID '+did+': '+(ID_DESC[did]||'ID OpenTherm standard/OEM')+'</div>';
}

function selectCan(key){
  selectedKey=key;
  const e=canMap.get(key);
  if(e) renderInspector(e.frame);
}

async function setMode(m){await fetch('/mode?set='+m,{method:'POST'});refresh();}
function dc(d){return d=='T->E'?'d0':d=='E->B'?'d1':d=='B->E'?'d2':'d3';}

let busy=false;
async function refresh(){
  if(paused||busy) return;
  busy=true;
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

    const now=Date.now();
    lastLog=j.log||[];
    const chron=[...lastLog].sort((a,b)=>a.seq-b.seq);
    if(chron.length && chron[chron.length-1].seq < lastSeq) lastSeq=0;
    for(const x of chron){
      if(x.seq<=lastSeq) continue;
      lastSeq=x.seq;
      const key=x.id+'|'+x.dir;
      let e=canMap.get(key);
      if(!e){
        e={key, id:x.id, dir:x.dir, count:0, lastMs:null, cycleMs:null, val:null, changedAt:0, frame:x};
        canMap.set(key,e);
      }
      e.count++;
      if(e.lastMs!==null && x.ms>=e.lastMs) e.cycleMs=x.ms-e.lastMs;
      if(e.val!==null && e.val!==x.val) e.changedAt=now;
      e.val=x.val;
      e.lastMs=x.ms;
      e.frame=x;
    }

    const rows=[...canMap.values()].sort((a,b)=>a.id-b.id || (DIR_ORDER[a.dir]??9)-(DIR_ORDER[b.dir]??9));
    document.getElementById('can').innerHTML=rows.map(e=>{
      const x=e.frame;
      const u16=parseHex16(x.val);
      const hb=hex2(u16>>8), lb=hex2(u16);
      const ageS=Math.max(0, (j.uptime_s*1000 - e.lastMs)/1000);
      const isFreshChg=(now - e.changedAt) < 1500;
      const cls=[dc(x.dir), selectedKey===e.key?'sel':'', ageS>10?'stale':''].filter(Boolean).join(' ');
      const cyc=e.cycleMs!==null ? e.cycleMs+' ms' : '&mdash;';
      return '<tr class="'+cls+'" onclick="selectCan(\''+e.key+'\')">'+
        '<td><b>'+String(x.id).padStart(3,'0')+'</b> '+esc(x.name)+'</td>'+
        '<td>'+esc(x.dir)+(x.mod?'*':'')+'</td>'+
        '<td>'+esc(x.type)+'</td>'+
        '<td>'+esc(x.raw)+'</td>'+
        '<td><span class="'+(isFreshChg?'chg':'')+'">'+hb+' '+lb+'</span></td>'+
        '<td class="exp">'+explainPacket(x)+'</td>'+
        '<td class="num">'+e.count+'</td>'+
        '<td class="num">'+cyc+'</td>'+
        '<td class="num">'+ageS.toFixed(1)+'s</td>'+
        '<td class="'+(x.ok?'':'bad')+'">'+(x.ok?'OK':'BAD')+'</td></tr>';
    }).join('');

    if(selectedKey && canMap.has(selectedKey)) renderInspector(canMap.get(selectedKey).frame);

    document.getElementById('log').innerHTML=lastLog.map((x,idx)=>
      '<tr class="'+dc(x.dir)+'" onclick="renderInspector(lastLog['+idx+'])">'+
      '<td>'+x.seq+'</td><td>'+x.ms+'</td><td>'+esc(x.dir)+(x.mod?'*':'')+'</td>'+
      '<td>'+esc(x.type)+'</td><td>'+x.id+' ('+esc(x.name)+')</td>'+
      '<td>'+esc(x.raw)+'</td><td>'+esc(x.val)+'</td>'+
      '<td class="exp">'+explainPacket(x)+'</td>'+
      '<td class="'+(x.ok?'':'bad')+'">'+(x.ok?'OK':'BAD')+'</td></tr>'
    ).join('');
  }catch(e){} finally { busy=false; }
}
refresh(); setInterval(refresh,100);
</script></body></html>"""

ser = None
ser_lock = threading.Lock()
state_lock = threading.Lock()
live_seq = 0
live_log = collections.deque(maxlen=64)
live_state = {
    "version": "0.5.0-usb",
    "mode": "fake",
    "uptime_s": 0,
    "rssi": 0,
    "ch": False,
    "dhw": False,
    "flame": False,
    "tset": 45.0,
    "boiler_t": 42.5,
    "return_t": 36.0,
    "dhw_t": 48.0,
    "mod": 25,
    "bar": 1.40,
    "therm_frames": 0,
    "boil_frames": 0,
    "therm_edges": 0,
    "boil_edges": 0,
}

FRAME_RE = re.compile(
    r"^\[\s*(\d+)\s*ms\]\s+(T->E|E->T|E->B|B->E)\s+(\S+)\s+ID=(\d+)\s+\(([^)]*)\)\s+val=(0x[0-9A-Fa-f]+)\s+\(([-0-9.]+)\)\s+raw=(0x[0-9A-Fa-f]+)\s+(OK|BAD_PARITY)(.*)$"
)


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


def update_live_from_frame(m):
    global live_seq
    ms = int(m.group(1))
    direction = m.group(2)
    mtype = m.group(3)
    did = int(m.group(4))
    name = m.group(5).strip()
    val_hex = m.group(6)
    f88 = float(m.group(7))
    raw_hex = m.group(8)
    ok = m.group(9) == "OK"
    mod = "*MOD*" in m.group(10)
    u16 = int(val_hex, 16)

    with state_lock:
        live_seq += 1
        live_log.appendleft({
            "seq": live_seq,
            "ms": ms,
            "dir": direction,
            "mod": mod,
            "type": mtype,
            "id": did,
            "name": name,
            "raw": raw_hex,
            "val": val_hex,
            "f88": f88,
            "ok": ok,
        })
        live_state["uptime_s"] = max(live_state["uptime_s"], ms // 1000)
        if direction == "T->E":
            live_state["therm_frames"] += 1
        elif direction == "B->E":
            live_state["boil_frames"] += 1
        if ok:
            if did == 0 and mtype == "READ_ACK":
                live_state["ch"] = bool(u16 & 0x0002)
                live_state["dhw"] = bool(u16 & 0x0004)
                live_state["flame"] = bool(u16 & 0x0008)
            elif did == 1 and mtype in ("WRITE", "WRITE_ACK"):
                live_state["tset"] = round(f88, 1)
            elif did == 17 and mtype == "READ_ACK":
                live_state["mod"] = round(f88)
            elif did == 18 and mtype == "READ_ACK":
                live_state["bar"] = round(f88, 2)
            elif did == 25 and mtype == "READ_ACK":
                live_state["boiler_t"] = round(f88, 1)
            elif did == 26 and mtype == "READ_ACK":
                live_state["dhw_t"] = round(f88, 1)
            elif did == 28 and mtype == "READ_ACK":
                live_state["return_t"] = round(f88, 1)


def reader_thread():
    buf = bytearray()
    while True:
        try:
            chunk = ser.read(ser.in_waiting or 1)
            if not chunk:
                continue
            buf.extend(chunk)
            while b"\n" in buf:
                raw_line, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                line = raw_line.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                if line.startswith("JSON:"):
                    try:
                        j = json.loads(line[5:])
                        with state_lock:
                            for k in ("version", "mode", "uptime_s", "rssi", "therm_edges", "boil_edges"):
                                if k in j:
                                    live_state[k] = j[k]
                    except ValueError:
                        pass
                else:
                    m = FRAME_RE.match(line)
                    if m:
                        update_live_from_frame(m)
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
            with state_lock:
                snap = dict(live_state)
                snap["ids"] = []
                snap["log"] = list(live_log)
            self.send_reply(200, "application/json", json.dumps(snap))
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
                with state_lock:
                    live_state["mode"] = m
                self.send_reply(200, "application/json", f'{{"mode":"{m}"}}')
            else:
                self.send_reply(400, "application/json", '{"error":"use fake|mirror|mitm"}')
        elif parsed.path == "/reboot":
            send_cmd("REBOOT")
            self.send_reply(200, "application/json", '{"ok":true}')
        else:
            self.send_reply(404, "text/plain", "Not found")


def sync_thread():
    time.sleep(1.0)
    while True:
        try:
            send_cmd("DEBUG")
        except Exception:
            pass
        time.sleep(5.0)


def main():
    global ser
    port = pick_port()
    http_port = int(sys.argv[2]) if len(sys.argv) >= 3 else 8080
    print(f"[USB] Opening {port} @ 921600...")
    ser = serial.Serial(port, 921600, timeout=0.2)
    threading.Thread(target=reader_thread, daemon=True).start()
    threading.Thread(target=sync_thread, daemon=True).start()
    print(f"[HTTP] OpenTherm-MITM USB Proxy ready at http://localhost:{http_port}")
    ThreadingHTTPServer(("127.0.0.1", http_port), ProxyHandler).serve_forever()


if __name__ == "__main__":
    main()
