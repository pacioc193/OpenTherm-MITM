#!/usr/bin/env python3
"""
Local HTTP -> USB Serial proxy for OpenTherm-MITM (works with zero Wi-Fi!).
Requires: pip install pyserial
Usage:    python usb_proxy.py [COM_PORT] [HTTP_PORT]
Open:     http://localhost:8080
"""

import asyncio
import collections
import json
import queue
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
    serial = None

HTML_PAGE = r"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>OpenTherm-MITM Control &amp; CAN Monitor</title>
<style>
body{background:#11151c;color:#e6edf3;font:13px/1.45 system-ui,-apple-system,sans-serif;margin:14px}
code,pre,.mono{font-family:ui-monospace,SFMono-Regular,Consolas,monospace}
h2{margin:0 0 8px;color:#58a6ff}
h3{margin:0 0 8px;color:#c9d1d9;font-size:14px}
.bar{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-bottom:12px}
button{background:#21262d;color:#e6edf3;border:1px solid #30363d;padding:5px 10px;border-radius:5px;cursor:pointer;font:inherit;font-size:12.5px}
button:hover{background:#30363d}
button.act{background:#1f6feb;border-color:#58a6ff;color:#fff}
button.on{background:#238636;border-color:#3fb950;color:#fff}
button.danger{background:#b62324;border-color:#f85149;color:#fff}
input[type=number]{background:#0d1117;color:#e6edf3;border:1px solid #30363d;border-radius:4px;padding:4px 6px;width:78px;font-family:monospace;font-size:13px}
input[type=number]:focus{outline:1px solid #58a6ff;border-color:#58a6ff}
.two-col{display:grid;grid-template-columns:1.35fr 1fr;gap:12px;margin-bottom:12px}
@media(max-width:980px){.two-col{grid-template-columns:1fr}}
.box{background:#161b22;border:1px solid #30363d;border-radius:6px;padding:10px}
table{width:100%;border-collapse:collapse;background:#161b22}
th,td{border:1px solid #262c36;padding:6px 8px;text-align:left;vertical-align:middle}
th{background:#1f242d;color:#8b949e;font-size:12px}
.val-big{font-family:monospace;font-size:14px;font-weight:bold;color:#79c0ff}
.val-therm{font-family:monospace;font-size:14px;font-weight:bold;color:#f0c674}
.ctrl{display:flex;gap:6px;align-items:center;flex-wrap:wrap}
.pill{display:inline-block;padding:2px 7px;border-radius:10px;font-size:11px;font-weight:bold}
.pill-on{background:#1f4e2a;color:#56d364}
.pill-off{background:#262c36;color:#8b949e}
.pill-err{background:#5a1d1d;color:#ff7b72}
details.panel{background:#161b22;border:1px solid #30363d;border-radius:6px;padding:8px 10px;margin-bottom:10px}
details.panel summary{cursor:pointer;color:#58a6ff;font-weight:bold;user-select:none}
details.panel[open] summary{margin-bottom:8px}
.inspector{background:#0d1117;border:1px solid #58a6ff;border-radius:5px;padding:10px;margin-bottom:10px;display:none}
.inspector h4{margin:0 0 6px;color:#58a6ff}
.bits{display:flex;flex-wrap:wrap;gap:6px;margin:6px 0}
.bitbox{background:#161b22;border:1px solid #30363d;border-radius:4px;padding:4px 8px;font-family:monospace}
.bitbox .bk{color:#8b949e;font-size:10px}.bitbox .bv{font-size:12px;font-weight:bold}
tbody#can tr, tbody#log tr{cursor:pointer;font-family:monospace;font-size:12.5px}
tbody#can tr:hover, tbody#log tr:hover{background:#1f2937}
tr.sel{outline:1px solid #58a6ff;background:#172235}
tr.stale{opacity:0.55}
.chg{background:#3b2e0a;color:#ffd866;border-radius:3px;padding:1px 4px;font-weight:bold}
.num{text-align:right;white-space:nowrap}
.d0{color:#f0c674}.d1{color:#ff7b72}.d2{color:#56d364}.d3{color:#79c0ff}.bad{color:#ff5555;font-weight:bold}
.exp{color:#e6edf3;font-family:system-ui,-apple-system,sans-serif;font-size:12.5px}
.muted{color:#8b949e;font-size:12px}
.legend-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:8px;margin-top:6px;font-size:12px}
</style></head><body>
<h2>OpenTherm-MITM &mdash; Pannello Caldaia &amp; Monitor Live</h2>
<div class="bar">
  <button id="bfake" onclick="setMode('fake')">Fake Boiler</button>
  <button id="bmirror" onclick="setMode('mirror')">Mirror</button>
  <button id="bmitm" onclick="setMode('mitm')">MITM</button>
  <button onclick="paused=!paused;this.textContent=paused?'Resume':'Pause'">Pause</button>
  <button onclick="resetCan()">Reset Monitor</button>
  <span class="pill pill-on" id="linkBadge">...</span>
  <span class="muted" id="hdrInfo">connessione...</span>
</div>

<div class="two-col">
  <!-- TABELLA 1: DATI CHE SCRIVIAMO AL TERMOSTATO (MODIFICABILI) -->
  <div class="box">
    <h3>Valori inviati al Termostato (Caldaia Virtuale &mdash; Modificabili)</h3>
    <div class="bar" style="margin-bottom:8px">
      <button id="bManual" onclick="toggleBool('manual')">Auto (segue termostato)</button>
      <button id="bFlame" onclick="toggleBool('flame')">Fiamma: OFF</button>
      <button id="bCh" onclick="toggleBool('ch')">Risc. CH: OFF</button>
      <button id="bDhw" onclick="toggleBool('dhw')">ACS DHW: OFF</button>
      <button id="bFault" onclick="toggleBool('fault')">Guasto: OFF</button>
    </div>
    <table>
      <thead>
        <tr><th>ID</th><th>Parametro</th><th>Attuale</th><th>Modifica (invia al termostato)</th></tr>
      </thead>
      <tbody id="txTable"></tbody>
    </table>
  </div>

  <!-- TABELLA 2: DATI LETTI DAL TERMOSTATO -->
  <div class="box">
    <h3>Dati ricevuti dal Termostato (Live)</h3>
    <table>
      <thead>
        <tr><th>ID</th><th>Parametro</th><th>Valore letto</th></tr>
      </thead>
      <tbody id="rxTable"></tbody>
    </table>
    <div class="muted" style="margin-top:8px">
      Modifica i valori a sinistra e osserva come cambia il display del termostato (o cambia la temperatura sul termostato per vedere aggiornarsi i valori qui sopra).
    </div>
  </div>
</div>

<!-- PANNELLO COLLASSABILE: COMANDI AVANZATI & DIAGNOSTICA CALDAIA (MITM / IMMERGAS) -->
<details class="panel" open>
  <summary>Comandi Avanzati &amp; Diagnostica Extra Caldaia (ID non inviati dal termostato)</summary>
  <div class="bar" style="margin-bottom:8px">
    <button class="danger" onclick="sendSet('reset_boiler',1)">Reset Blocco Caldaia (ID 004)</button>
    <button id="bExtraPoll" onclick="toggleBool('extra_poll')">Polling Extra ID: OFF</button>
    <span class="ctrl">
      <input type="number" id="in_probe" min="0" max="255" value="115" placeholder="ID">
      <button onclick="sendSet('probe',document.getElementById('in_probe').value)">Leggi ID singolo</button>
    </span>
    <span class="muted">Interroga ID 15, 19, 33, 115, 116, 120 sulla caldaia in modalit&agrave; MITM</span>
  </div>
  <table>
    <thead><tr><th>ID</th><th>Parametro Extra Caldaia</th><th>Valore letto</th></tr></thead>
    <tbody id="extraTable"></tbody>
  </table>
</details>

<!-- PANNELLO COLLASSABILE: BTHOME V2 BLE BEACON -->
<details class="panel" open>
  <summary>BTHome v2 BLE Beacon (UUID 0xFCD2 &mdash; per Shelly BLU Gateway / Home Assistant / nRF)</summary>
  <div class="bar" style="margin-bottom:6px">
    <span class="pill pill-on">BLE ATTIVO</span>
    <span>Nome: <code>OT-MITM</code></span>
    <span>MAC: <code id="btMac">--</code></span>
    <span>Batteria: <span id="btBat" class="pill pill-off">-- %</span></span>
    <span>RSSI: <code id="btRssi">--</code></span>
    <span>Packet ID: <code id="btPkt">0</code> (<code id="btType">--</code>)</span>
  </div>
  <div class="bar" style="margin-bottom:6px">
    <button class="act" onclick="sendSet('pwr',1)">Misura Consumi</button>
    <button onclick="sendSet('pwr',0)">Reset Consumi</button>
    <span class="muted">Profiler nRF52840: <code id="btPwr" style="color:#7ee787">--</code></span>
  </div>
  <div class="muted">Service Data Hex (<code>0xFCD2</code>): <code id="btHex" style="color:#79c0ff">--</code></div>
  <div id="btDecoded" class="muted" style="margin-top:6px;color:#c9d1d9">In attesa di pacchetti BTHome v2...</div>
</details>

<!-- PANNELLO COLLASSABILE: SCANNER ID CALDAIA (0..127) -->
<details class="panel" id="scanPanel">
  <summary>Scanner ID Caldaia (0&ndash;127 su GPIO 19/22 &mdash; per scoprire gli ID della Immergas)</summary>
  <div class="bar" style="margin-bottom:8px">
    <button class="act" onclick="startScan()">Avvia Scan (0..127)</button>
    <button onclick="stopScan()">Stop</button>
    <label class="muted"><input type="checkbox" id="showUnk" onchange="renderScan()"> Mostra anche UNK_ID / NO_REPLY</label>
    <span class="muted" id="scanStatus">Pronto (collega OT TX=GPIO19 e OT RX=GPIO22 alla caldaia)</span>
  </div>
  <table>
    <thead><tr><th>ID</th><th>Nome</th><th>Risposta</th><th>Raw (32b)</th><th>Val</th><th>Decodifica</th><th>Par</th></tr></thead>
    <tbody id="scanBody"></tbody>
  </table>
</details>

<!-- PANNELLO COLLASSABILE: PERSISTENZA PACCHETTI STILE CAN-BUS -->
<details class="panel" id="canPanel">
  <summary>Persistenza Pacchetti &mdash; Monitor stile CAN-bus (<span id="canCount">0</span> ID attivi &mdash; clicca per espandere)</summary>
  <div class="inspector" id="inspector"></div>
  <table>
    <thead>
      <tr>
        <th>ID</th><th>Dir</th><th>Type</th><th>Raw (32b)</th><th>HB LB</th>
        <th>Spiegazione</th><th class="num">Count</th><th class="num">Cycle</th><th class="num">Age</th><th>Par</th>
      </tr>
    </thead>
    <tbody id="can"></tbody>
  </table>
</details>

<!-- STREAM GREZZO COLLASSABILE -->
<details class="panel">
  <summary>Stream cronologico grezzo (ultimi 64 pacchetti)</summary>
  <table>
    <thead><tr><th>#</th><th>Time</th><th>Dir</th><th>Type</th><th>ID</th><th>Hex</th><th>Val</th><th>Spiegazione</th><th>Par</th></tr></thead>
    <tbody id="log"></tbody>
  </table>
</details>

<!-- GUIDA RAPIDA COLLASSABILE -->
<details class="panel">
  <summary>Guida rapida OpenTherm (direzioni, tipi di messaggio e frame 32-bit)</summary>
  <div class="legend-grid">
    <div>
      <b>Direzioni:</b><br>
      <span class="d0 mono">T-&gt;E</span> Termostato &rarr; ESP32<br>
      <span class="d3 mono">E-&gt;T</span> ESP32 &rarr; Termostato (risposta)<br>
      <span class="d1 mono">E-&gt;B</span> ESP32 &rarr; Caldaia<br>
      <span class="d2 mono">B-&gt;E</span> Caldaia &rarr; ESP32
    </div>
    <div>
      <b>Tipi di messaggio:</b><br>
      <code>READ</code> / <code>READ_ACK</code> = lettura / risposta<br>
      <code>WRITE</code> / <code>WRITE_ACK</code> = scrittura / conferma<br>
      <code>DATA_INV</code> / <code>UNK_ID</code> = invalido / non supportato
    </div>
    <div>
      <b>Frame 32 bit:</b><br>
      <code>[P:1b][Type:3b][0000:4b][ID:8b][Data:16b]</code><br>
      <code>f8.8</code> = <code>int16 / 256</code>
    </div>
  </div>
</details>

<script>
let paused=false;
let busy=false;
let lastLog=[];
let lastSeq=0;
let selectedKey=null;
let curState={};
const canMap=new Map();

const TX_FIELDS=[
  {id:'025', key:'boiler_t', label:'Temp. Mandata Caldaia', unit:'&deg;C', step:'0.5', min:0, max:90},
  {id:'028', key:'return_t', label:'Temp. Ritorno Impianto', unit:'&deg;C', step:'0.5', min:0, max:90},
  {id:'026', key:'dhw_t',    label:'Temp. Acqua Sanitaria (ACS)', unit:'&deg;C', step:'0.5', min:0, max:80},
  {id:'027', key:'out_t',    label:'Temp. Esterna (Sonda)', unit:'&deg;C', step:'0.5', min:-30, max:50},
  {id:'017', key:'mod',      label:'Modulazione Bruciatore', unit:'%', step:'5', min:0, max:100},
  {id:'018', key:'bar',      label:'Pressione Impianto', unit:'bar', step:'0.1', min:0, max:4},
  {id:'056', key:'dhw_set',  label:'Setpoint ACS', unit:'&deg;C', step:'1', min:35, max:65},
  {id:'057', key:'max_ch',   label:'Max Temp. Mandata', unit:'&deg;C', step:'1', min:25, max:85},
  {id:'014', key:'max_mod',  label:'Max Modulazione (MITM)', unit:'%', step:'5', min:0, max:100},
  {id:'005', key:'fault_code', label:'Codice Errore OEM (Fault)', unit:'', step:'1', min:0, max:255}
];

function buildTxRows(){
  document.getElementById('txTable').innerHTML=TX_FIELDS.map(f=>
    '<tr>'+
    '<td class="mono"><b>'+f.id+'</b></td>'+
    '<td>'+f.label+'</td>'+
    '<td class="val-big" id="v_'+f.key+'">--</td>'+
    '<td><div class="ctrl">'+
      '<input type="number" id="in_'+f.key+'" step="'+f.step+'" min="'+f.min+'" max="'+f.max+'" onkeydown="if(event.key===\'Enter\')applyField(\''+f.key+'\')">'+
      '<button onclick="applyField(\''+f.key+'\')">Invia</button>'+
    '</div></td></tr>'
  ).join('');
}
buildTxRows();

async function sendSet(k, v){
  await fetch('/set?k='+encodeURIComponent(k)+'&v='+encodeURIComponent(v), {method:'POST'});
}

async function applyField(k){
  const inp=document.getElementById('in_'+k);
  if(!inp || inp.value==='') return;
  await sendSet(k, inp.value);
}

async function toggleBool(k){
  const next = curState[k] ? 0 : 1;
  await sendSet(k, next);
}

const DIR_ORDER={'T->E':0,'E->B':1,'B->E':2,'E->T':3};
const DIR_IT={'T->E':'Termostato &rarr; ESP32','E->T':'ESP32 &rarr; Termostato','E->B':'ESP32 &rarr; Caldaia','B->E':'Caldaia &rarr; ESP32'};
const ID_DESC={
  0:'Stato Master/Slave',1:'Temp. mandata richiesta (TSet)',2:'Configurazione Master',
  3:'Configurazione Slave (caldaia)',4:'Comando remoto',5:'Flag guasti + codice OEM',
  6:'Parametri remoti caldaia (RBP-flags)',9:'Override setpoint remoto',
  14:'Max modulazione consentita (%)',15:'Max kW / MinMod (%)',16:'Setpoint stanza',
  17:'Modulazione bruciatore (%)',18:'Pressione impianto (bar)',19:'Portata ACS (L/min)',
  24:'Temp. ambiente termostato',25:'Temp. mandata caldaia',26:'Temp. acqua sanitaria (ACS)',
  27:'Temp. esterna',28:'Temp. ritorno',48:'Range ACS (min-max)',49:'Range mandata (min-max)',
  56:'Setpoint ACS',57:'Max mandata riscaldamento',
  13:'Storico guasti (ultimo codice)',35:'Ventilatore set/reale (Hz, x60 = RPM)',36:'Corrente fiamma',
  77:'Immergas: modulazione richiesta (%)',85:'Immergas: giri ventilatore reali (RPM)',101:'Immergas OEM 101 (sconosciuto)',
  124:'Versione OpenTherm Master',125:'Versione OpenTherm Slave',126:'Versione prodotto Master',127:'Versione prodotto Slave'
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
  document.getElementById('canCount').textContent='0';
}

function decodeStatus(u16, isReply){
  const hb=(u16>>8)&0xFF, lb=u16&0xFF;
  const m=[];
  if(hb&1)m.push('CH=ON'); else m.push('CH=off');
  if(hb&2)m.push('DHW=ON'); else m.push('DHW=off');
  if(hb&4)m.push('Cool');
  if(!isReply) return 'Comandi: '+m.join(', ');
  const s=[];
  if(lb&1)s.push('GUASTO!');
  if(lb&2)s.push('Risc.ATTIVO');
  if(lb&4)s.push('ACS ATTIVA');
  if(lb&8)s.push('FIAMMA');
  return 'Caldaia: '+(s.length?s.join(', '):'Standby')+' | Echo: '+m.slice(0,2).join(', ');
}

function decodeValue(id, u16, isReply){
  const hb=(u16>>8)&0xFF, lb=u16&0xFF;
  switch(id){
    case 0: return decodeStatus(u16, isReply);
    case 1: return 'Mandata richiesta: '+f88Val(u16)+' &deg;C';
    case 3: return isReply ? ((hb&1?'ACS ':'')+(hb&2?'ON/OFF':'Modulante')+', MemberID='+lb) : 'Richiesta capacit&agrave; caldaia';
    case 5: return (hb?'Guasto 0x'+hex2(hb):'Nessun guasto')+', OEM='+lb;
    case 6: {
      const tr=[]; if(hb&1)tr.push('ACS'); if(hb&2)tr.push('MaxMandata');
      const rw=[]; if(lb&1)rw.push('ACS'); if(lb&2)rw.push('MaxMandata');
      return 'Abilitati: '+(tr.join('+')||'none')+' | R/W: '+(rw.join('+')||'none');
    }
    case 14: return 'Max modulazione: '+f88Val(u16)+' %';
    case 16: return 'Setpoint stanza: '+f88Val(u16)+' &deg;C';
    case 17: return 'Modulazione: '+f88Val(u16)+' %';
    case 18: return 'Pressione: '+f88Val(u16)+' bar';
    case 35: return 'Ventola set '+(hb*60)+' RPM ('+hb+' Hz), reale '+(lb*60)+' RPM ('+lb+' Hz)';
    case 77: return 'Modulazione richiesta: '+f88Val(u16)+' %';
    case 85: return 'Ventola reale: '+u16+' RPM';
    case 24: return 'Temp. ambiente: '+f88Val(u16)+' &deg;C';
    case 25: return 'Temp. mandata: '+f88Val(u16)+' &deg;C';
    case 26: return 'Temp. ACS: '+f88Val(u16)+' &deg;C';
    case 27: return 'Temp. esterna: '+f88Val(u16)+' &deg;C';
    case 28: return 'Temp. ritorno: '+f88Val(u16)+' &deg;C';
    case 48: return 'Range ACS: '+lb+'..'+hb+' &deg;C';
    case 49: return 'Range mandata: '+lb+'..'+hb+' &deg;C';
    case 56: return 'Setpoint ACS: '+f88Val(u16)+' &deg;C';
    case 57: return 'Max mandata: '+f88Val(u16)+' &deg;C';
    case 124: case 125: return 'OpenTherm v'+f88Val(u16);
    case 126: case 127: return 'Tipo='+hb+', Ver='+lb;
    default: return 'HB='+hb+', LB='+lb+', f8.8='+f88Val(u16);
  }
}

function explainPacket(x){
  const u16=parseHex16(x.val);
  const isReply=(x.type==='READ_ACK'||x.type==='WRITE_ACK'||x.type==='DATA_INV'||x.type==='UNK_ID');
  const who = x.dir==='T->E' ? 'Termostato' : x.dir==='E->T' ? 'ESP32' : x.dir==='E->B' ? 'ESP32->Caldaia' : 'Caldaia';
  if(x.type==='UNK_ID') return who+': ID '+x.id+' non supportato';
  if(x.type==='DATA_INV') return who+': dato non valido';
  if(x.type==='READ' && x.id!==0) return who+' chiede: '+(ID_DESC[x.id]||('ID '+x.id));
  const verb = x.type==='WRITE' ? 'imposta' : x.type==='WRITE_ACK' ? 'conferma' : isReply ? 'risponde' : 'invia';
  return who+' '+verb+' &rarr; '+decodeValue(x.id, u16, isReply)+(x.mod?' <b>[MOD]</b>':'');
}

function renderInspector(x){
  const raw=parseHex32(x.raw);
  const par=(raw>>>31)&1, mtype=(raw>>>28)&7, spare=(raw>>>24)&0xF, did=(raw>>>16)&0xFF, dval=raw&0xFFFF;
  const hb=(dval>>8)&0xFF, lb=dval&0xFF;
  const el=document.getElementById('inspector');
  el.style.display='block';
  el.innerHTML=
    '<h4>Ispettore ID '+did+' ('+esc(x.name)+') &mdash; '+esc(x.raw)+' ('+(DIR_IT[x.dir]||x.dir)+')</h4>'+
    '<div class="exp" style="margin-bottom:8px"><b>Spiegazione:</b> '+explainPacket(x)+'</div>'+
    '<div class="bits">'+
      '<div class="bitbox"><div class="bk">Parit&agrave;</div><div class="bv">'+par+' ('+(x.ok?'OK':'BAD')+')</div></div>'+
      '<div class="bitbox"><div class="bk">MsgType</div><div class="bv">'+bin(mtype,3)+' ('+esc(x.type)+')</div></div>'+
      '<div class="bitbox"><div class="bk">Spare</div><div class="bv">'+bin(spare,4)+'</div></div>'+
      '<div class="bitbox"><div class="bk">Data ID</div><div class="bv">'+bin(did,8)+' = '+did+'</div></div>'+
      '<div class="bitbox"><div class="bk">High Byte</div><div class="bv">'+bin(hb,8)+' (0x'+hex2(hb)+')</div></div>'+
      '<div class="bitbox"><div class="bk">Low Byte</div><div class="bv">'+bin(lb,8)+' (0x'+hex2(lb)+')</div></div>'+
      '<div class="bitbox"><div class="bk">Valore</div><div class="bv">u16='+dval+' | f8.8='+f88Val(dval)+'</div></div>'+
    '</div>';
}

function selectCan(key){
  selectedKey=key;
  const e=canMap.get(key);
  if(e) renderInspector(e.frame);
}

async function setMode(m){await fetch('/mode?set='+m,{method:'POST'});}
async function startScan(){await fetch('/scan?act=start',{method:'POST'});}
async function stopScan(){await fetch('/scan?act=stop',{method:'POST'});}
function dc(d){return d=='T->E'?'d0':d=='E->B'?'d1':d=='B->E'?'d2':'d3';}

let lastScan=[];
function renderScan(){
  const showAll=document.getElementById('showUnk').checked;
  const rows=lastScan.filter(x=>showAll || (x.type!=='NO_REPLY' && x.type!=='UNK_ID'));
  document.getElementById('scanBody').innerHTML=rows.map(x=>{
    const cls=x.type==='READ_ACK'?'d2':x.type==='DATA_INV'?'d0':x.type==='UNK_ID'?'muted':'muted';
    const dec=x.type==='NO_REPLY'?'Nessuna risposta':x.type==='UNK_ID'?'ID non supportato dalla caldaia':decodeValue(x.id,parseHex16(x.val),true);
    return '<tr class="'+cls+'"><td><b>'+String(x.id).padStart(3,'0')+'</b></td><td>'+(ID_DESC[x.id]?esc(x.name||''):'Custom')+'</td><td>'+esc(x.type)+'</td><td>'+esc(x.raw)+'</td><td>'+esc(x.val)+'</td><td class="exp">'+dec+'</td><td>'+esc(x.par)+'</td></tr>';
  }).join('');
}

async function refresh(){
  if(paused||busy) return;
  busy=true;
  try{
    const r=await fetch('/debug'); const j=await r.json();
    curState=j;
    ['fake','mirror','mitm'].forEach(m=>document.getElementById('b'+m).className=(j.mode===m?'act':''));
    const lb=document.getElementById('linkBadge');
    if(j.link==='BLE'){
      lb.textContent='BLE WIRELESS ('+(j.link_detail||'scansione...')+')';
      lb.className=j.link_connected?'pill pill-on':'pill pill-off';
    }else{
      lb.textContent='USB SERIAL ('+(j.link_detail||'COM')+')';
      lb.className='pill pill-on';
    }
    document.getElementById('hdrInfo').textContent=
      'Mode: '+j.mode+' | Up: '+j.uptime_s+'s | Frames T:'+j.therm_frames+' B:'+j.boil_frames+' | Edges T:'+j.therm_edges;

    // BTHome v2 beacon info (decoded)
    document.getElementById('btMac').textContent=j.bthome_mac||'--';
    document.getElementById('btPkt').textContent=j.bthome_pkt||0;
    document.getElementById('btType').textContent=j.bthome_type||'--';
    document.getElementById('btHex').textContent=j.bthome_hex||'--';
    document.getElementById('btRssi').textContent=(j.rssi && j.rssi!==0)?(j.rssi+' dBm'):'--';
    const batEl=document.getElementById('btBat');
    if(j.battery!==null && j.battery!==undefined){
      batEl.textContent=j.battery+'%';
      batEl.className='pill '+(j.battery>=50?'pill-on':(j.battery>=20?'pill-off':'pill-err'));
    }else{
      batEl.textContent='-- %';
      batEl.className='pill pill-off';
    }
    const btParts=[];
    if(j.bthome_temps && j.bthome_temps.length){
      const lbl=['BoilerT','DhwT','RoomT','TSet','RoomSet'];
      btParts.push('<b>TEMPS:</b> '+j.bthome_temps.map((v,i)=>(lbl[i]||('T'+i))+'=<code>'+v.toFixed(2)+'&deg;C</code>').join(' | '));
    }
    const b2=[];
    if(j.battery!==null && j.battery!==undefined) b2.push('Bat=<code>'+j.battery+'%</code>');
    if(j.bthome_bar!==null && j.bthome_bar!==undefined) b2.push('Bar=<code>'+j.bthome_bar.toFixed(2)+'</code>');
    if(j.bthome_mod!==null && j.bthome_mod!==undefined) b2.push('Mod=<code>'+j.bthome_mod+'%</code>');
    if(j.bthome_ch!==null && j.bthome_ch!==undefined) b2.push('CH=<code>'+(j.bthome_ch?'ON':'off')+'</code>');
    if(j.bthome_dhw!==null && j.bthome_dhw!==undefined) b2.push('DHW=<code>'+(j.bthome_dhw?'ON':'off')+'</code>');
    if(j.bthome_flame!==null && j.bthome_flame!==undefined) b2.push('Fiamma=<code>'+(j.bthome_flame?'ON':'off')+'</code>');
    if(j.bthome_fault!==null && j.bthome_fault!==undefined) b2.push('Guasto=<code>'+(j.bthome_fault?'FAULT':'ok')+'</code>');
    if(j.bthome_fault_code!==null && j.bthome_fault_code!==undefined) b2.push('OEM=<code>'+j.bthome_fault_code+'</code>');
    if(b2.length) btParts.push('<b>BOILER:</b> '+b2.join(' | '));
    document.getElementById('btDecoded').innerHTML=btParts.length?btParts.join('<br>'):'In attesa di pacchetti BTHome v2...';
    document.getElementById('btPwr').textContent=j.pwr_line||'--';

    // Boiler ID scanner state
    if(j.scan){
      lastScan=j.scan.results||[];
      const st=j.scan.running ? ('Scansione in corso: '+j.scan.progress+'/128...') : ('Completata ('+lastScan.filter(x=>x.type==='READ_ACK').length+' ID READ_ACK)');
      if(j.scan.running || lastScan.length) document.getElementById('scanStatus').textContent=st;
      if(document.getElementById('scanPanel').open) renderScan();
    }

    // Update toggle buttons
    const bm=document.getElementById('bManual');
    bm.textContent=j.manual?'Manuale (bloccato)':'Auto (segue termostato)';
    bm.className=j.manual?'act':'';
    const bf=document.getElementById('bFlame'); bf.textContent='Fiamma: '+(j.flame?'ON':'OFF'); bf.className=j.flame?'on':'';
    const bc=document.getElementById('bCh'); bc.textContent='Risc. CH: '+(j.ch?'ON':'OFF'); bc.className=j.ch?'on':'';
    const bd=document.getElementById('bDhw'); bd.textContent='ACS DHW: '+(j.dhw?'ON':'OFF'); bd.className=j.dhw?'on':'';
    const be=document.getElementById('bFault'); be.textContent='Guasto: '+(j.fault?'ON':'OFF'); be.className=j.fault?'danger':'';
    const bep=document.getElementById('bExtraPoll'); bep.textContent='Polling Extra ID: '+(j.extra_poll?'ON':'OFF'); bep.className=j.extra_poll?'on':'';

    document.getElementById('extraTable').innerHTML=[
      ['015', 'Potenza Max / Min Modulazione', '<span class="mono">'+(j.cap_mod||'--')+'</span>'],
      ['019', 'Portata Acqua Calda ACS (DhwFlow)', '<span class="val-big">'+(j.dhw_flow??'--')+' L/min</span>'],
      ['033', 'Temperatura Fumi (ExhaustT)', '<span class="val-big">'+(j.exhaust_t??'--')+' &deg;C</span>'],
      ['115', 'Codice Diagnostico OEM (OemDiag)', '<span class="mono">'+(j.oem_diag??'--')+'</span>'],
      ['116', 'Contatore Accensioni Bruciatore', '<span class="mono">'+(j.burn_cnt??'--')+'</span>'],
      ['120', 'Ore Funzionamento Bruciatore', '<span class="mono">'+(j.burn_hrs??'--')+' h</span>']
    ].map(row=>'<tr><td class="mono"><b>'+row[0]+'</b></td><td>'+row[1]+'</td><td>'+row[2]+'</td></tr>').join('');

    // Update editable TX table values (without clobbering focused input!)
    for(const f of TX_FIELDS){
      const val=j[f.key];
      const vEl=document.getElementById('v_'+f.key);
      if(vEl && val!==undefined) vEl.innerHTML=val+' '+f.unit;
      const inp=document.getElementById('in_'+f.key);
      if(inp && document.activeElement!==inp && inp.value==='' && val!==undefined) inp.value=val;
    }

    // Update read-only Thermostat RX table
    document.getElementById('rxTable').innerHTML=[
      ['024', 'Temp. Ambiente (RoomT)', '<span class="val-therm">'+(j.room_t??'--')+' &deg;C</span>'],
      ['016', 'Setpoint Stanza (RoomSet)', '<span class="val-therm">'+(j.room_set??'--')+' &deg;C</span>'],
      ['001', 'Temp. Mandata Richiesta (TSet)', '<span class="val-therm">'+(j.tset??'--')+' &deg;C</span>'],
      ['000', 'Richiesta Riscaldamento (CH)', j.req_ch?'<span class="pill pill-on">ON</span>':'<span class="pill pill-off">OFF</span>'],
      ['000', 'Richiesta Acqua Calda (DHW)', j.req_dhw?'<span class="pill pill-on">ON</span>':'<span class="pill pill-off">OFF</span>'],
      ['014', 'Max Modulazione Richiesta', '<span class="val-therm">'+(j.max_mod??'--')+' %</span>'],
      ['124', 'Versione OpenTherm Termostato', '<span class="mono">'+(j.ot_ver_m||'--')+'</span>'],
      ['126', 'Versione Prodotto Termostato', '<span class="mono">'+(j.master_ver||'--')+'</span>']
    ].map(row=>'<tr><td class="mono"><b>'+row[0]+'</b></td><td>'+row[1]+'</td><td>'+row[2]+'</td></tr>').join('');

    // Accumulate CAN-bus monitor even when collapsed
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

    document.getElementById('canCount').textContent=canMap.size;
    if(document.getElementById('canPanel').open){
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
    }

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
refresh(); setInterval(refresh,150);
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
    "fault": False,
    "fault_code": 0,
    "manual": False,
    "req_ch": False,
    "req_dhw": False,
    "tset": 45.0,
    "boiler_t": 42.5,
    "return_t": 36.0,
    "dhw_t": 48.0,
    "out_t": 12.0,
    "dhw_set": 50.0,
    "max_ch": 65.0,
    "room_t": 0.0,
    "room_set": 0.0,
    "max_mod": 0.0,
    "ot_ver_m": "--",
    "master_ver": "--",
    "mod": 25,
    "bar": 1.40,
    "therm_frames": 0,
    "boil_frames": 0,
    "therm_edges": 0,
    "boil_edges": 0,
    "bthome_pkt": 0,
    "bthome_mac": "--",
    "bthome_hex": "--",
    "bthome_type": "--",
    "bthome_temps": [],
    "bthome_bar": None,
    "bthome_mod": None,
    "bthome_ch": None,
    "bthome_dhw": None,
    "bthome_flame": None,
    "bthome_fault": None,
    "bthome_fault_code": None,
    "battery": None,
    "pwr_line": "--",
    "link": "USB",
    "link_detail": "--",
    "link_connected": False,
    "extra_poll": False,
    "cap_mod": "--",
    "dhw_flow": "--",
    "exhaust_t": "--",
    "oem_diag": "--",
    "burn_cnt": "--",
    "burn_hrs": "--",
}
scan_state = {"running": False, "progress": 0, "results": []}

FRAME_RE = re.compile(
    r"^\[\s*(\d+)\s*ms\]\s+(T->E|E->T|E->B|B->E)\s+(\S+)\s+ID=(\d+)\s+\(([^)]*)\)\s+val=(0x[0-9A-Fa-f]+)\s+\(([-0-9.]+)\)\s+raw=(0x[0-9A-Fa-f]+)\s+(OK|BAD_PARITY)(.*)$"
)
SCAN_RE = re.compile(
    r"^SCAN:ID=(\d+)\s+TYPE=(\S+)\s+VAL=(0x[0-9A-Fa-f]+)\s+RAW=(0x[0-9A-Fa-f]+)\s+(\S+)$"
)
BLE_FRAME_RE = re.compile(
    r"^(T->E|E->T|E->B|B->E)\s+(\S+)\s+(\d+)\(([^)]*)\)\s+(0x[0-9A-Fa-f]+)\s+([-0-9.]+)\s+(OK|BAD)$"
)
BLE_SCAN_RE = re.compile(
    r"^SCAN:(\d+)\s+(\S+)\s+(0x[0-9A-Fa-f]+)\s+(OK|BAD)$"
)
MSG_TYPE_NUM = {"READ": 0, "WRITE": 1, "INV_DATA": 2, "READ_ACK": 4, "WRITE_ACK": 5, "DATA_INV": 6, "UNK_ID": 7}

ble_mode = False
ble_tx_q = queue.Queue()
ble_start_ts = time.time()


def build_ot_raw_hex(mtype: str, did: int, u16: int) -> str:
    t = MSG_TYPE_NUM.get(mtype, 0)
    f = ((t & 7) << 28) | ((did & 0xFF) << 16) | (u16 & 0xFFFF)
    v = f
    v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1
    if v & 1:
        f |= (1 << 31)
    return f"0x{f:08X}"


def handle_ble_line(line: str):
    global live_seq
    if line.startswith("PWR:"):
        with state_lock:
            live_state["pwr_line"] = line
        print(f"[BLE] {line}", flush=True)
        return

    if line == "SCAN:DONE":
        with state_lock:
            scan_state["running"] = False
        print(f"[BLE] {line}", flush=True)
        return

    sm = BLE_SCAN_RE.match(line)
    if sm:
        sid = int(sm.group(1))
        mtype = sm.group(2)
        val_hex = sm.group(3)
        par = sm.group(4)
        raw_hex = build_ot_raw_hex(mtype, sid, int(val_hex, 16))
        with state_lock:
            scan_state["progress"] = sid + 1
            scan_state["results"].append({"id": sid, "type": mtype, "val": val_hex, "raw": raw_hex, "par": par})
        print(f"[BLE] {line}", flush=True)
        return

    bm = BLE_FRAME_RE.match(line)
    if bm:
        ms = int((time.time() - ble_start_ts) * 1000)
        direction, mtype, did_s, name, val_hex, f88_s, ok_s = bm.groups()
        did = int(did_s)
        u16 = int(val_hex, 16)
        raw_hex = build_ot_raw_hex(mtype, did, u16)
        fake_line = f"[{ms:8d} ms] {direction} {mtype:<9s} ID={did:03d} ({name:<9s}) val={val_hex} ({f88_s}) raw={raw_hex} {'OK' if ok_s == 'OK' else 'BAD_PARITY'}"
        m = FRAME_RE.match(fake_line)
        if m:
            update_live_from_frame(m)
        print(f"[BLE] {line}", flush=True)
        return

    print(f"[BLE] {line}", flush=True)


def decode_bthome_v2(data: bytes):
    """Decode BTHome v2 Service Data payload (0xFCD2) from OT-MITM (TEMPS or BOILER packet)."""
    import struct
    if not data or (data[0] & 0xE0) != 0x40:
        return None
    i = 1
    out = {"packet_id": 0, "temps": []}
    while i < len(data):
        oid = data[i]; i += 1
        if oid == 0x00 and i < len(data):
            out["packet_id"] = data[i]; i += 1
        elif oid == 0x01 and i < len(data):
            out["battery"] = data[i]; i += 1
        elif oid == 0x02 and i + 1 < len(data):
            raw = struct.unpack_from("<h", data, i)[0]
            out["temps"].append(raw / 100.0); i += 2
        elif oid == 0x04 and i + 2 < len(data):
            raw = data[i] | (data[i + 1] << 8) | (data[i + 2] << 16)
            out["bar"] = raw / 100000.0; i += 3
        elif oid == 0x0F and i < len(data):
            out["ch"] = bool(data[i]); i += 1
        elif oid == 0x10 and i < len(data):
            out["dhw"] = bool(data[i]); i += 1
        elif oid == 0x1D and i < len(data):
            out["flame"] = bool(data[i]); i += 1
        elif oid == 0x26 and i < len(data):
            out["fault"] = bool(data[i]); i += 1
        elif oid == 0x09 and i < len(data):
            out.setdefault("counts8", []).append(data[i]); i += 1
        elif oid == 0x0B and i + 2 < len(data):
            i += 3  # estimated burner power (not shown here)
        elif oid == 0x0C and i + 1 < len(data):
            out["vdd_v"] = struct.unpack_from("<H", data, i)[0] / 1000.0; i += 2
        elif oid == 0x16 and i < len(data):
            out["mitm_active"] = bool(data[i]); i += 1
        elif oid == 0x2E and i < len(data):
            out.setdefault("mod", data[i]); i += 1
        elif oid == 0x2F and i < len(data):
            out["mod_req"] = data[i]; i += 1
        elif oid == 0x3D and i + 1 < len(data):
            out.setdefault("counts16", []).append(struct.unpack_from("<H", data, i)[0]); i += 2
        elif oid == 0x43 and i + 1 < len(data):
            i += 2  # flame current
        else:
            break
    return out


def update_live_from_bthome(payload: bytes, rssi=None):
    parsed = decode_bthome_v2(payload)
    if not parsed:
        return None
    with state_lock:
        live_state["bthome_pkt"] = parsed["packet_id"]
        live_state["bthome_hex"] = payload.hex().upper()
        if rssi is not None:
            live_state["rssi"] = int(rssi)
        if parsed["temps"]:
            live_state["bthome_type"] = "TEMPS"
            live_state["bthome_temps"] = parsed["temps"]
        elif "counts8" in parsed or "counts16" in parsed:
            live_state["bthome_type"] = "COUNTS"
            c8 = parsed.get("counts8", [])
            c16 = parsed.get("counts16", [])
            if c8:
                live_state["bthome_fault_code"] = c8[0]
            if len(c16) >= 2:
                live_state["fan_set_rpm"] = c16[0]
                live_state["fan_rpm"] = c16[1]
            if "mod_req" in parsed:
                live_state["mod_req"] = parsed["mod_req"]
        else:
            live_state["bthome_type"] = "BOILER"
            if "battery" in parsed:
                live_state["battery"] = parsed["battery"]
            if "bar" in parsed:
                live_state["bthome_bar"] = parsed["bar"]
            if "mod" in parsed:
                live_state["bthome_mod"] = parsed["mod"]
            if "ch" in parsed:
                live_state["bthome_ch"] = parsed["ch"]
            if "dhw" in parsed:
                live_state["bthome_dhw"] = parsed["dhw"]
            if "flame" in parsed:
                live_state["bthome_flame"] = parsed["flame"]
            if "fault" in parsed:
                live_state["bthome_fault"] = parsed["fault"]
            if "fault_code" in parsed:
                live_state["bthome_fault_code"] = parsed["fault_code"]
    return parsed


def ble_worker_thread():
    try:
        from bleak import BleakClient, BleakScanner
    except ImportError:
        print("Missing bleak. Install it with:  pip install bleak")
        sys.exit(1)

    BTHOME_UUID = "0000fcd2-0000-1000-8000-00805f9b34fb"
    GATT_CMD_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
    GATT_STAT_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

    async def loop_ble():
        while True:
            try:
                print("[BLE] Scanning for 'OT-MITM' + BTHome v2 (0xFCD2)...", flush=True)
                found_dev = None
                got_battery = False
                seen_bthome = {}  # addr -> list of (payload, rssi) seen before scan-response name arrives

                def process_bthome(payload, rssi):
                    nonlocal got_battery
                    p = update_live_from_bthome(payload, rssi)
                    if p and "battery" in p:
                        got_battery = True
                        print(f"[BTHome] BOILER pkt={p['packet_id']} Bat={p['battery']}% Bar={p.get('bar',0):.2f} Mod={p.get('mod',0)}% RSSI={rssi}dBm", flush=True)
                    elif p and p["temps"]:
                        print(f"[BTHome] TEMPS  pkt={p['packet_id']} T={p['temps']} RSSI={rssi}dBm", flush=True)

                def on_detect(device, adv):
                    nonlocal found_dev
                    name = (device.name or adv.local_name or "")
                    payload = (adv.service_data or {}).get(BTHOME_UUID)
                    if payload:
                        seen_bthome.setdefault(device.address, []).append((payload, adv.rssi))
                    if name in ("OT-MITM", "OT") or (found_dev and device.address == found_dev.address):
                        if found_dev is None:
                            found_dev = device
                            for prev_p, prev_r in seen_bthome.get(device.address, []):
                                process_bthome(prev_p, prev_r)
                            seen_bthome.pop(device.address, None)
                        elif payload:
                            process_bthome(payload, adv.rssi)

                async with BleakScanner(on_detect):
                    # Wait up to 10s to catch OT-MITM + BTHome v2 battery packet (alternates every 4s)
                    for _ in range(100):
                        if found_dev and (got_battery or live_state["battery"] is not None):
                            break
                        await asyncio.sleep(0.1)

                dev = found_dev
                if not dev:
                    await asyncio.sleep(1.0)
                    continue
                print(f"[BLE] Connected to {dev.name or 'OT-MITM'} ({dev.address})", flush=True)
                with state_lock:
                    live_state["bthome_mac"] = dev.address
                    live_state["version"] = "BLE-NUS"
                    live_state["link"] = "BLE"
                    live_state["link_detail"] = dev.address
                    live_state["link_connected"] = True

                buf = bytearray()
                def on_notify(_sender, data: bytearray):
                    buf.extend(data)
                    while b"\n" in buf:
                        raw_l, _, rest = buf.partition(b"\n")
                        buf[:] = rest
                        txt = raw_l.decode("utf-8", errors="replace").strip()
                        if txt:
                            handle_ble_line(txt)

                async with BleakClient(dev) as client:
                    await client.start_notify(GATT_STAT_UUID, on_notify)
                    while client.is_connected:
                        try:
                            cmd = ble_tx_q.get_nowait()
                            await client.write_gatt_char(GATT_CMD_UUID, cmd.encode("ascii"), response=True)
                            print(f"[BLE-TX] {cmd}", flush=True)
                        except queue.Empty:
                            await asyncio.sleep(0.05)
                with state_lock:
                    live_state["link_connected"] = False
                print("[BLE] Disconnected, reconnecting...", flush=True)
            except Exception as exc:
                print(f"[BLE] Error: {exc}", flush=True)
                await asyncio.sleep(2.0)

    asyncio.run(loop_ble())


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
            if did == 0 and direction == "T->E":
                live_state["req_ch"] = bool(u16 & 0x0100)
                live_state["req_dhw"] = bool(u16 & 0x0200)
            elif did == 0 and mtype == "READ_ACK":
                live_state["fault"] = bool(u16 & 0x0001)
                live_state["ch"] = bool(u16 & 0x0002)
                live_state["dhw"] = bool(u16 & 0x0004)
                live_state["flame"] = bool(u16 & 0x0008)
            elif did == 1 and mtype in ("WRITE", "WRITE_ACK"):
                live_state["tset"] = round(f88, 1)
            elif did == 14 and mtype in ("WRITE", "WRITE_ACK"):
                live_state["max_mod"] = round(f88, 1)
            elif did == 16 and mtype in ("WRITE", "WRITE_ACK"):
                live_state["room_set"] = round(f88, 2)
            elif did == 17 and mtype == "READ_ACK":
                live_state["mod"] = round(f88)
            elif did == 18 and mtype == "READ_ACK":
                live_state["bar"] = round(f88, 2)
            elif did == 24 and mtype in ("WRITE", "WRITE_ACK"):
                live_state["room_t"] = round(f88, 2)
            elif did == 25 and mtype == "READ_ACK":
                live_state["boiler_t"] = round(f88, 1)
            elif did == 26 and mtype == "READ_ACK":
                live_state["dhw_t"] = round(f88, 1)
            elif did == 27 and mtype == "READ_ACK":
                live_state["out_t"] = round(f88, 1)
            elif did == 28 and mtype == "READ_ACK":
                live_state["return_t"] = round(f88, 1)
            elif did == 56 and mtype in ("READ_ACK", "WRITE_ACK"):
                live_state["dhw_set"] = round(f88, 1)
            elif did == 57 and mtype in ("READ_ACK", "WRITE_ACK"):
                live_state["max_ch"] = round(f88, 1)
            elif did == 15 and mtype == "READ_ACK":
                live_state["cap_mod"] = f"{(u16 >> 8) & 0xFF} kW / min {u16 & 0xFF}%"
            elif did == 19 and mtype == "READ_ACK":
                live_state["dhw_flow"] = round(f88, 2)
            elif did == 33 and mtype == "READ_ACK":
                live_state["exhaust_t"] = u16 if u16 < 32768 else u16 - 65536
            elif did == 115 and mtype == "READ_ACK":
                live_state["oem_diag"] = u16
            elif did == 116 and mtype == "READ_ACK":
                live_state["burn_cnt"] = u16
            elif did == 120 and mtype == "READ_ACK":
                live_state["burn_hrs"] = u16
            elif did == 124 and direction == "T->E":
                live_state["ot_ver_m"] = f"v{f88:.2f}"
            elif did == 126 and direction == "T->E":
                live_state["master_ver"] = f"Tipo {(u16 >> 8) & 0xFF}, Ver {u16 & 0xFF}"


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
                if "JSON:{" in line:
                    idx = line.index("JSON:{")
                    try:
                        j = json.loads(line[idx + 5:])
                        with state_lock:
                            for k in (
                                "version", "mode", "uptime_s", "rssi",
                                "therm_edges", "boil_edges",
                                "ch", "dhw", "flame", "fault", "fault_code", "manual",
                                "boiler_t", "return_t", "dhw_t", "out_t",
                                "dhw_set", "max_ch", "mod", "bar",
                                "bthome_pkt", "bthome_mac", "bthome_hex",
                            ):
                                if k in j:
                                    live_state[k] = j[k]
                        if j.get("bthome_hex") and j["bthome_hex"] != "--":
                            try:
                                update_live_from_bthome(bytes.fromhex(j["bthome_hex"]))
                            except ValueError:
                                pass
                    except ValueError:
                        pass
                elif line == "SCAN:START":
                    with state_lock:
                        scan_state["running"] = True
                        scan_state["progress"] = 0
                        scan_state["results"] = []
                    print(line, flush=True)
                elif line == "SCAN:DONE":
                    with state_lock:
                        scan_state["running"] = False
                    print(line, flush=True)
                elif line.startswith("SCAN:ID="):
                    sm = SCAN_RE.match(line)
                    if sm:
                        with state_lock:
                            sid = int(sm.group(1))
                            scan_state["progress"] = sid + 1
                            scan_state["results"].append({
                                "id": sid,
                                "type": sm.group(2),
                                "val": sm.group(3),
                                "raw": sm.group(4),
                                "par": sm.group(5),
                            })
                    print(line, flush=True)
                else:
                    m = FRAME_RE.match(line)
                    if m:
                        update_live_from_frame(m)
                    print(line, flush=True)
        except Exception as exc:
            print(f"[USB] Read error: {exc}", flush=True)
            time.sleep(0.5)


def send_cmd(cmd):
    if ble_mode:
        # Translate USB serial commands to portable BLE GATT key=val commands
        if cmd.startswith("MODE "):
            ble_tx_q.put("mode=" + cmd[5:].strip())
        elif cmd.startswith("SET "):
            parts = cmd[4:].strip().split()
            if len(parts) == 2:
                ble_tx_q.put(f"{parts[0]}={parts[1]}")
        elif cmd == "SCAN":
            ble_tx_q.put("scan=1")
        elif cmd == "SCAN_STOP":
            ble_tx_q.put("scan=0")
        elif cmd.startswith("OT "):
            parts = cmd[3:].strip().split()
            if len(parts) >= 2:
                wd_m = max(1, int(parts[2]) // 60) if len(parts) >= 3 else 5
                ble_tx_q.put(f"ch={parts[0]} tset={parts[1]} wd={wd_m}")
        return
    with ser_lock:
        ser.write((cmd + "\n").encode("ascii"))
        ser.flush()


ALLOWED_SET_KEYS = {
    "boiler_t", "return_t", "dhw_t", "out_t", "mod", "bar",
    "dhw_set", "max_ch", "max_mod", "flame", "ch", "dhw",
    "fault", "fault_code", "manual", "reset_boiler", "probe", "extra_poll", "pwr",
}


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
                snap["scan"] = {
                    "running": scan_state["running"],
                    "progress": scan_state["progress"],
                    "results": list(scan_state["results"]),
                }
            self.send_reply(200, "application/json", json.dumps(snap))
        elif parsed.path == "/ot":
            q = parse_qs(parsed.query)
            ch = 1 if q.get("ch", ["0"])[0] in ("1", "true") else 0
            try:
                tset = float(q.get("tset", ["45.0"])[0])
                wd = int(q.get("wd", ["300"])[0])
            except ValueError:
                self.send_reply(400, "application/json", '{"error":"invalid tset/wd"}')
                return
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
        elif parsed.path == "/set":
            q = parse_qs(parsed.query)
            k = q.get("k", [""])[0]
            v_str = q.get("v", [""])[0]
            if k not in ALLOWED_SET_KEYS:
                self.send_reply(400, "application/json", '{"error":"invalid key"}')
                return
            try:
                val = float(v_str)
            except ValueError:
                self.send_reply(400, "application/json", '{"error":"invalid value"}')
                return
            send_cmd(f"SET {k} {val:.2f}")
            with state_lock:
                if k in ("flame", "ch", "dhw", "fault", "manual", "extra_poll"):
                    live_state[k] = val != 0
                    if k in ("flame", "ch", "dhw"):
                        live_state["manual"] = True
                elif k in ("reset_boiler", "probe"):
                    pass
                elif k == "fault_code":
                    live_state["fault_code"] = int(val)
                    live_state["fault"] = val > 0
                else:
                    live_state[k] = round(val, 2)
                    if k in ("boiler_t", "return_t"):
                        live_state["manual"] = True
            self.send_reply(200, "application/json", '{"ok":true}')
        elif parsed.path == "/scan":
            act = parse_qs(parsed.query).get("act", ["start"])[0]
            if act == "stop":
                send_cmd("SCAN_STOP")
            else:
                with state_lock:
                    scan_state["running"] = True
                    scan_state["progress"] = 0
                    scan_state["results"] = []
                send_cmd("SCAN")
            self.send_reply(200, "application/json", '{"ok":true}')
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
    global ser, ble_mode
    arg1 = sys.argv[1].lower() if len(sys.argv) >= 2 else ""
    http_port = int(sys.argv[2]) if len(sys.argv) >= 3 else 8080
    if arg1 in ("ble", "--ble"):
        ble_mode = True
        with state_lock:
            live_state["link"] = "BLE"
            live_state["link_detail"] = "scansione..."
            live_state["link_connected"] = False
        threading.Thread(target=ble_worker_thread, daemon=True).start()
        print(f"[HTTP] OpenTherm-MITM BLE Proxy ready at http://localhost:{http_port}")
        ThreadingHTTPServer(("127.0.0.1", http_port), ProxyHandler).serve_forever()
        return

    if serial is None:
        print("Missing pyserial. Install it with:  pip install pyserial")
        sys.exit(1)
    port = pick_port()
    with state_lock:
        live_state["link"] = "USB"
        live_state["link_detail"] = f"{port} @ 921600"
        live_state["link_connected"] = True
    print(f"[USB] Opening {port} @ 921600...")
    ser = serial.Serial(port, 921600, timeout=0.2)
    threading.Thread(target=reader_thread, daemon=True).start()
    threading.Thread(target=sync_thread, daemon=True).start()
    print(f"[HTTP] OpenTherm-MITM USB Proxy ready at http://localhost:{http_port}")
    ThreadingHTTPServer(("127.0.0.1", http_port), ProxyHandler).serve_forever()


if __name__ == "__main__":
    main()
