#!/usr/bin/env python3
"""Browser UI for calibrating the APDS9960 from live Mercator USB readings."""

from __future__ import annotations

import json
import re
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

READING = re.compile(r"APDS9960_RAW R=(\d+) G=(\d+) B=(\d+) C=(\d+)")
HEADER = Path(__file__).resolve().parents[1] / "src" / "apds9960_calibration.h"
HOST, PORT = "127.0.0.1", 8765


def solve(matrix, values):
    augmented = [row[:] + [value] for row, value in zip(matrix, values)]
    size = len(values)
    for column in range(size):
        pivot = max(range(column, size), key=lambda row: abs(augmented[row][column]))
        if abs(augmented[pivot][column]) < 1e-10:
            raise ValueError("Samples do not span enough different colours")
        augmented[column], augmented[pivot] = augmented[pivot], augmented[column]
        divisor = augmented[column][column]
        augmented[column] = [value / divisor for value in augmented[column]]
        for row in range(size):
            if row != column:
                factor = augmented[row][column]
                augmented[row] = [value - factor * source for value, source in
                                   zip(augmented[row], augmented[column])]
    return [augmented[row][-1] for row in range(size)]


def fit(samples):
    features, targets = [], []
    for (red, green, blue, clear), target in samples:
        if clear:
            features.append([red / clear, green / clear, blue / clear, 1.0])
            targets.append([channel / 255.0 for channel in target])
    if len(features) < 4:
        raise ValueError("Capture at least four non-dark reference colours")
    normal = [[sum(row[i] * row[j] for row in features) for j in range(4)]
              for i in range(4)]
    for i in range(4):
        normal[i][i] += 1e-6
    return [solve(normal, [sum(row[i] * target[channel]
                               for row, target in zip(features, targets))
                           for i in range(4)]) for channel in range(3)]


def cpp_float(value):
    text = f"{value:.9g}"
    if "." not in text and "e" not in text.lower():
        text += ".0"
    return text + "f"


def write_header(samples):
    matrix = fit(samples)
    rows = "\n".join("    {" + ", ".join(cpp_float(value) for value in row) + "},"
                     for row in matrix)
    template = HEADER.read_text()
    start = template.index("static constexpr float APDS9960_COLOUR_MATRIX")
    body_start = template.index("{", start)
    body_end = template.index("};", body_start)
    HEADER.write_text(template[:body_start] + "{\n" + rows + "\n" + template[body_end:])


class State:
    def __init__(self):
        self.latest = None
        self.samples = []
        self.connection = None
        self.generation = 0
        self.port = ""
        self.error = ""
        self.lock = threading.Lock()

    def connect(self, port):
        if serial is None:
            raise RuntimeError("pyserial is missing; run: python3 -m pip install pyserial")
        new_connection = serial.Serial(port, 115200, timeout=0.5)
        with self.lock:
            old_connection = self.connection
            self.generation += 1
            generation = self.generation
            self.connection = new_connection
            self.port = port
            self.latest = None
            self.error = ""
        if old_connection:
            old_connection.close()
        threading.Thread(target=self.reader,
                         args=(new_connection, generation), daemon=True).start()

    def disconnect(self):
        with self.lock:
            self.generation += 1
            connection = self.connection
            self.connection = None
            self.port = ""
            self.latest = None
        if connection:
            connection.close()

    def reader(self, connection, generation):
        while True:
            try:
                with self.lock:
                    if generation != self.generation or connection is not self.connection:
                        return
                line = connection.readline().decode("utf-8", errors="ignore")
                match = READING.search(line)
                if match:
                    with self.lock:
                        self.latest = tuple(map(int, match.groups()))
                        self.error = ""
            except Exception as error:
                with self.lock:
                    if generation == self.generation and connection is self.connection:
                        self.error = str(error)
                        self.connection = None
                        self.port = ""
                return


STATE = State()

PAGE = r"""<!doctype html><html><head><meta charset="utf-8"><title>APDS9960 calibration</title>
<style>body{font:16px system-ui;max-width:780px;margin:40px auto;padding:0 20px;background:#16181d;color:#eee}.panel{background:#242832;padding:22px;border-radius:14px;margin:14px 0}button,select,input{font:inherit;padding:9px;margin:4px}#swatch{width:180px;height:80px;border:2px solid white;border-radius:6px;background:#000;display:inline-block}#raw{font-family:ui-monospace,monospace}.ok{color:#7ee787}.error{color:#ff7b72}</style></head>
<body><h1>APDS9960 colour calibration</h1><div class="panel"><select id="port"></select><button onclick="refreshPorts()">Refresh</button><button onclick="connect()">Connect</button><span id="status"></span></div>
<div class="panel"><div id="swatch"></div><p id="raw">Waiting for sensor data…</p></div>
<div class="panel"><input id="colour" type="color" value="#ffffff"><button id="captureButton" onclick="capture()" disabled>Capture reference colour</button><button onclick="clearSamples()">Clear samples</button><p id="samples">0 samples</p><p>Use at least four distinct samples. White, red, green and blue reference surfaces are recommended.</p><button onclick="generate()">Generate firmware calibration</button></div>
<script>
async function api(path,body){let r=await fetch(path,{method:body?'POST':'GET',headers:{'Content-Type':'application/json'},body:body?JSON.stringify(body):null}),j=await r.json();if(!r.ok)throw Error(j.error);return j}
const portElement=document.getElementById('port'),statusElement=document.getElementById('status'),swatchElement=document.getElementById('swatch'),rawElement=document.getElementById('raw'),colourElement=document.getElementById('colour'),samplesElement=document.getElementById('samples'),captureButton=document.getElementById('captureButton');
async function refreshPorts(){let j=await api('/ports');portElement.innerHTML=j.ports.map(p=>`<option>${p}</option>`).join('');let preferred=j.ports.find(p=>p.startsWith('/dev/cu.usb'));if(preferred)portElement.value=preferred}
async function connect(){statusElement.textContent=' connecting…';statusElement.className='';try{let j=await api('/connect',{port:portElement.value});statusElement.textContent=' connected to '+j.port;statusElement.className='ok'}catch(e){statusElement.textContent=' '+e;statusElement.className='error'}}
async function capture(){try{let j=await api('/capture',{colour:colourElement.value});samplesElement.textContent=j.samples+' samples'}catch(e){alert(e)}}
async function clearSamples(){let j=await api('/clear',{});samplesElement.textContent=j.samples+' samples'}
async function generate(){try{let j=await api('/generate',{});alert(j.message)}catch(e){alert(e)}}
async function poll(){try{let j=await api('/state');captureButton.disabled=!j.connected||!j.reading;samplesElement.textContent=j.samples+' samples';if(j.reading){let [r,g,b,c]=j.reading,m=Math.max(r,g,b,1),rgb=[r,g,b].map(x=>Math.round(x*255/m));swatchElement.style.background=`rgb(${rgb})`;rawElement.textContent=`R ${r}   G ${g}   B ${b}   Clear ${c}   Light ${Math.min(100,Math.round(c*100/4095))}%`}if(j.error){statusElement.textContent=' '+j.error;statusElement.className='error'}}catch(e){}setTimeout(poll,500)}
refreshPorts();poll();</script></body></html>"""

REFERENCE_PAGE = r"""<!doctype html><html><head><meta charset="utf-8"><title>APDS9960 reference colour</title>
<style>
html,body{width:100%;height:100%;margin:0;overflow:hidden;font:16px system-ui;background:#fff}
#help{position:fixed;bottom:18px;left:18px;padding:9px 16px;border-radius:10px;background:#000b;color:white;text-align:center}
#palette{position:fixed;left:50%;top:18px;transform:translateX(-50%);display:grid;grid-template-columns:repeat(8,34px);gap:5px;padding:10px;background:#000b;border-radius:12px}
.swatch{width:34px;height:34px;box-sizing:border-box;border:1px solid #fff8}.selected{outline:4px solid white;outline-offset:1px}
#status{position:fixed;right:18px;bottom:18px;padding:9px 13px;background:#000b;color:white;border-radius:9px}
</style></head><body><div id="help">Arrow keys: choose colour &nbsp; Enter/Space: capture sample</div><div id="palette"></div><div id="status">Ready</div>
<script>
const paletteElement=document.getElementById('palette'),statusElement=document.getElementById('status');
function hsv(h,s,v){let i=Math.floor(h*6),f=h*6-i,p=v*(1-s),q=v*(1-f*s),t=v*(1-(1-f)*s),a=[[v,t,p],[q,v,p],[p,v,t],[p,q,v],[t,p,v],[v,p,q]][i%6];return '#'+a.map(x=>Math.round(x*255).toString(16).padStart(2,'0')).join('')}
const greys=['#ffffff','#dddddd','#bbbbbb','#999999','#777777','#555555','#333333','#000000'];
const colours=[...greys];for(let row of [[.35,1],[.65,1],[1,1],[1,.72],[1,.45]])for(let column=0;column<8;column++)colours.push(hsv(column/8,row[0],row[1]));
colours.push('#ff0000','#00ff00','#0000ff','#00ffff','#ff00ff','#ffff00','#000000','#ffffff');
let selected=0,connected=false,hasReading=false;
async function api(path,body){let r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)}),j=await r.json();if(!r.ok)throw Error(j.error);return j}
function render(){document.body.style.background=colours[selected];paletteElement.innerHTML=colours.map((colour,index)=>`<div class="swatch ${index===selected?'selected':''}" style="background:${colour}"></div>`).join('');statusElement.textContent=colours[selected]}
async function capture(){if(!connected||!hasReading){statusElement.textContent='Connect the serial device and wait for data first';return}try{let j=await api('/capture',{colour:colours[selected]});statusElement.textContent=`Captured ${colours[selected]} — ${j.samples} samples`;setTimeout(render,1200)}catch(e){statusElement.textContent=e}}
async function pollConnection(){try{let r=await fetch('/state'),j=await r.json();connected=j.connected;hasReading=!!j.reading;if(!connected)statusElement.textContent='Serial device not connected'}catch(e){connected=false;hasReading=false}setTimeout(pollConnection,500)}
document.addEventListener('keydown',event=>{let row=Math.floor(selected/8),column=selected%8,rowCount=colours.length/8;if(event.key==='ArrowLeft')column=(column+7)%8;else if(event.key==='ArrowRight')column=(column+1)%8;else if(event.key==='ArrowUp')row=(row+rowCount-1)%rowCount;else if(event.key==='ArrowDown')row=(row+1)%rowCount;else if(event.key==='Enter'||event.key===' '){event.preventDefault();capture();return}else return;event.preventDefault();selected=row*8+column;render()});
render();pollConnection();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def send_json(self, value, status=200):
        data = json.dumps(value).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/":
            data = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        elif self.path == "/reference":
            data = REFERENCE_PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        elif self.path == "/ports":
            ports = [item.device for item in list_ports.comports()] if list_ports else []
            self.send_json({"ports": ports})
        elif self.path == "/state":
            with STATE.lock:
                self.send_json({"reading": STATE.latest, "samples": len(STATE.samples),
                                "error": STATE.error, "port": STATE.port,
                                "connected": STATE.connection is not None})
        else:
            self.send_json({"error": "Not found"}, 404)

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length", 0))
            body = json.loads(self.rfile.read(length) or b"{}")
            if self.path == "/connect":
                STATE.connect(body["port"])
                result = {"ok": True, "port": body["port"]}
            elif self.path == "/capture":
                with STATE.lock:
                    if STATE.connection is None:
                        raise ValueError("Serial device is not connected")
                    if STATE.latest is None:
                        raise ValueError("No sensor reading received yet")
                    colour = body["colour"].lstrip("#")
                    target = tuple(int(colour[index:index + 2], 16) for index in (0, 2, 4))
                    STATE.samples.append((STATE.latest, target))
                    result = {"samples": len(STATE.samples)}
            elif self.path == "/clear":
                with STATE.lock:
                    STATE.samples.clear()
                result = {"samples": 0}
            elif self.path == "/generate":
                with STATE.lock:
                    write_header(STATE.samples)
                result = {"message": f"Wrote {HEADER}. Rebuild and upload the firmware."}
            else:
                raise ValueError("Unknown request")
            self.send_json(result)
        except Exception as error:
            self.send_json({"error": str(error)}, 400)


if __name__ == "__main__":
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    url = f"http://{HOST}:{PORT}"
    print(f"APDS9960 calibration app: {url}")
    webbrowser.open(url, new=2)
    webbrowser.open(url + "/reference", new=2)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        STATE.disconnect()
        server.server_close()
