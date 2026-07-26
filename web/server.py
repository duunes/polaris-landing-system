#!/usr/bin/env python3

import argparse
import base64
import hashlib
import json
import logging
import math
import os
import shutil
import struct
import time
from datetime import datetime, timezone
from http import server
from pathlib import Path
from socketserver import ThreadingMixIn
from threading import Lock
from urllib.parse import urlparse


PAGE = """<!doctype html>
<html lang="de">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Polaris Beacon Debug</title>
<style>
*{box-sizing:border-box} body{margin:0;background:#0b0e12;color:#e8edf2;
font-family:system-ui,sans-serif}.wrap{width:min(1200px,100%);margin:auto;padding:20px}
h1{font-size:24px;margin:0 0 14px}.camera{position:relative;background:#000;
border:1px solid #29313b;border-radius:10px;overflow:hidden}
#stream{display:block;width:100%;height:auto}#guidance{position:absolute;inset:0;
width:100%;height:100%;pointer-events:none}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;
margin-top:12px}.card{background:#151a21;border:1px solid #29313b;border-radius:8px;
padding:12px}.label{color:#8f9baa;font-size:12px}.value{font-size:22px;margin-top:3px}
.ok{color:#55d68b}.bad{color:#ff6b6b}.legend{color:#aab4c0;font-size:14px;
line-height:1.6;margin-top:14px}a{color:#71b7ff}
</style>
</head>
<body><main class="wrap">
<h1>Polaris Landing System – Live Blob Debug</h1>
<div class="camera"><img id="stream" src="/stream.mjpg" alt="Livebild">
<canvas id="guidance"></canvas></div>
<div class="grid">
 <div class="card"><div class="label">Beacon</div><div id="detected" class="value">–</div></div>
 <div class="card"><div class="label">Confidence</div><div id="confidence" class="value">–</div></div>
 <div class="card"><div class="label">Blob-Kandidaten</div><div id="blobs" class="value">–</div></div>
 <div class="card"><div class="label">Gematchte LEDs</div><div id="matched" class="value">–</div></div>
 <div class="card"><div class="label">Detector-Latenz</div><div id="latency" class="value">–</div></div>
 <div class="card"><div class="label">Kamera-FPS</div><div id="fps" class="value">–</div></div>
 <div class="card"><div class="label">Temporal-Fenster</div><div id="temporal" class="value">–</div></div>
 <div class="card"><div class="label">Track / Ringe</div><div id="track" class="value">–</div></div>
 <div class="card"><div class="label">Bildfehler X / Y</div><div id="errorxy" class="value">–</div></div>
 <div class="card"><div class="label">Simulierter Korrekturbefehl</div><div id="command" class="value">–</div></div>
</div>
<div class="legend">Orange: akzeptierter Blob · Gelb: Subpixel-Zentrum ·
Grün: geometrisch gematchte LED · Violett: Beacon-Zentrum ·
Türkis: Sollpfeil zur Bildmitte · Spur: gefilterte Zielhistorie ·
<a href="/snapshot.jpg" target="_blank">Snapshot öffnen</a> ·
<a href="/annotate">Muster anlernen</a> ·
<a href="/api/status" target="_blank">Status JSON</a></div>
</main>
<script>
const streamImage=document.getElementById('stream');
const guidance=document.getElementById('guidance');
const guidanceContext=guidance.getContext('2d');
const targetTrail=[];
let reconnectTimer;
function reconnectStream(){
 clearTimeout(reconnectTimer);
 streamImage.src='/stream.mjpg?t='+Date.now();
}
streamImage.onerror=()=>{reconnectTimer=setTimeout(reconnectStream,1000)};
window.addEventListener('online',reconnectStream);
function drawArrow(x1,y1,x2,y2,color){
 const angle=Math.atan2(y2-y1,x2-x1),head=18;
 guidanceContext.beginPath();guidanceContext.moveTo(x1,y1);
 guidanceContext.lineTo(x2,y2);guidanceContext.strokeStyle=color;
 guidanceContext.lineWidth=4;guidanceContext.stroke();
 guidanceContext.beginPath();guidanceContext.moveTo(x2,y2);
 guidanceContext.lineTo(x2-head*Math.cos(angle-.55),y2-head*Math.sin(angle-.55));
 guidanceContext.lineTo(x2-head*Math.cos(angle+.55),y2-head*Math.sin(angle+.55));
 guidanceContext.closePath();guidanceContext.fillStyle=color;guidanceContext.fill();
}
function renderGuidance(s){
 const width=streamImage.naturalWidth||960,height=streamImage.naturalHeight||600;
 if(guidance.width!==width||guidance.height!==height){
  guidance.width=width;guidance.height=height;targetTrail.length=0;
 }
 guidanceContext.clearRect(0,0,width,height);
 const cx=width/2,cy=height/2;
 guidanceContext.strokeStyle='rgba(255,255,255,.8)';guidanceContext.lineWidth=2;
 guidanceContext.beginPath();guidanceContext.arc(cx,cy,18,0,Math.PI*2);
 guidanceContext.moveTo(cx-28,cy);guidanceContext.lineTo(cx+28,cy);
 guidanceContext.moveTo(cx,cy-28);guidanceContext.lineTo(cx,cy+28);
 guidanceContext.stroke();
 if((!s.track_locked&&!s.coarse_detected)||!Number.isFinite(s.center_x_px)||!Number.isFinite(s.center_y_px)){
  document.getElementById('errorxy').textContent='kein Lock';
  document.getElementById('command').textContent='HOLD';
  return;
 }
 const sourceWidth=s.image_width_px||1280,sourceHeight=s.image_height_px||800;
 const tx=s.center_x_px*width/sourceWidth,ty=s.center_y_px*height/sourceHeight;
 targetTrail.push({x:tx,y:ty});if(targetTrail.length>80)targetTrail.shift();
 guidanceContext.beginPath();
 targetTrail.forEach((p,i)=>i?guidanceContext.lineTo(p.x,p.y):
                                   guidanceContext.moveTo(p.x,p.y));
 guidanceContext.strokeStyle='rgba(113,183,255,.65)';guidanceContext.lineWidth=3;
 guidanceContext.stroke();
 const guidanceColor=s.coarse_detected?'#ff9f43':
  (s.track_state==='COAST'?'#ffd166':'#28e0d1');
 drawArrow(cx,cy,tx,ty,guidanceColor);
 guidanceContext.beginPath();guidanceContext.arc(tx,ty,10,0,Math.PI*2);
 guidanceContext.fillStyle=guidanceColor;
 guidanceContext.fill();
 const errorX=s.center_x_px-sourceWidth/2,errorY=s.center_y_px-sourceHeight/2;
 const commandX=Math.max(-1,Math.min(1,errorX/(sourceWidth*.5)));
 const commandY=Math.max(-1,Math.min(1,errorY/(sourceHeight*.5)));
 document.getElementById('errorxy').textContent=
  Math.round(errorX)+' / '+Math.round(errorY)+' px';
 document.getElementById('command').textContent=
  'X '+commandX.toFixed(2)+' · Y '+commandY.toFixed(2);
}
function updateStatus(s){
  const d=document.getElementById('detected');
  d.textContent=s.detected?'ERKANNT':(s.coarse_detected?'COARSE':'NEIN');
  d.className='value '+((s.detected||s.coarse_detected)?'ok':'bad');
  confidence.textContent=(s.confidence??0).toFixed(2);
  blobs.textContent=s.candidate_blobs??0; matched.textContent=s.matched_leds??0;
  latency.textContent=(s.processing_time_ms??0).toFixed(1)+' ms';
  fps.textContent=(s.camera_fps??0).toFixed(1);
  temporal.textContent=(s.temporal_used?'AKTIV ':'WARMUP ')+(s.temporal_frame_count??0);
  track.textContent=(s.track_state??'SEARCH')+' / '+(s.visible_ring_count??0);
  renderGuidance(s);
}
let statusSocket,reconnectDelay=500,statusReconnectTimer;
function connectStatusSocket(){
 clearTimeout(statusReconnectTimer);
 const protocol=location.protocol==='https:'?'wss':'ws';
 statusSocket=new WebSocket(protocol+'://'+location.host+'/ws/status');
 statusSocket.onopen=()=>{reconnectDelay=500};
 statusSocket.onmessage=event=>{
  try{updateStatus(JSON.parse(event.data))}
  catch(e){console.warn('Ungültige Polaris-Telemetrie',e)}
 };
 statusSocket.onerror=()=>statusSocket.close();
 statusSocket.onclose=()=>{
  detected.textContent='OFFLINE';detected.className='value bad';
  statusReconnectTimer=setTimeout(connectStatusSocket,reconnectDelay);
  reconnectDelay=Math.min(5000,reconnectDelay*1.6);
 };
}
connectStatusSocket();
</script></body></html>"""

ANNOTATE_PAGE = """<!doctype html>
<html lang="de"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Polaris Muster anlernen</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#0b0e12;color:#e8edf2;
font-family:system-ui,sans-serif}.wrap{width:min(1200px,100%);margin:auto;padding:20px}
.stage{position:relative;display:inline-block;max-width:100%;background:#000}
#image{display:block;max-width:100%;height:auto}#marks{position:absolute;inset:0;width:100%;height:100%}
button,a{display:inline-block;margin:10px 6px 0 0;padding:10px 14px;border:0;
border-radius:7px;background:#e8edf2;color:#111;text-decoration:none;cursor:pointer}
.primary{background:#55d68b}.danger{background:#ff8c8c}.status{margin-top:12px}
.hint{color:#aab4c0;line-height:1.55}.count{font-size:22px;color:#71b7ff}
</style></head><body><main class="wrap">
<h1>Blinksequenz anlernen</h1>
<p class="hint">Lege Entfernung und sichtbare LED-Anzahl für dieses Profil
fest. Markiere pro eingefrorenem Bild die fünf gerade leuchtenden LEDs.
Teilprofile mit 5 oder 10 LEDs sind für Nah-/Fernbereiche gedacht; 15 LEDs
bilden das vollständige Muster. Punkt- und Ringreihenfolge sind egal.</p>
<div>
 <label>Entfernung: <input id="distance" type="number" min="0.1" step="0.1"
 value="2.0"> m</label>
 <label style="margin-left:16px">Sichtbare LEDs:
  <select id="visibleLeds" onchange="resetSequence()">
   <option value="15">15 (3 Ringe)</option>
   <option value="10">10 (2 Ringe)</option>
   <option value="5">5 (1 Ring)</option>
  </select>
 </label>
</div>
<div class="stage"><img id="image" src="/snapshot.jpg?freeze=1"><canvas id="marks"></canvas></div>
<div>Phase <strong id="phaseNumber">1</strong>/<strong id="phaseTarget">3</strong>:
 <span class="count"><span id="count">0</span>/5</span>
 · übernommene LEDs: <strong id="total">0</strong>/<strong id="ledTarget">15</strong>
 · gespeicherte Ansichten: <strong id="samples">–</strong></div>
<div>
 <button onclick="undo()">Letzten Punkt löschen</button>
 <button class="danger" onclick="resetSequence()">Sequenz verwerfen</button>
 <button onclick="reloadImage()">Anderes Bild für diese Phase</button>
 <button class="primary" id="phaseButton" onclick="acceptPhase()">Phase übernehmen</button>
 <a href="/">Zurück zum Livebild</a>
</div><div id="status" class="status"></div>
</main><script>
const image=document.getElementById('image'),canvas=document.getElementById('marks');
const ctx=canvas.getContext('2d'),points=[],phases=[];
function requiredPhases(){return Number(document.getElementById('visibleLeds').value)/5}
function fit(){canvas.width=image.naturalWidth;canvas.height=image.naturalHeight;draw()}
image.onload=fit;window.addEventListener('resize',draw);
canvas.addEventListener('click',e=>{
 if(points.length>=5)return;
 const r=canvas.getBoundingClientRect();
 points.push({x:(e.clientX-r.left)*canvas.width/r.width,
              y:(e.clientY-r.top)*canvas.height/r.height});draw();
});
function draw(){ctx.clearRect(0,0,canvas.width,canvas.height);
 points.forEach((p,i)=>{ctx.beginPath();ctx.arc(p.x,p.y,9,0,Math.PI*2);
 ctx.fillStyle='rgba(0,255,80,.35)';ctx.fill();ctx.strokeStyle='#00ff66';
 ctx.lineWidth=3;ctx.stroke();ctx.fillStyle='#fff';ctx.font='bold 15px sans-serif';
 ctx.fillText(String(i+1),p.x+11,p.y-11)});count.textContent=points.length}
function undo(){points.pop();draw()}function clearAll(){points.length=0;draw()}
function reloadImage(){clearAll();image.src='/snapshot.jpg?freeze='+Date.now()}
function resetSequence(){phases.length=0;clearAll();updateProgress();reloadImage();
 document.getElementById('status').textContent=
  'Sequenz verworfen. Bitte mit einer neuen Blinkphase beginnen.'}
function updateProgress(){
 const required=requiredPhases();
 phaseNumber.textContent=phases.length+1;total.textContent=phases.length*5;
 phaseTarget.textContent=required;ledTarget.textContent=required*5;
 phaseButton.textContent=phases.length===required-1?'Phase übernehmen und Profil speichern':
  'Phase übernehmen und nächstes Bild einfrieren';
}
function acceptPhase(){
 const status=document.getElementById('status');
 if(points.length!==5){status.textContent='Bitte genau fünf leuchtende LEDs markieren.';return}
 phases.push(points.map(p=>({x:p.x,y:p.y})));clearAll();updateProgress();
 if(phases.length<requiredPhases()){
  status.textContent='Phase übernommen. Jetzt einen anderen leuchtenden Ring markieren.';
  image.src='/snapshot.jpg?freeze='+Date.now();return;
 }
 saveSequence();
}
async function saveSequence(){
 const status=document.getElementById('status');
 // Jeder symmetrische Fünferring hat denselben Beacon-Mittelpunkt. Durch
 // reine Translation bleiben Ringgröße und Form erhalten, Bewegungsversatz
 // zwischen den drei eingefrorenen Bildern verschwindet.
 const centers=phases.map(phase=>({
  x:phase.reduce((s,p)=>s+p.x,0)/phase.length,
  y:phase.reduce((s,p)=>s+p.y,0)/phase.length}));
 const target={x:centers.reduce((s,p)=>s+p.x,0)/centers.length,
              y:centers.reduce((s,p)=>s+p.y,0)/centers.length};
 const combined=[];
 phases.forEach((phase,i)=>phase.forEach(p=>combined.push(
  {x:p.x+target.x-centers[i].x,y:p.y+target.y-centers[i].y})));
 const distance=Number(document.getElementById('distance').value);
 if(!Number.isFinite(distance)||distance<=0){
  status.textContent='Bitte eine gültige Entfernung größer null eingeben.';return;
 }
 status.textContent='Entfernungsprofil wird ausgerichtet und gespeichert …';
 try{const r=await fetch('/api/patterns',{method:'POST',headers:{'Content-Type':'application/json'},
 body:JSON.stringify({points:combined,sequence_phases:phases,
                     distance_m:distance,
                     width:canvas.width,height:canvas.height})});
 const data=await r.json();if(!r.ok)throw Error(data.error||'Speichern fehlgeschlagen');
 samples.textContent=data.sample_count;
 status.textContent='Profil bei '+distance.toFixed(1)+' m gespeichert. Weitere Sequenz markieren '+
  'oder Landing Core neu starten, um das Gesamtmodell zu aktivieren.';
 phases.length=0;clearAll();updateProgress();image.src='/snapshot.jpg?freeze='+Date.now();
 }catch(e){status.textContent='Fehler: '+e.message}
}
async function loadSampleCount(){
 try{const r=await fetch('/api/patterns');const data=await r.json();
 samples.textContent=data.sample_count??0}catch(e){samples.textContent='?'}
}
updateProgress();loadSampleCount();
</script></body></html>"""


class PolarisHandler(server.BaseHTTPRequestHandler):
    publish_dir: Path
    pattern_file: Path
    annotations_dir: Path
    pattern_lock = Lock()

    def do_GET(self):
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            self._send_bytes(PAGE.encode(), "text/html; charset=utf-8")
        elif path == "/annotate":
            self._send_bytes(ANNOTATE_PAGE.encode(), "text/html; charset=utf-8")
        elif path == "/snapshot.jpg":
            self._send_file("latest.jpg", "image/jpeg")
        elif path == "/api/status":
            self._send_status()
        elif path == "/ws/status":
            self._send_status_websocket()
        elif path == "/api/patterns":
            self._send_pattern_status()
        elif path == "/health":
            self._send_health()
        elif path == "/stream.mjpg":
            self._send_stream()
        else:
            self.send_error(404, "Nicht gefunden")

    def do_POST(self):
        if urlparse(self.path).path != "/api/patterns":
            self.send_error(404, "Nicht gefunden")
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0 or length > 65536:
                raise ValueError("Ungültige Nachrichtengröße")
            payload = json.loads(self.rfile.read(length))
            points = payload.get("points", [])
            width, height = int(payload["width"]), int(payload["height"])
            if len(points) not in (5, 10, 15) or width <= 0 or height <= 0:
                raise ValueError("5, 10 oder 15 Punkte und eine gültige Bildgröße sind erforderlich")
            distance_m = float(payload["distance_m"])
            if not math.isfinite(distance_m) or distance_m <= 0:
                raise ValueError("Die Entfernung muss größer null sein")
            coordinates = [(float(point["x"]), float(point["y"])) for point in points]
            if any(not (math.isfinite(x) and math.isfinite(y) and
                        0 <= x < width and 0 <= y < height) for x, y in coordinates):
                raise ValueError("Mindestens ein Punkt liegt außerhalb des Bildes")
            sequence_phases = payload.get("sequence_phases")
            if sequence_phases is not None:
                if (not isinstance(sequence_phases, list) or
                        len(sequence_phases) != len(points) // 5 or
                        any(not isinstance(phase, list) or len(phase) != 5
                            for phase in sequence_phases)):
                    raise ValueError("Das Profil benötigt eine Phase je fünf LEDs")
                sequence_phases = [
                    [(float(point["x"]), float(point["y"])) for point in phase]
                    for phase in sequence_phases
                ]
                if any(not (math.isfinite(x) and math.isfinite(y) and
                            0 <= x < width and 0 <= y < height)
                       for phase in sequence_phases for x, y in phase):
                    raise ValueError("Ein Phasenpunkt liegt außerhalb des Bildes")
            result = self._store_pattern(
                coordinates, width, height, sequence_phases, distance_m)
            self._send_bytes(json.dumps(result).encode(), "application/json")
        except (ValueError, KeyError, TypeError, json.JSONDecodeError) as error:
            self._send_bytes(json.dumps({"error": str(error)}).encode(),
                             "application/json", 400)

    def _store_pattern(self, points, width, height, sequence_phases=None,
                       distance_m=None):
        center_x = sum(point[0] for point in points) / len(points)
        center_y = sum(point[1] for point in points) / len(points)
        rms = math.sqrt(sum((x-center_x)**2 + (y-center_y)**2 for x, y in points)
                        / len(points))
        if rms < 5:
            raise ValueError("Die markierten Punkte liegen zu dicht beieinander")
        normalized = [((x-center_x)/rms, (y-center_y)/rms) for x, y in points]
        timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
        with self.pattern_lock:
            self.annotations_dir.mkdir(parents=True, exist_ok=True)
            image_source = self.publish_dir / "latest.jpg"
            image_name = f"pattern_{timestamp}.jpg"
            if image_source.exists():
                shutil.copy2(image_source, self.annotations_dir / image_name)
            metadata = {"timestamp": timestamp, "image": image_name,
                        "width": width, "height": height, "points_px": points,
                        "normalized_points": normalized,
                        "distance_m": distance_m,
                        "visible_led_count": len(points),
                        "capture_mode": ("three_phase_sequence"
                                         if sequence_phases else "single_frame")}
            if sequence_phases:
                metadata["sequence_phases_px"] = sequence_phases
            (self.annotations_dir / f"pattern_{timestamp}.json").write_text(
                json.dumps(metadata, indent=2), encoding="utf-8")
            samples = self._load_normalized_samples()
            representative = self._representative_pattern(samples)
            profiles = self._load_distance_profiles()
            self.pattern_file.parent.mkdir(parents=True, exist_ok=True)
            part = self.pattern_file.with_suffix(self.pattern_file.suffix + ".part")
            lines = [
                "# Permutation-invariant representative of annotated 2D samples.",
                f"# sample_count: {len(samples)}",
                "# Point order is irrelevant; these are not metric 3D coordinates.",
                "led_model_xy_m:",
            ]
            lines.extend(f"  - [{x:.9f}, {y:.9f}]" for x, y in representative)
            lines.append("led_models_xy_normalized:")
            for sample in samples:
                lines.append("  -")
                lines.extend(f"    - [{x:.9f}, {y:.9f}]" for x, y in sample)
            lines.append("distance_profiles:")
            for profile in profiles:
                lines.append(f"  - distance_m: {profile['distance_m']:.3f}")
                lines.append(
                    f"    visible_led_count: {profile['visible_led_count']}")
            part.write_text("\n".join(lines) + "\n", encoding="utf-8")
            os.replace(part, self.pattern_file)
        return {"saved": True, "point_count": len(points),
                "pattern_file": str(self.pattern_file),
                "sample_count": len(samples),
                "restart_required": True}

    def _load_normalized_samples(self):
        samples = []
        for path in sorted(self.annotations_dir.glob("pattern_*.json")):
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
                points = [(float(x), float(y)) for x, y in data["normalized_points"]]
                if len(points) in (5, 10, 15):
                    samples.append(points)
            except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError):
                logging.warning("Ungültiges Annotationssample ignoriert: %s", path)
        if not samples:
            raise ValueError("Kein gültiges Annotationssample vorhanden")
        return samples

    def _load_distance_profiles(self):
        profiles = []
        for path in sorted(self.annotations_dir.glob("pattern_*.json")):
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
                points = data["normalized_points"]
                if len(points) not in (5, 10, 15):
                    continue
                distance = data.get("distance_m")
                if distance is None:
                    continue
                distance = float(distance)
                if math.isfinite(distance) and distance > 0:
                    profiles.append({
                        "distance_m": distance,
                        "visible_led_count": len(points),
                    })
            except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError):
                continue
        return profiles

    @staticmethod
    def _representative_pattern(samples):
        largest = max(len(sample) for sample in samples)
        samples = [sample for sample in samples if len(sample) == largest]
        if len(samples) == 1:
            return samples[0]

        def fingerprint(sample):
            distances = []
            for left in range(len(sample)):
                for right in range(left + 1, len(sample)):
                    dx = sample[left][0] - sample[right][0]
                    dy = sample[left][1] - sample[right][1]
                    distances.append(math.hypot(dx, dy))
            return sorted(distances)

        fingerprints = [fingerprint(sample) for sample in samples]
        scores = []
        for index, current in enumerate(fingerprints):
            score = 0.0
            for other_index, other in enumerate(fingerprints):
                if index == other_index:
                    continue
                score += math.sqrt(sum((a-b)**2 for a, b in zip(current, other))
                                   / len(current))
            scores.append(score)
        return samples[min(range(len(samples)), key=scores.__getitem__)]

    def _send_bytes(self, data, content_type, status=200):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _send_file(self, name, content_type):
        try:
            self._send_bytes((self.publish_dir / name).read_bytes(), content_type)
        except FileNotFoundError:
            self.send_error(503, "Landing Core liefert noch keine Frames")

    def _send_status(self):
        try:
            data = (self.publish_dir / "status.json").read_bytes()
            json.loads(data)
            self._send_bytes(data, "application/json")
        except (FileNotFoundError, json.JSONDecodeError):
            self._send_bytes(b'{"status":"starting"}', "application/json", 503)

    @staticmethod
    def _websocket_text_frame(payload):
        data = payload if isinstance(payload, bytes) else payload.encode("utf-8")
        length = len(data)
        if length < 126:
            header = bytes((0x81, length))
        elif length <= 0xFFFF:
            header = bytes((0x81, 126)) + struct.pack("!H", length)
        else:
            header = bytes((0x81, 127)) + struct.pack("!Q", length)
        return header + data

    def _send_status_websocket(self):
        if self.headers.get("Upgrade", "").lower() != "websocket":
            self.send_error(426, "WebSocket Upgrade erforderlich")
            return
        key = self.headers.get("Sec-WebSocket-Key")
        if not key:
            self.send_error(400, "Sec-WebSocket-Key fehlt")
            return
        accept = base64.b64encode(hashlib.sha1(
            (key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11")
            .encode("ascii")).digest()).decode("ascii")
        self.send_response(101, "Switching Protocols")
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.end_headers()
        status_path = self.publish_dir / "status.json"
        last_mtime = 0
        try:
            while True:
                try:
                    mtime = status_path.stat().st_mtime_ns
                    if mtime != last_mtime:
                        payload = status_path.read_bytes()
                        json.loads(payload)
                        self.wfile.write(self._websocket_text_frame(payload))
                        self.wfile.flush()
                        last_mtime = mtime
                except (FileNotFoundError, json.JSONDecodeError):
                    pass
                time.sleep(0.03)
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    def _send_health(self):
        image = self.publish_dir / "latest.jpg"
        fresh = image.exists() and time.time() - image.stat().st_mtime < 3.0
        data = json.dumps({"status": "ok" if fresh else "degraded",
                           "landing_core_stream": fresh}).encode()
        self._send_bytes(data, "application/json", 200 if fresh else 503)

    def _send_pattern_status(self):
        self.annotations_dir.mkdir(parents=True, exist_ok=True)
        count = sum(1 for _ in self.annotations_dir.glob("pattern_*.json"))
        self._send_bytes(json.dumps({
            "sample_count": count,
            "pattern_file": str(self.pattern_file),
            "active": self.pattern_file.exists(),
        }).encode(), "application/json")

    def _send_stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        last_mtime = 0
        try:
            while True:
                path = self.publish_dir / "latest.jpg"
                try:
                    mtime = path.stat().st_mtime_ns
                    if mtime != last_mtime:
                        frame = path.read_bytes()
                        self.wfile.write(b"--FRAME\r\nContent-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                        self.wfile.write(frame + b"\r\n")
                        self.wfile.flush()
                        last_mtime = mtime
                except FileNotFoundError:
                    pass
                time.sleep(0.03)
        except (BrokenPipeError, ConnectionResetError):
            return

    def log_message(self, format_, *args):
        logging.info("%s - %s", self.client_address[0], format_ % args)


class ThreadingServer(ThreadingMixIn, server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--publish-dir", type=Path, default=Path("/tmp/polaris-web"))
    parser.add_argument("--pattern-file", type=Path, default=Path(
        "/home/rouven/polaris-landing-system/landing-core/config/learned_pattern.yaml"))
    parser.add_argument("--annotations-dir", type=Path, default=Path(
        "/home/rouven/polaris-landing-system/web/annotations"))
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    PolarisHandler.publish_dir = args.publish_dir
    PolarisHandler.pattern_file = args.pattern_file
    PolarisHandler.annotations_dir = args.annotations_dir
    httpd = ThreadingServer((args.host, args.port), PolarisHandler)
    logging.info("Polaris Web Debug: http://%s:%d", args.host, args.port)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()


if __name__ == "__main__":
    main()
