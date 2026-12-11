#!/usr/bin/python3
"""
Surveillance télécommandée pour le robot MR-25
----------------------------------------------
- Flux vidéo MJPEG (Pi Camera via picamera2, sinon webcam USB via OpenCV)
- Pilotage depuis une page web (boutons maintenus, flèches du clavier)
- Sécurités : arrêt si plus de commande reçue, arrêt si obstacle devant

À placer dans le dossier MR25 (à côté de MR25.py et calibration_moteurs.txt)
et à lancer depuis ce dossier :   python3 surveillance.py
Puis ouvrir : http://10.3.141.1:8000
"""

import io
import time
import threading
from functools import wraps
from threading import Condition

from flask import Flask, Response, request, jsonify, render_template_string

import MR25

# ───────────────────────── Réglages ─────────────────────────
USER = "robot"
PASSWORD = "changez-moi"      # CHANGEZ CE MOT DE PASSE
PORT = 8000

WIDTH, HEIGHT, FPS = 640, 480, 15
ROTATE_180 = True             # True si la caméra est montée à l'envers
SPEED_MOVE = 45               # vitesse avancer/reculer (0-100)
SPEED_TURN = 40               # vitesse de rotation
OBSTACLE_MM = 40              # arrêt si obstacle plus proche (capteurs 2,3,4)
WATCHDOG_S = 0.6              # arrêt si aucune commande depuis ce délai

# ───────────────────────── Caméra ─────────────────────────


class Camera:
    """Fournit la dernière image JPEG. picamera2 en priorité, OpenCV sinon."""

    def __init__(self):
        self.frame = None
        self.condition = Condition()
        try:
            self._start_picamera2()
            print("Caméra : Pi Camera (picamera2)")
        except Exception as e:
            print("picamera2 indisponible (%s), essai webcam USB..." % e)
            self._start_opencv()
            print("Caméra : webcam USB (OpenCV)")

    def _publish(self, jpeg):
        with self.condition:
            self.frame = jpeg
            self.condition.notify_all()

    def _start_picamera2(self):
        from picamera2 import Picamera2
        from picamera2.encoders import JpegEncoder
        from picamera2.outputs import FileOutput

        camera = self

        class Output(io.BufferedIOBase):
            def write(self, buf):
                camera._publish(bytes(buf))

        self.picam2 = Picamera2()
        from libcamera import Transform
        config = self.picam2.create_video_configuration(
            main={"size": (WIDTH, HEIGHT)},
            controls={"FrameRate": FPS},
            transform=Transform(hflip=ROTATE_180, vflip=ROTATE_180),
        )
        self.picam2.configure(config)
        self.picam2.start_recording(JpegEncoder(), FileOutput(Output()))

    def _start_opencv(self):
        import cv2

        cap = cv2.VideoCapture(0)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        if not cap.isOpened():
            raise RuntimeError("Aucune caméra détectée")

        def loop():
            while True:
                ok, img = cap.read()
                if ok:
                    if ROTATE_180:
                        img = cv2.rotate(img, cv2.ROTATE_180)
                    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
                    if ok:
                        self._publish(jpg.tobytes())
                time.sleep(1.0 / FPS)

        threading.Thread(target=loop, daemon=True).start()

    def stream(self):
        while True:
            with self.condition:
                self.condition.wait()
                frame = self.frame
            yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n")


# ───────────────────────── Robot ─────────────────────────
# Le port série est unique : on protège tous les appels MR25 par un verrou.
robot_lock = threading.Lock()
state = {"cmd": "stop", "last": time.time()}


def apply_command(cmd):
    with robot_lock:
        if cmd == "forward":
            MR25.forward(SPEED_MOVE)
        elif cmd == "back":
            MR25.back(SPEED_MOVE)
        elif cmd == "left":
            MR25.turnLeft(SPEED_TURN)
        elif cmd == "right":
            MR25.turnRight(SPEED_TURN)
        else:
            cmd = "stop"
            MR25.stop()
    state["cmd"] = cmd


def safety_loop():
    """Arrêt automatique : perte de connexion ou obstacle devant."""
    while True:
        time.sleep(0.2)
        if state["cmd"] == "stop":
            continue
        if time.time() - state["last"] > WATCHDOG_S:
            apply_command("stop")
            continue
        if state["cmd"] == "forward":
            with robot_lock:
                d = [MR25.proxSensor(i) for i in (2, 3, 4)]
            if any(v is not None and v < OBSTACLE_MM for v in d):
                apply_command("stop")


# ───────────────────────── Web ─────────────────────────
app = Flask(__name__)
camera = None


def requires_auth(f):
    @wraps(f)
    def wrapper(*args, **kwargs):
        a = request.authorization
        if not a or a.username != USER or a.password != PASSWORD:
            return Response("Authentification requise", 401,
                            {"WWW-Authenticate": 'Basic realm="MR-25"'})
        return f(*args, **kwargs)
    return wrapper


PAGE = """<!doctype html>
<html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MR-25 Surveillance</title>
<style>
 body{font-family:sans-serif;background:#111;color:#eee;text-align:center;margin:0;padding:8px}
 img{width:100%;max-width:640px;border-radius:8px;background:#000}
 .pad{display:grid;grid-template-columns:repeat(3,80px);gap:8px;justify-content:center;margin:12px 0}
 button{height:80px;font-size:28px;border:0;border-radius:12px;background:#2d5;color:#000;
        touch-action:none;user-select:none}
 button:active{background:#fc3}
 #stop{background:#e44}
 #status{font-size:14px;opacity:.8}
</style></head><body>
<h2>MR-25</h2>
<img src="/video" alt="flux vidéo">
<div class="pad">
 <span></span><button data-c="forward">▲</button><span></span>
 <button data-c="left">◀</button><button id="stop" data-c="stop">■</button><button data-c="right">▶</button>
 <span></span><button data-c="back">▼</button><span></span>
</div>
<div id="status">…</div>
<script>
let timer=null, current="stop";
function send(c){ fetch("/cmd?c="+c,{method:"POST"}).catch(()=>{}); }
function start(c){ stopHold(false); current=c; send(c); if(c!="stop") timer=setInterval(()=>send(c),200); }
function stopHold(notify=true){ if(timer){clearInterval(timer);timer=null;} if(notify){send("stop");} }
document.querySelectorAll("button").forEach(b=>{
  const c=b.dataset.c;
  b.addEventListener("pointerdown",e=>{e.preventDefault();start(c);});
  ["pointerup","pointerleave","pointercancel"].forEach(ev=>b.addEventListener(ev,()=>{ if(c!="stop") stopHold(); }));
});
const keys={ArrowUp:"forward",ArrowDown:"back",ArrowLeft:"left",ArrowRight:"right"," ":"stop"};
let down=null;
addEventListener("keydown",e=>{ const c=keys[e.key]; if(c&&down!==e.key){down=e.key;start(c);e.preventDefault();} });
addEventListener("keyup",e=>{ if(keys[e.key]&&down===e.key){down=null;stopHold();} });
async function status(){
  try{ const s=await (await fetch("/status")).json();
    document.getElementById("status").textContent=
      "Batterie : "+s.battery.toFixed(2)+" V  |  Capteurs avant : "+s.prox.join(" / ")+" mm";
  }catch(e){ document.getElementById("status").textContent="Connexion perdue"; }
}
setInterval(status,3000); status();
</script></body></html>"""


@app.route("/")
@requires_auth
def index():
    return render_template_string(PAGE)


@app.route("/video")
@requires_auth
def video():
    return Response(camera.stream(),
                    mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/cmd", methods=["POST"])
@requires_auth
def cmd():
    c = request.args.get("c", "stop")
    state["last"] = time.time()
    if c != state["cmd"] or c == "stop":
        apply_command(c)
    return jsonify(ok=True)


@app.route("/status")
@requires_auth
def status():
    with robot_lock:
        v = MR25.battery()
        prox = [MR25.proxSensor(i) for i in (2, 3, 4)]
    return jsonify(battery=v, prox=prox)


if __name__ == "__main__":
    camera = Camera()
    threading.Thread(target=safety_loop, daemon=True).start()
    try:
        app.run(host="0.0.0.0", port=PORT, threaded=True)
    finally:
        apply_command("stop")
