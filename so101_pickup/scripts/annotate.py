#!/usr/bin/env python3
"""Draw trash boxes in the browser; saves YOLO labels. Loopback only.

  ~/robot-arm/.venv/bin/python scripts/annotate.py        # then open http://127.0.0.1:8092/
  from a laptop: ssh -L 8092:127.0.0.1:8092 <pi>

Label what is really there, without looking at any model output: model-suggested boxes would
bias the accuracy measurement. "No trash" saves an empty label; skipped images stay unlabelled
and are never scored.
"""
import argparse
import json
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup import dataset as ds  # noqa: E402

PAGE = """<!doctype html><meta charset=utf-8><title>Annotate trash</title><style>
body{font:15px sans-serif;margin:16px;background:#1b1b1b;color:#eee}canvas{cursor:crosshair;max-width:100%;border:1px solid #666}
button{font:inherit;padding:8px 14px;margin:8px 6px 0 0}</style><div id=info></div><canvas id=c></canvas><br>
<button id=save>Save boxes (s)</button><button id=none>No trash (n)</button><button id=undo>Undo (u)</button>
<button id=prev>Back</button><button id=next>Skip</button><p id=msg></p><script>
let L=[],i=0,B=[],d=null,im=new Image();const $=x=>document.getElementById(x),c=$('c'),g=c.getContext('2d');
function draw(){g.drawImage(im,0,0);g.lineWidth=2;g.strokeStyle='#0f0';for(const b of B.concat(d?[d]:[]))g.strokeRect(b[0],b[1],b[2]-b[0],b[3]-b[1])}
function show(){if(!L.length){$('info').textContent='No images yet';return}const x=L[i];d=null;
$('info').textContent=(i+1)+'/'+L.length+'  '+x.stem+'  '+(x.boxes===null?'UNLABELLED':x.boxes.length+' boxes')+'   unlabelled left: '+L.filter(y=>y.boxes===null).length;
im=new Image();im.onload=()=>{c.width=im.width;c.height=im.height;B=(x.boxes||[]).map(b=>[b[0]*im.width,b[1]*im.height,b[2]*im.width,b[3]*im.height]);draw()};im.src='/image/'+encodeURIComponent(x.stem)}
function at(e){const r=c.getBoundingClientRect();return[Math.min(Math.max((e.clientX-r.left)*c.width/r.width,0),c.width),Math.min(Math.max((e.clientY-r.top)*c.height/r.height,0),c.height)]}
c.onpointerdown=e=>{const p=at(e);d=[p[0],p[1],p[0],p[1]];c.setPointerCapture(e.pointerId)};
c.onpointermove=e=>{if(d){const p=at(e);d[2]=p[0];d[3]=p[1];draw()}};
c.onpointerup=()=>{if(!d)return;const b=[Math.min(d[0],d[2]),Math.min(d[1],d[3]),Math.max(d[0],d[2]),Math.max(d[1],d[3])];d=null;if(b[2]-b[0]>4&&b[3]-b[1]>4)B.push(b);draw()};
async function save(boxes){const x=L[i],n=boxes.map(b=>[b[0]/c.width,b[1]/c.height,b[2]/c.width,b[3]/c.height]);
const r=await fetch('/label/'+encodeURIComponent(x.stem),{method:'POST',body:JSON.stringify(n)});if(!r.ok){$('msg').textContent='NOT SAVED: '+await r.text();return}
$('msg').textContent='saved '+x.stem;x.boxes=n;step(1)}
function step(k){i=Math.min(Math.max(i+k,0),L.length-1);show()}
$('save').onclick=()=>B.length?save(B):$('msg').textContent='Draw a box, or press "No trash"';$('none').onclick=()=>save([]);
$('undo').onclick=()=>{B.pop();draw()};$('prev').onclick=()=>step(-1);$('next').onclick=()=>step(1);
onkeydown=e=>({s:$('save'),n:$('none'),u:$('undo'),ArrowLeft:$('prev'),ArrowRight:$('next')}[e.key]?.click());
fetch('/list').then(r=>r.json()).then(j=>{L=j;i=Math.max(0,L.findIndex(x=>x.boxes===null));show()})</script>"""


def make_server(root: Path, port: int) -> ThreadingHTTPServer:
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            stems = {p.stem: p for p in (root / "images").glob("*.jpg")}
            if self.path == "/":
                return self._send(200, "text/html", PAGE.encode())
            if self.path == "/list":
                lab = ds.scan(root).labelled
                return self._send(200, "application/json", json.dumps(
                    [{"stem": s, "boxes": lab.get(s)} for s in sorted(stems)]).encode())
            stem = unquote(self.path.removeprefix("/image/"))
            if self.path.startswith("/image/") and stem in stems:
                return self._send(200, "image/jpeg", stems[stem].read_bytes())
            self._send(404, "text/plain", b"not found")

        def do_POST(self):
            try:
                n = int(self.headers.get("Content-Length", 0))
                if not self.path.startswith("/label/") or n > 100_000:
                    raise ValueError("bad request")
                ds.write_label(root, unquote(self.path.removeprefix("/label/")), json.loads(self.rfile.read(n)))
            except (ValueError, TypeError) as exc:
                return self._send(400, "text/plain", str(exc).encode())
            self._send(200, "text/plain", b"ok")

    return ThreadingHTTPServer(("127.0.0.1", port), H)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=Path.home() / "so101-data" / "validation")
    ap.add_argument("--port", type=int, default=8092)
    a = ap.parse_args()
    srv = make_server(a.root, a.port)
    print(f"annotate {a.root} at http://127.0.0.1:{a.port}/  (Ctrl-C to stop)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
