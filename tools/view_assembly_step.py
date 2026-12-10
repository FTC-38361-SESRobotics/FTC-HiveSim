"""[已废弃作“看真车”用途] 减面网格不是 CAD。\n\n在浏览器里打开 StarterBot 总装预览（可旋转/缩放）。

不依赖 SolidWorks / pyglet。使用本机已三角化的 STEP 缓存减面 GLB。

用法（在 local/ 下）::
    python tools/view_assembly_step.py
"""
from __future__ import annotations

import argparse
import http.server
import socketserver
import threading
import time
import webbrowser
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT / "src" / "biobuzz_sim" / "assets" / "robots" / "gobilda_starterbot_mecanum"
CACHE = ASSET / "preview" / "_step_tol5_meters.npz"
VIEW_GLB = ASSET / "preview" / "assembly_view_120k.glb"
VIEW_HTML = ASSET / "preview" / "assembly_view.html"


def _log(msg: str) -> None:
    print(msg, flush=True)


def ensure_view_mesh(target_faces: int, rebuild: bool = False) -> Path:
    import trimesh
    import fast_simplification as fs

    if rebuild and VIEW_GLB.exists():
        VIEW_GLB.unlink()
    if VIEW_GLB.is_file() and VIEW_GLB.stat().st_size > 1_000_000 and not rebuild:
        _log(f"reuse {VIEW_GLB.name}")
        return VIEW_GLB
    if not CACHE.is_file():
        raise SystemExit(f"missing {CACHE}\n先跑: python tools/build_starterbot_parts.py")
    _log(f"load {CACHE.name} …")
    data = np.load(CACHE)
    v = np.asarray(data["v"], dtype=np.float64)
    f = np.asarray(data["f"], dtype=np.int64)
    _log(f"  faces={len(f)}")
    _log(f"decimate → {target_faces} …")
    v2, f2 = fs.simplify(v, f, target_count=int(target_faces))
    _log(f"  faces={len(f2)}")
    mesh = trimesh.Trimesh(vertices=v2, faces=f2, process=False)
    mesh.visual.face_colors = [180, 180, 185, 255]
    VIEW_GLB.parent.mkdir(parents=True, exist_ok=True)
    mesh.export(VIEW_GLB)
    mesh.export(VIEW_GLB.with_suffix(".obj"))
    _log(f"wrote {VIEW_GLB}")
    return VIEW_GLB


def write_html() -> Path:
    html = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8"/>
  <title>StarterBot 总装预览</title>
  <style>
    html, body { margin:0; height:100%; background:#1a1c1f; color:#ddd;
      font-family: system-ui, sans-serif; overflow:hidden; }
    #c { width:100%; height:100%; display:block; }
    #hud { position:fixed; left:12px; top:12px; background:rgba(0,0,0,.55);
      padding:8px 12px; border-radius:8px; font-size:13px; line-height:1.45;
      pointer-events:none; }
  </style>
  <script type="importmap">
  {
    "imports": {
      "three": "https://unpkg.com/three@0.160.0/build/three.module.js",
      "three/addons/": "https://unpkg.com/three@0.160.0/examples/jsm/"
    }
  }
  </script>
</head>
<body>
  <div id="hud">StarterBot 总装预览（STEP 减面）<br/>
    左键旋转 · 滚轮缩放 · 右键平移</div>
  <canvas id="c"></canvas>
  <script type="module">
    import * as THREE from 'three';
    import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
    import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

    const canvas = document.getElementById('c');
    const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    renderer.setSize(innerWidth, innerHeight);
    renderer.outputColorSpace = THREE.SRGBColorSpace;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x1a1c1f);
    const camera = new THREE.PerspectiveCamera(50, innerWidth/innerHeight, 0.01, 50);
    camera.position.set(0.55, 0.35, 0.7);

    const controls = new OrbitControls(camera, canvas);
    controls.enableDamping = true;
    controls.target.set(0, 0.12, 0);

    scene.add(new THREE.HemisphereLight(0xffffff, 0x334455, 1.1));
    const key = new THREE.DirectionalLight(0xffffff, 1.0);
    key.position.set(1.2, 2.0, 0.8);
    scene.add(key);
    const fill = new THREE.DirectionalLight(0x99aacc, 0.45);
    fill.position.set(-1.5, 0.8, -1.0);
    scene.add(fill);
    const grid = new THREE.GridHelper(1.5, 15, 0x445566, 0x2a3038);
    scene.add(grid);

    const hud = document.getElementById('hud');
    hud.innerHTML += '<br/>加载中…';
    const loader = new GLTFLoader();
    loader.load('./assembly_view_120k.glb', (gltf) => {
      const root = gltf.scene;
      scene.add(root);
      const box = new THREE.Box3().setFromObject(root);
      const size = box.getSize(new THREE.Vector3());
      const center = box.getCenter(new THREE.Vector3());
      controls.target.copy(center);
      const dist = Math.max(size.x, size.y, size.z) * 1.6;
      camera.position.copy(center).add(new THREE.Vector3(dist, dist*0.55, dist));
      controls.update();
      hud.innerHTML = 'StarterBot 总装预览（STEP 减面）<br/>左键旋转 · 滚轮缩放 · 右键平移';
    }, undefined, (err) => {
      hud.innerHTML = '加载失败: ' + err;
      console.error(err);
    });

    addEventListener('resize', () => {
      camera.aspect = innerWidth / innerHeight;
      camera.updateProjectionMatrix();
      renderer.setSize(innerWidth, innerHeight);
    });
    (function tick(){
      requestAnimationFrame(tick);
      controls.update();
      renderer.render(scene, camera);
    })();
  </script>
</body>
</html>
"""
    VIEW_HTML.write_text(html, encoding="utf-8")
    return VIEW_HTML


class _Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(VIEW_HTML.parent), **kwargs)

    def log_message(self, fmt: str, *args) -> None:  # noqa: A003
        pass


def serve_and_open(port: int = 8765) -> None:
    write_html()
    httpd = socketserver.TCPServer(("127.0.0.1", port), _Handler)
    httpd.allow_reuse_address = True
    thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    thread.start()
    url = f"http://127.0.0.1:{port}/{VIEW_HTML.name}"
    _log(f"浏览器打开: {url}")
    _log("左键旋转 · 滚轮缩放 · 右键平移 · 本窗口 Ctrl+C 结束")
    webbrowser.open(url)
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--faces", type=int, default=120_000)
    ap.add_argument("--rebuild", action="store_true")
    ap.add_argument("--port", type=int, default=8765)
    args = ap.parse_args()
    ensure_view_mesh(args.faces, rebuild=args.rebuild)
    serve_and_open(args.port)


if __name__ == "__main__":
    main()
