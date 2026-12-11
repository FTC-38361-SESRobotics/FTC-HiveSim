"""独立 OpenGL 观赛窗：位姿快照驱动，不经 MuJoCo Renderer。

ops 大屏与 Tk 同进程时只用 pygame（GLUT 会抢上下文导致闪退）。
独立脚本可 allow_glut=True。

完善：光照 + 显示列表、场地区域、观赛 HUD、相机快捷键、全屏。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from biobuzz_sim.gui.camera import PRESET_ORDER, OrbitCam
from biobuzz_sim.match import rules as _rules
from biobuzz_sim.physics.field_collision import aframe_leg_boxes
from biobuzz_sim.physics.robot_named import load as load_named_manifest
from biobuzz_sim.present.mesh_load import concat_meshes, load_obj_triangles

FIELD_DIR = (Path(__file__).resolve().parents[1] / "assets" / "field")
NAMED_DIR = (Path(__file__).resolve().parents[1] / "assets" / "robots"
             / "gobilda_starterbot_mecanum" / "meshes" / "named")
PARTS_DIR = NAMED_DIR.parent / "parts"
_GRIP = ("wheel_LF.obj", "wheel_RF.obj", "wheel_LB.obj", "wheel_RB.obj")


def _wgl_get_current():
    """当前 WGL (hdc, ctx)；非 Windows 或失败则 (None, None)。"""
    try:
        import ctypes
        gl = ctypes.WinDLL("opengl32")
        gl.wglGetCurrentDC.restype = ctypes.c_void_p
        gl.wglGetCurrentContext.restype = ctypes.c_void_p
        hdc = gl.wglGetCurrentDC()
        ctx = gl.wglGetCurrentContext()
        if hdc and ctx:
            return hdc, ctx
    except Exception:  # noqa: BLE001
        pass
    return None, None


def _wgl_make_current(hdc, ctx) -> bool:
    if not hdc or not ctx:
        return False
    try:
        import ctypes
        gl = ctypes.WinDLL("opengl32")
        gl.wglMakeCurrent.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        gl.wglMakeCurrent.restype = ctypes.c_int
        return bool(gl.wglMakeCurrent(hdc, ctx))
    except Exception:  # noqa: BLE001
        return False


def default_present_size() -> Tuple[int, int]:
    """按显示器选观赛窗尺寸（优先 1600×900 / 1920×1080，不低于 1280×720）。"""
    try:
        import pygame
        pygame.display.init()
        info = pygame.display.Info()
        sw = int(info.current_w or 1920)
        sh = int(info.current_h or 1080)
        w = min(1920, max(1280, sw - 100))
        h = min(1080, max(720, sh - 140))
        # 保持约 16:9
        if w / max(h, 1) > 1.9:
            w = int(h * 16 / 9)
        elif w / max(h, 1) < 1.5:
            h = int(w * 9 / 16)
        return int(w), int(h)
    except Exception:  # noqa: BLE001
        return 1600, 900


def try_open_present(width: Optional[int] = None, height: Optional[int] = None,
                     title: str = "BIOBUZZ · 观赛大屏",
                     allow_glut: bool = False) -> Optional["PresentWindow"]:
    if width is None or height is None:
        dw, dh = default_present_size()
        width = width or dw
        height = height or dh
    try:
        return PresentWindow(width=width, height=height, title=title,
                             allow_glut=allow_glut)
    except Exception as exc:  # noqa: BLE001
        print(f"[ops] OpenGL 观赛窗不可用，将降级 MuJoCo Renderer：{exc}",
              flush=True)
        return None


class PresentWindow:
    def __init__(self, width: int = 1600, height: int = 900,
                 title: str = "BIOBUZZ · 观赛大屏", allow_glut: bool = False):
        self.width, self.height = int(width), int(height)
        self.title = title
        self._alive = True
        self._drag = False
        self._last_xy = (0, 0)
        self.orbit = OrbitCam("overview")
        self._backend = ""
        self._pygame = None
        self._pending_snap: Optional[dict] = None
        self._pending_orbit: Optional[OrbitCam] = None
        self._assets_ready = False
        self._aframe_boxes = aframe_leg_boxes()
        self._lists: Dict[str, int] = {}
        self._gpu: Dict[str, Tuple] = {}
        self._vbo_ids: List[int] = []
        self._font = None
        self._hud_cache_key = None
        self._hud_tex_top = None      # 顶栏纹理
        self._hud_tex_side = None
        self._hud_tex_foot = None
        self._hud_top_size = (0, 0)
        self._hud_side_size = (0, 0)
        self._hud_foot_size = (0, 0)
        self._hud_band_h = 88
        self._fps_ema = 0.0
        self._fps_t = 0.0
        self._fps_n = 0
        self._fullscreen = False
        self._windowed_size = (self.width, self.height)
        self._preset_cb = None  # optional Callable[[str], None]

        self._pygame_err = ""
        self._gl_hdc = None
        self._gl_ctx = None
        if self._try_pygame():
            self._load_all_assets()
            self._compile_lists()
            return
        if allow_glut and self._try_glut():
            self._load_all_assets()
            self._compile_lists()
            return
        hint = self._pygame_err or "未安装 pygame"
        if sys.version_info >= (3, 14):
            hint += "；Python 3.14 请用: pip install pygame-ce"
        else:
            hint += "；请用: pip install -e \".[present]\" 或 pip install pygame-ce"
        raise RuntimeError(
            f"需要 pygame（与 Tk 同进程不能用 GLUT）：{hint}")

    def set_preset_callback(self, cb) -> None:
        """相机预设切换时通知 dashboard（同步 Tk 轨道）。"""
        self._preset_cb = cb

    def _load_all_assets(self) -> None:
        self._field_batches = self._load_field()
        self._hive_batches = self._load_hives()
        self._robot_struct = self._load_robot_struct()
        self._wheel_meshes = self._load_wheels()
        self._fly_mesh = self._load_flywheel()
        self._assets_ready = True

    # ---------------------------------------------------------------- backends
    def _try_pygame(self) -> bool:
        try:
            import pygame
            from pygame.locals import DOUBLEBUF, OPENGL, RESIZABLE
        except Exception as exc:  # noqa: BLE001
            self._pygame_err = f"import 失败: {exc}"
            return False
        try:
            pygame.init()
            pygame.display.set_caption(self.title)
            self._pygame = pygame
            # 固定管线（glMatrixMode / 光照）需要兼容剖面；默认核芯剖面会 1282。
            try:
                pygame.display.gl_set_attribute(pygame.GL_CONTEXT_MAJOR_VERSION, 2)
                pygame.display.gl_set_attribute(pygame.GL_CONTEXT_MINOR_VERSION, 1)
                pygame.display.gl_set_attribute(
                    pygame.GL_CONTEXT_PROFILE_MASK,
                    pygame.GL_CONTEXT_PROFILE_COMPATIBILITY)
                pygame.display.gl_set_attribute(pygame.GL_DOUBLEBUFFER, 1)
                pygame.display.gl_set_attribute(pygame.GL_DEPTH_SIZE, 24)
            except Exception:  # noqa: BLE001
                pass
            # 不强制 vsync：这台机器上 vsync=1 会把帧率锁到约 27。
            # 刷新由 Tk 的 60Hz after 节流；物理在另一线程，不受绘制等待影响。
            pygame.display.set_mode(
                (self.width, self.height), DOUBLEBUF | OPENGL | RESIZABLE)
            self._capture_gl_current()
            try:
                self._font = pygame.font.SysFont("Consolas", 22)
                self._font_lg = pygame.font.SysFont("Consolas", 36, bold=True)
                self._font_sm = pygame.font.SysFont("Microsoft YaHei UI", 16)
            except Exception:  # noqa: BLE001
                self._font = pygame.font.Font(None, 22)
                self._font_lg = pygame.font.Font(None, 36)
                self._font_sm = pygame.font.Font(None, 18)
            self._backend = "pygame"
            self._init_gl_state()
            print(f"[ops] 观赛窗 {self.width}×{self.height} (pygame/OpenGL)",
                  flush=True)
            return True
        except Exception as exc:  # noqa: BLE001
            self._pygame_err = f"建窗失败: {exc}"
            try:
                pygame.display.quit()
            except Exception:  # noqa: BLE001
                pass
            return False

    def _try_glut(self) -> bool:
        try:
            from OpenGL.GLUT import (
                glutCreateWindow, glutDisplayFunc, glutInit,
                glutInitDisplayMode, glutInitWindowSize, glutMouseFunc,
                glutMotionFunc, glutReshapeFunc, glutSetWindowTitle,
                GLUT_DEPTH, GLUT_DOUBLE, GLUT_RGBA,
            )
        except Exception:
            return False
        glutInit(sys.argv)
        glutInitDisplayMode(GLUT_RGBA | GLUT_DOUBLE | GLUT_DEPTH)
        glutInitWindowSize(self.width, self.height)
        glutCreateWindow(self.title.encode("utf-8", errors="ignore"))
        try:
            glutSetWindowTitle(self.title)
        except Exception:  # noqa: BLE001
            pass
        glutDisplayFunc(self._glut_display)
        glutReshapeFunc(self._glut_reshape)
        glutMouseFunc(self._glut_mouse)
        glutMotionFunc(self._glut_motion)
        self._backend = "glut"
        self._init_gl_state()
        return True

    def _capture_gl_current(self) -> None:
        """记下 pygame 刚建好的 WGL 上下文，供 Tk 抢上下文之后绑回来。"""
        hdc, ctx = _wgl_get_current()
        if hdc and ctx:
            self._gl_hdc, self._gl_ctx = hdc, ctx

    def _bind_gl(self) -> None:
        if self._backend != "pygame":
            return
        if self._gl_hdc and self._gl_ctx:
            _wgl_make_current(self._gl_hdc, self._gl_ctx)

    def _init_gl_state(self) -> None:
        from OpenGL.GL import (
            GL_AMBIENT_AND_DIFFUSE, GL_COLOR_MATERIAL, GL_DEPTH_TEST,
            GL_DIFFUSE, GL_FRONT_AND_BACK, GL_LESS, GL_LIGHT0, GL_LIGHTING,
            GL_MODELVIEW, GL_NORMALIZE, GL_POSITION, GL_PROJECTION,
            glClearColor, glColorMaterial, glDepthFunc, glEnable,
            glLightfv, glLoadIdentity, glMatrixMode, glViewport,
        )
        from OpenGL.GLU import gluPerspective
        self._bind_gl()
        glEnable(GL_DEPTH_TEST)
        glDepthFunc(GL_LESS)
        glEnable(GL_NORMALIZE)
        glEnable(GL_COLOR_MATERIAL)
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE)
        glEnable(GL_LIGHTING)
        glEnable(GL_LIGHT0)
        glLightfv(GL_LIGHT0, GL_POSITION, (2.5, -3.0, 6.0, 1.0))
        glLightfv(GL_LIGHT0, GL_DIFFUSE, (0.95, 0.95, 0.92, 1.0))
        glClearColor(0.06, 0.08, 0.10, 1.0)
        glViewport(0, 0, self.width, self.height)
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        gluPerspective(45.0, max(self.width, 1) / max(self.height, 1), 0.05, 40.0)
        glMatrixMode(GL_MODELVIEW)

    def _compile_lists(self) -> None:
        from OpenGL.GL import (
            GL_ARRAY_BUFFER, GL_COMPILE, GL_STATIC_DRAW,
            glBindBuffer, glBufferData, glColor3f, glDeleteBuffers,
            glDeleteLists, glEndList, glGenBuffers, glGenLists, glNewList,
        )
        for name, lid in list(self._lists.items()):
            try:
                glDeleteLists(lid, 1)
            except Exception:  # noqa: BLE001
                pass
        self._lists.clear()
        if self._vbo_ids:
            try:
                glDeleteBuffers(len(self._vbo_ids), self._vbo_ids)
            except Exception:  # noqa: BLE001
                pass
        self._vbo_ids.clear()
        self._gpu.clear()

        def _upload(key: str, tris, rgb=None) -> None:
            flat = np.ascontiguousarray(tris, dtype=np.float32).reshape(-1, 3)
            if flat.shape[0] < 3:
                return
            vbo = int(glGenBuffers(1))
            glBindBuffer(GL_ARRAY_BUFFER, vbo)
            glBufferData(GL_ARRAY_BUFFER, flat.nbytes, flat, GL_STATIC_DRAW)
            glBindBuffer(GL_ARRAY_BUFFER, 0)
            self._gpu[key] = (vbo, int(flat.shape[0]), rgb)
            self._vbo_ids.append(vbo)

        for i, (tris, rgb) in enumerate(self._field_batches):
            _upload(f"field_{i}", tris, rgb)
        _upload("robot", self._robot_struct)
        for i, mesh in enumerate(self._wheel_meshes):
            _upload(f"wheel_{i}", mesh)
        if len(self._fly_mesh):
            _upload("fly", self._fly_mesh)
        for side, batches in self._hive_batches.items():
            for i, (tris, rgb) in enumerate(batches):
                _upload(f"hive_{side}_{i}", tris, rgb)
        _upload("sphere", _unit_sphere_tris())
        # A 架盒（数量少，仍用显示列表）
        lid = glGenLists(1)
        glNewList(lid, GL_COMPILE)
        glColor3f(0.28, 0.28, 0.30)
        for pos, half in self._aframe_boxes:
            _draw_box(pos, half)
        glEndList()
        self._lists["aframe"] = lid

    # ---------------------------------------------------------------- assets
    def _load_field(self) -> List[Tuple[np.ndarray, Tuple[float, float, float]]]:
        import json
        man_path = FIELD_DIR / "manifest.json"
        out: List[Tuple[np.ndarray, Tuple[float, float, float]]] = []
        if not man_path.is_file():
            return out
        allow = {"tiles", "lines", "perimeter", "frame", "flowers"}
        for m in json.loads(man_path.read_text(encoding="utf-8")).get("meshes", []):
            if m.get("component") not in allow:
                continue
            obj = FIELD_DIR / m["obj"]
            lim = 40_000 if m.get("component") in ("flowers",) else 80_000
            tris = load_obj_triangles(obj, max_tris=lim)
            if not len(tris):
                continue
            col = m.get("color") or [0.7, 0.7, 0.7, 1.0]
            out.append((tris, (float(col[0]), float(col[1]), float(col[2]))))
        return out

    def _load_hives(self) -> Dict[str, List[Tuple[np.ndarray, Tuple[float, float, float]]]]:
        import json
        out: Dict[str, List[Tuple[np.ndarray, Tuple[float, float, float]]]] = {
            "red": [], "blue": [],
        }
        hive_man = FIELD_DIR / "hive_lo" / "manifest_hive.json"
        if not hive_man.is_file():
            return out
        for m in json.loads(hive_man.read_text(encoding="utf-8")).get("meshes", []):
            comp = m.get("component", "")
            side = "red" if comp == "red_hive" else (
                "blue" if comp == "blue_hive" else "")
            if not side:
                continue
            obj = FIELD_DIR / "hive_lo" / Path(m["obj"]).name
            col = m.get("color") or [0.8, 0.8, 0.8, 1.0]
            lim = 12_000 if abs(float(col[0]) - 0.902) > 0.05 else 8_000
            tris = load_obj_triangles(obj, max_tris=lim)
            if not len(tris):
                continue
            out[side].append((tris, (float(col[0]), float(col[1]), float(col[2]))))
        return out

    def _load_robot_struct(self) -> np.ndarray:
        man = load_named_manifest()
        if not man:
            return np.zeros((0, 3), dtype=np.float32)
        parts = []
        budget = 60_000
        used = 0
        for v in man.get("visuals") or []:
            if v.get("class") != "structure":
                continue
            if used >= budget:
                break
            remain = max(200, (budget - used) // 3)
            tris = load_obj_triangles(
                NAMED_DIR / v["file"], max_tris=min(800, remain))
            if not len(tris):
                continue
            parts.append(tris)
            used += len(tris) // 3
        return concat_meshes(parts)

    def _load_wheels(self) -> List[np.ndarray]:
        return [load_obj_triangles(PARTS_DIR / fn, max_tris=8000) for fn in _GRIP]

    def _load_flywheel(self) -> np.ndarray:
        man = load_named_manifest()
        if not man or not man.get("flywheel"):
            return np.zeros((0, 3), dtype=np.float32)
        return load_obj_triangles(
            NAMED_DIR / man["flywheel"]["file"], max_tris=6000)

    # ---------------------------------------------------------------- lifecycle
    @property
    def alive(self) -> bool:
        return self._alive

    def close(self) -> None:
        if not self._alive:
            return
        self._alive = False
        if self._backend == "pygame" and self._pygame is not None:
            try:
                self._pygame.display.quit()
            except Exception:  # noqa: BLE001
                pass

    def poll(self, orbit: OrbitCam) -> bool:
        if not self._alive:
            return False
        if self._backend == "pygame":
            return self._poll_pygame(orbit)
        if self._backend == "glut":
            return self._poll_glut(orbit)
        return False

    def _apply_preset(self, orbit: OrbitCam, name: str) -> None:
        orbit.apply_preset(name)
        if self._preset_cb is not None:
            try:
                self._preset_cb(name)
            except Exception:  # noqa: BLE001
                pass

    def _toggle_fullscreen(self) -> None:
        if self._backend != "pygame" or self._pygame is None:
            return
        pygame = self._pygame
        from pygame.locals import DOUBLEBUF, FULLSCREEN, OPENGL, RESIZABLE
        self._fullscreen = not self._fullscreen
        if self._fullscreen:
            self._windowed_size = (self.width, self.height)
            info = pygame.display.Info()
            pygame.display.set_mode(
                (info.current_w, info.current_h),
                DOUBLEBUF | OPENGL | FULLSCREEN)
            self._resize(info.current_w, info.current_h)
        else:
            w, h = self._windowed_size
            pygame.display.set_mode((w, h), DOUBLEBUF | OPENGL | RESIZABLE)
            self._resize(w, h)
        self._capture_gl_current()
        self._init_gl_state()
        self._compile_lists()

    def _poll_pygame(self, orbit: OrbitCam) -> bool:
        self._bind_gl()
        pygame = self._pygame
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                self.close()
                return False
            if ev.type == pygame.VIDEORESIZE and not self._fullscreen:
                self._resize(ev.w, ev.h)
            elif ev.type == pygame.MOUSEBUTTONDOWN:
                if ev.button == 1:
                    self._drag = True
                    self._last_xy = ev.pos
                elif ev.button == 4:
                    orbit.zoom(0.9)
                elif ev.button == 5:
                    orbit.zoom(1.1)
            elif ev.type == pygame.MOUSEBUTTONUP and ev.button == 1:
                self._drag = False
            elif ev.type == pygame.MOUSEMOTION and self._drag:
                x, y = ev.pos
                orbit.orbit(float(x - self._last_xy[0]),
                            float(y - self._last_xy[1]))
                self._last_xy = (x, y)
            elif ev.type == pygame.KEYDOWN:
                if ev.key == pygame.K_ESCAPE:
                    if self._fullscreen:
                        self._toggle_fullscreen()
                    else:
                        self.close()
                        return False
                elif ev.key == pygame.K_F11:
                    self._toggle_fullscreen()
                elif ev.key in (pygame.K_1, pygame.K_2, pygame.K_3, pygame.K_4,
                                pygame.K_5, pygame.K_6, pygame.K_7, pygame.K_8):
                    idx = ev.key - pygame.K_1
                    if 0 <= idx < len(PRESET_ORDER):
                        self._apply_preset(orbit, PRESET_ORDER[idx])
                elif ev.key == pygame.K_r:
                    self._apply_preset(orbit, "overview")
        self.orbit = orbit
        return True

    def _poll_glut(self, orbit: OrbitCam) -> bool:
        self.orbit = orbit
        try:
            from OpenGL.GLUT import glutMainLoopEvent
            glutMainLoopEvent()
        except Exception:  # noqa: BLE001
            pass
        return self._alive

    def _glut_reshape(self, w, h):
        self._resize(w, h)

    def _glut_mouse(self, button, state, x, y):
        from OpenGL.GLUT import GLUT_DOWN, GLUT_LEFT_BUTTON
        if button == GLUT_LEFT_BUTTON:
            self._drag = state == GLUT_DOWN
            self._last_xy = (x, y)
        if state == GLUT_DOWN and button in (3, 4):
            self.orbit.zoom(0.9 if button == 3 else 1.1)

    def _glut_motion(self, x, y):
        if not self._drag:
            return
        dx = x - self._last_xy[0]
        dy = y - self._last_xy[1]
        self._last_xy = (x, y)
        self.orbit.orbit(float(dx), float(dy))

    def _glut_display(self) -> None:
        if self._pending_snap is not None and self._pending_orbit is not None:
            self._draw_frame(self._pending_snap, self._pending_orbit)
        try:
            from OpenGL.GLUT import glutSwapBuffers
            glutSwapBuffers()
        except Exception:  # noqa: BLE001
            pass

    def _resize(self, w: int, h: int) -> None:
        self._bind_gl()
        from OpenGL.GL import (
            GL_MODELVIEW, GL_PROJECTION, glLoadIdentity, glMatrixMode, glViewport,
        )
        from OpenGL.GLU import gluPerspective
        w, h = max(1, int(w)), max(1, int(h))
        self.width, self.height = w, h
        self._hud_cache_key = None  # 尺寸变了，强制重建顶栏纹理
        glViewport(0, 0, w, h)
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        gluPerspective(45.0, w / h, 0.05, 40.0)
        glMatrixMode(GL_MODELVIEW)

    # ---------------------------------------------------------------- draw
    def draw(self, snap: Dict[str, Any], orbit: OrbitCam) -> None:
        if not self._alive:
            return
        if self._backend == "glut":
            self._pending_snap = snap
            self._pending_orbit = orbit
            try:
                from OpenGL.GLUT import glutPostRedisplay, glutMainLoopEvent
                glutPostRedisplay()
                glutMainLoopEvent()
            except Exception:  # noqa: BLE001
                self._draw_frame(snap, orbit)
            return
        if self._backend == "pygame":
            self._bind_gl()
        self._draw_frame(snap, orbit)
        if self._backend == "pygame":
            self._pygame.display.flip()

    def _call(self, key: str) -> None:
        rec = self._gpu.get(key)
        if rec is not None:
            self._draw_gpu(rec)
            return
        from OpenGL.GL import glCallList
        lid = self._lists.get(key)
        if lid:
            glCallList(lid)

    def _draw_gpu(self, rec) -> None:
        import ctypes
        from OpenGL.GL import (
            GL_ARRAY_BUFFER, GL_FLOAT, GL_TRIANGLES, GL_VERTEX_ARRAY,
            glBindBuffer, glColor3f, glDrawArrays, glEnableClientState,
            glVertexPointer,
        )
        vbo, n, rgb = rec
        if rgb is not None:
            glColor3f(*rgb)
        glBindBuffer(GL_ARRAY_BUFFER, vbo)
        glEnableClientState(GL_VERTEX_ARRAY)
        glVertexPointer(3, GL_FLOAT, 0, ctypes.c_void_p(0))
        glDrawArrays(GL_TRIANGLES, 0, n)
        glBindBuffer(GL_ARRAY_BUFFER, 0)

    def _draw_frame(self, snap: Dict[str, Any], orbit: OrbitCam) -> None:
        from OpenGL.GL import (
            GL_COLOR_BUFFER_BIT, GL_DEPTH_BUFFER_BIT, GL_LIGHTING, GL_LINES,
            GL_MODELVIEW, glBegin, glClear, glColor3f, glDisable, glEnable,
            glEnd, glLineWidth, glLoadIdentity, glMatrixMode, glMultMatrixf,
            glPopMatrix, glPushMatrix, glScalef, glTranslatef, glVertex3f,
        )
        from OpenGL.GLU import gluLookAt

        glMatrixMode(GL_MODELVIEW)
        glLoadIdentity()
        eye, look, up = _orbit_eye(orbit)
        gluLookAt(eye[0], eye[1], eye[2],
                  look[0], look[1], look[2],
                  up[0], up[1], up[2])
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glEnable(GL_LIGHTING)

        for i in range(len(self._field_batches)):
            self._call(f"field_{i}")
        self._call("aframe")
        _draw_zones()

        robots = snap.get("robots") or {}
        for key, rob in robots.items():
            color = (0.86, 0.16, 0.16) if rob.get("alliance") == "red" \
                else (0.14, 0.36, 0.92)
            glPushMatrix()
            glMultMatrixf(_mat4(rob["mat"], rob["pos"]))
            glColor3f(*color)
            self._call("robot")
            glPopMatrix()
            parts = rob.get("parts") or {}
            for wi in range(4):
                part = parts.get(f"wheel_{key}{wi}")
                if part is None:
                    continue
                glPushMatrix()
                glMultMatrixf(_mat4(part["mat"], part["pos"]))
                glColor3f(0.18, 0.18, 0.20)
                self._call(f"wheel_{wi}")
                glPopMatrix()
            for ii in range(2):
                part = parts.get(f"intake_{key}{ii}_b")
                if part is None:
                    continue
                glPushMatrix()
                glMultMatrixf(_mat4(part["mat"], part["pos"]))
                glColor3f(0.95, 0.45, 0.12)
                _draw_cylinder(0.024, 0.045 if ii else 0.037)
                glPopMatrix()
            part = parts.get(f"launcher_{key}")
            if part is not None and "fly" in self._lists:
                glPushMatrix()
                glMultMatrixf(_mat4(part["mat"], part["pos"]))
                glColor3f(0.85, 0.2, 0.15)
                self._call("fly")
                glPopMatrix()
            # 车顶标签锚点（小柱）
            p = rob["pos"]
            glDisable(GL_LIGHTING)
            glColor3f(*color)
            glLineWidth(2.0)
            glBegin(GL_LINES)
            glVertex3f(float(p[0]), float(p[1]), float(p[2]) + 0.05)
            glVertex3f(float(p[0]), float(p[1]), float(p[2]) + 0.28)
            glEnd()
            glEnable(GL_LIGHTING)

        for ball in snap.get("balls") or []:
            kind = str(ball.get("kind", "POLLEN"))
            if kind == "POLLEN":
                glColor3f(1.0, 0.94, 0.25)
            elif "red" in kind:
                glColor3f(0.9, 0.1, 0.1)
            else:
                glColor3f(0.1, 0.1, 0.9)
            p = ball["pos"]
            r = float(ball.get("radius", 0.032))
            if ball.get("carried"):
                r *= 0.85
            glPushMatrix()
            glTranslatef(float(p[0]), float(p[1]), float(p[2]))
            glScalef(r, r, r)
            self._call("sphere")
            glPopMatrix()

        for alliance in ("red", "blue"):
            hive = (snap.get("hives") or {}).get(alliance)
            if hive is None:
                continue
            glPushMatrix()
            glMultMatrixf(_mat4(hive["mat"], hive["pos"]))
            i = 0
            while f"hive_{alliance}_{i}" in self._lists:
                self._call(f"hive_{alliance}_{i}")
                i += 1
            glPopMatrix()

        self._draw_hud_overlay(snap)

    def _hud_key(self, snap: Dict[str, Any]) -> tuple:
        hud = snap.get("hud") or {}
        sc = hud.get("score") or {}
        tip = hud.get("tip_pct") or {}
        tips = hud.get("tips") or {}
        carried = tuple(
            (k, int(r.get("carried", 0)))
            for k, r in sorted((snap.get("robots") or {}).items()))
        ev = tuple(
            (round(float(e.get("t", 0)), 1), e.get("kind"), e.get("points"),
             e.get("alliance"))
            for e in (hud.get("events") or [])[:5])
        return (
            self.width, self.height,
            str(hud.get("phase")), round(float(hud.get("remaining", 0)), 0),
            round(float(hud.get("t", snap.get("t", 0))), 1),
            sc.get("red"), sc.get("blue"),
            int(float(tip.get("red", 0))), int(float(tip.get("blue", 0))),
            tips.get("red"), tips.get("blue"),
            bool(hud.get("paused")), round(float(hud.get("speed", 1.0)), 2),
            str(hud.get("camera")), carried, ev, int(self._fps_ema),
        )

    def _upload_tex(self, attr: str, surf) -> int:
        """把小 Surface 上传为 GL 纹理；返回 tex id。"""
        from OpenGL.GL import (
            GL_LINEAR, GL_RGBA, GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER,
            GL_TEXTURE_MIN_FILTER, GL_TEXTURE_WRAP_S, GL_TEXTURE_WRAP_T,
            GL_UNSIGNED_BYTE, glBindTexture, glGenTextures, glTexImage2D,
            glTexParameteri,
        )
        try:
            from OpenGL.GL import GL_CLAMP_TO_EDGE as _CLAMP
        except ImportError:  # noqa: BLE001
            from OpenGL.GL import GL_CLAMP as _CLAMP
        pygame = self._pygame
        tex = getattr(self, attr)
        if tex is None:
            tex = int(glGenTextures(1))
            setattr(self, attr, tex)
        w, h = surf.get_size()
        # pygame 2：tobytes；旧版：tostring
        to_bytes = getattr(pygame.image, "tobytes", None) or pygame.image.tostring
        raw = to_bytes(surf, "RGBA", True)
        glBindTexture(GL_TEXTURE_2D, tex)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, _CLAMP)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, _CLAMP)
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0,
                     GL_RGBA, GL_UNSIGNED_BYTE, raw)
        return tex

    def _blit_tex(self, tex: int, x: int, y: int, w: int, h: int) -> None:
        """窗口像素（原点左上）贴一张完整纹理。"""
        from OpenGL.GL import (
            GL_BLEND, GL_DEPTH_TEST, GL_LIGHTING, GL_MODELVIEW,
            GL_ONE_MINUS_SRC_ALPHA, GL_PROJECTION, GL_QUADS, GL_SRC_ALPHA,
            GL_TEXTURE_2D, glBegin, glBindTexture, glBlendFunc, glColor4f,
            glDisable, glEnable, glEnd, glLoadIdentity, glMatrixMode,
            glOrtho, glPopMatrix, glPushMatrix, glTexCoord2f, glVertex2f,
        )
        win_h = self.height
        y0 = win_h - y - h
        y1 = win_h - y
        glDisable(GL_DEPTH_TEST)
        glDisable(GL_LIGHTING)
        glEnable(GL_BLEND)
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
        glEnable(GL_TEXTURE_2D)
        glBindTexture(GL_TEXTURE_2D, tex)
        glMatrixMode(GL_PROJECTION)
        glPushMatrix()
        glLoadIdentity()
        glOrtho(0, self.width, 0, win_h, -1, 1)
        glMatrixMode(GL_MODELVIEW)
        glPushMatrix()
        glLoadIdentity()
        glColor4f(1, 1, 1, 1)
        glBegin(GL_QUADS)
        # tostring(..., True) → v=0 在图像底
        glTexCoord2f(0, 0); glVertex2f(x, y0)
        glTexCoord2f(1, 0); glVertex2f(x + w, y0)
        glTexCoord2f(1, 1); glVertex2f(x + w, y1)
        glTexCoord2f(0, 1); glVertex2f(x, y1)
        glEnd()
        glPopMatrix()
        glMatrixMode(GL_PROJECTION)
        glPopMatrix()
        glMatrixMode(GL_MODELVIEW)
        glDisable(GL_TEXTURE_2D)
        glDisable(GL_BLEND)
        glEnable(GL_DEPTH_TEST)
        glEnable(GL_LIGHTING)

    def _draw_hud_overlay(self, snap: Dict[str, Any]) -> None:
        """紧凑 HUD：顶栏 / 侧栏 / 脚注三块小纹理，禁止全屏 glDrawPixels。"""
        if self._backend != "pygame" or self._pygame is None or self._font is None:
            return
        import time as _time
        now = _time.perf_counter()
        self._fps_n += 1
        if self._fps_t <= 0:
            self._fps_t = now
        if now - self._fps_t >= 0.5:
            inst = self._fps_n / max(now - self._fps_t, 1e-6)
            self._fps_ema = (inst if self._fps_ema <= 0
                             else 0.7 * self._fps_ema + 0.3 * inst)
            self._fps_t, self._fps_n = now, 0

        key = self._hud_key(snap)
        pygame = self._pygame
        w, h = self.width, self.height
        band = self._hud_band_h

        if key != self._hud_cache_key:
            self._hud_cache_key = key
            hud = snap.get("hud") or {}
            sc = hud.get("score") or {}
            tip = hud.get("tip_pct") or {}
            tips = hud.get("tips") or {}

            top = pygame.Surface((w, band), pygame.SRCALPHA)
            top.fill((8, 12, 18, 175))
            title = self._font_sm.render(
                f"{hud.get('phase', '—')}   "
                f"t={float(hud.get('t', snap.get('t', 0))):5.1f}s   "
                f"rem={float(hud.get('remaining', 0)):4.0f}s   "
                f"×{float(hud.get('speed', 1)):g}   "
                f"{self._fps_ema:4.0f}fps   cam={hud.get('camera', '—')}"
                + ("   PAUSE" if hud.get("paused") else ""),
                True, (200, 214, 226))
            top.blit(title, (16, 8))
            red_s = self._font_lg.render(str(sc.get("red", 0)), True, (230, 80, 80))
            blu_s = self._font_lg.render(str(sc.get("blue", 0)), True, (70, 130, 240))
            colon = self._font_lg.render(":", True, (220, 220, 220))
            cx = w // 2
            top.blit(red_s, (cx - red_s.get_width() - 18, 28))
            top.blit(colon, (cx - 6, 28))
            top.blit(blu_s, (cx + 14, 28))

            def tip_bar(surf, x0, pct, fill, label):
                pygame.draw.rect(surf, (40, 48, 58), (x0, 56, 160, 10),
                                 border_radius=3)
                pw = int(160 * min(max(pct, 0), 100) / 100.0)
                if pw > 0:
                    pygame.draw.rect(surf, fill, (x0, 56, pw, 10),
                                     border_radius=3)
                surf.blit(self._font_sm.render(label, True, (180, 190, 200)),
                          (x0, 40))

            tip_bar(top, 16, float(tip.get("red", 0)), (230, 179, 90),
                    f"红 TIP {tip.get('red', 0):.0f}%  tips={tips.get('red', 0)}")
            tip_bar(top, w - 176, float(tip.get("blue", 0)), (78, 196, 217),
                    f"蓝 TIP {tip.get('blue', 0):.0f}%  tips={tips.get('blue', 0)}")
            self._upload_tex("_hud_tex_top", top)
            self._hud_top_size = (w, band)

            side_h = 12 + 18 * max(1, len(snap.get("robots") or {}))
            side = pygame.Surface((160, side_h), pygame.SRCALPHA)
            side.fill((8, 12, 18, 150))
            y0 = 6
            for rk, rob in sorted((snap.get("robots") or {}).items()):
                col = (230, 80, 80) if rob.get("alliance") == "red" \
                    else (70, 130, 240)
                side.blit(self._font_sm.render(
                    f"{rk} ×{int(rob.get('carried', 0))}", True, col), (10, y0))
                y0 += 18
            self._upload_tex("_hud_tex_side", side)
            self._hud_side_size = side.get_size()

            events = (hud.get("events") or [])[:5]
            foot_h = 28 + 18 * len(events)
            foot_w = min(460, w - 16)
            foot = pygame.Surface((foot_w, foot_h), pygame.SRCALPHA)
            foot.fill((8, 12, 18, 150))
            fy = 6
            for e in events:
                line = (f"{e.get('t', 0):5.1f}  {str(e.get('alliance', '?'))[:1]}  "
                        f"{e.get('kind', ''):10} +{e.get('points', 0)}")
                col = (230, 180, 100) if e.get("alliance") == "red" \
                    else (120, 180, 240)
                foot.blit(self._font_sm.render(line, True, col), (8, fy))
                fy += 18
            hint = self._font_sm.render(
                "1-8相机 R全景 拖拽/滚轮 F11全屏 Esc关", True, (120, 140, 160))
            foot.blit(hint, (max(8, foot_w - hint.get_width() - 8),
                             foot_h - 20))
            self._upload_tex("_hud_tex_foot", foot)
            self._hud_foot_size = foot.get_size()

        tw, th = self._hud_top_size
        if self._hud_tex_top and tw > 0:
            self._blit_tex(self._hud_tex_top, 0, 0, tw, th)
        sw, sh = self._hud_side_size
        if self._hud_tex_side and sw > 0:
            self._blit_tex(self._hud_tex_side, 8, band + 6, sw, sh)
        fw, fh = self._hud_foot_size
        if self._hud_tex_foot and fw > 0:
            self._blit_tex(self._hud_tex_foot, 8, h - fh - 8, fw, fh)


def _draw_zones() -> None:
    """LOADING / GARDEN 半透明地面框。"""
    from OpenGL.GL import (
        GL_BLEND, GL_LIGHTING, GL_ONE_MINUS_SRC_ALPHA, GL_QUADS, GL_SRC_ALPHA,
        glBegin, glBlendFunc, glColor4f, glDisable, glEnable, glEnd, glVertex3f,
    )
    glDisable(GL_LIGHTING)
    glEnable(GL_BLEND)
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
    z = -0.018

    def rect(r, rgba):
        x0, x1, y0, y1 = r
        glColor4f(*rgba)
        glBegin(GL_QUADS)
        glVertex3f(x0, y0, z)
        glVertex3f(x1, y0, z)
        glVertex3f(x1, y1, z)
        glVertex3f(x0, y1, z)
        glEnd()

    rect(_rules.LOADING_ZONE["red"], (0.9, 0.2, 0.2, 0.22))
    rect(_rules.LOADING_ZONE["blue"], (0.2, 0.4, 0.95, 0.22))
    rect(_rules.GARDEN["red"], (0.95, 0.85, 0.2, 0.28))
    rect(_rules.GARDEN["blue"], (0.95, 0.85, 0.2, 0.28))
    glDisable(GL_BLEND)
    glEnable(GL_LIGHTING)


def _orbit_eye(orbit: OrbitCam):
    az = math.radians(float(orbit.azimuth))
    el = math.radians(float(orbit.elevation))
    dist = float(orbit.dist)
    look = np.asarray(orbit.look, dtype=float)
    cx = dist * math.cos(el) * math.cos(az)
    cy = dist * math.cos(el) * math.sin(az)
    cz = dist * math.sin(el)
    eye = look + np.array([cx, cy, cz], dtype=float)
    up = np.array([0.0, 0.0, 1.0], dtype=float)
    return eye, look, up


def _mat4(mat3, pos) -> list:
    m = np.asarray(mat3, dtype=np.float32).reshape(3, 3)
    p = np.asarray(pos, dtype=np.float32).reshape(3)
    out = np.eye(4, dtype=np.float32)
    out[:3, :3] = m
    out[:3, 3] = p
    return out.T.flatten().tolist()


def _unit_sphere_tris(slices: int = 12) -> np.ndarray:
    stacks = 8
    verts = []
    for i in range(stacks):
        lat0 = math.pi * (-0.5 + i / stacks)
        lat1 = math.pi * (-0.5 + (i + 1) / stacks)
        for j in range(slices):
            lng0 = 2 * math.pi * j / slices
            lng1 = 2 * math.pi * (j + 1) / slices

            def _p(lat, lng):
                return (math.cos(lat) * math.cos(lng),
                        math.cos(lat) * math.sin(lng),
                        math.sin(lat))

            v00, v01 = _p(lat0, lng0), _p(lat0, lng1)
            v10, v11 = _p(lat1, lng0), _p(lat1, lng1)
            verts.extend((v00, v10, v11, v00, v11, v01))
    return np.asarray(verts, dtype=np.float32)


def _draw_tris(tris: np.ndarray) -> None:
    if tris is None or len(tris) < 3:
        return
    from OpenGL.GL import (
        GL_FLOAT, GL_TRIANGLES, GL_VERTEX_ARRAY, glDisableClientState,
        glDrawArrays, glEnableClientState, glVertexPointer,
    )
    flat = np.ascontiguousarray(tris, dtype=np.float32).reshape(-1, 3)
    glEnableClientState(GL_VERTEX_ARRAY)
    glVertexPointer(3, GL_FLOAT, 0, flat)
    glDrawArrays(GL_TRIANGLES, 0, flat.shape[0])
    glDisableClientState(GL_VERTEX_ARRAY)


def _draw_box(pos, half) -> None:
    from OpenGL.GL import GL_QUADS, glBegin, glEnd, glNormal3f, glVertex3f
    x, y, z = pos
    hx, hy, hz = half
    xs, ys, zs = (x - hx, x + hx), (y - hy, y + hy), (z - hz, z + hz)
    faces = (
        (((xs[0], ys[0], zs[0]), (xs[1], ys[0], zs[0]),
          (xs[1], ys[1], zs[0]), (xs[0], ys[1], zs[0])), (0, 0, -1)),
        (((xs[0], ys[0], zs[1]), (xs[0], ys[1], zs[1]),
          (xs[1], ys[1], zs[1]), (xs[1], ys[0], zs[1])), (0, 0, 1)),
        (((xs[0], ys[0], zs[0]), (xs[0], ys[0], zs[1]),
          (xs[1], ys[0], zs[1]), (xs[1], ys[0], zs[0])), (0, -1, 0)),
        (((xs[0], ys[1], zs[0]), (xs[1], ys[1], zs[0]),
          (xs[1], ys[1], zs[1]), (xs[0], ys[1], zs[1])), (0, 1, 0)),
        (((xs[0], ys[0], zs[0]), (xs[0], ys[1], zs[0]),
          (xs[0], ys[1], zs[1]), (xs[0], ys[0], zs[1])), (-1, 0, 0)),
        (((xs[1], ys[0], zs[0]), (xs[1], ys[0], zs[1]),
          (xs[1], ys[1], zs[1]), (xs[1], ys[1], zs[0])), (1, 0, 0)),
    )
    glBegin(GL_QUADS)
    for face, n in faces:
        glNormal3f(*n)
        for v in face:
            glVertex3f(*v)
    glEnd()


def _draw_cylinder(radius: float, half_y: float, slices: int = 12) -> None:
    from OpenGL.GL import GL_TRIANGLE_STRIP, glBegin, glEnd, glNormal3f, glVertex3f
    glBegin(GL_TRIANGLE_STRIP)
    for i in range(slices + 1):
        th = 2 * math.pi * i / slices
        x = radius * math.cos(th)
        z = radius * math.sin(th)
        glNormal3f(math.cos(th), 0.0, math.sin(th))
        glVertex3f(x, -half_y, z)
        glVertex3f(x, half_y, z)
    glEnd()


def _draw_sphere(radius: float, slices: int = 10) -> None:
    from OpenGL.GL import GL_TRIANGLE_STRIP, glBegin, glEnd, glNormal3f, glVertex3f
    stacks = max(4, slices // 2)
    for i in range(stacks):
        lat0 = math.pi * (-0.5 + i / stacks)
        lat1 = math.pi * (-0.5 + (i + 1) / stacks)
        glBegin(GL_TRIANGLE_STRIP)
        for j in range(slices + 1):
            lng = 2 * math.pi * j / slices
            for lat in (lat0, lat1):
                nx = math.cos(lat) * math.cos(lng)
                ny = math.cos(lat) * math.sin(lng)
                nz = math.sin(lat)
                glNormal3f(nx, ny, nz)
                glVertex3f(radius * nx, radius * ny, radius * nz)
        glEnd()
