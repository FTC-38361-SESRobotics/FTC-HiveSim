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


def try_open_present(width: int = 1440, height: int = 900,
                     title: str = "BIOBUZZ · 观赛大屏",
                     allow_glut: bool = False) -> Optional["PresentWindow"]:
    try:
        return PresentWindow(width=width, height=height, title=title,
                             allow_glut=allow_glut)
    except Exception as exc:  # noqa: BLE001
        print(f"[ops] OpenGL 观赛窗不可用，将降级 MuJoCo Renderer：{exc}",
              flush=True)
        return None


class PresentWindow:
    def __init__(self, width: int = 1440, height: int = 900,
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
        self._font = None
        self._hud_surf = None
        self._fullscreen = False
        self._windowed_size = (self.width, self.height)
        self._preset_cb = None  # optional Callable[[str], None]

        if self._try_pygame():
            self._load_all_assets()
            self._compile_lists()
            return
        if allow_glut and self._try_glut():
            self._load_all_assets()
            self._compile_lists()
            return
        raise RuntimeError(
            "需要 pygame（与 Tk 同进程时不能用 GLUT，会闪退）")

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
        except Exception:
            return False
        pygame.init()
        pygame.display.set_caption(self.title)
        self._pygame = pygame
        pygame.display.set_mode(
            (self.width, self.height), DOUBLEBUF | OPENGL | RESIZABLE)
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
        return True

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

    def _init_gl_state(self) -> None:
        from OpenGL.GL import (
            GL_AMBIENT_AND_DIFFUSE, GL_COLOR_MATERIAL, GL_DEPTH_TEST,
            GL_DIFFUSE, GL_FRONT_AND_BACK, GL_LESS, GL_LIGHT0, GL_LIGHTING,
            GL_MODELVIEW, GL_NORMALIZE, GL_POSITION, GL_PROJECTION,
            glClearColor, glColorMaterial, glDepthFunc, glEnable,
            glLightfv, glLoadIdentity, glMatrixMode, glViewport,
        )
        from OpenGL.GLU import gluPerspective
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
            GL_COMPILE, glCallList, glColor3f, glDeleteLists, glEndList,
            glGenLists, glNewList,
        )
        # 清旧
        for name, lid in list(self._lists.items()):
            try:
                glDeleteLists(lid, 1)
            except Exception:  # noqa: BLE001
                pass
        self._lists.clear()

        def _list_tris(key: str, tris, rgb=None):
            lid = glGenLists(1)
            glNewList(lid, GL_COMPILE)
            if rgb is not None:
                glColor3f(*rgb)
            _draw_tris(tris)
            glEndList()
            self._lists[key] = lid

        for i, (tris, rgb) in enumerate(self._field_batches):
            _list_tris(f"field_{i}", tris, rgb)
        _list_tris("robot", self._robot_struct)
        for i, mesh in enumerate(self._wheel_meshes):
            _list_tris(f"wheel_{i}", mesh)
        if len(self._fly_mesh):
            _list_tris("fly", self._fly_mesh)
        for side, batches in self._hive_batches.items():
            for i, (tris, rgb) in enumerate(batches):
                _list_tris(f"hive_{side}_{i}", tris, rgb)
        # A 架盒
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
        self._init_gl_state()
        self._compile_lists()

    def _poll_pygame(self, orbit: OrbitCam) -> bool:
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
        from OpenGL.GL import (
            GL_MODELVIEW, GL_PROJECTION, glLoadIdentity, glMatrixMode, glViewport,
        )
        from OpenGL.GLU import gluPerspective
        w, h = max(1, int(w)), max(1, int(h))
        self.width, self.height = w, h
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
        self._draw_frame(snap, orbit)
        if self._backend == "pygame":
            self._pygame.display.flip()

    def _call(self, key: str) -> None:
        from OpenGL.GL import glCallList
        lid = self._lists.get(key)
        if lid:
            glCallList(lid)

    def _draw_frame(self, snap: Dict[str, Any], orbit: OrbitCam) -> None:
        from OpenGL.GL import (
            GL_COLOR_BUFFER_BIT, GL_DEPTH_BUFFER_BIT, GL_LIGHTING, GL_LINES,
            GL_MODELVIEW, glBegin, glClear, glColor3f, glDisable, glEnable,
            glEnd, glLineWidth, glLoadIdentity, glMatrixMode, glMultMatrixf,
            glPopMatrix, glPushMatrix, glTranslatef, glVertex3f,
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
            _draw_sphere(r, slices=10)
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

    def _draw_hud_overlay(self, snap: Dict[str, Any]) -> None:
        """正交投影 HUD：比分 / 阶段 / TIP / 事件。"""
        if self._backend != "pygame" or self._pygame is None or self._font is None:
            return
        from OpenGL.GL import (
            GL_BLEND, GL_DEPTH_TEST, GL_LIGHTING, GL_ONE_MINUS_SRC_ALPHA,
            GL_RGBA, GL_SRC_ALPHA, GL_UNSIGNED_BYTE,
            glBlendFunc, glDisable, glDrawPixels, glEnable, glWindowPos2i,
        )
        hud = snap.get("hud") or {}
        pygame = self._pygame
        w, h = self.width, self.height
        surf = pygame.Surface((w, h), pygame.SRCALPHA)
        # 顶栏半透明底
        bar = pygame.Surface((w, 78), pygame.SRCALPHA)
        bar.fill((8, 12, 18, 170))
        surf.blit(bar, (0, 0))

        phase = str(hud.get("phase", "—"))
        rem = float(hud.get("remaining", 0.0))
        t = float(hud.get("t", snap.get("t", 0.0)))
        sc = hud.get("score") or {}
        tip = hud.get("tip_pct") or {}
        tips = hud.get("tips") or {}
        paused = bool(hud.get("paused"))
        speed = float(hud.get("speed", 1.0))

        title = self._font_sm.render(
            f"{phase}   t={t:5.1f}s   rem={rem:4.0f}s   "
            f"×{speed:g}   cam={hud.get('camera', '—')}"
            + ("   PAUSE" if paused else ""),
            True, (200, 214, 226))
        surf.blit(title, (16, 10))

        red_s = self._font_lg.render(str(sc.get("red", 0)), True, (230, 80, 80))
        blu_s = self._font_lg.render(str(sc.get("blue", 0)), True, (70, 130, 240))
        colon = self._font_lg.render(":", True, (220, 220, 220))
        cx = w // 2
        surf.blit(red_s, (cx - red_s.get_width() - 18, 28))
        surf.blit(colon, (cx - 6, 28))
        surf.blit(blu_s, (cx + 14, 28))

        # TIP 条
        def tip_bar(x0, pct, fill, label):
            pygame.draw.rect(surf, (40, 48, 58), (x0, 56, 160, 10), border_radius=3)
            pw = int(160 * min(max(pct, 0), 100) / 100.0)
            if pw > 0:
                pygame.draw.rect(surf, fill, (x0, 56, pw, 10), border_radius=3)
            lab = self._font_sm.render(label, True, (180, 190, 200))
            surf.blit(lab, (x0, 40))

        tip_bar(16, float(tip.get("red", 0)), (230, 179, 90),
                f"红 TIP {tip.get('red', 0):.0f}%  tips={tips.get('red', 0)}")
        tip_bar(w - 176, float(tip.get("blue", 0)), (78, 196, 217),
                f"蓝 TIP {tip.get('blue', 0):.0f}%  tips={tips.get('blue', 0)}")

        # 车载球数
        y0 = 90
        for key, rob in (snap.get("robots") or {}).items():
            n = int(rob.get("carried", 0))
            col = (230, 80, 80) if rob.get("alliance") == "red" else (70, 130, 240)
            txt = self._font_sm.render(f"{key}×{n}", True, col)
            surf.blit(txt, (16, y0))
            y0 += 18

        # 事件
        y0 = h - 20 - 18 * min(6, len(hud.get("events") or []))
        foot = pygame.Surface((min(420, w), h - y0 + 8), pygame.SRCALPHA)
        foot.fill((8, 12, 18, 140))
        surf.blit(foot, (8, y0 - 8))
        for e in (hud.get("events") or []):
            line = (f"{e.get('t', 0):5.1f}  {str(e.get('alliance', '?'))[:1]}  "
                    f"{e.get('kind', ''):10} +{e.get('points', 0)}")
            col = (230, 180, 100) if e.get("alliance") == "red" else (120, 180, 240)
            surf.blit(self._font_sm.render(line, True, col), (16, y0))
            y0 += 18

        hint = self._font_sm.render(
            "1-8 相机  R 全景  拖拽旋转  滚轮缩放  F11 全屏  Esc 关闭",
            True, (120, 140, 160))
        surf.blit(hint, (w - hint.get_width() - 12, h - 22))

        # 上传到 GL（pygame 图元原点在左上；tostring flip 后配合 WindowPos）
        glDisable(GL_DEPTH_TEST)
        glDisable(GL_LIGHTING)
        glEnable(GL_BLEND)
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
        raw = pygame.image.tostring(surf, "RGBA", True)
        glWindowPos2i(0, 0)
        glDrawPixels(w, h, GL_RGBA, GL_UNSIGNED_BYTE, raw)
        glDisable(GL_BLEND)
        glEnable(GL_DEPTH_TEST)
        glEnable(GL_LIGHTING)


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
