"""Pyglet window, native pyglet UI and GL. Shared by solids and sketch editing."""

import ctypes
import math
import sys
import time

from . import glview as _g
from .clipboard import copy_to_clipboard, create_window


def _name_ranges(names):
    """Contiguous vertex ranges per entity, computed once when uploading a scene."""
    ranges = {}
    start = 0
    while start < len(names):
        name = names[start]
        end = start + 1
        while end < len(names) and names[end] == name:
            end += 1
        ranges.setdefault(name, []).append(slice(start, end))
        start = end
    return ranges


class MeshHandle(object):
    def __init__(self, viewer, name):
        self._viewer = viewer
        self._name = name

    def set_enabled(self, on):
        rec = self._viewer._overlays.get(self._name)
        if rec is not None:
            rec["enabled"] = bool(on)

    def set_transparency(self, amount):
        rec = self._viewer._overlays.get(self._name)
        if rec is not None:
            rec["alpha"] = max(0.0, min(1.0, float(amount)))

    def set_selection_mode(self, _mode):
        return None

    def set_smooth_shade(self, _on):
        return None

    def update_vertex_positions(self, verts):
        self._viewer._update_overlay_verts(self._name, verts)


class _CamParams(object):
    def __init__(self, cam):
        self._cam = cam

    def get_position(self):
        return self._cam.eye

    def get_look_dir(self):
        return self._cam.frame()[0]

    def get_up_dir(self):
        return self._cam.frame()[1]

    def get_right_dir(self):
        return self._cam.frame()[2]

    def get_aspect(self):
        return self._cam.aspect

    def get_fov_vertical_deg(self):
        return math.degrees(self._cam.fov)


class Viewer(object):
    """Window host. Sketch code talks to this the way it used to talk to Polyscope."""

    def __init__(self, title="Camber", *, visible=True, size=None, borderless=False):
        borderless = borderless and sys.platform == "win32"
        pyglet, np, ui_class = _g._import_gl(ui=visible)
        self._pyglet = pyglet
        self._np = np
        self._ui = None
        self._ui_letters = set()
        from pyglet.graphics.api import gl
        from pyglet.enums import GeometryMode
        self._gl = gl
        self._triangles = GeometryMode.TRIANGLES
        w, h = size or (_g._WINDOW_W, _g._WINDOW_H)
        try:
            screen = pyglet.display.get_display().get_default_screen()
            if size is None:
                w = min(w, int(screen.width))
                h = min(h, int(screen.height))
        except Exception:
            pass
        window = None
        for samples in (4, 0):
            for major, minor in ((4, 0), (3, 3)):
                try:
                    config = pyglet.config.Config()
                    config.opengl = pyglet.config.OpenGLUserConfig(
                        double_buffer=True,
                        depth_size=24,
                        stencil_size=8,
                        sample_buffers=int(samples > 0),
                        samples=samples,
                        major_version=major,
                        minor_version=minor,
                    )
                    window = create_window(w, h, title, resizable=True, config=config, visible=visible,
                                           style="borderless" if borderless else None)
                    break
                except Exception:
                    window = None
            if window is not None:
                break
        if window is None:
            window = create_window(w, h, title, resizable=True, visible=visible,
                                   style="borderless" if borderless else None)
        self.window = window
        self._render_viewport = pyglet.graphics.Viewport(0, 0, w, h)
        self._render_clip = pyglet.graphics.Viewport(0, 0, w, h)
        self._scene_clipping = False
        self._target_group = pyglet.graphics.Group()
        self._target_group.set_viewport(self._render_viewport)
        self._target_group.set_scissor(self._render_clip)
        self._program_groups = {}
        self._closed = False
        self._solid = None
        self._overlays = {}
        self._scene = None
        self._peel = None
        self._dummy_depth = 0
        self._section_cap = None
        self._section_cap_key = None
        for name in ("_mesh_prog", "_wire_prog", "_line_prog", "_point_prog",
                     "_flat_prog", "_blit_prog", "_resolve_prog", "_depth_copy_prog",
                     "_blit_vl", "_resolve_vl", "_depth_copy_vl"):
            setattr(self, name, None)
        try:
            self.title = title
            if visible:
                self._ui = ui_class(window)
                self._ui.shortcut_letters = self._ui_letters
            self._batch = pyglet.graphics.Batch()
            self._mesh_prog = self._compile(_g._MESH_VERT, _g._MESH_FRAG)
            self._wire_prog = self._compile(_g._WIRE_VERT, _g._WIRE_FRAG)
            self._line_prog = self._compile(_g._LINE_VERT, _g._LINE_FRAG)
            self._point_prog = self._compile(_g._POINT_VERT, _g._POINT_FRAG)
            self._flat_prog = self._compile(_g._FLAT_VERT, _g._FLAT_FRAG)
            self._blit_prog = self._compile(_g._BLIT_VERT, _g._BLIT_FRAG)
            self._resolve_prog = self._compile(_g._BLIT_VERT, _g._RESOLVE_FRAG)
            self._depth_copy_prog = self._compile(_g._BLIT_VERT, _g._DEPTH_COPY_FRAG)
            quad = (-1.0, -1.0, 0.0, 3.0, -1.0, 0.0, -1.0, 3.0, 0.0)
            self._blit_vl = self._blit_prog.vertex_list(
                3, self._triangles, group=self._program_groups[self._blit_prog], in_pos=quad)
            self._resolve_vl = self._resolve_prog.vertex_list(
                3, self._triangles, group=self._program_groups[self._resolve_prog], in_pos=quad)
            self._depth_copy_vl = self._depth_copy_prog.vertex_list(
                3, self._triangles, group=self._program_groups[self._depth_copy_prog], in_pos=quad)
            self.camera = _g.Camera()
            from .view_cube import ViewCube
            self._view_cube = ViewCube()
            self.allow_viewport_menu = None
            self._right_press = None
            self._tick = None
            self._hidden_parts = set()
            self._wireframe = False
            self.checker = True
            self.show_edges = True
            self.show_points = True
            self.show_fps = False
            self.quality = "high"           # "high" | "balanced" | "fast"
            self.adaptive_quality = False
            self._busy_until = 0.0
            self._frame_stamp = time.monotonic()
            self._frame_count = 0
            self._fps = 0.0
            self._title_text = title
            self._split_cache = None
            self._source_packed = None
            self._applied_hidden = frozenset()
            self._span_cache = {}
            self._last_highlight = ([], [])
            self._solid_transparent = False
            self.section_plane = None
            self.section_fill = True
            self._held = set()
            self._transparency = "none"
            self._draw_fbo = 0
            self._draw_w = 1
            self._draw_h = 1
            self._draw_samples = 1
            self._draw_ssaa = 1
            gl = self._gl
            self._dummy_depth = self._make_tex(
                gl.GL_DEPTH_COMPONENT24, gl.GL_DEPTH_COMPONENT, gl.GL_UNSIGNED_INT, 1, 1, True)
            window.push_handlers(self)
            # pyglet's Window.on_key_press closes on Esc. Keep Esc for selection.
            window.on_key_press = self._ignore_default_escape
            self._sync_size()
            try:
                from .view import _center_native_window
                _center_native_window(title)
            except Exception:
                pass
        except BaseException:
            self.close()
            raise

    def _compile(self, vert, frag):
        shader = self._pyglet.graphics.shader
        program = shader.ShaderProgram(shader.Shader(vert, "vertex"), shader.Shader(frag, "fragment"), vertex_layout=None)
        self._program_groups[program] = self._pyglet.graphics.ShaderGroup(program, parent=self._target_group)
        return program

    def _flat(self, array):
        return self._np.asarray(array, dtype="f4").ravel()

    def _colors(self, n, rgb):
        n = int(n)
        if n <= 0:
            return self._np.zeros((0, 3), dtype="f4")
        return self._np.repeat(self._np.asarray([rgb], dtype="f4"), n, axis=0)

    def _indexed(self, prog, nvert, indices, batch=None, **attrs):
        gl = self._gl
        data = {}
        for name, array in attrs.items():
            data[name] = self._flat(array)
        idx = self._np.asarray(indices, dtype="i4").ravel()
        return prog.vertex_list_indexed(
            int(nvert), self._triangles, idx, batch=batch or self._batch, group=self._program_groups[prog], **data)

    def _array(self, prog, nvert, **attrs):
        gl = self._gl
        data = {}
        for name, array in attrs.items():
            data[name] = self._flat(array)
        return prog.vertex_list(int(nvert), self._triangles, batch=self._batch, group=self._program_groups[prog], **data)

    def _delete(self, vl):
        if vl is None:
            return
        try:
            vl.delete()
        except Exception:
            pass

    def _draw(self, prog, vl, ranges=None):
        if vl is None:
            return
        prog.use()
        if ranges is None:
            vl.draw(self._triangles)
            return
        if not ranges:
            return
        domain = vl.domain
        original = domain.draw_subset
        def draw_subset(mode, vertex_list):
            self._draw_ranges(vertex_list, mode, ranges)
        domain.draw_subset = draw_subset
        try:
            vl.draw(self._triangles)
        finally:
            domain.draw_subset = original

    def _draw_ranges(self, vl, mode, ranges):
        """Draw index or vertex spans of one already-uploaded buffer."""
        from pyglet.graphics.api.gl import GLsizei, GLint, GLintptr, GLvoid
        import ctypes
        from pyglet.graphics.api.gl.enums import geometry_map
        domain = vl.domain
        ctx = domain._context
        gl_mode = geometry_map[mode]
        count = len(ranges)
        if hasattr(vl, "index_count"):
            stream = domain.index_stream
            element = stream.index_element_size
            base = vl.index_start
            if count == 1:
                start, size = ranges[0]
                ctx.glDrawElements(gl_mode, int(size), stream.gl_type, (base + int(start)) * element)
                return
            offsets = [(base + int(start)) * element for start, _ in ranges]
            sizes = (GLsizei * count)(*(int(size) for _, size in ranges))
            pointers = (ctypes.POINTER(GLvoid) * count)(*(GLintptr * count)(*offsets))
            ctx.glMultiDrawElements(gl_mode, sizes, stream.gl_type, pointers, count)
            return
        base = vl.start
        if count == 1:
            start, size = ranges[0]
            ctx.glDrawArrays(gl_mode, base + int(start), int(size))
            return
        firsts = (GLint * count)(*(base + int(start) for start, _ in ranges))
        sizes = (GLsizei * count)(*(int(size) for _, size in ranges))
        ctx.glMultiDrawArrays(gl_mode, firsts, sizes, count)

    def _span_payload(self, part, kind):
        """Visible draw spans. None keeps the single full-buffer draw."""
        hidden = getattr(self, "_applied_hidden", frozenset())
        if not hidden:
            return None
        runs = (part.get("part_ranges") or {}).get(kind)
        if not runs:
            return None
        cache = self._span_cache
        key = (id(part), kind, hidden)
        spans = cache.get(key)
        if spans is None:
            spans = []
            for name, start, count in runs:
                if count <= 0 or name in hidden:
                    continue
                if spans and spans[-1][0] + spans[-1][1] == start:
                    spans[-1] = (spans[-1][0], spans[-1][1] + count)
                else:
                    spans.append((start, count))
            spans = tuple(spans)
            cache[key] = spans
        return spans

    def _draw_part(self, prog, part, kind):
        self._draw(prog, None if part is None else part.get(kind), None if part is None else self._span_payload(part, kind))

    def _make_wire(self, verts, faces):
        # Wireframe reuses the indexed surface mesh at draw time. Expanding
        # every triangle into a second VBO triples large scenes and can exhaust
        # the graphics driver when wireframe is first drawn.
        return None

    def _ignore_default_escape(self, symbol, modifiers):
        return None

    def on_key_press(self, symbol, modifiers):
        if symbol in self._held:
            return None
        self._held.add(symbol)
        self._letter(symbol, True)
        if symbol == self._pyglet.window.key.D and self._ui is not None and not self._ui.text_input_focused:
            self._ui.set_theme("dark" if self._ui.theme_name == "light" else "light")
            return None
        if self._wants_keyboard():
            return None
        key = self._pyglet.window.key
        if symbol == key.W:
            self._wireframe = not self._wireframe
        elif symbol == key.L:
            self.show_edges = not self.show_edges
        elif symbol == key.O:
            self.show_points = not self.show_points
        elif symbol == key.G:
            self.cycle_quality()
        elif symbol == self._pyglet.window.key.T:
            self.set_solid_transparent(not self._solid_transparent)
        return None

    def on_key_release(self, symbol, modifiers):
        self._held.discard(symbol)
        self._letter(symbol, False)

    def on_deactivate(self):
        self._held.clear()
        self._ui_letters.clear()

    def _wants_keyboard(self):
        return self._ui is not None and self._ui.io.WantCaptureKeyboard

    def _letter(self, symbol, down):
        try:
            name = self._pyglet.window.key.symbol_string(symbol)
        except Exception:
            return
        if not name or len(name) != 1 or not name.isalpha():
            return
        letters = self._ui_letters
        if letters is None:
            return
        if down:
            letters.add(name.upper())
        else:
            letters.discard(name.upper())

    def on_resize(self, width, height):
        self._sync_size()

    def on_close(self):
        # The native close button dispatches on_close; handling the event
        # suppresses pyglet's default handler, so close the window ourselves.
        self.close()
        return self._pyglet.event.EVENT_HANDLED

    def close(self):
        """Release owned GL resources while their context is still current."""
        if self._closed:
            return
        self._close_resources()

    def _close_resources(self):
        # Set this before invoking any native cleanup.  A driver/context loss
        # or Window.close() may dispatch on_close synchronously.
        self._closed = True
        try:
            self.window.switch_to()
            self._release_solid()
            self._delete(self._section_cap)
            self._section_cap = None
            for record in self._overlays.values():
                self._release_gpu(record)
            self._overlays.clear()
            self._release_scene()
            self._release_peel()
            self._gl_del(self._gl.glDeleteTextures, self._dummy_depth)
            self._dummy_depth = 0
            for name in ("_blit_vl", "_resolve_vl", "_depth_copy_vl"):
                resource = getattr(self, name)
                if resource is not None:
                    resource.delete()
                    setattr(self, name, None)
            self._gl.glUseProgram(0)
            for name in ("_mesh_prog", "_wire_prog", "_line_prog", "_point_prog",
                         "_flat_prog", "_blit_prog", "_resolve_prog", "_depth_copy_prog"):
                resource = getattr(self, name)
                if resource is not None:
                    resource.delete()
                    setattr(self, name, None)
            if self._ui is not None:
                self._ui.shutdown()
                self._ui = None
        finally:
            self.window.close()

    def on_draw(self):
        if self._closed:
            return
        self._draw_frame()

    def _draw_frame(self):
        self._sync_size()
        if self._ui is None:
            self._draw_scene()
            return
        self._ui.new_frame()
        # Draw viewport controls beneath application panels, before their input
        # and layout. Floating tools keep priority and the caller's last item.
        self._viewport_context_menu()
        x, y, w, h = self._ui.viewport_rect
        if self._navigation_cancels_turn():
            self.camera.cancel_turn()
        elif self.camera.step_turn():
            self.fit_scene()
        if w >= 160 and h >= 160:
            size = self._view_cube.size
            direction = self._view_cube.draw(self._ui, self.camera.frame(), (x+12, y+h-size-12, size, size))
            if direction is not None:
                self.camera.start_turn(direction)
                self.fit_scene()
        if self._tick is not None:
            self._tick()
        if self._closed:
            return
        x, y, w, h = self._ui.viewport_rect
        sx = self.camera.width / max(1, self.window.width)
        sy = self.camera.height / max(1, self.window.height)
        self.camera.viewport = (x*sx, y*sy, w*sx, h*sy)
        self._note_interaction()
        self._draw_scene()
        self._bind_window()
        gl = self._gl
        gl.glDisable(gl.GL_DEPTH_TEST)
        gl.glEnable(gl.GL_BLEND)
        try:
            self._ui.render()
        finally:
            gl.glDisable(gl.GL_BLEND)
            gl.glEnable(gl.GL_DEPTH_TEST)
        self._count_frame()

    def fit_scene(self):
        """Frame the model on the current orientation and pull it inside the clip planes."""
        from .view import _fit_view
        _fit_view(self)

    def _viewport_menu_allowed(self):
        allow = self.allow_viewport_menu
        if allow is None:
            return True
        return bool(allow())

    def _viewport_context_menu(self):
        from .gui import MenuItem
        ui = self._ui
        items = [
            MenuItem("Fit", shortcut="F"),
            None,
            MenuItem("Edges", shortcut="L", checked=self.show_edges),
            MenuItem("Points", shortcut="O", checked=self.show_points),
            MenuItem("Wireframe", shortcut="W", checked=self._wireframe),
            None,
            MenuItem(f"Quality: {self.quality}", shortcut="G"),
            MenuItem("Show FPS in title", checked=self.show_fps),
        ]
        choice = ui.ContextMenu("Viewport", items)
        if choice == (0,):
            self.camera.cancel_turn()
            self.fit_scene()
        elif choice == (2,):
            self.show_edges = not self.show_edges
        elif choice == (3,):
            self.show_points = not self.show_points
        elif choice == (4,):
            self._wireframe = not self._wireframe
        elif choice == (6,):
            self.cycle_quality()
        elif choice == (7,):
            self.show_fps = not self.show_fps
            self._apply_title()
        io = ui.GetIO()
        pos = tuple(getattr(io, "MousePos", (-1.0, -1.0)))
        if bool(io.MouseClicked[1]):
            self._right_press = pos
        if not bool(io.MouseReleased[1]):
            if not bool(io.MouseDown[1]):
                self._right_press = None
            return
        press = self._right_press
        self._right_press = None
        if press is None or not self._viewport_menu_allowed() or bool(io.WantCaptureMouse):
            return
        if (pos[0] - press[0]) ** 2 + (pos[1] - press[1]) ** 2 > 25.0:
            return
        x, y, w, h = ui.viewport_rect
        if x <= pos[0] < x + w and y <= pos[1] < y + h:
            ui.OpenContextMenu("Viewport")
            # Opening happens after this frame's menu pass. Draw it now so the
            # frame that created it does not treat the popup as unseen and close it.
            ui.ContextMenu("Viewport", items)

    def _navigation_cancels_turn(self):
        io = self._ui.GetIO()
        if bool(io.MouseDown[2]) or (bool(io.MouseDown[0]) and bool(io.MouseDown[1])):
            return True
        if abs(float(getattr(io, "MouseWheel", 0.0))) > 0.0:
            return True
        press = self._right_press
        if press is None or not bool(io.MouseDown[1]):
            return False
        pos = io.MousePos
        return (pos[0] - press[0]) ** 2 + (pos[1] - press[1]) ** 2 > 25.0

    def _set_render_viewport(self, x, y, width, height):
        self._render_viewport.set(x, y, width, height)
        self._gl.glViewport(x, y, width, height)
        if self._scene_clipping:
            self._clip_scene_viewport(width, height)
        else:
            self._render_clip.set(x, y, width, height)

    def _sync_size(self):
        w, h = self.window.get_size()
        fb = getattr(self.window, "get_framebuffer_size", None)
        if fb is not None:
            try:
                fw, fh = fb()
            except Exception:
                fw, fh = w, h
        else:
            fw, fh = w, h
        self.camera.width = max(int(fw), 1)
        self.camera.height = max(int(fh), 1)
        self._set_render_viewport(0, 0, self.camera.width, self.camera.height)

    def capture_rgba(self, label=None, *, include_ui=False):
        """Render to an owned offscreen target and return top-down RGBA pixels.

        An invisible X11 window has no reliable back buffer. Resolving into
        our own FBO also makes capture independent of occlusion and desktop
        compositing. The renderer and its anti-aliasing are shared with show().
        Set include_ui to render the application's frame callback and controls.
        """
        self.window.switch_to()
        self._sync_size()
        gl = self._gl
        w, h = int(self.camera.width), int(self.camera.height)
        color = depth = fbo = 0
        try:
            color = self._make_tex(gl.GL_RGBA8, gl.GL_RGBA, gl.GL_UNSIGNED_BYTE, w, h)
            depth = self._make_tex(gl.GL_DEPTH_COMPONENT24, gl.GL_DEPTH_COMPONENT, gl.GL_UNSIGNED_INT, w, h, True)
            fbo = self._gl_gen(gl.glGenFramebuffers)
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, fbo)
            gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0, gl.GL_TEXTURE_2D, color, 0)
            gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_DEPTH_ATTACHMENT, gl.GL_TEXTURE_2D, depth, 0)
            gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0)
            if gl.glCheckFramebufferStatus(gl.GL_FRAMEBUFFER) != gl.GL_FRAMEBUFFER_COMPLETE:
                raise RuntimeError("Cannot allocate image capture framebuffer")
            self._capture_fbo = fbo
            if include_ui:
                self._draw_frame()
            else:
                self._draw_scene()
            self._bind_window()
            if label:
                gl.glDisable(gl.GL_DEPTH_TEST)
                caption = self._pyglet.text.Label(str(label), x=16, y=self.window.height-24,
                                                  font_size=12, color=(45, 50, 58, 255))
                caption.draw()
                caption.delete()
            buf = (ctypes.c_ubyte * (w*h*4))()
            gl.glPixelStorei(gl.GL_PACK_ALIGNMENT, 1)
            gl.glReadBuffer(gl.GL_COLOR_ATTACHMENT0)
            gl.glReadPixels(0, 0, w, h, gl.GL_RGBA, gl.GL_UNSIGNED_BYTE, buf)
            arr = self._np.frombuffer(buf, dtype=self._np.uint8).reshape(h, w, 4)
            return arr[::-1].copy()
        finally:
            self._capture_fbo = 0
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)
            self._gl_del(gl.glDeleteFramebuffers, fbo)
            self._gl_del(gl.glDeleteTextures, color)
            self._gl_del(gl.glDeleteTextures, depth)

    def capture_image(self, *, include_ui=True):
        """Capture an owned render target as a pyglet image, including controls."""
        pixels = self.capture_rgba(include_ui=include_ui)
        height, width = pixels.shape[:2]
        return self._pyglet.image.ImageData(width, height, "RGBA", pixels.tobytes(), pitch=-width*4)

    def set_user_callback(self, fn):
        self._tick = fn

    def show(self):
        self._pyglet.app.run()

    def unshow(self):
        self.close()

    def set_solid(self, packed):
        """Upload a packed scene as ONE merged GPU part.

        Per-assembly-part vertex lists cost four draw calls each; with hundreds of parts the
        frame time is all Python/driver call overhead. Hiding a part only changes the draw
        ranges inside those buffers.
        """
        self._hidden_parts = set()
        self._applied_hidden = frozenset()
        self._span_cache = {}
        self._split_cache = None
        self._release_solid()
        if packed is None:
            self._solid = None
            self._source_packed = None
            return
        self._source_packed = packed
        self._install_merged(packed)

    def _install_merged(self, packed):
        gpu = self._upload_solid(packed)
        gpu["name"] = ""
        self._solid = {"packed": self._source_packed, "parts": [gpu]}

    def set_hidden_parts(self, hidden):
        hidden = frozenset(hidden or ())
        self._hidden_parts = set(hidden)
        if hidden == getattr(self, "_applied_hidden", None):
            return
        # The merged buffers stay on the GPU. The next frame draws different spans.
        self._applied_hidden = hidden
        self._span_cache = {}

    def _gpu_parts(self):
        solid = self._solid
        if solid is None:
            return []
        return solid.get("parts") or []

    def _visible_gpu_parts(self):
        hidden = getattr(self, "_hidden_parts", set())
        return [part for part in self._gpu_parts() if part.get("name") not in hidden]

    def visible_part_packeds(self):
        return [part["packed"] for part in self._visible_gpu_parts()]

    def look_at_dir(self, pos, center, up, *args):
        self.camera.eye = (float(pos[0]), float(pos[1]), float(pos[2]))
        self.camera.center = (float(center[0]), float(center[1]), float(center[2]))
        self.camera.up = (float(up[0]), float(up[1]), float(up[2]))

    def set_view_center_raw(self, center, *args):
        self.camera.center = (float(center[0]), float(center[1]), float(center[2]))

    def set_view_center_and_look_at(self, center, *args):
        self.set_view_center_raw(center)

    def get_view_center(self):
        return self.camera.center

    def get_view_camera_parameters(self):
        return _CamParams(self.camera)

    def get_view_projection_mode(self):
        return "orthographic" if self.camera.ortho else "perspective"

    def set_view_projection_mode(self, mode):
        self.camera.ortho = "ortho" in str(mode).lower()

    def get_vertical_fov_degrees(self):
        return math.degrees(self.camera.fov)

    def set_vertical_fov_degrees(self, deg):
        self.camera.fov = math.radians(min(170.0, max(1.0, float(deg))))

    def get_length_scale(self):
        tan_half = math.tan(0.5 * self.camera.fov)
        return self.camera.zoom / max(2.0 * tan_half, 1e-8)

    def get_window_size(self):
        return self.window.get_size()

    def get_bounding_box(self):
        solid = self._solid
        if solid is None:
            raise RuntimeError("no solid")
        return solid["packed"]["bounds"]

    def set_transparency_mode(self, mode):
        name = str(mode or "none").lower()
        if "pretty" in name:
            self._transparency = "pretty"
        elif "simple" in name:
            self._transparency = "simple"
        else:
            self._transparency = "none"

    def set_solid_transparent(self, enabled):
        """Render the workpiece translucently while retaining its colors and picks."""
        self._solid_transparent = bool(enabled)
        self.set_transparency_mode("pretty" if enabled else "none")

    def key_down(self, name):
        key = getattr(self._pyglet.window.key, name, None)
        return (not self._wants_keyboard() and key is not None and key in self._held
                and (self._ui is None or key not in self._ui._consumed_keys))

    def register_surface_mesh(
            self, name, verts, faces, color=(0.7, 0.7, 0.7), transparency=0.0,
            smooth_shade=True, material=None, back_face_policy=None, **kwargs):
        alpha = max(0.0, min(1.0, 1.0 - float(transparency or 0.0)))
        self._overlays[name] = {
            "verts": [tuple(v) for v in verts],
            "faces": [tuple(f[:3]) for f in faces],
            "color": (float(color[0]), float(color[1]), float(color[2])),
            "alpha": alpha,
            "flat": material == "flat" or not smooth_shade,
            "enabled": True,
            "gpu": None,
        }
        return MeshHandle(self, name)

    def remove_surface_mesh(self, name, error_if_absent=False):
        rec = self._overlays.pop(name, None)
        if rec is None and error_if_absent:
            raise KeyError(name)
        if rec is not None:
            self._release_gpu(rec)

    def _update_overlay_verts(self, name, verts):
        rec = self._overlays.get(name)
        if rec is None:
            return
        rec["verts"] = [tuple(v) for v in verts]
        self._release_gpu(rec)

    def _release_gpu(self, rec):
        gpu = rec.get("gpu")
        rec["gpu"] = None
        if not gpu:
            return
        self._delete(gpu.get("vl"))
        self._delete(gpu.get("wire"))

    def _release_solid(self):
        solid = self._solid
        self._solid = None
        if not solid:
            return
        parts = solid.get("parts")
        if not parts:
            parts = [solid]
        for part in parts:
            for key in ("mesh", "line", "line_cap", "point", "wire", "opaque_mesh"):
                self._delete(part.get(key))

    def _upload_overlay(self, rec):
        if rec.get("gpu") is not None:
            return rec["gpu"]
        verts = rec["verts"]
        faces = rec["faces"]
        if not verts or not faces:
            return None
        nvert = len(verts)
        idx = rec["faces"]
        if rec["flat"]:
            vl = self._indexed(self._flat_prog, nvert, idx, in_pos=verts)
            rec["gpu"] = {
                "vl": vl,
                "nvert": nvert,
                "flat": True,
                "wire": self._make_wire(verts, faces),
            }
            return rec["gpu"]
        nrm = _g._face_normals(verts, faces)
        vl = self._indexed(
            self._mesh_prog,
            nvert,
            idx,
            in_pos=verts,
            in_n=nrm,
            in_color=self._colors(nvert, rec["color"]),
            in_uv=[(0.0, 0.0)] * nvert,
        )
        rec["gpu"] = {
            "vl": vl,
            "nvert": nvert,
            "flat": False,
            "wire": self._make_wire(verts, faces),
        }
        return rec["gpu"]

    def _upload_solid(self, packed):
        out = {
            "packed": packed,
            "mesh": None,
            "line": None,
            "line_cap": None,
            "point": None,
            "wire": None,
            "base": None,
            "line_base": None,
            "line_cap_base": None,
            "point_base": None,
        }
        if packed["mesh_idx"]:
            pos = packed["mesh_pos"]
            nrm = packed["mesh_n"]
            uvs = packed.get("mesh_uv")
            if not uvs or len(uvs) != len(pos):
                uvs = [(0.0, 0.0)] * len(pos)
            base = self._np.asarray(packed["mesh_color"], dtype="f4")
            out["mesh"] = self._indexed(
                self._mesh_prog,
                len(pos),
                packed["mesh_idx"],
                in_pos=pos,
                in_n=nrm,
                in_color=base,
                in_uv=uvs,
            )
            out["base"] = base
            out["wire"] = self._make_wire(pos, packed["mesh_idx"])
        if packed["line_idx"]:
            n = len(packed["line_start"])
            base = self._colors(n, _g._LINE_COLOR)
            out["line"] = self._indexed(
                self._line_prog,
                n,
                packed["line_idx"],
                in_start=packed["line_start"],
                in_end=packed["line_end"],
                in_next=packed["line_next"],
                in_color=base,
            )
            out["line_base"] = base
        if packed["line_cap_pos"]:
            n = len(packed["line_cap_pos"])
            base = self._colors(n, _g._LINE_COLOR)
            out["line_cap"] = self._array(
                self._point_prog,
                n,
                in_pos=packed["line_cap_pos"],
                in_corner=packed["line_cap_corner"],
                in_color=base,
            )
            out["line_cap_base"] = base
        if packed["point_pos"]:
            n = len(packed["point_pos"])
            base = self._colors(n, _g._POINT_COLOR)
            out["point"] = self._array(
                self._point_prog,
                n,
                in_pos=packed["point_pos"],
                in_corner=packed["point_corner"],
                in_color=base,
            )
            out["point_base"] = base
        out["opaque_mesh"] = None
        out["selected_line"] = False
        out["part_ranges"] = _g.part_draw_ranges(packed)
        out["name_ranges"] = {key: _name_ranges(packed.get(key) or ()) for key in
                              ("vert_names", "line_names", "line_cap_names", "point_names")}
        out["color_state"] = {}
        return out

    def _is_sel(self, name, sel):
        if not name or not sel:
            return False
        if name in sel:
            return True
        try:
            from .view import _name_is_selected
            return _name_is_selected(name, sel)
        except Exception:
            return False

    def _write_colors(self, vl, colors):
        if vl is None:
            return
        flat = self._flat(colors)
        try:
            # pyglet exposes a ctypes view whose getter invalidates the GPU
            # buffer. A NumPy copy avoids converting millions of floats to
            # Python objects for each selection change.
            self._np.ctypeslib.as_array(vl.in_color)[:] = flat
            return
        except (AttributeError, TypeError, ValueError):
            pass
        try:
            vl.set_attribute_data("in_color", flat)
            return
        except Exception:
            pass
        try:
            vl.in_color = flat
        except Exception:
            pass

    def highlight_solid(self, selected, mate_refs=None):
        self._last_highlight = (list(selected or []), list(mate_refs or []))
        solid = self._solid
        if solid is None:
            return
        sel = set(selected or [])
        refs = list(mate_refs or [])
        from .view import _constraint_ref_color

        def paint(part, key, vl, base, hl_rgb, alias_lookup=None):
            if vl is None or base is None:
                return False, None
            ranges = part["name_ranges"][key]
            changes = []
            for name in ranges:
                aliases = None
                if alias_lookup is not None:
                    aliases = alias_lookup.get(name)
                mate = _constraint_ref_color(name, refs, aliases)
                if mate is not None:
                    changes.append((name, tuple(mate)))
                elif sel and (
                        self._is_sel(name, sel)
                        or (aliases and any(self._is_sel(alias, sel) for alias in aliases))):
                    changes.append((name, tuple(hl_rgb)))
            state = tuple(changes)
            previous, colors = part["color_state"].get(key, ((), None))
            if state == previous:
                return bool(state), colors
            colors = base.copy() if changes else base
            for name, color in changes:
                for span in ranges[name]:
                    colors[span] = color
            self._write_colors(vl, colors)
            part["color_state"][key] = state, colors
            return bool(changes), colors

        selected_line = False
        for part in self._gpu_parts():
            packed = part["packed"]
            _, mesh_colors = paint(
                part, "vert_names", part["mesh"], part["base"], _g._SELECT_SURFACE)
            selected_line = paint(
                part, "line_names", part["line"], part["line_base"], _g._SELECT_CURVE)[0] or selected_line
            paint(
                part, "line_cap_names", part.get("line_cap"), part.get("line_cap_base"), _g._SELECT_CURVE)
            paint(
                part, "point_names", part["point"], part["point_base"], _g._SELECT_POINT,
                packed.get("point_aliases") or {})
            self._rebuild_opaque_highlight(part, refs, mesh_colors)
        solid["selected_line"] = selected_line

    def _rebuild_opaque_highlight(self, part, refs, colors):
        self._delete(part.get("opaque_mesh"))
        part["opaque_mesh"] = None
        packed = part.get("packed") or {}
        if part.get("mesh") is None or colors is None:
            return
        from .view import _mate_triangle_indices
        kept = _mate_triangle_indices(packed.get("mesh_idx") or [], packed.get("vert_names") or [], refs)
        if not kept:
            return
        pos = packed["mesh_pos"]
        nrm = packed["mesh_n"]
        uvs = packed.get("mesh_uv")
        if not uvs or len(uvs) != len(pos):
            uvs = [(0.0, 0.0)] * len(pos)
        part["opaque_mesh"] = self._indexed(
            self._mesh_prog,
            len(pos),
            kept,
            in_pos=pos,
            in_n=nrm,
            in_color=colors,
            in_uv=uvs,
        )

    def set_title(self, text):
        self._title_text = text
        self._apply_title()

    def _apply_title(self):
        text = self._title_text
        if self.show_fps and self._fps > 0.0:
            text = f"{text}  [{self._fps:.0f} fps]"
        try:
            self.window.set_caption(text)
        except Exception:
            pass

    def cycle_quality(self):
        order = ("high", "balanced", "fast")
        self.quality = order[(order.index(self.quality) + 1) % len(order)]

    def _render_settings(self):
        """(ssaa, msaa) for this frame. Navigation keeps the same preset."""
        quality = self.quality
        if quality == "fast":
            return 1, 1
        ssaa, msaa = max(int(_g._SSAA), 1), max(int(getattr(_g, "_MSAA", 1)), 1)
        if quality == "balanced":
            return 1, min(msaa, 4)
        return ssaa, msaa

    def _note_interaction(self):
        io = self._ui.GetIO()
        try:
            busy = any(bool(io.MouseDown[i]) for i in range(3)) or abs(float(io.MouseWheel)) > 0.0
        except Exception:
            busy = False
        if busy or self.camera._turn is not None:
            self._busy_until = time.monotonic() + 0.25

    def _count_frame(self):
        self._frame_count += 1
        now = time.monotonic()
        if now - self._frame_stamp >= 0.5:
            self._fps = self._frame_count / (now - self._frame_stamp)
            self._frame_stamp, self._frame_count = now, 0
            if self.show_fps:
                self._apply_title()

    def _set_camera(self, view, proj, cam):
        light = _g._light_in_view(cam)
        self._mesh_prog.use()
        names = self._mesh_prog.uniforms
        self._mesh_prog["u_view"] = view
        self._mesh_prog["u_proj"] = proj
        self._mesh_prog["u_checker"] = bool(self.checker)
        plane = self.section_plane
        self._mesh_prog["u_section_enabled"] = plane is not None
        self._mesh_prog["u_section_normal"] = plane[0] if plane else (0.0, 0.0, 1.0)
        self._mesh_prog["u_section_offset"] = float(plane[1]) if plane else 0.0
        for program in (self._line_prog, self._point_prog):
            program.use()
            program["u_section_enabled"] = plane is not None
            program["u_section_normal"] = plane[0] if plane else (0.0, 0.0, 1.0)
            program["u_section_offset"] = float(plane[1]) if plane else 0.0
        self._mesh_prog.use()
        self._mesh_prog["u_wireframe"] = False
        if "u_eye" in names:
            self._mesh_prog["u_eye"] = tuple(float(x) for x in cam.eye)
        if "u_light_dir" in names:
            self._mesh_prog["u_light_dir"] = light
        if "u_alpha" in names:
            self._mesh_prog["u_alpha"] = 1.0
        self._flat_prog.use()
        self._flat_prog["u_view"] = view
        self._flat_prog["u_proj"] = proj

    def _set_wire(self, view, proj):
        self._wire_prog.use()
        self._wire_prog["u_view"] = view
        self._wire_prog["u_proj"] = proj
        self._wire_prog["u_color"] = _g._WIRE_COLOR
        ssaa = max(float(getattr(self, "_draw_ssaa", _g._SSAA)), 1.0)
        self._wire_prog["u_width_px"] = _g._WIRE_WIDTH_PX * ssaa

    def _draw_wireframe(self, parts):
        """Draw triangle edges from the existing indexed mesh without a second VBO."""
        gl = self._gl
        if not hasattr(gl, "glPolygonMode"):
            return
        try:
            gl.glEnable(gl.GL_DEPTH_TEST)
            gl.glDepthFunc(gl.GL_LEQUAL)
            gl.glDepthMask(gl.GL_FALSE)
            gl.glPolygonMode(gl.GL_FRONT_AND_BACK, gl.GL_LINE)
            self._mesh_prog.use()
            self._mesh_prog["u_wireframe"] = True
            self._mesh_prog["u_checker"] = False
            self._mesh_prog["u_alpha"] = 1.0
            for part in parts:
                self._draw_part(self._mesh_prog, part, "mesh")
        finally:
            self._mesh_prog.use()
            self._mesh_prog["u_wireframe"] = False
            self._mesh_prog["u_checker"] = bool(self.checker)
            gl.glPolygonMode(gl.GL_FRONT_AND_BACK, gl.GL_FILL)
            gl.glDepthMask(gl.GL_TRUE)
            gl.glDepthFunc(gl.GL_LESS)

    def _set_impostor(
            self, prog, view, proj, radius, cam, depth_pull_px):
        prog.use()
        names = prog.uniforms
        if "u_view" in names:
            prog["u_view"] = view
        if "u_proj" in names:
            prog["u_proj"] = proj
        rad = float(max(radius, 1e-8))
        if "u_ortho" in names:
            prog["u_ortho"] = 1.0 if cam.ortho else 0.0
        if "u_near" in names:
            prog["u_near"] = float(cam.near)
        if "u_far" in names:
            prog["u_far"] = float(cam.far)
        if "u_view_scale" in names:
            prog["u_view_scale"] = float(cam.view_scale)
        if "u_viewport" in names:
            prog["u_viewport"] = (float(self._draw_w), float(self._draw_h))
        wpp = 2.0 * float(cam.view_scale) / float(max(int(self._draw_h), 1))
        if "u_radius_px" in names:
            prog["u_radius_px"] = rad / max(wpp, 1e-12)
        if "u_aa_px" in names:
            prog["u_aa_px"] = max(float(getattr(self, "_draw_ssaa", _g._SSAA)), 1.0)
        if "u_depth_pull_px" in names:
            ssaa = max(float(getattr(self, "_draw_ssaa", _g._SSAA)), 1.0)
            prog["u_depth_pull_px"] = float(depth_pull_px) * ssaa

    def _begin_impostors(self):
        gl = self._gl
        gl.glEnable(gl.GL_DEPTH_TEST)
        gl.glDepthFunc(gl.GL_LEQUAL)
        gl.glDepthMask(gl.GL_FALSE)
        gl.glEnable(gl.GL_MULTISAMPLE)
        a2c = getattr(gl, "GL_SAMPLE_ALPHA_TO_COVERAGE", None)
        a2one = getattr(gl, "GL_SAMPLE_ALPHA_TO_ONE", None)
        msaa = int(getattr(self, "_draw_samples", 1) or 1) > 1
        if msaa and a2c is not None:
            gl.glDisable(gl.GL_BLEND)
            gl.glEnable(a2c)
            if a2one is not None:
                gl.glEnable(a2one)
        else:
            if a2c is not None:
                gl.glDisable(a2c)
            if a2one is not None:
                gl.glDisable(a2one)
            gl.glEnable(gl.GL_BLEND)
            gl.glBlendFunc(gl.GL_SRC_ALPHA, gl.GL_ONE_MINUS_SRC_ALPHA)

    def _end_impostors(self):
        gl = self._gl
        a2c = getattr(gl, "GL_SAMPLE_ALPHA_TO_COVERAGE", None)
        a2one = getattr(gl, "GL_SAMPLE_ALPHA_TO_ONE", None)
        if a2c is not None:
            gl.glDisable(a2c)
        if a2one is not None:
            gl.glDisable(a2one)
        gl.glDepthFunc(gl.GL_LEQUAL)
        gl.glDepthMask(gl.GL_TRUE)
        gl.glEnable(gl.GL_DEPTH_TEST)
        gl.glDisable(gl.GL_BLEND)

    def _begin_line_union(self, scene):
        gl = self._gl
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, int(scene["line_fbo"]))
        self._set_render_viewport(0, 0, int(self._draw_w), int(self._draw_h))
        gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0)
        gl.glClearColor(0.0, 0.0, 0.0, 0.0)
        gl.glClear(gl.GL_COLOR_BUFFER_BIT)
        gl.glEnable(gl.GL_DEPTH_TEST)
        gl.glDepthFunc(gl.GL_LESS)
        gl.glDepthMask(gl.GL_FALSE)
        alpha_to_coverage = getattr(gl, "GL_SAMPLE_ALPHA_TO_COVERAGE", None)
        if alpha_to_coverage is not None:
            gl.glDisable(alpha_to_coverage)
        gl.glEnable(gl.GL_BLEND)
        gl.glBlendEquation(gl.GL_MAX)
        gl.glBlendFunc(gl.GL_ONE, gl.GL_ONE)

    def _finish_line_union(self, scene):
        gl = self._gl
        if int(scene.get("samples") or 1) > 1:
            gl.glBindFramebuffer(gl.GL_READ_FRAMEBUFFER, int(scene["line_fbo"]))
            gl.glBindFramebuffer(
                gl.GL_DRAW_FRAMEBUFFER, int(scene["line_resolve_fbo"]))
            gl.glBlitFramebuffer(
                0, 0, int(self._draw_w), int(self._draw_h),
                0, 0, int(self._draw_w), int(self._draw_h),
                gl.GL_COLOR_BUFFER_BIT, gl.GL_NEAREST)
        self._bind_draw_target()
        gl.glBlendEquation(gl.GL_FUNC_ADD)
        gl.glDisable(gl.GL_DEPTH_TEST)
        gl.glDepthMask(gl.GL_FALSE)
        gl.glEnable(gl.GL_BLEND)
        gl.glBlendFunc(gl.GL_SRC_ALPHA, gl.GL_ONE_MINUS_SRC_ALPHA)
        self._blit_color(scene["line_color"])
        gl.glDisable(gl.GL_BLEND)
        gl.glDepthMask(gl.GL_TRUE)
        gl.glDepthFunc(gl.GL_LESS)
        gl.glEnable(gl.GL_DEPTH_TEST)

    def _bind_draw_target(self):
        gl = self._gl
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, int(self._draw_fbo))
        self._set_render_viewport(0, 0, int(self._draw_w), int(self._draw_h))
        if self._draw_fbo:
            gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0)
        else:
            gl.glDrawBuffer(gl.GL_BACK)

    def _bind_window(self):
        gl = self._gl
        fbo = getattr(self, "_capture_fbo", 0)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, fbo)
        self._set_render_viewport(0, 0, int(self.camera.width), int(self.camera.height))
        gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0 if fbo else gl.GL_BACK)

    def _make_rb(self, internal, w, h, samples):
        gl = self._gl
        rb = self._gl_gen(gl.glGenRenderbuffers)
        gl.glBindRenderbuffer(gl.GL_RENDERBUFFER, rb)
        samples = int(samples)
        if samples > 1:
            gl.glRenderbufferStorageMultisample(
                gl.GL_RENDERBUFFER, samples, internal, int(w), int(h))
        else:
            gl.glRenderbufferStorage(gl.GL_RENDERBUFFER, internal, int(w), int(h))
        gl.glBindRenderbuffer(gl.GL_RENDERBUFFER, 0)
        return rb

    def _release_scene(self):
        scene = self._scene
        self._scene = None
        if not scene:
            return
        gl = self._gl
        for key in ("fbo", "resolve_fbo", "line_fbo", "line_resolve_fbo"):
            self._gl_del(gl.glDeleteFramebuffers, scene.get(key))
        for key in ("color_rb", "depth_rb", "line_rb"):
            self._gl_del(gl.glDeleteRenderbuffers, scene.get(key))
        for key in ("color", "depth", "line_color"):
            self._gl_del(gl.glDeleteTextures, scene.get(key))

    def _max_rb_size(self):
        cached = getattr(self, "_max_rb_cache", None)
        if cached is None:
            cached = self._max_rb_cache = self._query_max_rb_size()
        return cached

    def _query_max_rb_size(self):
        gl = self._gl
        buf = (ctypes.c_int * 1)()
        try:
            gl.glGetIntegerv(gl.GL_MAX_RENDERBUFFER_SIZE, buf)
        except Exception:
            return 8192
        return max(int(buf[0]), 1)

    def _max_samples(self):
        cached = getattr(self, "_max_samples_cache", None)
        if cached is None:
            cached = self._max_samples_cache = self._query_max_samples()
        return cached

    def _query_max_samples(self):
        gl = self._gl
        buf = (ctypes.c_int * 1)()
        try:
            gl.glGetIntegerv(gl.GL_MAX_SAMPLES, buf)
        except Exception:
            return 1
        return max(int(buf[0]), 1)

    def _try_scene(self, w, h, samples):
        gl = self._gl
        samples = max(int(samples), 1)
        color_rb = depth_rb = fbo = resolve_fbo = color = depth = 0
        line_rb = line_fbo = line_resolve_fbo = line_color = 0
        if samples > 1:
            color_rb = self._make_rb(gl.GL_RGBA8, w, h, samples)
            depth_rb = self._make_rb(gl.GL_DEPTH24_STENCIL8, w, h, samples)
            fbo = self._gl_gen(gl.glGenFramebuffers)
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, fbo)
            gl.glFramebufferRenderbuffer(gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0, gl.GL_RENDERBUFFER, color_rb)
            gl.glFramebufferRenderbuffer(gl.GL_FRAMEBUFFER, gl.GL_DEPTH_STENCIL_ATTACHMENT, gl.GL_RENDERBUFFER, depth_rb)
        else:
            color = self._make_tex(gl.GL_RGBA8, gl.GL_RGBA, gl.GL_UNSIGNED_BYTE, w, h)
            depth = self._make_tex(gl.GL_DEPTH24_STENCIL8, gl.GL_DEPTH_STENCIL, gl.GL_UNSIGNED_INT_24_8, w, h, True)
            fbo = self._gl_gen(gl.glGenFramebuffers)
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, fbo)
            gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0, gl.GL_TEXTURE_2D, color, 0)
            gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_DEPTH_STENCIL_ATTACHMENT, gl.GL_TEXTURE_2D, depth, 0)
        gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0)
        status = gl.glCheckFramebufferStatus(gl.GL_FRAMEBUFFER)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)
        if samples > 1:
            color = self._make_tex(gl.GL_RGBA8, gl.GL_RGBA, gl.GL_UNSIGNED_BYTE, w, h)
            resolve_fbo = self._gl_gen(gl.glGenFramebuffers)
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, resolve_fbo)
            gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0, gl.GL_TEXTURE_2D, color, 0)
            gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0)
            resolve_ok = gl.glCheckFramebufferStatus(gl.GL_FRAMEBUFFER) == gl.GL_FRAMEBUFFER_COMPLETE
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)
        else:
            resolve_ok = True
            resolve_fbo = 0
            depth_rb = 0
        if status == gl.GL_FRAMEBUFFER_COMPLETE and resolve_ok:
            line_color = self._make_tex(
                gl.GL_RGBA8, gl.GL_RGBA, gl.GL_UNSIGNED_BYTE, w, h)
            line_fbo = self._gl_gen(gl.glGenFramebuffers)
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, line_fbo)
            if samples > 1:
                line_rb = self._make_rb(gl.GL_RGBA8, w, h, samples)
                gl.glFramebufferRenderbuffer(
                    gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0,
                    gl.GL_RENDERBUFFER, line_rb)
                gl.glFramebufferRenderbuffer(
                    gl.GL_FRAMEBUFFER, gl.GL_DEPTH_ATTACHMENT,
                    gl.GL_RENDERBUFFER, depth_rb)
            else:
                gl.glFramebufferTexture2D(
                    gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0,
                    gl.GL_TEXTURE_2D, line_color, 0)
                gl.glFramebufferTexture2D(
                    gl.GL_FRAMEBUFFER, gl.GL_DEPTH_ATTACHMENT,
                    gl.GL_TEXTURE_2D, depth, 0)
            gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0)
            line_ok = gl.glCheckFramebufferStatus(
                gl.GL_FRAMEBUFFER) == gl.GL_FRAMEBUFFER_COMPLETE
            if samples > 1 and line_ok:
                line_resolve_fbo = self._gl_gen(gl.glGenFramebuffers)
                gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, line_resolve_fbo)
                gl.glFramebufferTexture2D(
                    gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0,
                    gl.GL_TEXTURE_2D, line_color, 0)
                gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0)
                line_ok = gl.glCheckFramebufferStatus(
                    gl.GL_FRAMEBUFFER) == gl.GL_FRAMEBUFFER_COMPLETE
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)
        else:
            line_ok = False
        if status != gl.GL_FRAMEBUFFER_COMPLETE or not resolve_ok or not line_ok:
            self._gl_del(gl.glDeleteFramebuffers, fbo)
            self._gl_del(gl.glDeleteFramebuffers, resolve_fbo)
            self._gl_del(gl.glDeleteFramebuffers, line_fbo)
            self._gl_del(gl.glDeleteFramebuffers, line_resolve_fbo)
            self._gl_del(gl.glDeleteRenderbuffers, color_rb)
            self._gl_del(gl.glDeleteRenderbuffers, depth_rb)
            self._gl_del(gl.glDeleteRenderbuffers, line_rb)
            self._gl_del(gl.glDeleteTextures, color)
            self._gl_del(gl.glDeleteTextures, depth)
            self._gl_del(gl.glDeleteTextures, line_color)
            return None
        scene = {
            "w": w, "h": h, "samples": samples,
            "fbo": fbo, "resolve_fbo": resolve_fbo,
            "color_rb": color_rb, "depth_rb": depth_rb, "color": color,
            "line_rb": line_rb, "line_fbo": line_fbo,
            "line_resolve_fbo": line_resolve_fbo, "line_color": line_color,
        }
        if samples <= 1:
            scene["depth"] = depth
        return scene

    def _ensure_scene(self, w, h, msaa=None):
        wanted = getattr(_g, "_MSAA", 4) if msaa is None else msaa
        samples = min(max(int(wanted), 1), self._max_samples())
        scene = self._scene
        if scene is not None and scene["w"] == w and scene["h"] == h and scene.get("samples") == samples:
            return scene
        self._release_scene()
        scene = self._try_scene(w, h, samples)
        if scene is None and samples > 1:
            scene = self._try_scene(w, h, 1)
        self._scene = scene
        return scene

    def _set_sample_shading(self, on):
        gl = self._gl
        cap = getattr(gl, "GL_SAMPLE_SHADING", None)
        if cap is None:
            return
        if on:
            gl.glEnable(gl.GL_MULTISAMPLE)
            gl.glEnable(cap)
            try:
                gl.glMinSampleShading(1.0)
            except Exception:
                pass
        else:
            gl.glDisable(cap)

    def _resolve_ssaa(self, scene, fw, fh):
        gl = self._gl
        w, h = int(scene["w"]), int(scene["h"])
        if int(scene.get("samples") or 1) > 1 and scene.get("resolve_fbo"):
            gl.glBindFramebuffer(gl.GL_READ_FRAMEBUFFER, int(scene["fbo"]))
            gl.glBindFramebuffer(gl.GL_DRAW_FRAMEBUFFER, int(scene["resolve_fbo"]))
            gl.glBlitFramebuffer(0, 0, w, h, 0, 0, w, h, gl.GL_COLOR_BUFFER_BIT, gl.GL_NEAREST)
            color = int(scene["color"])
        else:
            color = int(scene["color"])
        self._bind_window()
        gl.glDisable(gl.GL_DEPTH_TEST)
        gl.glDepthMask(gl.GL_FALSE)
        gl.glDisable(gl.GL_BLEND)
        self._resolve_prog.use()
        try:
            self._resolve_prog["u_image"] = 0
        except Exception:
            pass
        self._resolve_prog["u_ssaa"] = float(max(getattr(self, "_draw_ssaa", _g._SSAA), 1))
        gl.glActiveTexture(gl.GL_TEXTURE0)
        gl.glBindTexture(gl.GL_TEXTURE_2D, color)
        self._resolve_vl.draw(self._triangles)
        gl.glDepthMask(gl.GL_TRUE)
        gl.glEnable(gl.GL_DEPTH_TEST)

    def _unbind_tex_units(self, count=3):
        gl = self._gl
        for i in range(int(count)):
            gl.glActiveTexture(gl.GL_TEXTURE0 + i)
            gl.glBindTexture(gl.GL_TEXTURE_2D, 0)
        gl.glActiveTexture(gl.GL_TEXTURE0)

    def _set_peel(self, on):
        peel = 1.0 if on else 0.0
        vp = (float(self._draw_w), float(self._draw_h))
        dummy = self._dummy_depth
        opaque = dummy
        prev = dummy
        if on and self._peel is not None:
            opaque = self._peel["opaque_depth"]
            prev = self._peel["prev_depth"]
        gl = self._gl
        gl.glActiveTexture(gl.GL_TEXTURE1)
        gl.glBindTexture(gl.GL_TEXTURE_2D, int(opaque))
        gl.glActiveTexture(gl.GL_TEXTURE2)
        gl.glBindTexture(gl.GL_TEXTURE_2D, int(prev))
        gl.glActiveTexture(gl.GL_TEXTURE0)
        for prog in (self._mesh_prog, self._flat_prog):
            prog.use()
            prog["u_peel"] = peel
            prog["u_viewport"] = vp
            try:
                prog["t_opaque_depth"] = 1
                prog["t_peel_depth"] = 2
            except Exception:
                pass

    def _gl_gen(self, fn):
        ids = (ctypes.c_uint * 1)()
        fn(1, ids)
        return int(ids[0])

    def _gl_del(self, fn, handle):
        if not handle:
            return
        ids = (ctypes.c_uint * 1)(int(handle))
        fn(1, ids)

    def _make_tex(self, internal, fmt, ty, w, h, depth=False):
        gl = self._gl
        tex = self._gl_gen(gl.glGenTextures)
        gl.glBindTexture(gl.GL_TEXTURE_2D, tex)
        gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_MIN_FILTER, gl.GL_NEAREST)
        gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_MAG_FILTER, gl.GL_NEAREST)
        gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_WRAP_S, gl.GL_CLAMP_TO_EDGE)
        gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_WRAP_T, gl.GL_CLAMP_TO_EDGE)
        if depth:
            gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_COMPARE_MODE, gl.GL_NONE)
        gl.glTexImage2D(gl.GL_TEXTURE_2D, 0, internal, int(w), int(h), 0, fmt, ty, None)
        gl.glBindTexture(gl.GL_TEXTURE_2D, 0)
        return tex

    def _make_depth_fbo(self, depth_tex):
        gl = self._gl
        fbo = self._gl_gen(gl.glGenFramebuffers)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, fbo)
        gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_DEPTH_ATTACHMENT, gl.GL_TEXTURE_2D, depth_tex, 0)
        gl.glDrawBuffer(gl.GL_NONE)
        gl.glReadBuffer(gl.GL_NONE)
        ok = gl.glCheckFramebufferStatus(gl.GL_FRAMEBUFFER) == gl.GL_FRAMEBUFFER_COMPLETE
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)
        if not ok:
            self._gl_del(gl.glDeleteFramebuffers, fbo)
            return 0
        return fbo

    def _make_color_fbo(self, color_tex):
        gl = self._gl
        fbo = self._gl_gen(gl.glGenFramebuffers)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, fbo)
        gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0, gl.GL_TEXTURE_2D, color_tex, 0)
        gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0)
        ok = gl.glCheckFramebufferStatus(gl.GL_FRAMEBUFFER) == gl.GL_FRAMEBUFFER_COMPLETE
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)
        if not ok:
            self._gl_del(gl.glDeleteFramebuffers, fbo)
            return 0
        return fbo

    def _release_peel(self):
        peel = self._peel
        self._peel = None
        if not peel:
            return
        gl = self._gl
        for key in ("fbo", "opaque_fbo", "prev_fbo", "accum_fbo"):
            self._gl_del(gl.glDeleteFramebuffers, peel.get(key))
        for key in ("color", "depth", "opaque_depth", "prev_depth", "accum"):
            self._gl_del(gl.glDeleteTextures, peel.get(key))

    def _ensure_peel(self, w, h):
        peel = self._peel
        if peel is not None and peel["w"] == w and peel["h"] == h:
            return peel
        self._release_peel()
        gl = self._gl
        formats = []
        if getattr(gl, "GL_RGBA16F", None):
            formats.append((gl.GL_RGBA16F, gl.GL_FLOAT))
        formats.append((gl.GL_RGBA8, gl.GL_UNSIGNED_BYTE))
        for color_fmt, color_ty in formats:
            built = self._make_peel(w, h, color_fmt, color_ty)
            if built is not None:
                self._peel = built
                return built
        return None

    def _make_peel(self, w, h, color_fmt, color_ty):
        gl = self._gl
        color = self._make_tex(color_fmt, gl.GL_RGBA, color_ty, w, h)
        depth = self._make_tex(gl.GL_DEPTH_COMPONENT24, gl.GL_DEPTH_COMPONENT, gl.GL_UNSIGNED_INT, w, h, True)
        opaque = self._make_tex(gl.GL_DEPTH_COMPONENT24, gl.GL_DEPTH_COMPONENT, gl.GL_UNSIGNED_INT, w, h, True)
        prev = self._make_tex(gl.GL_DEPTH_COMPONENT24, gl.GL_DEPTH_COMPONENT, gl.GL_UNSIGNED_INT, w, h, True)
        fbo = self._gl_gen(gl.glGenFramebuffers)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, fbo)
        gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0, gl.GL_TEXTURE_2D, color, 0)
        gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_DEPTH_ATTACHMENT, gl.GL_TEXTURE_2D, depth, 0)
        gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0)
        status = gl.glCheckFramebufferStatus(gl.GL_FRAMEBUFFER)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)
        opaque_fbo = self._make_depth_fbo(opaque)
        prev_fbo = self._make_depth_fbo(prev)
        accum = self._make_tex(color_fmt, gl.GL_RGBA, color_ty, w, h)
        accum_fbo = self._make_color_fbo(accum)
        if status != gl.GL_FRAMEBUFFER_COMPLETE or not opaque_fbo or not prev_fbo or not accum_fbo:
            self._gl_del(gl.glDeleteFramebuffers, fbo)
            self._gl_del(gl.glDeleteFramebuffers, opaque_fbo)
            self._gl_del(gl.glDeleteFramebuffers, prev_fbo)
            self._gl_del(gl.glDeleteFramebuffers, accum_fbo)
            self._gl_del(gl.glDeleteTextures, color)
            self._gl_del(gl.glDeleteTextures, depth)
            self._gl_del(gl.glDeleteTextures, opaque)
            self._gl_del(gl.glDeleteTextures, prev)
            self._gl_del(gl.glDeleteTextures, accum)
            return None
        return {
            "w": w, "h": h, "fbo": fbo, "opaque_fbo": opaque_fbo, "prev_fbo": prev_fbo,
            "accum_fbo": accum_fbo, "color": color, "depth": depth,
            "opaque_depth": opaque, "prev_depth": prev, "accum": accum,
        }

    def _blit_depth(self, read_fbo, draw_fbo, w, h):
        gl = self._gl
        self._unbind_tex_units()
        gl.glBindFramebuffer(gl.GL_READ_FRAMEBUFFER, int(read_fbo))
        gl.glBindFramebuffer(gl.GL_DRAW_FRAMEBUFFER, int(draw_fbo))
        gl.glBlitFramebuffer(0, 0, w, h, 0, 0, w, h, gl.GL_DEPTH_BUFFER_BIT, gl.GL_NEAREST)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)

    def _copy_min_depth(self, depth_tex, dest_fbo, w, h):
        """Raise dest depth with this pass (Polyscope DepthMode::Greater)."""
        gl = self._gl
        self._unbind_tex_units()
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, int(dest_fbo))
        self._set_render_viewport(0, 0, int(w), int(h))
        gl.glDrawBuffer(gl.GL_NONE)
        gl.glEnable(gl.GL_DEPTH_TEST)
        gl.glDepthFunc(gl.GL_GREATER)
        gl.glDepthMask(gl.GL_TRUE)
        gl.glDisable(gl.GL_BLEND)
        gl.glColorMask(gl.GL_FALSE, gl.GL_FALSE, gl.GL_FALSE, gl.GL_FALSE)
        self._depth_copy_prog.use()
        try:
            self._depth_copy_prog["u_depth"] = 0
        except Exception:
            pass
        gl.glActiveTexture(gl.GL_TEXTURE0)
        gl.glBindTexture(gl.GL_TEXTURE_2D, int(depth_tex))
        self._depth_copy_vl.draw(self._triangles)
        gl.glBindTexture(gl.GL_TEXTURE_2D, 0)
        gl.glColorMask(gl.GL_TRUE, gl.GL_TRUE, gl.GL_TRUE, gl.GL_TRUE)
        gl.glDepthFunc(gl.GL_LESS)

    def _clear_depth_tex(self, fbo, value):
        gl = self._gl
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, int(fbo))
        gl.glDrawBuffer(gl.GL_NONE)
        gl.glClearDepth(float(value))
        gl.glClear(gl.GL_DEPTH_BUFFER_BIT)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)

    def _clear_color_fbo(self, fbo):
        gl = self._gl
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, int(fbo))
        gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0)
        gl.glClearColor(0.0, 0.0, 0.0, 0.0)
        gl.glClear(gl.GL_COLOR_BUFFER_BIT)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, 0)

    def _blit_color(self, tex):
        gl = self._gl
        self._blit_prog.use()
        try:
            self._blit_prog["u_image"] = 0
        except Exception:
            pass
        gl.glActiveTexture(gl.GL_TEXTURE0)
        gl.glBindTexture(gl.GL_TEXTURE_2D, int(tex))
        self._blit_vl.draw(self._triangles)

    def _draw_overlay(self, rec, alpha=None):
        gpu = self._upload_overlay(rec)
        if gpu is None:
            return
        a = rec["alpha"] if alpha is None else alpha
        ranges = rec.get("ranges")
        if gpu["flat"]:
            c = rec["color"]
            self._flat_prog["u_color"] = (c[0], c[1], c[2], a)
            self._draw(self._flat_prog, gpu["vl"], ranges)
            return
        self._mesh_prog["u_alpha"] = float(a)
        self._draw(self._mesh_prog, gpu["vl"], ranges)

    def _draw_overlay_list(self, recs, alpha=None):
        for rec in recs:
            self._draw_overlay(rec, alpha=alpha)

    def _draw_transparents(self, recs):
        if not recs:
            return
        gl = self._gl
        mode = self._transparency
        if mode == "none":
            self._set_peel(False)
            self._draw_overlay_list(recs, alpha=1.0)
            return
        if mode == "simple" or self._ensure_peel(self._draw_w, self._draw_h) is None:
            gl.glEnable(gl.GL_BLEND)
            gl.glBlendFunc(gl.GL_ONE, gl.GL_ONE_MINUS_SRC_ALPHA)
            gl.glEnable(gl.GL_DEPTH_TEST)
            gl.glDepthMask(gl.GL_FALSE)
            try:
                self._set_peel(False)
                self._draw_overlay_list(recs)
            finally:
                gl.glDepthMask(gl.GL_TRUE)
                gl.glDisable(gl.GL_BLEND)
            return
        self._draw_pretty(recs)

    def _draw_pretty(self, recs):
        """Front-to-back depth peel + under-composite (Polyscope Pretty)."""
        gl = self._gl
        peel = self._peel
        w, h = self._draw_w, self._draw_h
        self._unbind_tex_units()
        self._clear_depth_tex(peel["opaque_fbo"], 1.0)
        self._blit_depth(self._draw_fbo, peel["opaque_fbo"], w, h)
        self._clear_depth_tex(peel["prev_fbo"], 0.0)
        self._clear_color_fbo(peel["accum_fbo"])
        gl.glBlendEquation(gl.GL_FUNC_ADD)
        gl.glColorMask(gl.GL_TRUE, gl.GL_TRUE, gl.GL_TRUE, gl.GL_TRUE)
        for _pass in range(_g._PEEL_PASSES):
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, peel["fbo"])
            self._set_render_viewport(0, 0, w, h)
            gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0)
            gl.glClearColor(0.0, 0.0, 0.0, 0.0)
            gl.glClearDepth(1.0)
            gl.glClear(gl.GL_COLOR_BUFFER_BIT | gl.GL_DEPTH_BUFFER_BIT)
            gl.glEnable(gl.GL_DEPTH_TEST)
            gl.glDepthFunc(gl.GL_LESS)
            gl.glDepthMask(gl.GL_TRUE)
            gl.glDisable(gl.GL_BLEND)
            self._set_peel(True)
            self._draw_overlay_list(recs)
            self._unbind_tex_units()
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, peel["accum_fbo"])
            self._set_render_viewport(0, 0, w, h)
            gl.glDrawBuffer(gl.GL_COLOR_ATTACHMENT0)
            gl.glDisable(gl.GL_DEPTH_TEST)
            gl.glDepthMask(gl.GL_FALSE)
            gl.glEnable(gl.GL_BLEND)
            gl.glBlendFunc(gl.GL_ONE_MINUS_DST_ALPHA, gl.GL_ONE)
            self._blit_color(peel["color"])
            self._unbind_tex_units()
            self._copy_min_depth(peel["depth"], peel["prev_fbo"], w, h)
        self._bind_draw_target()
        gl.glDisable(gl.GL_DEPTH_TEST)
        gl.glDepthMask(gl.GL_FALSE)
        gl.glEnable(gl.GL_BLEND)
        gl.glBlendFunc(gl.GL_ONE, gl.GL_ONE_MINUS_SRC_ALPHA)
        self._blit_color(peel["accum"])
        gl.glDisable(gl.GL_BLEND)
        gl.glDepthMask(gl.GL_TRUE)
        gl.glEnable(gl.GL_DEPTH_TEST)
        gl.glDepthFunc(gl.GL_LESS)
        self._set_peel(False)
        self._unbind_tex_units()

    def _draw_section_caps(self, parts):
        """Fill the cut using GPU winding counts, including cavities and holes.

        Each closed occurrence is counted separately, so overlapping assembly
        parts cannot cancel one another. Moving the plane uploads four vertices;
        it never runs CSG or rebuilds the solid mesh.
        """
        if self.section_plane is None or not self.section_fill or not parts:
            return
        gl = self._gl
        normal, offset = self.section_plane
        bounds = self.get_bounding_box()
        key = (normal, offset, bounds)
        if key != self._section_cap_key:
            center = tuple((a+b)*.5 for a, b in zip(*bounds))
            center = _g._add(center, _g._mul(normal, offset-_g._dot(normal, center)))
            axis = min(range(3), key=lambda i: abs(normal[i]))
            u = _g._norm3(_g._cross(normal, tuple(float(i == axis) for i in range(3))))
            v = _g._cross(normal, u)
            half = tuple((b-a)*.5 for a, b in zip(*bounds))
            ru = max(sum(abs(u[i])*half[i] for i in range(3)), 1e-12)*1.01
            rv = max(sum(abs(v[i])*half[i] for i in range(3)), 1e-12)*1.01
            vertices = [_g._add(center, _g._add(_g._mul(u, a*ru), _g._mul(v, b*rv)))
                        for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            if self._section_cap is None:
                self._section_cap = self._indexed(self._flat_prog, 4, (0, 1, 2, 0, 2, 3), in_pos=vertices)
            else:
                self._section_cap.in_pos = self._flat(vertices)
            self._section_cap_key = key
        gl.glEnable(gl.GL_STENCIL_TEST)
        gl.glDisable(gl.GL_BLEND)
        try:
            for part in parts:
                if part.get("mesh") is None:
                    continue
                gl.glStencilMask(0xff)
                gl.glClearStencil(0)
                gl.glClear(gl.GL_STENCIL_BUFFER_BIT)
                gl.glColorMask(False, False, False, False)
                gl.glDepthMask(False)
                gl.glDisable(gl.GL_DEPTH_TEST)
                gl.glStencilFunc(gl.GL_ALWAYS, 0, 0xff)
                gl.glStencilOpSeparate(gl.GL_FRONT, gl.GL_KEEP, gl.GL_KEEP, gl.GL_INCR_WRAP)
                gl.glStencilOpSeparate(gl.GL_BACK, gl.GL_KEEP, gl.GL_KEEP, gl.GL_DECR_WRAP)
                self._draw_part(self._mesh_prog, part, "mesh")
                gl.glColorMask(True, True, True, True)
                gl.glDepthMask(True)
                gl.glEnable(gl.GL_DEPTH_TEST)
                gl.glStencilFunc(gl.GL_NOTEQUAL, 0, 0xff)
                gl.glStencilMask(0)
                gl.glStencilOp(gl.GL_KEEP, gl.GL_KEEP, gl.GL_KEEP)
                self._flat_prog.use()
                self._flat_prog["u_color"] = (.95, .66, .27, 1.0)
                self._draw(self._flat_prog, self._section_cap)
        finally:
            gl.glDisable(gl.GL_STENCIL_TEST)
            gl.glStencilMask(0xff)
            gl.glColorMask(True, True, True, True)
            gl.glDepthMask(True)
            gl.glEnable(gl.GL_DEPTH_TEST)

    def _background_color(self):
        if self._ui is not None and self._ui.theme_name == "dark":
            return (36 / 255, 39 / 255, 44 / 255)
        return _g._BG

    def _clip_scene_viewport(self, width, height):
        """Clip docked scene drawing in the current framebuffer's pixel coordinates."""
        if self.camera.viewport is None:
            return
        x, y, w, h = self.camera.viewport
        sx, sy = width/self.camera.width, height/self.camera.height
        left, right = math.floor(x*sx), math.ceil((x+w)*sx)
        bottom, top = math.floor((self.camera.height-y-h)*sy), math.ceil((self.camera.height-y)*sy)
        area = left, bottom, max(0, right-left), max(0, top-bottom)
        self._render_clip.set(*area)
        self._gl.glScissor(*area)
        self._gl.glEnable(self._gl.GL_SCISSOR_TEST)

    def _draw_scene(self):
        np = self._np
        cam = self.camera
        gl = self._gl
        fw, fh = cam.width, cam.height
        dist = _g._len(_g._sub(cam.eye, cam.center))
        cam._clip(max(cam.view_scale, 1e-3), max(dist, cam.view_scale))
        ssaa, msaa = self._render_settings()
        maxs = self._max_rb_size()
        while ssaa > 1 and (fw * ssaa > maxs or fh * ssaa > maxs):
            ssaa -= 1
        self._draw_ssaa = ssaa
        sw, sh = fw * ssaa, fh * ssaa
        use_fbo = ssaa > 1 or msaa > 1 or self.section_plane is not None
        scene = self._ensure_scene(sw, sh, msaa) if use_fbo else None
        if scene is None:
            self._draw_fbo = getattr(self, "_capture_fbo", 0)
            self._draw_w = fw
            self._draw_h = fh
            self._draw_samples = 1
        else:
            self._draw_fbo = scene["fbo"]
            self._draw_w = sw
            self._draw_h = sh
            self._draw_samples = int(scene.get("samples") or 1)
        self._scene_clipping = False
        self._bind_draw_target()
        use_msaa = scene is not None and int(scene.get("samples") or 1) > 1
        if use_msaa:
            gl.glEnable(gl.GL_MULTISAMPLE)
            self._set_sample_shading(True)
        else:
            self._set_sample_shading(False)
        gl.glDisable(gl.GL_SCISSOR_TEST)
        gl.glEnable(gl.GL_DEPTH_TEST)
        gl.glDepthFunc(gl.GL_LESS)
        gl.glDepthMask(gl.GL_TRUE)
        gl.glDisable(gl.GL_BLEND)
        gl.glDisable(gl.GL_CULL_FACE)
        background = self._background_color()
        gl.glClearColor(*background, 1.0)
        gl.glClearDepth(1.0)
        gl.glClear(gl.GL_COLOR_BUFFER_BIT | gl.GL_DEPTH_BUFFER_BIT)
        self._scene_clipping = True
        self._clip_scene_viewport(self._draw_w, self._draw_h)
        view = _g._mat4(cam.view_matrix(), np)
        proj = _g._mat4(cam.proj_matrix(), np)
        edge_r, point_r, _ = _g.overlay_radii(cam)
        self._set_camera(view, proj, cam)
        self._set_peel(False)

        parts = self._visible_gpu_parts()
        if not self._solid_transparent:
            for part in parts:
                if part.get("mesh") is not None:
                    self._draw_part(self._mesh_prog, part, "mesh")
        self._draw_section_caps(parts)

        opaque = []
        translucent = []
        for rec in self._overlays.values():
            if not rec.get("enabled"):
                continue
            if rec["alpha"] < 0.999 and self._transparency != "none":
                translucent.append(rec)
            else:
                opaque.append(rec)
        if self._solid_transparent:
            for part in parts:
                if part.get("mesh") is None:
                    continue
                translucent.append({
                    "alpha": _g._SURFACE_ALPHA,
                    "ranges": self._span_payload(part, "mesh"),
                    "gpu": {
                        "vl": part["mesh"],
                        "flat": False,
                        "wire": part.get("wire"),
                    },
                })
        self._draw_overlay_list(opaque)
        if self._solid_transparent:
            self._mesh_prog["u_alpha"] = 1.0
            for part in parts:
                self._draw(self._mesh_prog, part.get("opaque_mesh"))
        self._draw_transparents(translucent)

        if self._wireframe:
            self._draw_wireframe(parts)

        if parts:
            draw_line_strip = self.show_edges and any(part.get("line") is not None for part in parts)
            if draw_line_strip:
                use_line_union = scene is not None and scene.get("line_fbo")
                if use_line_union:
                    self._begin_line_union(scene)
                else:
                    self._begin_impostors()
                self._set_impostor(
                    self._line_prog, view, proj,
                    edge_r, cam,
                    depth_pull_px=_g._CURVE_DEPTH_PULL_PX)
                for part in parts:
                    self._draw_part(self._line_prog, part, "line")
                self._set_impostor(
                    self._point_prog, view, proj, edge_r, cam,
                    depth_pull_px=_g._CURVE_DEPTH_PULL_PX)
                for part in parts:
                    self._draw_part(self._point_prog, part, "line_cap")
                if use_line_union:
                    self._finish_line_union(scene)
                else:
                    self._end_impostors()
            if self.show_points and any(part.get("point") is not None for part in parts):
                self._begin_impostors()
                self._set_impostor(
                    self._point_prog, view, proj, point_r, cam,
                    depth_pull_px=_g._POINT_DEPTH_PULL_PX)
                for part in parts:
                    self._draw_part(self._point_prog, part, "point")
                self._end_impostors()

        if use_msaa:
            self._set_sample_shading(False)
        self._scene_clipping = False
        gl.glDisable(gl.GL_SCISSOR_TEST)
        if scene is not None:
            self._resolve_ssaa(scene, fw, fh)
        else:
            self._bind_window()
        from .inspection import _draw_annotations
        self._clip_scene_viewport(fw, fh)
        try:
            _draw_annotations(self)
        finally:
            gl.glDisable(gl.GL_SCISSOR_TEST)


def _assembly_part_names(obj, packed):
    """Keep per-occurrence visibility available for cached assembly displays."""
    from .display import DisplayScene
    names = _g.packed_part_names(packed)
    if callable(getattr(obj, "add_part", None)):
        return names
    if isinstance(obj, DisplayScene) and (len(names) > 1 or any("/" in name for name in names)):
        return names
    return []


def run_solid(obj, title="Camber", colors=None, checker=None, *, edges=True, points=True, quality="high", fps=False):
    import time

    from .view import (
        tick_cad_camera,
        _left_click_released,
        _want_mouse,
        _CAD,
        _draw_assembly_panel,
        _draw_footnote,
        _draw_copy_toast,
        _enter_sketch_mode,
        _leave_sketch_mode,
        _load_constraints,
        _load_operations,
        _draw_operations_panel,
        _orient_view_to_frame,
        _selected_plane_context,
    )

    viewer = Viewer(title)
    _CAD["orbit_held"] = False
    _CAD["orbiting"] = False
    _CAD["rotation_pivot"] = None
    packed = _g.pack_scene(_g._as_scene(obj), colors=colors)
    viewer.set_solid(packed)
    viewer.checker = not bool(colors) if checker is None else bool(checker)
    viewer.show_edges, viewer.show_points = bool(edges), bool(points)
    viewer.quality, viewer.show_fps = quality if quality in ("high", "balanced", "fast") else "high", bool(fps)
    viewer.camera.fit(*packed["bounds"])
    from .inspection import Section, _ViewerInspection
    viewer.inspection = _ViewerInspection(viewer, obj)
    measuring = [False]
    measure_start = [None]
    if isinstance(obj, Section):
        _orient_view_to_frame(viewer, obj.plane)
    selected = []
    viewer.selected = selected
    ui = viewer._ui
    latch = {"f": False, "p": False, "s": False, "v": False, "esc": False, "m": False, "i": False}
    toast_until = [0.0]
    sketch_session = [None]
    action_toast = ["", 0.0]
    transparent = [False]
    constraints = _load_constraints(obj)
    is_part = callable(getattr(obj, "sketch_interactive", None))
    operations = _load_operations(obj) if is_part else []
    part_names = _assembly_part_names(obj, packed)
    is_assembly = callable(getattr(obj, "add_part", None)) or bool(part_names)
    hidden_parts = set()
    mate_sel = [-1]
    operation_sel = [-1]
    mate_refs = [[]]
    menu_open = [True]
    dock_title = ("Assembly (M hide)" if part_names else
                  "Constraints (M hide, T transparency)" if is_assembly else
                  "Features (M hide)" if operations else None)
    if dock_title and ui is not None:
        ui.dock_panel(dock_title, "left")

    def apply_colors():
        viewer.highlight_solid(selected, mate_refs[0])

    def apply_mate_highlights():
        refs = []
        index = mate_sel[0]
        if 0 <= index < len(constraints):
            item = constraints[index]
            refs = item.get("entities") or item.get("refs") or []
        mate_refs[0] = refs
        apply_colors()

    def apply_visibility():
        viewer.set_hidden_parts(hidden_parts)

    def announce():
        label = _g._selection_python(selected) if selected else ""
        viewer.set_title(title + ("  —  " + label if label else ""))
        if label:
            copied = copy_to_clipboard(label, window=viewer.window)
            toast_until[0] = time.monotonic() + 3.5 if copied else 0.0
            if not copied:
                action_toast[:] = ["Could not copy selection to clipboard", time.monotonic() + 3.5]
        else:
            toast_until[0] = 0.0

    def pick_at():
        io = ui.GetIO()
        pos = getattr(io, "MousePos", None)
        if pos is None:
            return None
        mx = float(pos[0] if not hasattr(pos, "x") else pos.x)
        my = float(pos[1] if not hasattr(pos, "y") else pos.y)
        try:
            size = io.DisplaySize
            w = float(size[0] if hasattr(size, "__len__") else size.x)
            h = float(size[1] if hasattr(size, "__len__") else size.y)
        except Exception:
            w, h = viewer.get_window_size()
        if w < 2 or h < 2:
            return None
        ndc_x = 2.0 * mx / float(w) - 1.0
        ndc_y = 1.0 - 2.0 * my / float(h)
        origin, direction = viewer.camera.ray(ndc_x, ndc_y)
        point_r, curve_r = _g.pick_radii(viewer.camera)
        visible = viewer.visible_part_packeds()
        if not visible:
            return None
        return _g.pick_name(
            visible[0], origin, direction, point_r, curve_r, packeds=visible,
            clip_plane=viewer.section_plane, hidden=viewer._hidden_parts)

    def orbit_pivot_at_mouse():
        io = ui.GetIO()
        pos = getattr(io, "MousePos", None)
        size = getattr(io, "DisplaySize", None)
        if pos is None or size is None:
            return None
        mx = float(pos[0] if not hasattr(pos, "x") else pos.x)
        my = float(pos[1] if not hasattr(pos, "y") else pos.y)
        width = float(size[0] if hasattr(size, "__len__") else size.x)
        height = float(size[1] if hasattr(size, "__len__") else size.y)
        if width < 2.0 or height < 2.0:
            return None
        origin, direction = viewer.camera.ray(
            2.0 * mx / width - 1.0, 1.0 - 2.0 * my / height)
        nearest = None
        hidden = viewer._hidden_parts
        for scene in viewer.visible_part_packeds():
            face, distance = _g.first_visible_triangle(
                scene, origin, direction, hidden, viewer.section_plane)
            if face < 0:
                continue
            if distance != float("inf") and (nearest is None or distance < nearest):
                nearest = distance
        if nearest is None:
            return None
        return tuple(origin[i] + direction[i] * nearest for i in range(3))

    def tick():
        io = ui.GetIO()
        want = _want_mouse(ui, io)
        if viewer.key_down("Q"):
            viewer.unshow()
            return

        if sketch_session[0] is not None:
            session = sketch_session[0]
            session["tick"]()
            sketch_selected = list(selected)
            picked_name = session["state"].get("last_picked_name") or ""
            if sketch_selected:
                _draw_footnote(ui, "Picked: " + _g._selection_python(sketch_selected))
            elif picked_name:
                _draw_footnote(ui, "Picked: \"" + picked_name + "\"")
            else:
                _draw_footnote(ui, "Sketch: click a handle or named part anchor")
            if session["state"]["done"] is not None:
                transparent[0] = bool(getattr(viewer, "_solid_transparent", False))
                _leave_sketch_mode(viewer, session, sketch_session, action_toast, transparent)
                apply_colors()
            return

        if viewer.key_down("I"):
            if not latch["i"]:
                viewer.inspection.open = not viewer.inspection.open
                latch["i"] = True
        else:
            latch["i"] = False
        viewer.inspection.draw(ui, selected, lambda: _selected_plane_context(obj, selected))

        tick_cad_camera(viewer, ui, io, want, orbit_pivot_at_mouse)
        if viewer.key_down("F"):
            if not latch["f"]:
                viewer.camera.fit(*packed["bounds"])
                latch["f"] = True
        else:
            latch["f"] = False
        if viewer.key_down("P"):
            if not latch["p"]:
                viewer.camera.ortho = not viewer.camera.ortho
                latch["p"] = True
        else:
            latch["p"] = False
        if viewer.key_down("ESCAPE"):
            if not latch["esc"]:
                latch["esc"] = True
                if selected:
                    selected[:] = []
                    apply_colors()
                    announce()
        else:
            latch["esc"] = False
        if isinstance(obj, Section):
            if viewer.key_down("M"):
                if not latch["m"]:
                    measuring[0] = not measuring[0]
                    measure_start[0] = None
                    latch["m"] = True
            else:
                latch["m"] = False
            if viewer.key_down("ESCAPE"):
                measuring[0] = False
                measure_start[0] = None
        if constraints or part_names or operations:
            if viewer.key_down("M"):
                if not latch["m"]:
                    menu_open[0] = not menu_open[0]
                    latch["m"] = True
            else:
                latch["m"] = False
            if dock_title:
                ui.set_dock_visible(dock_title, menu_open[0] and sketch_session[0] is None)
            if is_assembly:
                mate_changed, vis_changed = _draw_assembly_panel(
                    ui, constraints, mate_sel, menu_open, part_names, hidden_parts)
                if mate_changed:
                    apply_mate_highlights()
                if vis_changed:
                    apply_visibility()
            elif operations:
                _draw_operations_panel(ui, operations, operation_sel, menu_open)
        if viewer.key_down("V"):
            if not latch["v"]:
                plane = _selected_plane_context(obj, selected)
                if plane is None:
                    action_toast[:] = ["Select one planar surface", time.monotonic() + 1.5]
                else:
                    _orient_view_to_frame(viewer, plane["frame"])
                    action_toast[:] = ["View normal to " + plane["name"], time.monotonic() + 1.5]
                latch["v"] = True
        else:
            latch["v"] = False
        if viewer.key_down("S"):
            if not latch["s"]:
                plane = _selected_plane_context(obj, selected)
                if plane is None:
                    action_toast[:] = [
                        "Select one planar face first, then press S",
                        time.monotonic() + 3.5,
                    ]
                elif plane["part"] is None:
                    action_toast[:] = [
                        "Selected object has no editable Part",
                        time.monotonic() + 3.5,
                    ]
                else:
                    _enter_sketch_mode(
                        viewer, ui, plane, sketch_session, action_toast, selected, apply_colors)
                latch["s"] = True
        else:
            latch["s"] = False
        if sketch_session[0] is not None:
            return
        if not want:
            released = _left_click_released(ui, io)
            if released is not None and measuring[0]:
                mouse = getattr(io, "MousePos", (0.0, 0.0))
                size = getattr(io, "DisplaySize", (1.0, 1.0))
                ndc_x = float(mouse[0]) / max(float(size[0]), 1.0) * 2.0 - 1.0
                ndc_y = 1.0 - float(mouse[1]) / max(float(size[1]), 1.0) * 2.0
                hit = obj.raycast(*viewer.camera.ray(ndc_x, ndc_y))
                if hit is not None:
                    if measure_start[0] is None:
                        measure_start[0] = hit
                    else:
                        result = obj.measure(measure_start[0], hit)
                        action_toast[:] = [f"Distance: {result.length:.6g} model units", time.monotonic()+3]
                        measure_start[0] = None
                        measuring[0] = False
                released = None
            if released is not None:
                ctrl = bool(getattr(io, "KeyCtrl", False))
                name = pick_at()
                if name:
                    if ctrl:
                        if name in selected:
                            selected.remove(name)
                        else:
                            selected.append(name)
                    else:
                        selected[:] = [name]
                    apply_colors()
                    announce()
                elif not ctrl and selected:
                    selected[:] = []
                    apply_colors()
                    announce()
        label = _g._selection_python(selected) if selected else ""
        display_label = _g._selection_display(
            selected, _g.merged_entity_types(viewer.visible_part_packeds())) if selected else ""
        if label:
            footnote = display_label + "    V: normal to planar face    S: sketch on that face"
        else:
            footnote = "Click a planar face, then press S to sketch  (V: view normal)"
        if isinstance(obj, Section):
            footnote = ("Pick second surface" if measure_start[0] else "Pick first surface") if measuring[0] else "M: measure between two surface picks"
            footnote += "    Model units; point-to-point distance    Esc: cancel"
        if constraints or part_names:
            footnote += "    M: assembly panel"
        footnote += "    I: inspect / section    D: theme"
        sel_top = _draw_footnote(ui, footnote)
        if time.monotonic() < toast_until[0]:
            _draw_copy_toast(ui, sel_top)
        elif time.monotonic() < action_toast[1]:
            _draw_copy_toast(ui, sel_top, action_toast[0])
        _ = _CAD

    viewer.set_user_callback(tick)
    viewer.show()
