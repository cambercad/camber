"""Nonblocking native file pickers for the modeling workspace (one file at a time)."""

import ctypes
import json
import os
from pathlib import Path
from queue import Empty, SimpleQueue
import shutil
import subprocess
import sys
from threading import Thread


class _FileDialog:
    _save = False
    _event = "on_dialog_open"

    def __init__(self, *, title, initial_dir, filetypes=(), initial_file="", default_ext="", owner=None):
        self.title = title
        self.initial_dir = Path(initial_dir).resolve()
        self.filetypes = tuple(filetypes)
        self.initial_file = initial_file
        self.default_ext = default_ext
        self.owner = owner
        self._handlers = {}
        self._running = False

    def push_handlers(self, **handlers):
        self._handlers.update(handlers)

    def open(self):
        from pyglet import clock

        if self._running:
            return
        self._result = SimpleQueue()
        self._running = True
        clock.schedule_interval(self._poll, 0.05)
        try:
            Thread(target=self._pick, daemon=True).start()
        except Exception:
            clock.unschedule(self._poll)
            self._running = False
            raise

    def _pick(self):
        try:
            if sys.platform == "win32":
                path = _windows_picker_process(self)
            elif sys.platform.startswith("linux"):
                path = _linux_pick(self)
            else:
                raise RuntimeError("Native file pickers are supported on Windows and Linux")
        except Exception as exc:
            self._result.put((None, exc))
        else:
            self._result.put((path, None))

    def _poll(self, _dt):
        from pyglet import clock

        try:
            path, error = self._result.get_nowait()
        except Empty:
            return
        clock.unschedule(self._poll)
        self._running = False
        if error is not None:
            handler = self._handlers.get("on_dialog_error")
            if handler is not None:
                handler(error)
                return
        handler = self._handlers.get(self._event)
        if handler is not None:
            handler((path or "") if self._save else ([path] if path else []))


class FileOpenDialog(_FileDialog):
    """Deliver a one-element path list, or an empty list on cancellation."""


class FileSaveDialog(_FileDialog):
    """Deliver a path string, or an empty string on cancellation."""

    _save = True
    _event = "on_dialog_save"


def _windows_picker_process(dialog):
    # The legacy native Open dialog can change its process's working directory
    # while navigating, even with OFN_NOCHANGEDIR. Isolate that from Camber.
    options = dict(title=dialog.title, initial_dir=str(dialog.initial_dir), filetypes=dialog.filetypes,
                   initial_file=dialog.initial_file, default_ext=dialog.default_ext)
    request = [dialog._save, options, getattr(dialog.owner, "_hwnd", None)]
    result = subprocess.run(
        [sys.executable, "-X", "utf8", str(Path(__file__).resolve())], input=json.dumps(request),
        capture_output=True, encoding="utf-8", creationflags=subprocess.CREATE_NO_WINDOW,
    )
    if result.returncode:
        raise OSError(result.stderr.strip() or f"Windows file picker exited with status {result.returncode}")
    return json.loads(result.stdout)


def _windows_pick(dialog, owner):
    from ctypes import wintypes as w

    class OpenFileName(ctypes.Structure):
        _fields_ = [
            ("lStructSize", w.DWORD), ("hwndOwner", w.HWND), ("hInstance", w.HINSTANCE),
            ("lpstrFilter", w.LPCWSTR), ("lpstrCustomFilter", w.LPWSTR),
            ("nMaxCustFilter", w.DWORD), ("nFilterIndex", w.DWORD),
            ("lpstrFile", w.LPWSTR), ("nMaxFile", w.DWORD),
            ("lpstrFileTitle", w.LPWSTR), ("nMaxFileTitle", w.DWORD),
            ("lpstrInitialDir", w.LPCWSTR), ("lpstrTitle", w.LPCWSTR),
            ("Flags", w.DWORD), ("nFileOffset", w.WORD), ("nFileExtension", w.WORD),
            ("lpstrDefExt", w.LPCWSTR), ("lCustData", w.LPARAM), ("lpfnHook", ctypes.c_void_p),
            ("lpTemplateName", w.LPCWSTR), ("pvReserved", ctypes.c_void_p),
            ("dwReserved", w.DWORD), ("FlagsEx", w.DWORD),
        ]

    # Explorer style, keep the current directory and require a valid parent path.
    flags = 0x80000 | 0x8 | 0x800
    flags |= 0x2 if dialog._save else 0x1000  # confirm overwrite / require existing file
    buffer = ctypes.create_unicode_buffer(32768)
    buffer.value = dialog.initial_file
    filters = "\0".join(piece for entry in dialog.filetypes for piece in entry) + "\0\0"
    options = OpenFileName(
        lStructSize=ctypes.sizeof(OpenFileName), hwndOwner=owner,
        lpstrFilter=filters if dialog.filetypes else None, nFilterIndex=1,
        lpstrFile=ctypes.cast(buffer, w.LPWSTR), nMaxFile=len(buffer),
        lpstrInitialDir=str(dialog.initial_dir), lpstrTitle=dialog.title, Flags=flags,
        lpstrDefExt=dialog.default_ext.lstrip(".") or None,
    )
    common = ctypes.WinDLL("comdlg32")
    pick = common.GetSaveFileNameW if dialog._save else common.GetOpenFileNameW
    pick.argtypes = [ctypes.POINTER(OpenFileName)]
    pick.restype = w.BOOL
    if pick(ctypes.byref(options)):
        return buffer.value
    common.CommDlgExtendedError.restype = w.DWORD
    error = common.CommDlgExtendedError()
    if error:
        raise OSError(f"Windows file picker failed (0x{error:04x})")
    return None


def _run_picker(args, *, native=False):
    result = subprocess.run(args, capture_output=True, text=True)
    if result.returncode == 0:
        return result.stdout.rstrip("\r\n") or None
    if result.returncode == 1 and (native or not result.stderr.strip()):
        return None  # native cancel / window close
    raise OSError(result.stderr.strip() or f"File picker exited with status {result.returncode}")


def _linux_pick(dialog):
    initial = str(dialog.initial_dir / dialog.initial_file) if dialog.initial_file else str(dialog.initial_dir) + "/"
    desktop = os.environ.get("XDG_CURRENT_DESKTOP", "").lower()
    tools = ("kdialog", "zenity") if "kde" in desktop else ("zenity", "kdialog")
    for tool in tools:
        executable = shutil.which(tool)
        if executable is None:
            continue
        if tool == "kdialog":
            action = "--getsavefilename" if dialog._save else "--getopenfilename"
            args = [executable, "--title", dialog.title, action, initial]
            if dialog.filetypes:
                args.append("\n".join(f"{pattern}|{name}" for name, pattern in dialog.filetypes))
        else:
            args = [executable, "--file-selection", "--title", dialog.title, "--filename", initial]
            if dialog._save:
                args.append("--save")
            args.extend(f"--file-filter={name} | {pattern}" for name, pattern in dialog.filetypes)
        path = _run_picker(args, native=True)
        if path and dialog._save:
            target = path + dialog.default_ext if dialog.default_ext and not Path(path).suffix else path
            # KDialog confirms its own path. Zenity versions differ in whether
            # --save confirms overwrites, so also protect its returned path here.
            if (tool == "zenity" or target != path) and os.path.lexists(target) and not _confirm_linux_overwrite(tool, executable, target):
                return None
            return target
        return path
    return _linux_tk_pick(dialog)


def _confirm_linux_overwrite(tool, executable, path):
    text = f"Replace the existing file?\n{path}"
    args = [executable, "--yesno", text] if tool == "kdialog" else [executable, "--question", "--text", text]
    return subprocess.run(args, capture_output=True).returncode == 0


def _linux_tk_pick(dialog):
    # The fallback runs in its own main thread/process; Tk never shares pyglet's event loop.
    script = """
import json
import sys
import tkinter as tk
from tkinter import filedialog

root = tk.Tk()
root.withdraw()
try:
    save, options = json.loads(sys.argv[1])
    pick = filedialog.asksaveasfilename if save else filedialog.askopenfilename
    print(pick(parent=root, **options) or "")
finally:
    root.destroy()
"""
    options = dict(title=dialog.title, initialdir=str(dialog.initial_dir), filetypes=dialog.filetypes)
    if dialog._save:
        options.update(initialfile=dialog.initial_file, defaultextension=dialog.default_ext)
    try:
        return _run_picker([sys.executable, "-c", script, json.dumps([dialog._save, options])])
    except OSError as exc:
        raise OSError(f"No usable Linux file picker. Install zenity, kdialog, or python3-tk. {exc}") from exc


if __name__ == "__main__":
    try:
        save, options, owner = json.load(sys.stdin)
        dialog = (FileSaveDialog if save else FileOpenDialog)(**options)
        print(json.dumps(_windows_pick(dialog, owner)))
    except Exception as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(1)
