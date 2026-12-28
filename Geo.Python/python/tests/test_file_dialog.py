import ctypes
import json
import os
from pathlib import Path
import subprocess
import tempfile
from threading import Event, Thread, get_ident
import unittest
from unittest.mock import Mock, patch

from camber import file_dialog as dialogs


class EventTests(unittest.TestCase):
    def test_native_selection_is_nonblocking_and_delivered_on_ui_thread(self):
        release = Event()
        threads = []
        dialog = dialogs.FileOpenDialog(title="Open", initial_dir=".")
        observed = []
        dialog.push_handlers(on_dialog_open=lambda paths: observed.append((get_ident(), paths)))

        def thread(**kwargs):
            worker = Thread(**kwargs)
            threads.append(worker)
            return worker

        def pick(*_args):
            if not release.wait(5):
                raise TimeoutError("test did not release picker")
            return "Größe.py"

        with patch.object(dialogs, "sys", Mock(platform="linux")), \
                patch.object(dialogs, "_linux_pick", side_effect=pick), \
                patch.object(dialogs, "Thread", side_effect=thread), \
                patch("pyglet.clock.schedule_interval") as schedule, \
                patch("pyglet.clock.unschedule") as unschedule:
            try:
                dialog.open()
                dialog.open()
                self.assertEqual(1, len(threads))
                schedule.assert_called_once()
                poll = schedule.call_args.args[0]
                poll(0.05)
                self.assertEqual([], observed)
            finally:
                release.set()
                for worker in threads:
                    worker.join(timeout=5)
            poll(0.05)
            self.assertEqual([(get_ident(), ["Größe.py"])], observed)
            unschedule.assert_called_once_with(poll)

    def test_save_cancellation_and_backend_failure_are_distinct(self):
        dialog = dialogs.FileSaveDialog(title="Save", initial_dir=".")
        saved, failed = Mock(), Mock()
        dialog.push_handlers(on_dialog_save=saved, on_dialog_error=failed)
        with patch.object(dialogs, "sys", Mock(platform="linux")), \
                patch.object(dialogs, "_linux_pick", side_effect=[None, OSError("no dialog")]), \
                patch.object(dialogs, "Thread", side_effect=lambda target, **kw: Mock(start=target)), \
                patch("pyglet.clock.schedule_interval"), patch("pyglet.clock.unschedule"):
            dialog.open()
            dialog._poll(0)
            saved.assert_called_once_with("")
            failed.assert_not_called()
            dialog.open()
            dialog._poll(0)
            saved.assert_called_once()
            self.assertEqual("no dialog", str(failed.call_args.args[0]))


class WindowsPickerTests(unittest.TestCase):
    def test_child_process_protocol_preserves_owner_and_unicode(self):
        dialog = dialogs.FileSaveDialog(title="Größe", initial_dir=".", default_ext=".py", owner=Mock(_hwnd=123))
        with patch.object(dialogs.subprocess, "CREATE_NO_WINDOW", 0x08000000, create=True), \
                patch.object(dialogs.subprocess, "run",
                             return_value=subprocess.CompletedProcess([], 0, json.dumps("Modèle.py"), "")) as run:
            self.assertEqual("Modèle.py", dialogs._windows_picker_process(dialog))
        save, options, owner = json.loads(run.call_args.kwargs["input"])
        self.assertTrue(save)
        self.assertEqual("Größe", options["title"])
        self.assertEqual(123, owner)

    def test_native_save_uses_unicode_owner_filters_and_overwrite_prompt(self):
        dialog = dialogs.FileSaveDialog(title="Save", initial_dir=".", initial_file="Größe.py",
                                        default_ext=".py", filetypes=[("Python models", "*.py")])
        selected = str(Path.cwd() / "Modèle.py")
        common = Mock()

        def save(pointer):
            options = pointer._obj
            buffer_pointer = ctypes.c_void_p.from_address(
                ctypes.addressof(options) + type(options).lpstrFile.offset).value
            self.assertEqual("Größe.py", ctypes.wstring_at(buffer_pointer))
            self.assertEqual(123, options.hwndOwner)
            self.assertEqual("py", options.lpstrDefExt)
            self.assertTrue(options.Flags & 0x2)
            ctypes.memmove(buffer_pointer, ctypes.create_unicode_buffer(selected),
                           ctypes.sizeof(ctypes.create_unicode_buffer(selected)))
            return True

        common.GetSaveFileNameW.side_effect = save
        with patch.object(ctypes, "WinDLL", return_value=common, create=True):
            self.assertEqual(selected, dialogs._windows_pick(dialog, 123))
        common.GetOpenFileNameW.assert_not_called()

    def test_native_cancel_is_not_a_common_dialog_error(self):
        dialog = dialogs.FileOpenDialog(title="Open", initial_dir=".")
        common = Mock()
        common.GetOpenFileNameW.return_value = False
        common.CommDlgExtendedError.side_effect = [0, 0x3002]
        with patch.object(ctypes, "WinDLL", return_value=common, create=True):
            self.assertIsNone(dialogs._windows_pick(dialog, None))
            with self.assertRaisesRegex(OSError, "0x3002"):
                dialogs._windows_pick(dialog, None)


class LinuxPickerTests(unittest.TestCase):
    def test_kde_uses_native_picker_and_passes_names_as_arguments(self):
        dialog = dialogs.FileOpenDialog(title="Open $(model)", initial_dir="path with spaces",
                                        filetypes=[("Python models", "*.py")])
        with patch.dict(os.environ, {"XDG_CURRENT_DESKTOP": "KDE"}), \
                patch.object(dialogs.shutil, "which", return_value="/usr/bin/kdialog"), \
                patch.object(dialogs, "_run_picker", return_value="/models/my house.py") as run:
            self.assertEqual("/models/my house.py", dialogs._linux_pick(dialog))
        args = run.call_args.args[0]
        self.assertEqual(["/usr/bin/kdialog", "--title", "Open $(model)", "--getopenfilename"], args[:4])
        self.assertEqual("*.py|Python models", args[-1])

    def test_linux_appends_suffix_and_checks_existing_target(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / "my model"
            target = path.with_suffix(".py")
            target.touch()
            dialog = dialogs.FileSaveDialog(title="Save", initial_dir=root, default_ext=".py")
            with patch.dict(os.environ, {"XDG_CURRENT_DESKTOP": "GNOME"}), \
                    patch.object(dialogs.shutil, "which", return_value="/usr/bin/zenity"), \
                    patch.object(dialogs, "_run_picker", return_value=str(path)), \
                    patch.object(dialogs, "_confirm_linux_overwrite", side_effect=[False, True]) as confirm:
                self.assertIsNone(dialogs._linux_pick(dialog))
                self.assertEqual(str(target), dialogs._linux_pick(dialog))
                confirm.assert_called_with("zenity", "/usr/bin/zenity", str(target))

    def test_native_cancel_and_tk_fallback(self):
        with patch.object(dialogs.subprocess, "run",
                          return_value=subprocess.CompletedProcess([], 1, "", "GTK warning")):
            self.assertIsNone(dialogs._run_picker(["zenity"], native=True))
            with self.assertRaises(OSError):
                dialogs._run_picker(["python"])
        dialog = dialogs.FileOpenDialog(title="Open", initial_dir=".")
        with patch.object(dialogs.shutil, "which", return_value=None), \
                patch.object(dialogs, "_linux_tk_pick", return_value="/tmp/test.py") as fallback:
            self.assertEqual("/tmp/test.py", dialogs._linux_pick(dialog))
            fallback.assert_called_once_with(dialog)
