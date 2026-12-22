"""Native open/save file dialogs (tkinter, opened only for the moment they are needed)."""
import os
import sys


def _root():
    import tkinter as tk
    root = tk.Tk()
    root.withdraw()
    root.attributes("-topmost", True)
    return root


def open_file(title, filetypes, initialdir=None):
    from tkinter import filedialog
    root = _root()
    try:
        path = filedialog.askopenfilename(title=title, filetypes=filetypes, initialdir=initialdir or os.getcwd(),
                                          parent=root)
    finally:
        root.destroy()
    return path or None


def save_file(title, initial, ext=".json", filetypes=(("Robot config", "*.json"),)):
    from tkinter import filedialog
    root = _root()
    try:
        path = filedialog.asksaveasfilename(title=title, defaultextension=ext,
                                            initialdir=os.path.dirname(initial), initialfile=os.path.basename(initial),
                                            filetypes=list(filetypes), parent=root)
    finally:
        root.destroy()
    return path or None


def ask_string(title, initial=""):
    from tkinter import simpledialog
    root = _root()
    try:
        return simpledialog.askstring(title, title + ":", initialvalue=initial, parent=root)
    finally:
        root.destroy()


def open_files(title, filetypes, initialdir=None):
    from tkinter import filedialog
    root = _root()
    try:
        paths = filedialog.askopenfilenames(title=title, filetypes=filetypes, initialdir=initialdir or os.getcwd(),
                                            parent=root)
    finally:
        root.destroy()
    return list(paths or [])


def ask_yes_no(title, message):
    from tkinter import messagebox
    root = _root()
    try:
        return messagebox.askyesno(title, message, parent=root)
    finally:
        root.destroy()


def show_info(title, message):
    from tkinter import messagebox
    root = _root()
    try:
        messagebox.showinfo(title, message, parent=root)
    finally:
        root.destroy()


def pick_many(title, message, items, checked=None, note="", ok="Add"):
    """A checklist: returns the indexes of the ticked items, or None if cancelled."""
    import tkinter as tk
    root = _root()
    result = {"v": None}
    try:
        win = tk.Toplevel(root)
        win.title(title)
        win.attributes("-topmost", True)
        win.resizable(False, True)
        tk.Label(win, text=message, justify="left", anchor="w").pack(fill="x", padx=12, pady=(10, 4))
        frame = tk.Frame(win)
        frame.pack(fill="both", expand=True, padx=12)
        canvas = tk.Canvas(frame, highlightthickness=0, height=min(26 * len(items), 360))
        sb = tk.Scrollbar(frame, orient="vertical", command=canvas.yview)
        inner = tk.Frame(canvas)
        inner.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.create_window((0, 0), window=inner, anchor="nw")
        canvas.configure(yscrollcommand=sb.set)
        canvas.pack(side="left", fill="both", expand=True)
        if len(items) > 13:
            sb.pack(side="right", fill="y")
        vars_ = []
        for i, it in enumerate(items):
            v = tk.BooleanVar(value=True if checked is None else bool(checked[i]))
            tk.Checkbutton(inner, text=it, variable=v, anchor="w", justify="left").pack(fill="x", anchor="w")
            vars_.append(v)
        if note:
            tk.Label(win, text=note, justify="left", anchor="w", fg="#555", wraplength=460).pack(fill="x", padx=12,
                                                                                                pady=(6, 0))
        btns = tk.Frame(win)
        btns.pack(fill="x", padx=12, pady=10)

        def done(ok):
            if ok:
                result["v"] = [i for i, v in enumerate(vars_) if v.get()]
            win.destroy()
        tk.Button(btns, text="Select all", command=lambda: [v.set(True) for v in vars_]).pack(side="left")
        tk.Button(btns, text="Select none", command=lambda: [v.set(False) for v in vars_]).pack(side="left", padx=6)
        tk.Button(btns, text="Cancel", width=9, command=lambda: done(False)).pack(side="right")
        tk.Button(btns, text=ok, width=9, command=lambda: done(True)).pack(side="right", padx=6)
        win.protocol("WM_DELETE_WINDOW", lambda: done(False))
        win.grab_set()
        win.wait_window()
    finally:
        root.destroy()
    return result["v"]


def choose_folder(title, initialdir=None):
    from tkinter import filedialog
    root = _root()
    try:
        path = filedialog.askdirectory(title=title, initialdir=initialdir or os.path.expanduser("~"),
                                       mustexist=True, parent=root)
    finally:
        root.destroy()
    return path or None


def pick_one(title, message, items):
    """A list to choose one item from: returns its index, or None if cancelled."""
    import tkinter as tk
    root = _root()
    result = {"v": None}
    try:
        win = tk.Toplevel(root)
        win.title(title)
        win.attributes("-topmost", True)
        tk.Label(win, text=message, justify="left", anchor="w").pack(fill="x", padx=12, pady=(10, 4))
        lb = tk.Listbox(win, height=min(18, len(items)), width=max(30, max(len(i) for i in items) + 2),
                        activestyle="dotbox", exportselection=False)
        for it in items:
            lb.insert("end", it)
        lb.pack(fill="both", expand=True, padx=12)
        lb.selection_set(0)
        lb.focus_set()

        def done(ok):
            if ok and lb.curselection():
                result["v"] = lb.curselection()[0]
            win.destroy()
        lb.bind("<Double-Button-1>", lambda e: done(True))
        lb.bind("<Return>", lambda e: done(True))
        btns = tk.Frame(win)
        btns.pack(fill="x", padx=12, pady=10)
        tk.Button(btns, text="Cancel", width=9, command=lambda: done(False)).pack(side="right")
        tk.Button(btns, text="OK", width=9, command=lambda: done(True)).pack(side="right", padx=6)
        win.protocol("WM_DELETE_WINDOW", lambda: done(False))
        win.grab_set()
        win.wait_window()
    finally:
        root.destroy()
    return result["v"]


def _win_clipboard(text):
    """Windows clipboard via the Win32 API (keeps every character, stays after the program exits)."""
    import ctypes
    from ctypes import wintypes
    user32, kernel32 = ctypes.WinDLL("user32"), ctypes.WinDLL("kernel32")
    user32.OpenClipboard.argtypes = [wintypes.HWND]
    user32.SetClipboardData.argtypes = [wintypes.UINT, wintypes.HANDLE]
    user32.SetClipboardData.restype = wintypes.HANDLE
    kernel32.GlobalAlloc.argtypes = [wintypes.UINT, ctypes.c_size_t]
    kernel32.GlobalAlloc.restype = wintypes.HGLOBAL
    kernel32.GlobalLock.argtypes = [wintypes.HGLOBAL]
    kernel32.GlobalLock.restype = ctypes.c_void_p
    kernel32.GlobalUnlock.argtypes = [wintypes.HGLOBAL]
    data = text.encode("utf-16-le") + b"\x00\x00"
    if not user32.OpenClipboard(None):
        return False
    try:
        user32.EmptyClipboard()
        h = kernel32.GlobalAlloc(0x0002, len(data))          # GMEM_MOVEABLE
        ptr = kernel32.GlobalLock(h)
        ctypes.memmove(ptr, data, len(data))
        kernel32.GlobalUnlock(h)
        return bool(user32.SetClipboardData(13, h))          # CF_UNICODETEXT
    finally:
        user32.CloseClipboard()


def _unix_clipboard(text):
    """Linux / macOS: hand the text to a clipboard tool, which keeps it after we let go
    (a Tk clipboard on X11 empties as soon as its window closes)."""
    import shutil
    import subprocess
    tools = [["pbcopy"]]
    if os.environ.get("WAYLAND_DISPLAY"):
        tools.append(["wl-copy"])
    tools += [["xclip", "-selection", "clipboard"], ["xsel", "--clipboard", "--input"]]
    for cmd in tools:
        if shutil.which(cmd[0]):
            try:
                subprocess.run(cmd, input=text.encode("utf-8"), check=True, timeout=5,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return True
            except Exception:
                continue
    return False


def clipboard_text():
    """The text on the clipboard ("" if there is none)."""
    root = _root()
    try:
        return str(root.clipboard_get())
    except Exception:
        return ""
    finally:
        root.destroy()


def copy_text(text):
    """Put text on the clipboard. Returns True if it worked."""
    if os.name == "nt":
        try:
            if _win_clipboard(text):
                return True
        except Exception:
            pass
    else:
        if _unix_clipboard(text):
            return True
        if sys.platform.startswith("linux"):
            return False             # Tk would drop it right away; the report file is still saved
    try:
        root = _root()
        root.clipboard_clear()
        root.clipboard_append(text)
        root.update()
        root.destroy()
        return True
    except Exception:
        return False
