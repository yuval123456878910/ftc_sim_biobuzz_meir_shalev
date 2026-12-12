"""Native open/save file dialogs (tkinter, opened only for the moment they are needed)."""
import os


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


def save_file(title, initial):
    from tkinter import filedialog
    root = _root()
    try:
        path = filedialog.asksaveasfilename(title=title, defaultextension=".json",
                                            initialdir=os.path.dirname(initial), initialfile=os.path.basename(initial),
                                            filetypes=[("Robot config", "*.json")], parent=root)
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


def pick_many(title, message, items, checked=None, note=""):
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
        tk.Button(btns, text="Add", width=9, command=lambda: done(True)).pack(side="right", padx=6)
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
