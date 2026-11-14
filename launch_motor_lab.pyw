"""Double-click to open Motor Lab without a console window."""
from pathlib import Path
import sys
import traceback

sys.path.insert(0, str(Path(__file__).resolve().parent / "Tools" / "motor_lab"))
try:
    from app import MotorLab
    MotorLab().mainloop()
except Exception:
    import tkinter as tk
    from tkinter import messagebox
    root = tk.Tk()
    root.withdraw()
    messagebox.showerror("Motor Lab startup", traceback.format_exc())
    root.destroy()

