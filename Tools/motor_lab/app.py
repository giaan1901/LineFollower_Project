"""Launch: python Tools/motor_lab/app.py (Python standard library only)."""
from datetime import datetime
import json
import math
from pathlib import Path
import queue
import threading
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from model import export_csv, fit, read_log
from stlink import ROOT, capture, probe


class MotorLab(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Motor Lab - STM32 / ST-LINK")
        self.geometry("1060x820")
        self.events = queue.Queue()
        self.busy = False
        self.results = []
        panel = ttk.Frame(self, padding=12)
        panel.pack(fill="both", expand=True)
        ttk.Label(panel, text="Both-motor transfer function", font=("", 18, "bold")).pack(anchor="w")
        ttk.Label(panel, text="SWD capture | GB370-520 | 12 V supply | left + right").pack(anchor="w")
        controls = ttk.Frame(panel)
        controls.pack(fill="x", pady=12)
        self.mode = tk.StringVar(value="multistep")
        self.duty = tk.StringVar(value="80")
        self.duration = tk.StringVar(value="8")
        self.cprs = [tk.StringVar(value="0"), tk.StringVar(value="0")]
        items = [("Input", self.mode), ("Duty (%)", self.duty),
                 ("Duration (s)", self.duration), ("Left counts/rev", self.cprs[0]),
                 ("Right counts/rev", self.cprs[1])]
        for i, (title, var) in enumerate(items):
            ttk.Label(controls, text=title).grid(row=0, column=i, padx=5, sticky="w")
            if i == 0:
                ttk.Combobox(controls, textvariable=var, values=["step", "ramp", "multistep"],
                             state="readonly", width=12).grid(row=1, column=i, padx=5)
            else:
                ttk.Entry(controls, textvariable=var, width=16).grid(row=1, column=i, padx=5)
        ttk.Label(panel, text="0 counts/rev = unknown: results stay in counts/s. 110 RPM is not encoder resolution.").pack(anchor="w")
        bar = ttk.Frame(panel)
        bar.pack(fill="x", pady=10)
        self.buttons = []
        for title, command in [("Detect ST-LINK", self.detect),
                               ("Flash + run both motors", self.start),
                               ("Open saved capture", self.open_capture),
                               ("Demo (no hardware)", self.demo)]:
            button = ttk.Button(bar, text=title, command=command)
            button.pack(side="left", padx=4)
            self.buttons.append(button)
        self.progress = ttk.Progressbar(panel, mode="indeterminate")
        self.progress.pack(fill="x")
        self.summary = tk.StringVar(value="Connect SWDIO, SWCLK, GND and target reference as required by your probe. Power the board and motor driver separately.")
        ttk.Label(panel, textvariable=self.summary, wraplength=1000, justify="left").pack(fill="x", pady=10)
        self.canvas = tk.Canvas(panel, background="#101923", height=330, highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda event: self.draw())
        self.console = tk.Text(panel, height=10, wrap="word", state="disabled")
        self.console.pack(fill="x", pady=8)
        self.protocol("WM_DELETE_WINDOW", self.close)
        self.after(100, self.poll)

    def log(self, text):
        self.events.put(("log", str(text)))

    def work(self, action):
        self.busy = True
        for button in self.buttons:
            button.configure(state="disabled")
        self.progress.start()
        def worker():
            try:
                action()
            except Exception as error:
                self.events.put(("error", str(error)))
            finally:
                self.events.put(("done", None))
        threading.Thread(target=worker, daemon=True).start()

    def poll(self):
        try:
            while True:
                kind, value = self.events.get_nowait()
                if kind in ("log", "error"):
                    self.console.configure(state="normal")
                    self.console.insert("end", value + "\n")
                    self.console.see("end")
                    self.console.configure(state="disabled")
                    if kind == "error":
                        messagebox.showerror("Motor Lab", value)
                elif kind == "results":
                    self.results = value
                    self.summary.set("\n".join(
                        f"{r['motor'].upper()}: G(s) = {r['transfer_function']}  [{r['units']} / PWM fraction]"
                        f"  RMSE={r['rmse']:.3g}, R²={r['r_squared']:.3f}" for r in value))
                    self.draw()
                elif kind == "done":
                    self.busy = False
                    self.progress.stop()
                    for button in self.buttons:
                        button.configure(state="normal")
        except queue.Empty:
            pass
        self.after(100, self.poll)

    def parameters(self):
        cprs = tuple(float(v.get()) for v in self.cprs)
        duty, duration = float(self.duty.get()), float(self.duration.get())
        if not all(math.isfinite(v) and v >= 0 for v in cprs):
            raise ValueError("Counts/revolution must be nonnegative finite numbers.")
        if not math.isfinite(duty) or not 0.1 <= duty <= 80:
            raise ValueError("Duty must be between 0.1% and 80%.")
        if not math.isfinite(duration) or not 1 <= duration <= 10:
            raise ValueError("Duration must be between 1 and 10 seconds.")
        if self.mode.get() == "multistep" and not 6 <= duration <= 8:
            raise ValueError("Multistep total powered duration must be 6..8 seconds.")
        return self.mode.get(), round(duty*10), round(duration*1000), cprs

    def detect(self):
        self.work(lambda: self.log(probe()))

    def start(self):
        try:
            mode, duty, duration, cprs = self.parameters()
        except ValueError as error:
            messagebox.showerror("Settings", str(error))
            return
        if not messagebox.askokcancel(
                "Run both motors",
                f"This flashes the project firmware and runs BOTH motors at up to {duty/10:g}% "
                f"using a {mode} input for {duration/1000:g} seconds.\n\n"
                "Lift the wheels or secure the intended load. Connect the 12 V motor supply. "
                "Close other debug sessions. Disconnect USB data from the MCU board (PA11 is LIN1).\n\n"
                "Start the test now?"):
            return
        folder = ROOT / "motor_captures" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        def action():
            binary = capture(folder, mode, duty, duration, self.log)
            self.analyze(binary, cprs, dict(mode=mode, duty_permille=duty, duration_ms=duration))
        self.work(action)

    def analyze(self, binary, cprs, metadata=None):
        rows = read_log(binary)
        folder = Path(binary).parent
        export_csv(rows, folder / "response.csv", cprs)
        results = []
        for motor in range(2):
            try:
                result = fit(rows, motor, cprs[motor])
                results.append(result)
                self.log(f"{result['motor']}: G(s) = {result['transfer_function']}")
                for warning in result["warnings"]:
                    self.log("  " + warning)
            except ValueError as error:
                self.log(f"{('LEFT', 'RIGHT')[motor]} fit failed: {error}")
        if not results:
            raise ValueError("Neither motor could be fitted. Raw binary and CSV are preserved.")
        (folder / "model.json").write_text(json.dumps(
            dict(settings=metadata or {}, counts_per_rev=cprs, results=results), indent=2),
            encoding="utf-8")
        self.log(f"Saved capture, CSV and model: {folder}")
        self.events.put(("results", results))

    def open_capture(self):
        try:
            cprs = tuple(float(v.get()) for v in self.cprs)
            if not all(math.isfinite(v) and v >= 0 for v in cprs):
                raise ValueError("Counts/revolution must be nonnegative finite numbers.")
        except ValueError as error:
            messagebox.showerror("Settings", str(error))
            return
        filename = filedialog.askopenfilename(filetypes=[("RAM capture", "*.bin")])
        if filename:
            self.work(lambda: self.analyze(Path(filename), cprs))

    def demo(self):
        from demo import generate
        folder = ROOT / "motor_captures" / ("demo_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        def action():
            folder.mkdir(parents=True, exist_ok=True)
            binary = folder / "capture.bin"
            generate(binary)
            self.log("DEMO: synthetic data, not measurements from your motors.")
            self.analyze(binary, (0, 0), dict(synthetic=True))
        self.work(action)

    def draw(self):
        c = self.canvas
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if not self.results or w < 100:
            c.create_text(w/2, h/2, text="Capture or open a log to view measured and fitted speed.",
                          fill="#cbd5e1")
            return
        for index, result in enumerate(self.results):
            top, bottom = index*h/len(self.results)+25, (index+1)*h/len(self.results)-25
            left, right = 80, w-20
            times = result["time_s"]
            values = result["measured"] + result["predicted"] + [0]
            low, high = min(values), max(values)
            span = high-low or 1
            low, high = low-span*0.08, high+span*0.08
            def xy(t, v):
                return (left+(right-left)*t/max(times[-1], 0.001),
                        bottom-(bottom-top)*(v-low)/(high-low))
            c.create_text(left, top-12, anchor="w", fill="white",
                          text=result["motor"].upper() + " speed (" + result["units"] + ")")
            for j in range(3):
                val = low+(high-low)*j/2
                y = xy(0, val)[1]
                c.create_line(left, y, right, y, fill="#293747")
                c.create_text(left-6, y, anchor="e", text=f"{val:.0f}", fill="#cbd5e1")
            for key, color in [("measured", "#44c9df"), ("predicted", "#ffa95c")]:
                coords = [v for t, value in zip(times, result[key]) for v in xy(t, value)]
                c.create_line(*coords, fill=color, width=1.5)
            c.create_text(right, bottom+12, anchor="e", fill="#cbd5e1",
                          text=f"{times[-1]:.1f} s   cyan: measured   orange: fit")

    def close(self):
        if self.busy:
            messagebox.showinfo("Test running", "Wait for the operation to finish. "
                                "Disconnect motor power for an emergency stop.")
            return
        self.destroy()


if __name__ == "__main__":
    MotorLab().mainloop()


