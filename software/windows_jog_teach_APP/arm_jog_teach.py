"""
ARM Phase 1 - Joint Jog & Teach desktop app

Install:
    python -m pip install pyserial

Run:
    python arm_jog_teach.py

The app stores taught joint targets locally as JSON.
It does not provide Cartesian/IK jogging in Phase 1.
"""

import json
import time
import threading
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None


class ArmApp:
    def __init__(self, root):
        self.root = root
        self.root.title("4-DOF Arm | Joint Jog & Teach")
        self.root.geometry("900x850")
        self.root.minsize(780, 700)

        self.ser = None
        self.serial_lock = threading.Lock()
        self.points = []

        # These are GUI starting values, not measured physical positions.
        self.joint_values = {
            "J1": 0.0,
            "J2": -75.0,
            "J3": 0.0,
            "J4": 0.0,
            "GRIP": 90.0,
        }

        self.vars = {}
        self.step = tk.StringVar(value="5")
        self.status = tk.StringVar(value="Disconnected")
        self.port = tk.StringVar()

        self.build()
        self.refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def build(self):
        top = ttk.Frame(self.root, padding=10)
        top.pack(fill="x")

        ttk.Label(top, text="Serial port").pack(side="left")

        self.port_box = ttk.Combobox(
            top,
            textvariable=self.port,
            width=18,
            state="readonly",
        )
        self.port_box.pack(side="left", padx=5)

        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left")
        ttk.Button(top, text="Connect", command=self.connect).pack(side="left", padx=5)
        ttk.Button(top, text="Disconnect", command=self.disconnect).pack(side="left")

        ttk.Label(self.root, textvariable=self.status, padding=8).pack(anchor="w")

        opts = ttk.LabelFrame(self.root, text="Jog increment", padding=8)
        opts.pack(fill="x", padx=10, pady=4)

        for value in ("1", "5", "10"):
            ttk.Radiobutton(
                opts,
                text=value + "°",
                value=value,
                variable=self.step,
            ).pack(side="left", padx=8)

        frame = ttk.LabelFrame(self.root, text="Joint jogging", padding=10)
        frame.pack(fill="x", padx=10, pady=5)

        for joint in ("J1", "J2", "J3", "J4"):
            row = ttk.Frame(frame)
            row.pack(fill="x", pady=5)

            ttk.Label(row, text=joint, width=8).pack(side="left")

            ttk.Button(
                row,
                text="−",
                width=5,
                command=lambda j=joint: self.nudge(j, -1),
            ).pack(side="left")

            ttk.Label(
                row,
                textvariable=self.value_var(joint),
                width=12,
                anchor="center",
            ).pack(side="left")

            ttk.Button(
                row,
                text="+",
                width=5,
                command=lambda j=joint: self.nudge(j, 1),
            ).pack(side="left")

            minus = ttk.Button(row, text="Hold −", width=8)
            plus = ttk.Button(row, text="Hold +", width=8)
            minus.pack(side="left", padx=(14, 2))
            plus.pack(side="left", padx=2)

            minus.bind(
                "<ButtonPress-1>",
                lambda event, j=joint: self.hold_start(j, -1),
            )
            minus.bind(
                "<ButtonRelease-1>",
                lambda event, j=joint: self.hold_stop(j),
            )
            minus.bind("<Leave>", lambda event, j=joint: self.hold_stop(j))

            plus.bind(
                "<ButtonPress-1>",
                lambda event, j=joint: self.hold_start(j, 1),
            )
            plus.bind(
                "<ButtonRelease-1>",
                lambda event, j=joint: self.hold_stop(j),
            )
            plus.bind("<Leave>", lambda event, j=joint: self.hold_stop(j))

        grip = ttk.LabelFrame(self.root, text="Gripper MG995", padding=10)
        grip.pack(fill="x", padx=10, pady=5)

        ttk.Button(
            grip,
            text="Open",
            command=lambda: self.servo("GRIP", 90),
        ).pack(side="left", padx=5)

        ttk.Button(
            grip,
            text="Close",
            command=lambda: self.servo("GRIP", 180),
        ).pack(side="left", padx=5)

        ttk.Label(
            grip,
            text="Firmware calibration: 90° = OPEN, 180° = CLOSED.",
        ).pack(side="left", padx=10)

        actions = ttk.LabelFrame(self.root, text="Teach & replay", padding=10)
        actions.pack(fill="both", expand=True, padx=10, pady=5)

        ttk.Button(
            actions,
            text="Save current point",
            command=self.save_point,
        ).pack(side="left", padx=4)

        ttk.Button(actions, text="Replay", command=self.replay).pack(side="left", padx=4)
        ttk.Button(
            actions,
            text="Delete selected",
            command=self.delete_point,
        ).pack(side="left", padx=4)
        ttk.Button(
            actions,
            text="Save project",
            command=self.save_project,
        ).pack(side="left", padx=4)
        ttk.Button(
            actions,
            text="Load project",
            command=self.load_project,
        ).pack(side="left", padx=4)

        self.listbox = tk.Listbox(actions, height=10)
        self.listbox.pack(fill="both", expand=True, pady=8)

        bottom = ttk.Frame(self.root, padding=8)
        bottom.pack(fill="x")

        ttk.Button(
            bottom,
            text="HOME J1 + J2",
            command=self.home,
        ).pack(side="left")

        ttk.Button(
            bottom,
            text="STOP STEPPERS",
            command=self.stop,
        ).pack(side="left", padx=8)

        ttk.Button(
            bottom,
            text="Read position",
            command=self.read_position,
        ).pack(side="left")

        # Live serial console: TX = Python -> ESP32, RX = ESP32 -> Python.
        monitor = ttk.LabelFrame(
            self.root,
            text="Serial Monitor (TX / RX)",
            padding=8,
        )
        monitor.pack(fill="both", expand=False, padx=10, pady=(2, 10))

        toolbar = ttk.Frame(monitor)
        toolbar.pack(fill="x")

        ttk.Label(
            toolbar,
            text="Live ESP32 communication",
        ).pack(side="left")

        ttk.Button(
            toolbar,
            text="Clear log",
            command=self.clear_log,
        ).pack(side="right")

        self.serial_log = tk.Text(
            monitor,
            height=9,
            wrap="word",
            state="disabled",
        )
        self.serial_log.pack(side="left", fill="both", expand=True, pady=(6, 0))

        scroll = ttk.Scrollbar(
            monitor,
            orient="vertical",
            command=self.serial_log.yview,
        )
        scroll.pack(side="right", fill="y", pady=(6, 0))
        self.serial_log.configure(yscrollcommand=scroll.set)

        self.log_message(
            "INFO",
            "Firmware protocol: HOME, POS, JOG, HOLD, RELEASE, SERVO. "
            "STOP stops J1/J2 steppers; it does not cancel servo targets.",
        )

    def value_var(self, joint):
        if joint not in self.vars:
            self.vars[joint] = tk.StringVar(
                value=f"{self.joint_values[joint]:.1f}°"
            )
        return self.vars[joint]

    def set_value(self, joint, value):
        self.joint_values[joint] = float(value)
        self.value_var(joint).set(f"{float(value):.1f}°")

    def refresh_ports(self):
        if list_ports is None:
            return

        ports = [port.device for port in list_ports.comports()]
        self.port_box["values"] = ports

        if ports and self.port.get() not in ports:
            self.port.set(ports[0])

    def log_message(self, direction, message):
        """Append a timestamped line to the on-screen serial monitor."""
        stamp = time.strftime("%H:%M:%S")
        log_line = f"[{stamp}] {direction}: {message}\n"

        def append():
            if not hasattr(self, "serial_log"):
                return

            self.serial_log.configure(state="normal")
            self.serial_log.insert("end", log_line)
            self.serial_log.see("end")
            self.serial_log.configure(state="disabled")

        try:
            self.root.after(0, append)
        except tk.TclError:
            pass

    def clear_log(self):
        self.serial_log.configure(state="normal")
        self.serial_log.delete("1.0", "end")
        self.serial_log.configure(state="disabled")

    def connect(self):
        if serial is None:
            messagebox.showerror(
                "Missing package",
                "Install pyserial using:\npython -m pip install pyserial",
            )
            return

        if not self.port.get():
            messagebox.showwarning(
                "No serial port",
                "Select the ESP32 COM port first.",
            )
            return

        if self.ser and self.ser.is_open:
            self.status.set("Already connected")
            return

        try:
            self.ser = serial.Serial(
                self.port.get(),
                115200,
                timeout=0.2,
            )

            self.log_message(
                "INFO",
                f"Connected to {self.port.get()} at 115200 baud",
            )

            # ESP32 boards may reset when the serial port opens.
            time.sleep(2)

            self.status.set(
                "Connected - keep motor/servo power OFF during software checks"
            )

            active_serial = self.ser
            threading.Thread(
                target=self.reader,
                args=(active_serial,),
                daemon=True,
            ).start()

        except Exception as error:
            self.ser = None
            messagebox.showerror("Connection error", str(error))

    def disconnect(self):
        current = self.ser

        if current is not None:
            try:
                if current.is_open:
                    with self.serial_lock:
                        current.write(b"STOP\n")
                    self.log_message("TX", "STOP (stepper stop; servo targets are not cancelled)")
                    time.sleep(0.05)
            except Exception as error:
                self.log_message("ERROR", f"Could not send STOP: {error}")

            try:
                current.close()
            except Exception:
                pass

            self.ser = None

        self.status.set("Disconnected")
        self.log_message("INFO", "Serial connection closed")

    def send(self, cmd):
        current = self.ser

        if current is None or not current.is_open:
            messagebox.showwarning(
                "Not connected",
                "Connect to the ESP32 first.",
            )
            self.log_message("ERROR", f"Not connected; command not sent: {cmd}")
            return False

        try:
            # IMPORTANT: send a real newline character as the command terminator.
            payload = (cmd + "\n").encode("ascii")

            with self.serial_lock:
                current.write(payload)
                current.flush()

        except Exception as error:
            self.log_message("ERROR", f"TX failed for {cmd}: {error}")
            self.root.after(
                0,
                lambda: self.status.set("Serial write error"),
            )
            return False

        self.log_message("TX", cmd)
        return True

    def reader(self, active_serial):
        """Read ESP32 replies continuously and show every received line."""
        while self.ser is active_serial and active_serial.is_open:
            try:
                raw = active_serial.readline()

                if not raw:
                    continue

                line = raw.decode("ascii", errors="ignore").strip()

                if not line:
                    continue

                self.log_message("RX", line)

                if line.startswith("POS,"):
                    fields = line.split(",")
                    values = dict(zip(fields[1::2], fields[2::2]))

                    for joint in ("J1", "J2", "J3", "J4", "GRIP"):
                        if joint in values:
                            try:
                                value = float(values[joint])
                                self.root.after(
                                    0,
                                    lambda j=joint, v=value: self.set_value(j, v),
                                )
                            except ValueError:
                                self.log_message(
                                    "ERROR",
                                    f"Invalid {joint} value in POS response",
                                )

                elif line.startswith("ERR,"):
                    self.root.after(
                        0,
                        lambda msg=line: self.status.set(msg),
                    )

                elif line == "READY,ARM_PHASE1":
                    self.root.after(
                        0,
                        lambda: self.status.set(
                            "ESP32 ready - keep actuator power OFF during checks"
                        ),
                    )

            except Exception as error:
                if self.ser is active_serial:
                    self.log_message("ERROR", f"Serial reader stopped: {error}")
                break

    def nudge(self, joint, direction):
        amount = direction * float(self.step.get())

        if joint in ("J1", "J2"):
            self.send(f"JOG,{joint},{amount}")
        else:
            self.servo(joint, self.joint_values[joint] + amount)

    def hold_start(self, joint, direction):
        if joint in ("J1", "J2"):
            self.send(f"HOLD,{joint},{direction},1")
        else:
            self.status.set(
                "For J3/J4 use the step buttons; servo hold jogging is not enabled."
            )

    def hold_stop(self, joint):
        if joint in ("J1", "J2"):
            self.send(f"RELEASE,{joint}")

    def servo(self, joint, angle):
        if joint == "GRIP":
            angle = max(90, min(180, float(angle)))
        else:
            angle = max(-90, min(90, float(angle)))

        if self.send(f"SERVO,{joint},{angle}"):
            self.set_value(joint, angle)

    def home(self):
        self.send("HOME")

    def stop(self):
        self.send("STOP")

    def read_position(self):
        if self.send("POS"):
            self.status.set("Requested position - waiting for ESP32 POS response...")

    def save_point(self):
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning(
                "Not connected",
                "Connect and read the ESP32 position before teaching.",
            )
            return

        messagebox.showinfo(
            "Position check",
            "First click 'Read position' and confirm the displayed values. "
            "Then click Save current point.",
        )

        point = dict(self.joint_values)
        self.points.append(point)

        self.listbox.insert(
            "end",
            f"P{len(self.points)} | "
            + "  ".join(f"{key}:{value:.1f}" for key, value in point.items()),
        )

    def delete_point(self):
        selection = self.listbox.curselection()

        if not selection:
            return

        index = selection[0]
        self.listbox.delete(index)
        self.points.pop(index)

        self.listbox.delete(0, "end")
        for number, point in enumerate(self.points, 1):
            self.listbox.insert(
                "end",
                f"P{number} | "
                + "  ".join(
                    f"{key}:{value:.1f}" for key, value in point.items()
                ),
            )

    def replay(self):
        if not self.points:
            messagebox.showinfo("Replay", "There are no saved points.")
            return

        if not messagebox.askyesno(
            "Replay",
            "Replay sends motion commands to the robot. "
            "Only continue after the arm is safely prepared and the motion "
            "limits have been verified. Continue?",
        ):
            return

        def run():
            for point in self.points:
                for joint in ("J1", "J2"):
                    delta = point[joint] - self.joint_values[joint]
                    if not self.send(f"JOG,{joint},{delta}"):
                        return
                    time.sleep(max(0.5, abs(delta) / 8))

                for joint in ("J3", "J4", "GRIP"):
                    if not self.send(
                        f"SERVO,{joint},{point[joint]},0"
                    ):
                        return
                    self.root.after(
                        0,
                        lambda j=joint, v=point[joint]: self.set_value(j, v),
                    )
                    time.sleep(0.3)

            self.root.after(
                0,
                lambda: self.status.set("Replay commands sent (motion completion is estimated)"),
            )

        threading.Thread(target=run, daemon=True).start()

    def save_project(self):
        filename = filedialog.asksaveasfilename(
            defaultextension=".json",
            filetypes=[("Arm project", "*.json")],
        )

        if filename:
            Path(filename).write_text(
                json.dumps({"points": self.points}, indent=2),
                encoding="utf-8",
            )

    def load_project(self):
        filename = filedialog.askopenfilename(
            filetypes=[("Arm project", "*.json")],
        )

        if not filename:
            return

        try:
            data = json.loads(Path(filename).read_text(encoding="utf-8"))
            loaded_points = data.get("points", [])

            if not isinstance(loaded_points, list):
                raise ValueError("The project file does not contain a points list.")

            self.points = loaded_points
            self.listbox.delete(0, "end")

            for number, point in enumerate(self.points, 1):
                self.listbox.insert(
                    "end",
                    f"P{number} | "
                    + "  ".join(
                        f"{key}:{float(value):.1f}"
                        for key, value in point.items()
                    ),
                )

        except Exception as error:
            messagebox.showerror("Load project error", str(error))

    def close(self):
        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = ArmApp(root)
    root.mainloop()
