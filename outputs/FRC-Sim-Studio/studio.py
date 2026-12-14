"""Windows front end for assembling and testing MuJoCo scenes."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json
import os
import re
import subprocess
import sys
import tempfile
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

import mujoco

from project import HERE, PRESETS, configure, import_model, run_check, save_project, settings, editable_bodies, set_body_joint, hinge_names, add_motor_drive, KT, reduce_file

WORKSPACE = HERE.parent.parent
SCRATCH = WORKSPACE / "work"
DEFAULT_ASSEMBLY = HERE.parent / "FRC-MuJoCo/assembly"
URL_PATTERN = re.compile(r"https://cad\.onshape\.com/documents/[a-f0-9]+/[wv]/[a-f0-9]+/e/[a-f0-9]+/?", re.I)


def import_onshape(url, credential_file, folder):
    from dotenv import dotenv_values

    credentials = dotenv_values(credential_file)
    if not ((credentials.get("ONSHAPE_ACCESS_KEY") and credentials.get("ONSHAPE_SECRET_KEY"))
            or credentials.get("ONSHAPE_SECRET_BEARER")):
        raise ValueError("The selected .env does not contain an Onshape credential pair or OAuth token.")
    env = os.environ.copy()
    env["ONSHAPE_API"] = "https://cad.onshape.com"
    for key in ("ONSHAPE_ACCESS_KEY", "ONSHAPE_SECRET_KEY", "ONSHAPE_SECRET_BEARER"):
        env.pop(key, None)
        if credentials.get(key):
            env[key] = credentials[key]
    config = {"url": url, "output_format": "mujoco", "freejoint": False,
              "joint_properties": {"*": {"actuated": False}}}
    (folder / "config.json").write_text(json.dumps(config, indent=2), encoding="utf-8")
    exporter = SCRATCH / "frc-env/Scripts/onshape-to-robot.exe"
    outcome = subprocess.run([str(exporter), ".", "--safe"], cwd=folder, env=env,
                             capture_output=True, creationflags=subprocess.CREATE_NO_WINDOW,
                             timeout=1800)
    scene = folder / "scene.xml"
    if outcome.returncode or not scene.exists():
        raise RuntimeError(f"Onshape export failed (exit {outcome.returncode}). Check assembly access and API permissions.")
    return scene


class Studio:
    def __init__(self, window):
        self.window = window
        self.executor = ThreadPoolExecutor(max_workers=1)
        self.session = Path(tempfile.mkdtemp(prefix="frc-studio-", dir=SCRATCH))
        self.staged = None
        self.active_drive = ""
        self.drive_kt = None
        self.fields = {}
        self.buttons = []
        self.setup()
        self.load(PRESETS["Bunnybots intake"])

    def setup(self):
        self.window.title("FRC Sim Studio - Model to motion")
        self.window.geometry("850x670")
        self.window.minsize(710, 600)
        self.window.configure(bg="#111b2a")
        style = ttk.Style()
        style.theme_use("clam")
        style.configure(".", font=("Segoe UI", 10), background="#f1f5fa", foreground="#162338")
        style.configure("TButton", padding=(12, 7))
        style.configure("Primary.TButton", background="#146a68", foreground="white")
        style.map("Primary.TButton", background=[("active", "#0b5353")])
        header = tk.Frame(self.window, bg="#111b2a")
        header.pack(fill="x", padx=26, pady=(18, 16))
        tk.Label(header, text="FRC Sim Studio", font=("Segoe UI", 24, "bold"),
                 bg="#111b2a", fg="#f1f5fa").pack(anchor="w")
        tk.Label(header, text="MuJoCo model setup and testing", font=("Segoe UI", 11),
                 bg="#111b2a", fg="#b6c9dd").pack(anchor="w")

        panel = ttk.Frame(self.window, padding=18)
        panel.pack(fill="both", expand=True, padx=26, pady=(0, 22))
        toolbar = ttk.Frame(panel)
        toolbar.pack(fill="x")
        self.preset = tk.StringVar(value="Bunnybots intake")
        preset = ttk.Combobox(toolbar, textvariable=self.preset, values=list(PRESETS),
                              state="readonly", width=21)
        preset.pack(side="left", padx=(0, 8))
        preset.bind("<<ComboboxSelected>>", lambda _: self.load(PRESETS[self.preset.get()]))
        self.button(toolbar, "Open model", self.open_file)
        self.button(toolbar, "Import Onshape", self.prompt_import)
        self.button(toolbar, "Set up joint", self.joint_dialog)
        self.model_name = ttk.Label(panel, font=("Segoe UI", 13, "bold"))
        self.model_name.pack(anchor="w", pady=(16, 4))

        self.settings_frame = ttk.Frame(panel)
        self.settings_frame.pack(fill="x", pady=(0, 8))
        drive_bar = ttk.Frame(panel)
        drive_bar.pack(fill="x", pady=(2, 4))
        self.button(drive_bar, "Set up motor and gearing", self.motor_dialog)
        self.button(drive_bar, "Reduce STL", self.reduce_stl)
        self.drive_label = ttk.Label(drive_bar)
        self.drive_label.pack(side="left", padx=6)
        check_bar = ttk.Frame(panel)
        check_bar.pack(fill="x", pady=(4, 10))
        ttk.Label(check_bar, text="Test voltage (V)").pack(side="left", padx=(0, 7))
        self.volts = tk.StringVar(value="6")
        ttk.Entry(check_bar, textvariable=self.volts, width=5).pack(side="left", padx=(0, 12))
        self.button(check_bar, "Run physics check", self.check, "Primary.TButton")
        self.button(check_bar, "Simulate", self.preview)
        self.button(check_bar, "Foam replay", self.replay)
        self.button(check_bar, "Save project ZIP", self.save)
        self.status = ttk.Label(panel, text="", wraplength=730)
        self.status.pack(anchor="w", pady=(5, 6))
        self.report = tk.Text(panel, height=8, wrap="word", bg="#e4ecf4", fg="#162338",
                              relief="flat", padx=12, pady=10, font=("Consolas", 10), state="disabled")
        self.report.pack(fill="both", expand=True)

    def button(self, parent, label, callback, style="TButton"):
        button = ttk.Button(parent, text=label, command=callback, style=style)
        button.pack(side="left", padx=(0, 7))
        self.buttons.append(button)

    def show(self, text):
        self.report.configure(state="normal")
        self.report.delete("1.0", "end")
        self.report.insert("1.0", text)
        self.report.configure(state="disabled")

    def load(self, source):
        try:
            folder = Path(tempfile.mkdtemp(prefix="model-", dir=self.session))
            scene = import_model(source, folder)
            model = mujoco.MjModel.from_xml_path(str(scene))
            self.staged = scene
            self.active_drive = "Rollers_Kraken_3_V" if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "Rollers_Kraken_3_V") >= 0 else ""
            self.drive_kt = KT if self.active_drive else None
            self.drive_label.configure(text=self.active_drive or "Choose a motor to drive a joint")
            self.model_name.configure(text=Path(source).stem)
            self.status.configure(text=f"{model.njnt} joints  |  {model.nu} controls  |  {model.neq} constraints")
            for child in self.settings_frame.winfo_children():
                child.destroy()
            self.fields.clear()
            values = settings(scene)
            if not values:
                ttk.Label(self.settings_frame, text="This scene opens with its authored MJCF settings.").pack(anchor="w")
            for index, (name, number) in enumerate((values or {}).items()):
                row, col = divmod(index, 3)
                ttk.Label(self.settings_frame, text=name).grid(row=row * 2, column=col, sticky="w", padx=(0, 14))
                value = tk.StringVar(value=f"{number:.6g}")
                ttk.Entry(self.settings_frame, textvariable=value, width=17).grid(
                    row=row * 2 + 1, column=col, sticky="w", padx=(0, 14), pady=(2, 8))
                self.fields[name] = value
            names = hinge_names(scene)
            listing = "Hinges found: " + ", ".join(names) if names else "No named hinges found."
            self.show(listing + "\n\nSet up motor and gearing, then click Simulate. The physics check reports contact, torque, and speed.")
            if not model.njnt:
                self.show("This file has no active joints. Use Set up joint to create one. STL and OBJ are geometry only.")
            elif not model.nu:
                self.show(listing + "\n\nChoose Set up motor and gearing to drive an imported hinge.")
        except (OSError, ValueError) as error:
            messagebox.showerror("Could not open model", str(error), parent=self.window)

    def open_file(self):
        path = filedialog.askopenfilename(parent=self.window, filetypes=[("Robot models and meshes", "*.xml *.urdf *.stl *.obj"), ("All files", "*.*")])
        if path:
            self.load(Path(path))

    def reduce_stl(self):
        selected = filedialog.askopenfilename(parent=self.window, filetypes=[("STL mesh", "*.stl")])
        if not selected:
            return
        target = simpledialog.askinteger("Reduce STL", "Maximum triangle count",
                                         initialvalue=190000, minvalue=1, maxvalue=199999, parent=self.window)
        if target is None:
            return
        source = Path(selected)
        destination = filedialog.asksaveasfilename(parent=self.window, defaultextension=".stl",
            initialfile=source.stem + "-reduced.stl", filetypes=[("Binary STL", "*.stl")])
        if not destination:
            return

        def done(stats):
            self.status.configure(text="Reduced STL saved")
            self.show(f"{stats['input_faces']:,} to {stats['output_faces']:,} triangles. "
                      f"Largest bounds shift: {stats['max_bounds_shift']:.6g} STL units.\n{destination}")

        self.background("Reducing STL...", lambda: reduce_file(source, destination, target), done)

    def prepared(self):
        if self.staged is None:
            raise ValueError("Open a model first.")
        values = {name: float(field.get()) for name, field in self.fields.items()}
        return configure(self.staged, self.staged.with_name("configured.xml"), values)

    def background(self, start_message, function, success):
        for button in self.buttons:
            button.state(["disabled"])
        self.status.configure(text=start_message)
        future = self.executor.submit(function)

        def poll():
            if not future.done():
                self.window.after(200, poll)
                return
            for button in self.buttons:
                button.state(["!disabled"])
            try:
                success(future.result())
            except Exception as error:
                self.status.configure(text="Action failed")
                self.show(str(error))

        self.window.after(100, poll)

    def check(self):
        try:
            voltage = float(self.volts.get())
            if not -12 <= voltage <= 12:
                raise ValueError("Enter a test voltage from -12 to 12 V.")
            scene = self.prepared()
        except (OSError, ValueError) as error:
            self.show(str(error))
            return

        def done(result):
            self.status.configure(text="Physics check passed")
            self.show(result)

        drive, constant = self.active_drive, self.drive_kt
        self.background("Running physics check...", lambda: run_check(scene, voltage, drive, constant), done)

    def preview(self):
        try:
            scene = self.prepared()
            mujoco.MjModel.from_xml_path(str(scene))
            voltage = float(self.volts.get())
            subprocess.Popen([sys.executable, str(HERE / "run_model.py"), str(scene), str(voltage), self.active_drive])
            self.status.configure(text="Simulation opened. Use Control to adjust drives. Press R to reset.")
        except (OSError, ValueError) as error:
            self.show(str(error))

    def replay(self):
        try:
            scene = self.prepared()
            model = mujoco.MjModel.from_xml_path(str(scene))
            if any(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"roller_{n}") < 0
                   for n in range(1, 6)):
                raise ValueError("The visible foam replay is available for the Bunnybots intake preset.")
            volts = float(self.volts.get())
            if not -12 <= volts <= 12:
                raise ValueError("Enter a test voltage from -12 to 12 V.")
            viewer = HERE.parent / "FRC-MuJoCo/intake/visible_foam.py"
            subprocess.Popen([sys.executable, str(viewer), "--scene", str(scene), "--voltage", str(volts)])
            self.status.configure(text="Foam replay launched. Press R in the viewer to repeat.")
        except (OSError, ValueError) as error:
            self.show(str(error))

    def save(self):
        path = filedialog.asksaveasfilename(parent=self.window, defaultextension=".zip",
                                             filetypes=[("Portable MuJoCo project", "*.zip")])
        if path:
            try:
                scene = self.prepared()
                mujoco.MjModel.from_xml_path(str(scene))
                save_project(scene, path)
                self.show(f"Saved {path}\nExtract the ZIP and open scene.xml in MuJoCo.")
            except (OSError, ValueError) as error:
                self.show(str(error))

    def motor_dialog(self):
        if self.staged is None:
            return
        hinges = hinge_names(self.staged)
        if not hinges:
            self.show("Create or import a hinge joint before adding a rotary motor.")
            return
        dialog = tk.Toplevel(self.window)
        dialog.title("Set up motor and gearing")
        dialog.transient(self.window)
        form = ttk.Frame(dialog, padding=18)
        form.pack(fill="both", expand=True)
        motor_type = tk.StringVar(value="Kraken X60")
        drive_shaft = tk.StringVar(value=hinges[0])
        fields = {}
        for row, (name, default) in enumerate([
            ("Drive name", "Intake_motor"), ("Reduction (motor turns per shaft turn)", "3"),
            ("Rated voltage (V)", "12"), ("Free speed (RPM)", "6000"),
            ("Stall torque (N m)", "7.09"), ("Stall current (A)", "366"),
            ("Free current (A)", "2"), ("Current limit (A)", "40"),
        ], 2):
            ttk.Label(form, text=name).grid(row=row, column=0, sticky="w", pady=2)
            value = tk.StringVar(value=default)
            ttk.Entry(form, textvariable=value, width=28).grid(row=row, column=1, sticky="w")
            fields[name] = value
        ttk.Label(form, text="Motor").grid(row=0, column=0, sticky="w")
        motor_box = ttk.Combobox(form, state="readonly", textvariable=motor_type,
                                 values=("Kraken X60", "Custom datasheet"), width=25)
        motor_box.grid(row=0, column=1, sticky="w")
        ttk.Label(form, text="Output shaft").grid(row=1, column=0, sticky="w")
        ttk.Combobox(form, state="readonly", textvariable=drive_shaft, values=hinges, width=25).grid(
            row=1, column=1, sticky="w")

        def preset(_):
            if motor_type.get() == "Kraken X60":
                for field, setting in zip(list(fields.values())[2:], ("12", "6000", "7.09", "366", "2", "40")):
                    field.set(setting)
        motor_box.bind("<<ComboboxSelected>>", preset)
        ttk.Label(form, text="Optional driven shafts (one per line, joint_name = turns per output turn)\n"
                            "Use a negative value for a reversing gear pair. Example  front_roller = -1").grid(
            row=10, column=0, columnspan=2, sticky="w", pady=(10, 3))
        links = tk.Text(form, height=4, width=62)
        links.grid(row=11, column=0, columnspan=2, sticky="ew")

        def apply():
            try:
                name, ratio, *specs = [field.get().strip() for field in fields.values()]
                specs = tuple(map(float, specs))
                followers = {}
                for line in links.get("1.0", "end").splitlines():
                    if line.strip():
                        shaft, separator, amount = line.partition("=")
                        if not separator or shaft.strip() in followers:
                            raise ValueError("Enter each driven shaft once, in joint_name = ratio format.")
                        followers[shaft.strip()] = float(amount)
                add_motor_drive(self.staged, name, drive_shaft.get(), float(ratio), specs, followers)
                self.active_drive = name
                self.drive_kt = specs[2] / specs[3]
                self.volts.set(f"{specs[0]/2:g}")
                self.drive_label.configure(text=name)
                self.status.configure(text="Motor and gearing verified by the MuJoCo compiler")
                self.show(f"{name} drives {drive_shaft.get()} with a {ratio}:1 motor reduction. "
                          "Click Simulate to apply the test voltage.")
                dialog.destroy()
            except (OSError, ValueError) as error:
                messagebox.showerror("Could not configure motor", str(error), parent=dialog)

        ttk.Button(form, text="Apply motor and gears", command=apply, style="Primary.TButton").grid(
            row=12, column=1, sticky="e", pady=(10, 0))

    def joint_dialog(self):
        if self.staged is None:
            self.show("Open a model first.")
            return
        bodies = editable_bodies(self.staged)
        if not bodies:
            self.show("This model has no editable fixed or floating bodies.")
            return
        popup = tk.Toplevel(self.window)
        popup.title("Set up a body joint")
        popup.transient(self.window)
        form = ttk.Frame(popup, padding=18)
        form.pack(fill="both", expand=True)
        body = tk.StringVar(value=next(iter(bodies)))
        kind = tk.StringVar(value="hinge")
        ttk.Label(form, text="CAD body").grid(row=0, column=0, sticky="w")
        ttk.Combobox(form, textvariable=body, state="readonly", values=sorted(bodies), width=48).grid(row=0, column=1)
        ttk.Label(form, text="Joint type").grid(row=1, column=0, sticky="w")
        ttk.Combobox(form, textvariable=kind, state="readonly", values=("fixed", "hinge", "slide")).grid(
            row=1, column=1, sticky="w")
        controls = {}
        for row, (name, default) in enumerate([("Local axis X Y Z", "1 0 0"),
                                               ("Local anchor (m)", "0 0 0"),
                                               ("Drive limit (N·m or N)", "0")], 2):
            ttk.Label(form, text=name).grid(row=row, column=0, padx=(0, 10), pady=4, sticky="w")
            value = tk.StringVar(value=default)
            ttk.Entry(form, textvariable=value).grid(row=row, column=1, sticky="w")
            controls[name] = value
        ttk.Label(form, text="Use 0 for a passive joint. The joint connects to this body's existing parent.").grid(
            row=5, column=0, columnspan=2, pady=(6, 10), sticky="w")

        def apply():
            try:
                axis = tuple(map(float, controls["Local axis X Y Z"].get().split()))
                anchor = tuple(map(float, controls["Local anchor (m)"].get().split()))
                limit = float(controls["Drive limit (N·m or N)"].get())
                if len(axis) != 3 or len(anchor) != 3:
                    raise ValueError("Enter three values for the axis and anchor.")
                set_body_joint(self.staged, body.get(), kind.get(), axis, anchor, limit)
                self.status.configure(text="Joint setup compiled in MuJoCo")
                self.show(f"{body.get()} now uses a {kind.get()} connection. Open the viewer to test the motion.")
                popup.destroy()
            except (OSError, ValueError) as error:
                messagebox.showerror("Could not apply joint", str(error), parent=popup)

        ttk.Button(form, text="Apply and check", command=apply, style="Primary.TButton").grid(
            row=6, column=1, sticky="e")

    def prompt_import(self):
        config = json.loads((DEFAULT_ASSEMBLY / "config.json").read_text(encoding="utf-8-sig"))
        url = simpledialog.askstring("Import Onshape assembly", "Paste the URL of the Assembly tab.",
                                      initialvalue=config.get("url", ""), parent=self.window)
        if not url:
            return
        if not URL_PATTERN.fullmatch(url.strip()):
            self.show("Use a cad.onshape.com Assembly URL containing a workspace or version and an element.")
            return
        credentials = DEFAULT_ASSEMBLY / ".env"
        if not credentials.is_file():
            chosen = filedialog.askopenfilename(parent=self.window, title="Select your local Onshape .env")
            if not chosen:
                return
            credentials = Path(chosen)
        import_folder = Path(tempfile.mkdtemp(prefix="onshape-", dir=self.session))
        self.background("Exporting assembly from Onshape. Large assemblies can take several minutes.",
                        lambda: import_onshape(url.strip(), credentials, import_folder), self.load)


if __name__ == "__main__":
    SCRATCH.mkdir(exist_ok=True)
    root = tk.Tk()
    Studio(root)
    root.mainloop()
