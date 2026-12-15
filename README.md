# FRC Sim Studio

A local MuJoCo workbench for the Bunnybots intake. The included scene uses the
Onshape meshes, three Kraken drives, five roller shafts, selectable transmission
ratios, and a compliant 6 by 18 inch foam roller.

## Run on Windows

Install Python 3.12, then run from the repository root:

    py -3.12 -m venv work/frc-env
    .\work\frc-env\Scripts\python.exe -m pip install -r requirements.txt
    .\outputs\FRC-Sim-Studio\Run-Web-Studio.cmd

Open http://127.0.0.1:8765 if your browser does not open automatically.
The desktop launcher is outputs/FRC-Sim-Studio/Run-FRC-Sim-Studio.cmd.
In the browser, Replay pickup runs the included intake. Save ZIP bundles the
configured scene and its meshes for opening in MuJoCo.

For optional Onshape import in the desktop app, fill a local copy of
outputs/FRC-MuJoCo/assembly/.env.example named .env. Use keys from an account
with access to the assembly. The repository contains a blank template.

The web server runs on this PC. Private phone access can be started with
share_studio.py and the PC's private Wi-Fi address. This repository does not
deploy a public website.

Roller drag is the Kraken's 2 A free current (damping .0000617 on the motor shaft)
plus an estimated 0.05 N m of bearing and belt friction per roller. To calibrate,
run the real rollers empty, read stator current, and adjust each roller's
frictionloss until the simulated current matches.

Wheel and foam compliance and motor limits are estimates. Transmission stages
use ideal signed ratios. The external pivot drivetrain is visible, and the
pivot motors use the full CAD reduction of 20.36:1 (one 5:1 planetary per motor,
24:46 gears, 16:34 chain). If the real gearbox has two 5:1 stages, set both pivot
actuators' gear to 101.82. Pivot friction of 1 N m is an estimate.

## Run in a browser without the PC server

The vercel-app directory is the client-only version. It runs MuJoCo WASM
on the device and uses local file selection for intake ZIPs. See
vercel-app/README.md for the Vercel settings and supported features.
