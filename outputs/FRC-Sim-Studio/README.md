# FRC Sim Studio

Open Run-FRC-Sim-Studio.cmd. It uses the Python and MuJoCo already installed in
this workspace.

1. **Open model** imports local MJCF and URDF, preserving their authored joints.
   For URDF, meshes must use local paths. STL and OBJ import as one rigid body
   because those formats have no assembly or joint data. Use **Set up joint**
   to add a hinge or slide when needed. The parameters are local to the body
   and the connection uses the body's existing parent.
2. **Set up motor and gearing** selects a shaft and a Kraken X60 preset or
   custom datasheet. Enter motor turns per output turn for the reduction. Add
   other already-authored hinge names as `joint_name = ratio`, where the ratio
   is driven turns per output turn. For example, `front_roller = -0.5` reverses
   the shaft and runs it at half speed. Reopen the dialog to add another motor.
3. **Simulate** opens MuJoCo and applies the displayed test voltage to the last
   configured motor. The viewer controls can drive the other motors. Press R
   in the viewer to reset and reapply the test voltage. **Run physics check**
   reports torque, RPM, estimated current and game-piece travel if available.
4. **Save project ZIP** bundles the configured MJCF and assets. Open scene.xml
   from the extracted folder in MuJoCo. Original files are left intact.

Bunnybots intake includes the 6 x 18 inch foam roller and **Foam replay** for
visible compression. **Import Onshape** uses the local Onshape credential file
and exports moving mates marked with the Onshape-to-Robot `dof_` convention.
It does not infer a true revolute joint from a raw mesh or auto-route belts.
Gear constraints use ideal ratios. Assigning collision geometry and rigid body
groups on new CAD assemblies still requires review.

## Local browser app

Run `Run-Web-Studio.cmd` to start the server and open http://127.0.0.1:8765.
Keep the launcher window open while using the app. Stop the server by pressing
Ctrl+C in that window.

Use Replay pickup for the Bunnybots preset or Run with your own voltage
settings. Drag the image to orbit and scroll to zoom. Controls and physics
run in MuJoCo on this PC. Only the local browser receives rendered frames.
Use Open project for a self-contained XML, URDF, mesh, or a ZIP containing
the XML/URDF and its mesh files. Save ZIP exports the current MJCF and meshes.
A raw mesh still needs joint setup. The browser currently uses file uploads
for CAD exports. The credentialed Onshape importer is available in the desktop app.

In the browser, use **Transmission > Add stage** to connect two existing hinge
shafts. Choose meshing gears, a timing belt, or chain and sprockets. Enter the
driver and driven tooth counts, or enter driven turns per driver turn directly.
Meshing gears default to reverse. Timing belts and chain default to same-direction.
Use **Edit ratio** on an existing app-owned stage, or connect stages through
an intermediate shaft. These are ideal constraints without belt slip, backlash,
or a simulated chain path. Save ZIP preserves them in the MuJoCo model.

Use **Controls > Torque test** for deployment, loaded pickup, or an individual
voltage-driven shaft. Pick a signed voltage, a travel target, and a time limit.
The check begins from the saved reset pose, runs at the configured motor limits,
then sweeps lower torque caps if the motion succeeds. It reports shaft torque per
motor. The pivot total assumes both motor torques reach the joint through the
ideal gearbox ratios. Treat the lowest passing cap as a tested value for that
load and timing, with hardware validation still needed.

Use **Reduce STL** to convert an ASCII STL to binary or reduce its triangle count.
The default target is 190,000 triangles. The tool creates a new file and reports
the input and output counts and maximum outer-bound shift in STL units. Opening
a standalone ASCII or oversized STL also converts or reduces it in the staged
project automatically. STL files contain shapes, so use a joint-aware export
when you need assembly mates.

To enter a transmission ratio, choose **Driver : Driven**, then type the ratio
as **driver : driven**. For example, R4 : R5 with 16:32 makes R5 run at half
R4's speed. Expand the drive-type row to change direction or choose belt or
chain. Saving warns when it will replace an existing drive to the chosen shaft.
