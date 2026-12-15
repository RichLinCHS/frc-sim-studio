# FRC Sim Studio for the browser

This Vite app runs MuJoCo 4.1.0 WebAssembly and renders in Three.js.
The example is a generic roller. To see the Bunnybots intake, open a
project ZIP exported from FRC Sim Studio. The browser loads that file locally.
The app runs without the Windows workstation or the Python server.

For development, run npm ci and npm run dev in this directory. Run npm run
build for the production files in dist. Vercel can use the repository root
with its root vercel.json. If the Vercel project root is set to vercel-app,
the config in this directory applies instead.

The hosted version supports MJCF XML and ZIP loading, simulation playback,
actuator controls, basic telemetry, adding a Kraken, editing signed shaft
ratios, and exporting ZIPs. CAD conversion, STL reduction, the torque sweep,
and the visible foam deformation viewer remain in the local app. The imported
MuJoCo scene still uses its authored compliant contacts.

## Import from Onshape

Use Open project for MJCF or its project ZIP as before. A URDF ZIP keeps
its authored joints and meshes. STEP, IGES, OBJ, STL and GLB open locally
as geometry. For STL and OBJ, choose the units used for the Onshape export.
Geometry imports create fixed parts first. Use Set part motion to choose
a hinge, slide or free body and enter mass, the local axis and the local
pivot if needed. Add a Kraken and set its voltage to drive a hinge.
Geometry imports use box contact proxies and start with a 1 kg mass per
part. They do not infer Onshape mates, belts, or gear ratios from geometry.

Choose **Select parts**, then tap or click a visible part. The app highlights
its body and shows whether it is fixed, hinged, sliding, free, or follows a
moving parent. For geometry imports, use **Keep fixed** or **Set motion** on
that selection. **Choose part by name** is available when the part is hidden
behind another one. Use **Done selecting** to return to camera orbit.
Existing MJCF and URDF bodies can be inspected through the same picker.

### Add loose files

Choose **Import files** to open the import page. Drop files on the page or use
**Choose files** to add a batch. You can add more files before importing and
remove individual entries. Add the URDF or MJCF and any meshes or XML includes
it depends on. Select the main model if there are several. Standalone geometry
can be imported together as parts of one scene. Existing project ZIPs still
open through the same page. All files are read on your device.

The import page explains which files to add for each workflow. After a URDF or
MJCF is selected, it checks referenced meshes, textures and includes and lists
missing filenames. Add an included XML to reveal any dependencies inside it.
The Open in simulator button becomes available once the required files are present.

The import runs in a background worker and shows stages for CAD conversion,
MuJoCo compilation, and drawing the result. Use Cancel import to stop the
background work while keeping the selected files. The compiled model is
passed to the viewer so a URDF does not have to be compiled a second time.

If a URDF contains a thin belt or sheet mesh with too little solid volume,
the importer tries shell inertia for the identified mesh and reports the
adjustment. The resulting model retains the uploaded mesh and its URDF
joints. A belt mesh still needs shaft relationships to transmit motion.

Use **Move game piece** and drag the orange foam roller across the floor.
Press **Run** to resume physics from that position. If the scene has no game
piece, **Add foam roller** inserts the 6 by 18 inch proxy at an estimated
0.27 kg. The importer shows elapsed time and a rough ETA, which adapts to
successful imports of similar files on this device.
