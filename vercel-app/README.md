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
