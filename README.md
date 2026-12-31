# sw2robot

[![CI](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/jsk-ros-pkg/solidworks_urdf_exporter2)](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/releases/latest)
![Python](https://img.shields.io/badge/python-3.12+-blue.svg)
![PyPI](https://img.shields.io/pypi/v/sw2robot.svg)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue.svg)](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/blob/main/LICENSE)

[![Windows](https://img.shields.io/badge/Windows-download-0078D6?logo=windows&logoColor=white)](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/releases/latest)
[![macOS](https://img.shields.io/badge/macOS_(Apple_Silicon)-download-000000?logo=apple&logoColor=white)](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/releases/latest)
[![Linux](https://img.shields.io/badge/Linux_(x64)-download-FCC624?logo=linux&logoColor=black)](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/releases/latest)

> Click an OS badge to grab the latest prebuilt editor from the release page.
> Cross-platform for **edit / build / export**; the **extract** step (driving
> SolidWorks over COM) is **Windows + SolidWorks only**.

**SolidWorks → robot (URDF) converter.** Turn a SolidWorks assembly into a
URDF, then clean it up in the browser.

https://github.com/user-attachments/assets/96c70440-b0b2-4546-af10-1568d4b97819

**New here?** The [tutorial](https://jsk-ros-pkg.github.io/solidworks_urdf_exporter2/tutorial/)
([日本語](https://jsk-ros-pkg.github.io/solidworks_urdf_exporter2/ja/tutorial/))
builds a quadruped in SolidWorks from three simple parts and turns it into a
URDF; its files are in [`examples/quadruped`](examples/quadruped).

One import package, with two subpackages:

- **`sw2robot.exporter`** — the exporter. `extract` opens a throwaway copy of a `.sldasm`
  in a hidden SolidWorks instance and pulls the kinematic graph + per-link
  meshes into `graph.json` (slow, Windows + SolidWorks only). `build` turns that
  `graph.json` into a URDF (fast, headless, no SolidWorks). The original CAD file
  is never modified.
- **`sw2robot.editor`** — a single-page browser editor on top of the graph: re-root the
  tree, change joint types (incl. **Shift+drag box-select** to bulk-set a range),
  edit root frames, set materials/densities, see **live self-collision** as you
  drag, **auto joint limits** from a self-collision sweep, and export a ROS /
  robot-compiler package.

## How sw2robot relates to the classic exporter

sw2robot builds on — and is inspired by — the great, long-standing
[`solidworks_urdf_exporter`](https://github.com/ros/solidworks_urdf_exporter)
SolidWorks add-in. The two tools solve the same first mile differently, and they
**compose** rather than compete:

- **The kinematic tree is inferred, not hand-built.** The classic add-in asks you
  to lay out the link hierarchy and set each joint's origin and axis by hand
  inside SolidWorks. sw2robot instead **reads the assembly's existing mates
  (constraints)** to infer the link tree and joint axes automatically — then lets
  you correct anything it got wrong in the browser editor, rather than building it
  from scratch.
- **Editing is cross-platform.** Only the *extract* step needs Windows +
  SolidWorks; *edit / build / export* run natively on Windows, macOS, and Linux
  from a single prebuilt binary — no SolidWorks and no Python.
- **It also edits URDFs the classic exporter produced.** Already exporting with
  the classic add-in? Open that `.urdf` in sw2robot's editor to retype joints,
  add limits/mimic, set colours and inertials, rename links and joints, and
  re-export a ROS package. sw2robot works on *any* URDF, not only its own output.
  Re-rooting, end-coord frames, the root frame, materials and deleting links need
  a package extracted from CAD; on a plain `.urdf` those controls are greyed out.
- **An assembly the add-in already configured is read, not re-guessed.** The
  add-in stores its whole configuration inside the `.SLDASM`; sw2robot finds it
  and uses the authored link tree, names, frames and axes instead of inferring
  them. Add `sw2urdf_config: sw2urdf_compat` to the joint config to go further and
  reproduce the add-in's *own export* — its authored axis signs and the mass /
  inertia it computed — so a migrated URDF matches the one you already have.
  What you state for a link still wins over the add-in's numbers: a `masses:`
  or `inertial:` entry as in the default mode, and a `densities:` entry gives
  the default mode's density × SolidWorks solid volume, or, for a link with no
  SolidWorks solid, the add-in's mass and inertia scaled by the new density
  over the material's (`inertia="sw2urdf_volume"`).

Which one fits depends on your workflow, not on which is "better":

| | classic `solidworks_urdf_exporter` | sw2robot |
| --- | --- | --- |
| Extract (assembly → URDF) | Windows + SolidWorks | Windows + SolidWorks |
| Link tree & joint axes | set by hand in SolidWorks | inferred from mates, then edited |
| Edit / build / export | inside SolidWorks (Windows) | Windows / macOS / Linux |
| Edit an existing URDF | — | ✓ (any URDF, not just its own) |
| Install | SolidWorks add-in | single prebuilt binary (no Python) |

## Install in one line (no Python, no clone)

A single command downloads the prebuilt editor for your OS, drops it on your
`PATH` as `sw2robot-web`, and you're done. No Python, no cloning this repo.

**Linux / macOS** — with `curl`:

```bash
curl -LsSf https://jsk-ros-pkg.github.io/solidworks_urdf_exporter2/install.sh | sh
```

…or with `wget` if you don't have `curl`:

```bash
wget -qO- https://jsk-ros-pkg.github.io/solidworks_urdf_exporter2/install.sh | sh
```

**Windows** — in PowerShell:

```powershell
powershell -ExecutionPolicy ByPass -c "irm https://jsk-ros-pkg.github.io/solidworks_urdf_exporter2/install.ps1 | iex"
```

Then launch the editor (it opens `http://127.0.0.1:8090` in your browser —
`xdg-open` on Linux, the default browser elsewhere):

```bash
sw2robot-web
```

By default only this computer can reach the editor. If you previously opened it
from another machine, start it with `sw2robot-web --host 192.0.2.10` (replace
the example with the server's LAN IPv4 address) and use the printed URL.
For Docker, use `--host 0.0.0.0 --no-browser` inside the container and publish
`-p 127.0.0.1:8090:8090` for access from the Docker host only. The wildcard
listens on every IPv4 interface. With browser launch enabled, the editor opens
the loopback URL locally.
Only allow trusted clients to connect. The editor has no authentication and
can read and write local files.

The installer picks the matching `sw2robot-web-<os>-<arch>` asset from the
[latest release](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/releases/latest),
installs it to `~/.local/bin` (Windows: `%LOCALAPPDATA%\sw2robot\bin`), and adds
that dir to `PATH` if needed. Knobs:

```bash
# pin a version instead of latest
SW2ROBOT_VERSION=v0.3.2 curl -LsSf https://jsk-ros-pkg.github.io/solidworks_urdf_exporter2/install.sh | sh
# or, when piping:  ... | sh -s -- --version v0.3.2 --bin-dir /usr/local/bin

# choose the install dir / don't touch any shell rc
SW2ROBOT_INSTALL_DIR=/usr/local/bin SW2ROBOT_NO_MODIFY_PATH=1 curl -LsSf .../install.sh | sh
```

Prebuilt binaries currently ship for **Linux x64**, **Linux arm64**,
**macOS (Apple Silicon)**, and **Windows x64**. Re-running the installer upgrades
in place; the editor can
also self-update from its own UI. Prefer to grab the file by hand, or need a
different OS/arch? The per-OS steps below still apply.

### Opening a `.urdf` with sw2robot

The installer also registers a `.urdf` file association, so you can hand a URDF
straight to the editor the same way on Linux and macOS:

```bash
xdg-open robot.urdf      # Linux
open robot.urdf          # macOS
```

Either launches the editor with that URDF loaded (URDF-input mode). A `.urdf`
also gets an **Open With → sw2robot** entry in the file manager / Finder, and
sw2robot shows up in your application menu. Pass `SW2ROBOT_NO_DESKTOP=1` to the
installer (or `--no-desktop`) to skip this. Linux needs `xdg-utils` installed
for the association; without it the binary still installs and the step is
skipped with a note.

## Quick start — download the Windows `.exe` (no Python)

If you just want to convert a SolidWorks assembly, you don't need to install
Python or clone this repo. Grab the prebuilt editor and run it:

1. **Download.** Go to the
   [latest release](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/releases/latest)
   and download `sw2robot-web-windows-x64-v<version>.exe` (under *Assets*).
   It's a single self-contained file — nothing to install.
2. **Run it.** Double-click the `.exe`. A console window opens, a local server
   starts, and your default browser opens the editor at
   `http://127.0.0.1:8090` automatically.
   - Windows SmartScreen may warn that the publisher is unknown (the binary is
     unsigned). Click **More info → Run anyway**.
   - To pick a different port or skip auto-opening the browser, run it from a
     terminal: `sw2robot-web-windows-x64-v<version>.exe --port 9000 --no-browser`.
3. **Extract a robot.** Open your `.sldasm` assembly with the in-app file
   picker — the **🗄 file browser** (lists SolidWorks' recent files for
   one-click access) or **📋 paste a full path**. SolidWorks needs the real
   on-disk path to resolve referenced parts, which a browser never exposes for
   a drag-and-dropped file, so the editor opens by path rather than by drop.
   The app drives a hidden SolidWorks instance to pull the kinematic graph +
   meshes. Your original CAD file is never modified. Extracted packages are
   written to `%TEMP%\sw2robot\output`.
   - **The extract step needs SolidWorks installed on the same machine** — the
     app talks to it over COM; it does not embed SolidWorks.
   - No SolidWorks? You can still open and edit an already-extracted package,
     and the build / export steps work without it.
4. **Clean it up.** In the editor: re-root the tree, set joint types
   (Shift+drag to bulk-set a range), edit the root frame, set materials and
   densities, watch live self-collision as you drag joints, and run the
   auto joint-limit sweep.
5. **Export.** Export a ROS / robot-compiler package (URDF + meshes + configs)
   from the editor, ready to drop into your workspace.

Closing the console window stops the server and tears down the SolidWorks
instance it spawned.

## Quick start — macOS / Linux (no SolidWorks)

SolidWorks does not run on macOS / Linux, so the `extract` step (assembly →
graph) is Windows-only. **Everything else — open & edit an already-extracted
package, open & edit *any* URDF, build, and export — runs natively** on macOS
and Linux. A STEP assembly can also be imported without SolidWorks; see
[Import a STEP assembly](#import-a-step-assembly-no-solidworks).

**Option A — download the prebuilt editor** (no Python). Grab the asset for
your OS from the [latest release](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/releases/latest)
(under *Assets*):

**macOS (Apple Silicon)** — `sw2robot-web-macos-arm64-v<version>.zip`. Unzip it
to get `sw2robot-web.app`; double-click to launch (it opens the editor in your
browser at `http://127.0.0.1:8090`).

```bash
# Gatekeeper blocks unsigned apps on first launch — clear the quarantine once,
# then double-click, or run it from a terminal to see the server log / URL:
xattr -dr com.apple.quarantine sw2robot-web.app
./sw2robot-web.app/Contents/MacOS/sw2robot-web
```

**Linux (x64)** — `sw2robot-web-linux-x64-v<version>` (a single binary):

```bash
chmod +x sw2robot-web-linux-x64-v<version>          # mark it executable once
./sw2robot-web-linux-x64-v<version>                 # opens http://127.0.0.1:8090
```

The binary is frozen against GLIBC 2.35, so it runs on **Ubuntu 22.04 or newer**
(22.04, 24.04, …).  On older distros you may hit a `GLIBC_2.xx not found` error
at launch — in that case run from source (Option B below) instead.

**Option B — run from source** (see [Install from source](#install-from-source-developers)
below):

```bash
python -m pip install -e ".[ui]"
# edit an already-extracted package, or open any URDF directly:
python -m sw2robot.editor.webserver path/to/robot.urdf
```

On Windows, use the [PowerShell source commands](#install-from-source-developers)
below. Skip the build step and pass your URDF path to the editor.

The editor opens in URDF-input mode when you point it at a `.urdf` file: re-root,
retype joints, set mimic/limits/materials, add end-coord ports, and re-export a
ROS package — then closing the tab leaves your original `.urdf` untouched.

An `.obj` visual with no `<material>` in the URDF is drawn with the colours of
the `.mtl` its `mtllib` line names (next to the `.obj`); before, such a visual
was drawn flat grey. A visual that has a `<material>` keeps that colour, as in
RViz. When the `.mtl` is missing or cannot be read, the visual stays grey and
the browser console names the file. Texture maps in the `.mtl` load only from
paths relative to it; a map with an absolute URL (`http://`, `https://`, `//`)
is left out with a console warning, so the editor never fetches from another
host.

## Editor — features & keyboard shortcuts

Everything below edits the package server-side and rebuilds the URDF in place
(~0.5 s), so the viewer always shows the real exported result.

**Kinematics**

- **Make root** — pick any link and make it the base; the tree is re-rooted and
  every edge between the old and new root is flipped automatically.
- **Joint types** — toggle a joint fixed ↔ movable, or **Shift+drag** a box over
  the tree to bulk-set a whole range at once.
- **Flip axis** — reverse a joint's positive direction in one keystroke.
- **Mimic** — link follower joints to a master so they move together; set a
  **multiplier** and **offset** per follower (URDF `<mimic>`). Move the master
  and the followers track it live.
- **Delete subtree** — drop a link and everything below it.
- **Actuator & physics** — per movable joint, set `<limit>` effort/velocity and
  the optional URDF `<dynamics>` (damping/friction), `<safety_controller>`
  (soft limits, k_position, k_velocity) and `<calibration>` (rising/falling).
  Blank fields stay unset. Persisted in `joints.yaml`, so they survive a
  re-extract (or hand-edit the same keys under each joint in `joints.yaml`).

**Coordinate frames**

- **Root frame** — rotate the root about its current axes or type exact numbers;
  or click a face to **align the root** to it (origin = face center). Written as
  `root_rpy` / `root_xyz` in `joints.yaml`.
  An authored base coordinate system supplies the root position and orientation.
  The exporter recognizes the imported SW2URDF base frame and the assembly
  conventions `Origin_global` and `base_origin`.
  Otherwise the root uses the CAD assembly axes with Y up. Opt in with
  `up_axis: z` to map CAD +X to URDF +X, CAD +Y to URDF +Z, and CAD +Z to
  URDF -Y. With an authored base frame the exporter warns and keeps the
  authored frame when `up_axis: z` or root pose offsets are present.
  The ROS 2 xacro uses the same robot poses as the URDF. After writing the
  URDF, the exporter compares each link at zero joint position with its
  CAD-derived pose and warns about differences over 0.1 mm or 0.001 rad.
- **⊕ Port (end-coords)** — click a face to drop a named, coordinate-only link
  there with **+Z = the face normal**, then nudge it with the gizmo
  (`g` move / `r` rotate) and **Place**. Handy for end-effector, sensor, or
  mount frames. Click a magenta marker to remove one. Stored under `ports:` in
  `joints.yaml`.
- **Export shape + weight?** — the checkbox on each link row in the joint tree.
  Uncheck it for a CAD-only part (a `dummy_axis` drawn just to carry a joint
  axis): the link and its joint stay in the tree, but the URDF gets a bare
  frame — no `<visual>`, no `<collision>`, no `<inertial>`. Stored as
  `frame_only:` in `joints.yaml`. (Different from **mass-only**, which keeps the
  weight and only works on a fixed child.)
- **CAD coordinate systems** — every named SolidWorks coordinate system (in the
  assembly, a sub-assembly, or inside a part file) becomes one of these
  coordinate-only links automatically, on the part it was drawn in — or, for a
  frame drawn in the top-level assembly, on the component its origin was picked
  from. Turn it off or pick a subset with `coordinate_system_links: off | all |
  [<name>, ...]` in `joints.yaml`; the default skips frames an embedded SW2URDF
  config already uses as link origins.

**Build variants** — the **sub-assemblies** panel turns CAD sub-assemblies
into single links of a variant robot (see *Build variants* under Use): choose
which sub-assemblies collapse, each link's parent, origin frame, boundary joint,
axis, joint type and limits, and preview the variant robot. The settings are
saved under `variants:` in `joints.yaml`; the normal robot is untouched.

**Collision geometry** — the link panel's *Collision* section picks the link's
collision source (CAD mesh / convex hull / CoACD / a mesh file / none) and
adds box, cylinder, sphere and capsule primitives that replace or add to it:
move / rotate / resize them with a gizmo or exact numbers, copy them along a
line or round an axis, or fit spheres / a capsule chain to the link (or a
picked region of it). Saved under `collision:` in `joints.yaml` (see
*Collision geometry per link* under Use); **⬭ prims** shows every link's.

**Authoring aids** — live self-collision highlight as you drag a joint, an
**auto joint-limit** sweep, per-link materials/densities, a `tf` view (frame
triads + parent links), and a sizeable ground grid.

**Navigation** — left-drag orbits, right-drag pans, the wheel dollies right into
the assembly so you can inspect internal parts. **Double-click a link** to make
it the orbit centre (then orbit and zoom around that part); press **`v`** to
recentre the orbit on it, or **`c`** for a full view reset.

**Keyboard shortcuts** (with a link selected or hovered):

| Key | Action |
| --- | --- |
| `t` | toggle joint **fixed ↔ movable** |
| `f` | **flip** the joint axis / direction |
| `m` | start **mimic** linking (then click followers · `Enter`/`m` apply · `Esc` cancel) |
| `r` / `R` | **make root** at this link |
| `Del` / `Backspace` | delete the link **+ its subtree** |
| `0` / `Home` | reset **pose** (all joints to 0) |
| `c` | reset the **view** (pose, iso camera, orbit back on the model) |
| `v` | **recentre** the orbit on the focused link (or model), keeping your angle/zoom |
| `Space` or right-click | open the view orientation menu at the pointer when it is over the viewer |
| `Esc` | close the view orientation menu, clear selection, or cancel the current mode |
| `click` · `dbl-click` · `Shift+drag` | select · **focus** (orbit around it + jump to its tree row) · box-select a range |
| mouse | left-drag orbit · right-drag pan · wheel zoom (dollies right inside the model) |

Click an axis tip on the navigation gizmo at the top right of the viewer to switch views, or drag the gizmo to orbit.
The menu offers **Normal to selected face** only when a face is selected in align or port mode.

In a port/end-coords placement session the gizmo owns the keys: `g` move,
`r` rotate, `Esc` cancel.

## Install from source (developers)

Prefer this if you want to hack on sw2robot or run it on a non-Windows machine
(view / edit / build / export work anywhere; only *extract* needs Windows +
SolidWorks).

**macOS and Linux**

```bash
python -m pip install -e .        # core: extract / build / web editor (view+edit)
python -m pip install -e ".[ui]"  # + live collision highlight, auto joint-limits
```

**Windows (PowerShell)**

Use `py -0p` to list installed interpreters and their paths. Check that
`py -3 --version` reports Python 3.12 or newer.

```powershell
py -3 -m pip install -e ".[ui]"
py -3 -m sw2robot.exporter.build examples/fingertip
py -3 -m sw2robot.editor.webserver examples/fingertip
```

Open http://127.0.0.1:8090 after the server starts.

For the other source examples on Windows, replace `python` with `py -3`
and `pip` with `py -3 -m pip`. If you need a specific interpreter or use
a virtual environment, use its executable for both commands. In PowerShell,
for example, run `& ".\.venv\Scripts\python.exe" -m pip install -e ".[ui]"`.
If you add the interpreter folder to your user `PATH`, open a new terminal
for the change to take effect.

`[ui]` adds `python-fcl` (collision queries); `scikit-robot` (FK, primitive
fitting) is a core dependency. The editor's view / edit / extract / build work
without `[ui]`; collision and auto-limits just report "not available" until it
is installed.

## Use

**Extract a `.sldasm` -> URDF** (Windows, with SolidWorks installed):

```powershell
py -3 -m sw2robot.exporter.export path/to/assembly.sldasm -o output
```

**Or a single `.sldprt` -> URDF.** Point the exact same command (or the editor's
🗄 file browser / 📋 path bar) at a lone part instead of an assembly:

```powershell
py -3 -m sw2robot.exporter.export path/to/part.sldprt -o output
```

A single part has no mates to infer a kinematic tree from, so this yields a
trivial **1-link, 0-joint URDF** — one rigid body with the part's mesh and its
**SolidWorks-native mass / centre-of-mass / inertia tensor** (exact CAD geometry
+ material, not a mesh estimate). Handy for a static prop, an environment
object, or a single end-effector/sensor body you want in a simulator with an
accurate inertial. It will not turn a multibody part into a jointed robot — that
needs an assembly with mates.

### Import a STEP assembly (no SolidWorks)

Any OS, from any CAD that writes STEP. This replaces the extract step: it
writes the same `graph.json` + meshes, which then build and edit as usual.

```bash
pip install -e ".[step]"    # build123d (OCP) + python-fcl
sw2robot-import-step path/to/assembly.step -o output
python -m sw2robot.exporter.build output/assembly
```

STEP carries no mates, so the relations the build infers joints from are
**guessed from geometry** between parts that touch: coaxial cylindrical faces
become CONCENTRIC (both radii kept, so a pin in its hole reads as a hinge),
touching coplanar faces COINCIDENT, a cylinder resting on a plane TANGENT.
Expect to correct some joints in the joint config or the editor. The STEP
hierarchy is flattened (one link candidate per solid), the largest solid is
marked grounded (STEP has no fixed flag), and there are no materials or mass
properties (inertia comes from the mesh).

### Remove personal metadata before sharing CAD files (no SolidWorks)

`.SLDPRT` / `.SLDASM` / `.SLDDRW` files carry who saved them (the Windows
account), where (every referenced part as `C:\Users\<account>\...`, and a
history of earlier save folders that re-saving in SolidWorks never clears),
the summary fields and custom properties. Everything is compressed inside the
file, so `grep` finds none of it.

```bash
sw2robot-scrub check cad/                 # report; exits 1 if anything personal is found
sw2robot-scrub clean cad/ -o cad_public/  # masked copies (or --in-place)
sw2robot-scrub clean cad/ -o out/ --term my-project --keep-custom
```

`clean` replaces each value with `_` of the same length and keeps every file
the same size: folders in paths (drive and file name kept, so assemblies still
find their parts next to them), the account names, summary fields and
custom-property values. Dates are reported, not changed. Run it as the last
step: saving in SolidWorks again writes the current account and folder back.

A folder run also picks up an extracted package's `graph.json` (absolute CAD
paths), its `meshes/cache_manifest.json` (the part file and texture images
each cached mesh came from) and its `meshes/*.3dxml`, whose `<Header><Author>`
holds the Windows account of whoever exported them. A cleaned manifest keeps
each mesh's configuration, so the mesh cache still reuses untextured meshes;
a mesh whose texture image paths were masked is exported again on the next
extract. In a `.3dxml` the author, absolute paths and
`--term` strings are masked in the XML entries; entry names, order, timestamps
and compression are kept, and the geometry entries are copied byte for byte.
A `--term` is masked in file names too (`lid_krs_2.3dxml` with `--term krs`
is written as `lid_____2.3dxml`), as `graph.json` and the assemblies name the
files once cleaned; two files that would get one name are refused.

**Open the browser editor** on an already-extracted package (no SolidWorks
needed — a sample is included):

```bash
python -m sw2robot.exporter.build examples/fingertip
python -m sw2robot.editor.webserver examples/fingertip
# then open http://127.0.0.1:8090
```

From the editor you can also extract a fresh package: open a `.sldasm` with the
in-app file picker (🗄 file browser of SolidWorks' recent files, or 📋 paste a
full path) and it drives SolidWorks for you. It opens by real on-disk path —
not by browser drag-and-drop, which never exposes the path SolidWorks needs to
resolve referenced parts.

**Headless build / edit / export** (no GUI):

```bash
python -m sw2robot.editor            # see the CLI
```

Without `--config`, `sw2robot`, `python -m sw2robot.editor`,
`python -m sw2robot.exporter.build` and `sw2urdf` (a fresh extract over an
existing package too) build with the package's own `<robot>.joints.yaml` —
the file the editor saves to — and leave it as it is; the log names the file
used. A template is written there only when the package has none. To start
over from the CAD defaults, pass `--fresh-config`: it writes a new template
over the package's file.

**Export a MuJoCo model.** `--mujoco` writes a standalone `<robot>_mjcf`
package — an MJCF model plus its binary-STL assets — next to the URDF one, and
the editor has the same thing as a **⬇ MuJoCo (MJCF)** button:

From the assembly on Windows with SolidWorks:

```powershell
py -3 -m sw2robot.exporter.export path/to/assembly.sldasm -o output --mujoco
```

From an already-extracted package (no SolidWorks):

```bash
python -m sw2robot.exporter.build output/<robot> --mujoco
```

A URDF that loads in RViz is not yet a model you can train on, so the export
does more than change file format. It merges fixed links (MuJoCo has no use for
one body per screw), then derives from the CAD itself:

* **per-joint damping** of `effort / velocity` — the torque-speed slope of that
  joint's own servo, so a leg cannot be swung faster in sim than the real motor
  can drive it, plus the joint's own viscous damping from its URDF
  `<dynamics damping>` (joints.yaml `dynamics:`), and that `<dynamics
  friction>` as the MJCF joint's `frictionloss` — scikit-robot's converter
  reads no `<dynamics>`, so sw2robot writes both (absolute values, N*s/m on a
  prismatic joint).  A mimic joint and a joint a closed loop decides have no
  servo of their own -- no actuator, a constraint moves them -- so instead of a
  motor's slope they get a small damping that keeps MuJoCo from letting them
  ring: a mimic joint 2 * its inertia / the time constant of its equality, a
  joint of a closed loop a tenth of its own `effort / velocity`.
  That one is not from the CAD; the package README lists it.
  With `--mujoco-actuator velocity` each servo is that motor, `slope * command`
  on top of the slope as joint damping: it reaches the speed it is commanded
  without load, gives the joint's effort at stall, and slows under load along
  the motor's own slope (`--mujoco-kv` writes a plain velocity servo with
  that gain instead);
* **a contact sphere per foot**, sized from that foot's own contact patch and
  tangent to its lowest point, because the convex hull of a flat bracket end
  gives contact points that jump around under a walking policy;
* **an IMU site and the sensors a locomotion task looks up by name**
  (`imu_ang_vel`, `imu_lin_vel`, `imu_lin_acc`, `root_angmom`);
* **a `home` keyframe** whose base height is computed so nothing starts below
  the floor. A joint whose range leaves out 0 starts there at the end of its
  range nearest to 0, and a mimic joint where its offset puts it; the foot
  spheres are placed for that pose, and the package README names such joints.

The base floats by default. `--mujoco-fixed-base` welds it to the world for an
arm bolted to a table — which also drops the foot spheres and the IMU, both
legged-robot features. `--mujoco-armature` takes the reflected rotor inertia,
the one number a CAD model cannot supply (it depends on the motor and the gear
ratio), and defaults to 0. `--collision` applies here as it does to the ROS
package.

Feeding it to an RL framework that brings its own actuator model (mjlab, say,
which deletes the MJCF's actuators and keyframe and substitutes its own) needs
two things: `--mujoco-no-backemf-damping`, so the joint is not damped twice
(the MJCF damping is then the URDF's `<dynamics damping>` alone, none without
it, plus the small damping of a mimic joint; `frictionloss` stays), and
foot names that match what the task config selects on. The contact sphere and
site are named after the link (`FL_foot_toe`, `FL_foot`) unless you say
otherwise; `write_mjcf_package(foot_links={"FL_foot": "FL", ...})` names them
after the leg instead (`FL_toe`, `FL`), which is the usual locomotion-task
convention.

The MJCF itself is written by
[`skrobot.urdf.urdf_to_mjcf`](https://github.com/iory/scikit-robot), which is
also where the per-joint damping and the measured base height come from. Real
CAD meshes routinely include shapes MuJoCo's compiler refuses — a material-split
single triangle, a stamped part with zero enclosed volume, a perfectly flat
sheet — so this needs **scikit-robot 0.3.34 or newer**; on 0.3.33 such an
assembly fails with `mesh volume is too small` or `at least 4 vertices
required`.

**Export for Isaac Sim (or any PBR renderer).** `--isaac` writes a standalone
`<robot>_isaac` package next to the URDF one: mesh references relative to the
URDF file (no ROS package path to set up), `.glb` visuals and `.stl` collision,
and no ROS build files.

For a fixture (a rig, a table, anything welded to the floor) add
`--world-link`, or `world_link: true` in the joint config: a massless `world`
root fixed to the base link at the base's assembly pose, so the URDF's origin
is the CAD assembly's origin. Without it the base part's own frame becomes
the origin, and a rig whose base part sits 74 mm above the CAD floor loads
74 mm into the simulator's ground. It is off by default, and independent of
`--isaac`, because a mobile robot must not be welded to the CAD origin;
`--no-world-link` overrides a config that turns it on.

A mobile robot usually wants its root on the floor instead: give the root a
name, `--world-link base_footprint` (or `world_link: base_footprint` in the
joint config), and it is named `base_footprint` and placed at the top
assembly's coordinate system of that name. Put that coordinate system on the
floor under the robot, X forward and Z up, and the URDF's origin is there
whatever the CAD origin is.

Prefer `world_link` when a component coordinate system should be an extra
root fixed to the selected base. Give the frame and its component instance
as in `frames:`, and optionally choose the root link name independently:

```yaml
world_link: "mount <plate-1>"
world_link_name: module_root
```

The component frame supplies the whole root pose as drawn. The link defaults
to `world` for component frames. `root_link_name` names the base below
the fixed joint. Use `frames:` when explicit `joints:` entries should
refer to the frame as a node in the tree.

```powershell
py -3 -m sw2robot.exporter.export path/to/assembly.sldasm -o output --isaac --world-link

# the ROS package can carry the same glb visuals
py -3 -m sw2robot.exporter.export path/to/assembly.sldasm -o output --ros-pkg --visual-format glb
```

For a ROS package with OBJ meshes and companion MTL colour files, use
`--visual-format obj` and/or `--collision-format obj` with either
`sw2robot.exporter.export` or `sw2robot.exporter.build` and `--ros-pkg` or
`--ros2`. The defaults are DAE for visuals and STL for collisions. Choose
OBJ for consumers such as MuJoCo or Drake that read OBJ, DAE for the usual
ROS visual workflow, or GLB when the consumer supports glTF PBR materials.

**ROS 2 names.** By default, ROS 2 packages use lowercase links, joints,
frames, ports, mesh and material filenames, and OBJ/MTL material identifiers
(including the colour hex digits). Keep using the original
keys in `link_names:`, `colors:` and other per-link settings. The exporter
resolves these before converting names. For example, if both `Arm` and
`arm` exist, `arm` keeps its name and `Arm` becomes `arm_2` (or the next
free suffix). The exporter reports the collision.

To preserve the previous spelling, set `keep_cad_case: true` at the top
of the joint YAML. Use the same setting for parent and child packages,
then fully export and install children before rebuilding their parent.
After changing the setting, do a full mesh export. ROS 1 and the working
URDF retain their original spelling.

**Updating the model description with existing meshes.** Run
`python -m sw2robot.exporter.build <source> --description-only` to update
the ROS package beside the source directory. Add `--ros2` for ROS 2. Use the
same package name, mesh directory, formats and collision settings as the full
export. Preflight lists missing files and files older than their source mesh.
Packages with a saved mesh layout also flag changes to the mesh conversion
settings, including baked frames and colors. Use `--allow-incomplete-meshes`
to proceed after reviewing that list. CoACD reuse needs a known part count
from an earlier full export or its cache. Run a full export if the part layout
is unavailable. Restore missing source meshes needed to place retained meshes
before continuing. The build command selects the wording for these options
from `LC_ALL`, `LC_MESSAGES`, or `LANG` in that order.

In the editor, select **Model description only (URDF/xacro, keep meshes)**
before exporting ROS 1 or ROS 2.
The editor checks the sibling package and downloads a ZIP to extract over it.
The HTTP endpoints `/api/export/zip` and `/api/export/zip/start` accept
`description_only=1` and `allow_incomplete_meshes=1`. A blocked synchronous
export returns HTTP 409 with `mesh_issues`. A blocked asynchronous export
reports that list in the `/api/progress` result and produces no download.

The `.glb` vertices are in the link frame, Z up, which trimesh-based loaders
(scikit-robot, and Isaac Sim through its URDF-to-USD conversion) take as they
are. glTF itself is Y up, and some loaders turn glTF content from Y up to Z up
on load -- Gazebo, and RViz 2 from rviz_rendering 15.1.4 -- which lays a Z-up
mesh on its side. For those, add `--glb-up y` to write the ROS package's `.glb`
in the glTF convention.

Each `.glb` carries one glTF PBR material -- metallic / roughness -- on top of
the CAD's per-face colours, which is what makes an aluminium extrusion read as
aluminium rather than grey clay. A `.glb` with no material is, by the glTF
spec, a fully rough metal, and that is what every mesh exported before this
looked like in Isaac Sim. The finish comes from, in order: a `materials:`
override in the joints config (`link_name: chrome`, or
`link_name: {metallic: 1.0, roughness: 0.3}`; presets in
`sw2robot/exporter/pbr.py`); the part's SolidWorks **appearance** (`satin
finish aluminum`, `chromium plate`, `black low gloss plastic`, ... -- read at
extract time and recorded on the link's `<!-- sw2robot appearance=... -->`
comment); the part's SolidWorks **material** name (`6061 Alloy`, `ABS`); else a
neutral dielectric. Measured on Isaac Sim 6.0.0: its URDF importer takes the
`.glb` geometry but drops the materials and even the colours, so for Isaac Sim
convert the package with scikit-robot's `urdf_to_usd` instead (it binds a
`UsdPreviewSurface` per finish from the glTF material and the result renders
as expected); add a dome light with an HDRI before judging the metals.
three.js and trimesh read the glb materials directly.

**Naming a link in the joint config.** Every per-link entry names its link
the same way: `colors:`, `materials:`, `densities:`, `masses:`, `inertial:`,
`mass_only:`,
`frame_only:`, `mass_reviewed:`, `collision:`, a port's `parent:`, a
`mirror_limbs:` entry's `root:` / `attach_to:` and a `gazebo_sensors:`
entry's `link:`. The canonical name is the link's component key (the `key=`
on its `<!-- sw2robot ... -->` comment, unchanged by `link_names:`), which is
what the editor writes. A name resolves in this order:

1. the key;
2. the part's SolidWorks name (`arm-2`);
3. an old ASCII-only key of a non-ASCII part, with a note;
4. the link's URDF name, as the writer emits it (`base_link` for the root, a
   `link_names:` rename after sanitising, a `_2` suffix after a clash), with
   a note naming the key to use;
5. the name of a mesh only that link uses, with a note.

A key wins over another link's URDF name. A mesh several links share
(instances of one part) and a part inside a sub-assembly the build keeps
whole name no single link: the build warns and applies the entry nowhere.
There is no partial-name matching, with two exceptions. The selectors
`base:`, `exclude:`, `expand:` and `no_expand:` keep matching part of a name.
A `base:` that names a part exactly picks that part, and an `exclude:` entry
that is the full name of an instance (`Foo-1`, `Asm-1/Foo-1`, or its link
name `Foo_1`) removes that instance and what lies inside it, never `Foo-10`;
this is what the editor's Delete writes. `exclude: [Foo]` still removes every
part whose name contains `Foo`.
A port `parent:` that names no link but is part of a link's name still lands
on the first such link for now, with a warning naming the key to write; this
will stop working in a later release. A `gazebo_sensors:` `link:` is the URDF
link name, so a URDF name wins there; any other name of the link is replaced
by its URDF name.

**Naming a joint in the joint config.** A joint's id is its row's `name:`,
else `parent__child` (the two links the row joins). `joint_names:`, a
`mimic:` `joint:`, `joint_reviewed:` and a variant's joint `source:` /
`drop_joints:` name a joint by its id, and the URDF joint name is the id
unless `joint_names:` renames it. A row naming a sub-assembly keeps its id
when a build variant or `expand:` expands the sub-assembly and binds the row
to the part mated across it; the pair of that part, which such builds used
as the id before, still names the joint, with a note. When the editor swaps a row's `parent:` and
`child:` (Make root), it pins the id: a row without `name:` gets
`name: <old parent__child>`, so every reference keeps its joint and the URDF
name does not change; turning the row back removes the pin. It also converts
the row's range and mimic (and its followers' mimic) so the joint value
reaches the same relative motion, unless the build orients the joint's axis
for its child (a limit mate), where the motion is already the same. A row
reversed without a pin (by hand, or by an older editor) is still found by its
old `parent__child`, with a note naming the id to use; a pair that fits
several rows names none and warns. A `joint_names:` display name still works
as a `mimic:` `joint:`, and an old `joint_reviewed:` entry naming the child
part still marks that joint. Two entries of one section that name the same
joint are reported by the config check.
**Reusing installed ROS 2 packages from a parent export.** In the parent's
`<robot>.joints.yaml`, map each exact CAD sub-assembly instance name to its
installed ROS 2 description package when exporting with `--ros2`.

```yaml
packages:
  gripper-1: gripper_description
  gripper-2:
    package: gripper_description
    prefix: right_
```

The default prefix is the sanitized instance name followed by `_`. The mapped
instance must have one attachment in the parent. Fixed is the default. For a
prismatic or revolute attachment, the parent keeps the joint, its mate axis
and limits, and its controller. A dedicated mount joint uses the authored
datum. Otherwise the visual origin locates the instance or expanded root
part in the moving frame. If that visual is absent, the exporter warns and
uses the joint frame. Leave `--merge-fixed` off. The attachment places
the child package's exported root frame relative to the parent link. ROS 2
composition adjusts the child's root contents for the parent attachment's
`up_axis` convention. Rebuild previously exported packages from their CAD
graphs to pick up this handling. Other authored root-frame settings and link
names must still match their use in the parent. For an occurrence
without an authored mount, parent references to the imported root use
`base_link`. The parent package declares the dependency and uses xacro for
display and control. Its import is resolved from the sourced ROS workspace at
xacro expansion time. A mapped ROS 2 package has no flattened
`urdf/<stem>.urdf`. Run `check.py` on the original CAD graph package. The
built-in MuJoCo exporter still uses the ordinary URDF; to use the composed
model in a downstream URDF workflow, expand the display xacro and resolve its
package mesh paths first. The parent generates controllers for its own joints
and can ship loop closures that reference parent-owned links and joints.
Imported geometry is unavailable when estimating the Gazebo spawn height.

A parent CAD instance colour (including opacity) applies to every visible
visual in the mounted package. An outer override takes precedence over a
nested one. Without an override the child keeps its materials. Rebuild the
child and parent packages to enable this in generated ROS 2 Xacro files.
Older child macros keep their materials and report a warning when the
parent supplies a colour. Shared meshes and MTL files stay unchanged.

When a ROS 2 package will be imported by another export, enable revision
metadata on the child export with `--ros2 --package-revision`, or set
`package_revision: true` in the child's joints YAML. The metadata is optional
and disabled by default. Once enabled, later exports refresh the revision.
Set `package_revision: false` to turn it off. The child saves its revision and CAD source manifest
beside its `graph.json`. Add `work_dir` to the parent's package mapping, relative
to the parent's working folder:

```yaml
packages:
  arm-1:
    package: arm_description
    work_dir: ../arm
```

With the child package installed in the sourced ROS workspace, the parent
compares the child's saved revision with the parent's subassembly graph and
can check the child's CAD sources. Older packages can supply either metadata
file from their installed `urdf/` directory. An unavailable working folder
with no legacy metadata skips the corresponding check. Revision diagnostics
are warnings. The revision comparison covers part poses, mate constraints and
CAD mass properties. Re-export the child after a CAD change to refresh its
revision metadata.
For a configured child working folder, the parent also compares the on-disk
ROS 2 export at its saved destination or beside the working folder with the
installed description files. A downloaded ZIP does not update that on-disk
reference. If the editor reports a difference, rebuild and source the
workspace that contains the intended child export.

In the browser editor, open **CAD Sub-assemblies** and use **ROS 2 package
imports** to select an occurrence and a module discovered through
`AMENT_PREFIX_PATH`. Choose **No package** and apply to clear a mapping.
The editor marks mapped occurrences as imported and shows the export warning
for the selected occurrence. Applying a change rebuilds the working CAD URDF
and saves the same top-level `packages` mapping. ROS 2 package export applies
the mapping when composing its xacro.

The editor HTTP API uses JSON on an open CAD package:

| Request | Body and response |
| --- | --- |
| `GET /api/subassembly_packages` | Returns `installed` (module package names) and `instances` (exact CAD names and their `mount` data, or `null`). A mount contains `package`, the effective `prefix`, `automatic_prefix`, and `diagnostic` (export warning or `null`). |
| `POST /api/subassembly_packages` | Accepts `{"name":"gripper-1","package":"gripper_description","prefix":"right_"}`. Returns the same data plus `ok`, `changed`, and `rebuilt`. |

Omit `prefix` to use the automatic prefix or send `"prefix":""` to use
no prefix. Send `{"name":"gripper-1","package":""}` to clear the mapping.
A new selection must come from the installed list. An existing missing
selection can still be edited or cleared. A stale instance can be cleared.
Each successful POST rebuilds, including when `changed` is false.
Invalid edits return HTTP 400
with a JSON `error`. A rebuild failure returns HTTP 500 and restores the
previous YAML.

**Reusing a ROS 2 description package in xacro.** Install the module's
description package in the ROS workspace and declare it as a runtime
dependency of the parent package. Include its main robot macro
and pass a distinct prefix and a mount pose for each occurrence.

```xml
<robot name="parent" xmlns:xacro="http://ros.org/wiki/xacro">
  <xacro:include filename="$(find gripper_description)/urdf/gripper_description.urdf.xacro"
                 ns="gripper"/>
  <link name="base_link"/>
  <xacro:gripper.gripper_description parent_link="base_link" prefix="left__"
                                     xyz="0.1 0.2 0" rpy="0 0 0" mount_joint="1"/>
  <xacro:gripper.gripper_description parent_link="base_link" prefix="right__"
                                     xyz="0.1 -0.2 0" rpy="0 0 3.14159265" mount_joint="1"/>
</robot>
```

The supplied origin places the module's exported root frame relative to the
parent link. Meshes stay in the module package. After rebuilding and reinstalling
the module under the same package name, the next xacro expansion of the parent
picks up the new description. This entry point exposes the geometry and
kinematic tree. Controller configuration is separate.

When exporting a parent without the child workspace sourced, record a custom
child filename in the parent's `packages` mapping with `urdf_stem` (without
`.urdf.xacro`). Set `macro` in the same mapping if the child macro name differs
from the stem with punctuation replaced by underscores. An unsourced shorthand
mapping accepts a legacy `<package>.module.xacro` at expansion time.
The editor records the custom stem and macro when it maps an installed child.
After re-exporting that legacy child, re-export its parent packages and
update handwritten includes to use the main macro.

**Per-joint actuator profiles.** Put `<robot>.actuators.yaml` at the
source package root beside `urdf/`, using the filename stem of the source
URDF. The MuJoCo, ROS 2/Gazebo and Isaac exports read the same file. For a
variant, use the variant URDF stem and its exported joint names.

```yaml title="actuators.yaml"
schema_version: "1.0"
actuators:
  elbow:
    mode: position
    kp_Nm_rad: 37
    kd_Nms_rad: 2
    armature_kgm2: 0.015
    effort_limit: 2
  slide:
    mode: velocity
    kv_Ns_m: 4
    velocity_limit: 1.5
  wrist: {mode: effort}
  caster: {mode: passive}
```

Angular joints take `kp_Nm_rad`, `kd_Nms_rad`, `kv_Nms_rad` and
`armature_kgm2`. Prismatic joints take `kp_N_m`, `kd_Ns_m`, `kv_Ns_m`
and `armature_kg`. Position requires positive kp and nonnegative kd.
Velocity requires positive kv. Effort and passive take no gains. Armature
is optional and nonnegative. The optional `effort_limit` and
`velocity_limit` are positive caps in URDF units and can only tighten the
corresponding hard limits. Use `extras` for application-specific metadata.
Joint names must be unique and refer to movable, non-mimic joints. With a
profile, unlisted movable joints are passive and per-joint settings take
precedence over MuJoCo's global actuator, armature and back-EMF defaults.
With no profile, the export uses its existing defaults. A zero URDF effort
or velocity value is treated as an unspecified cap.

MuJoCo writes per-joint armature and URDF passive dynamics, with effort
caps on actuators and velocity caps on velocity targets. ROS 2 uses an
effort-interface trajectory controller for position PD, a velocity PID
controller with proportional feedback, and a forward effort controller.
The generated URDF carries the effective hard limits. The ROS 2/Gazebo
controller configuration has no reflected-inertia setting.

Configured Isaac export requires `usd-core` and writes an additional
`.usda` articulation with its drive values. Angular gains are written
per degree and angular speed caps in degrees per second. The stage is
Z-up in metres and retains the exported link and joint transforms. Use
the USDA for the configured drives and armature. Passive damping and
friction are retained in the accompanying URDF.

**Build variants: sub-assemblies as single links.** A robot assembled from
CAD modules (a servo with its bracket, a leg) is often wanted twice: once with
every part, and once with each module as one rigid link. A *variant* is that
second robot, built from the same model: every sub-assembly is expanded, the
links of each collapsed sub-assembly are folded into one link named after it
(visuals, collisions and inertials combined by skrobot's `merge_fixed_links`,
so the total mass is unchanged), and the joints between them are the expanded
model's own joints. When a module is only screwed onto a servo horn, the servo
joint that turns the horn becomes the module's joint and the horn moves with
the module, as it does in the CAD. The other way round, when a module (a servo
with its bracket) is mounted by its own servo's horn, that servo joint becomes
the module's joint and the horn stays with the part it is screwed to; this
needs the module's sub-assembly to have a fixed part on the bracket side: a
part Fixed in SolidWorks (the first part placed in it is, by default) or mated
to the sub-assembly's own planes or origin, the same parts the normal build
holds the expanded module by. Variants live in `joints.yaml` and never
change the normal build:

```yaml
variants:
  modules:                        # variant name
    default: no_expand            # mode of sub-assemblies not listed below
    subassemblies:                # CAD instance -> auto | expand | no_expand
      arm-1: expand               #   expand keeps its parts as links;
      gripper-1: auto             #   auto: follow internal motion and embedded SW2URDF links
    links:                        # per variant link (a collapsed
      leg_left_1:                 #   sub-assembly's link name)
        parent: body_1            # pick the parent when several fit
        origin: {subassembly_coordinate_system: hip_frame}
        #   or {link: <member link>} / {coordinate_system: <top-level frame>}
        joint:                    # the joint into this link
          source: <expanded joint name>  # when detection is ambiguous
          type: revolute          # override the type and limits ...
          lower: -1.57
          upper: 1.57
          axis_reference: hip_axis       # ... or take the axis from a
                                         # top-level reference axis
    drop_joints: [<expanded joint name>] # break a loop
    configuration: <SolidWorks configuration>  # build from its saved snapshot
    settings: {joint_names: {...}}       # joints.yaml keys for this variant only
```

`configuration` and `settings` are described under **Switching assembly configurations offline** below. Names are the expanded model's link and joint names; `link_names:` /
`joint_names:` renames apply to the variant's output as they do to the normal
build's. A `gazebo_sensors:` entry on a part the variant folds into a bigger
link moves onto that link with its name, at the same place (its `pose` is
re-expressed in the variant link's frame), and a contact sensor there reports
only the collisions of its own part. An IMU whose pose turns it relative to
the link carrying it (its own `pose`, or a variant link oriented differently)
reports in a frame-only link `<name>_frame` added at that pose, in the normal
build and in variants alike; a closed loop whose two ends become
different variant links is carried over, one that closes inside a single
variant link is dropped with a note (that link is rigid). Build one with `--variant`:

```bash
python -m sw2robot.exporter.build output/<robot> --config output/<robot>/<robot>.joints.yaml \
    --variant modules --ros2
```

This writes `urdf/<robot>_modules.urdf` beside the normal URDF, and every
package option (`--ros-pkg`, `--ros2` with its Gazebo launch, `--mujoco`)
makes its package from the variant, named after it. `--isaac` is an option of
`sw2urdf` only; `sw2urdf ... --variant modules --isaac` makes the Isaac package
from the variant the same way. A variant that
cannot be resolved -- a link entered by two joints with no `parent` or `joint`
choice, a loop, a rotary joint whose link origin is off its axis, a name that
is not in the model -- fails with the list of problems instead of guessing.
So does a per-link setting (`masses:`, `densities:`, `mass_only:`,
`frame_only:`, `collision:`, `colors:`, `materials:`) keyed by a link the
normal build folds (a sub-assembly it keeps whole) when the variant builds that
sub-assembly from its parts: a setting on the whole is not split among the
parts. Key it by the parts instead (one entry each) or remove it.
In the editor, the **sub-assemblies** panel and the tree's *subassembly* mode
show and edit a variant (pick or create one at the top of the panel),
**preview robot** loads the variant exactly as it is built, and the export
box's **robot** selector exports a variant instead of the normal robot.
`sw2robot-web <pkg> --variant NAME` opens the editor on that variant, and the
headless `python -m sw2robot.editor <pkg> --config <yaml> --variant NAME`
builds and exports it. Configs that still
carry the older top-level `subassembly_modes:` / `subassembly_*` /
`collapsed_*` keys are read as the variant `collapsed` (with a deprecation
warning) and saved in the new form on the next edit.

**Only the joints a motor turns.** Mates often leave hardware free to spin
(a spacer on a bolt, a clamp on a pipe), and each becomes a revolute joint.
`actuated_joints_only: true` in `joints.yaml` keeps a movable joint only when a
motor turns it, and fixes the rest:

```yaml
actuated_joints_only: true
actuators: [pump_unit]        # name substrings that also mark a motor
not_actuator: [motor_dummy]   # ... and ones that never do
```

Motors are found by name: Robstride, Dynamixel (`XL430`, `XM430`, `XC330`, also
a servo modelled as a sub-assembly of its case and horn), a brushless motor
named by its KV rating, and parts named `motor` (not a mount, an ESC or a
propeller). A joint stays when it lies on a motor's axis (the motor's own
joint, a propeller or horn on its shaft) or on a shaft the motor turns through
pulleys or gears; parallel pulleys and gears within 0.3 m of a driven one are
taken to share its belt or mesh, since belts are rarely mated. Each motor or
pulley then turns ONE joint in each direction it has: of the joints on its
axis, the one whose moving side does not carry the motor (the horn's link, not
the servo body; the propeller, not the motor can) and that moves the most
parts. Belts and fasteners on a driven shaft are fixed. The build log lists
every joint it fixed and why. Joints an embedded SW2URDF configuration defines
are left as authored. A joint driven by a wire or by air is fixed
too; list its parts under `actuators:` to keep it.

**SolidWorks' Solve as Rigid and Lock rotation.** The extraction records how
SolidWorks solves each sub-assembly (Solve as Rigid / Flexible) and whether a
concentric mate has Lock rotation ticked. This fork applies both recorded settings by default.
To ignore either setting, use the corresponding line in `joints.yaml`:

```yaml
honor_solve_as_rigid: false   # allow auto to inspect internal motion
honor_lock_rotation: false    # ignore recorded concentric locks
```

A rigid instance stays whole in auto. If expanded, its parts are welded in
place. Mates to surrounding parts can still make joints. A locked concentric
pair is fixed against both rotation and axial travel. A limit-angle joint
uses an unlocked concentric pivot when available. Missing records fall back
to flexible instances and unlocked mates, including with explicit `true`.
Per-instance `solving:` and per-mate `lock_rotation:` overrides take priority
even when the corresponding switch is off.

**Collision geometry per link.** By default a link's `<collision>` is the same
CAD mesh as its `<visual>`, and simulators reduce that mesh to its convex
hull — so the concave features a robot relies on (the inner arc of a hook it
hangs from, a slot, a cradle) are filled in. The joint config's `collision:`
mapping sets each link's collision apart from its visual. Keys name a link
as every per-link entry does (see *Naming a link in the joint config*); the
entry is validated
when the config is read and unknown keys are an error:

```yaml
collision:
  hook_1:
    mode: coacd                    # mesh | hull | coacd | file | none
    coacd: {quality: fine, threshold: 0.05, max_convex_hull: 12}
  bracket_2:
    mode: file
    file: meshes/bracket_2_collision.stl   # relative to the package
  hanger_3:
    combine: replace               # the primitives replace the mode (default)
    primitives:                    #   ... or add to it: combine: add
      - {name: arc_0, type: cylinder, xyz: [0, 0.02, 0], rpy: [1.5708, 0, 0],
         radius: 0.006, length: 0.03}
      - {name: tip, type: sphere, xyz: [0, 0.05, 0], radius: 0.008}
      - {name: shank, type: box, xyz: [0, 0, -0.02], size: [0.01, 0.01, 0.04]}
      - {name: grip, type: capsule, xyz: [0, 0, 0.01], radius: 0.005, length: 0.02}
```

* `mode` is the collision *source*: `mesh` (the CAD mesh, the default — an
  export's global `--collision` mode still converts it), `hull` (its convex
  hull), `coacd` (a CoACD convex decomposition with this link's `quality`
  preset and optional `threshold` / `max_convex_hull`; needs the optional
  `coacd` package), `file` (your mesh, placed like the visual: export it from
  CAD in the part's own coordinates; `.stl` / `.obj` / `.dae` / `.glb` in
  metres, `.3dxml` in mm; a missing file fails the build) or `none`.
* `primitives` are in the **link frame** (metres, URDF `xyz` / `rpy`):
  `box` (`size`), `cylinder` (`radius`, `length`), `sphere` (`radius`) and
  `capsule` (`radius`, `length` = the straight part between its end-sphere
  centres). Cylinders and capsules run along their local Z. Each one's
  `name` becomes its `<collision name>`, so a Gazebo contact sensor can report
  exactly it (`gazebo_sensors: [{..., type: contact, collisions: [arc_0]}]`).
  With primitives, `combine: replace` (the default) drops the source and
  `combine: add` keeps it.
* Inertia never depends on any of this: it stays the SolidWorks mass
  properties (or the visual mesh with its density).

What each output writes: the **working URDF** has the hull / CoACD parts as
`meshes/collision/<link>_hull.stl` / `<link>_coacd_<i>.stl` (cached by the
source mesh's content), and primitives as native `<box>` / `<cylinder>` /
`<sphere>`. **URDF has no capsule**, so a capsule is written as a cylinder
plus a sphere at each end, all three carrying the capsule's name. The **ROS 1
/ ROS 2 packages** (and the Gazebo xacro) take that URDF as it is; a global
`--collision hull|coacd|primitive` there converts only the links left on
`mesh` (configured collisions carry a `<!-- sw2robot: collision from
joints.yaml -->` marker), and primitives keep their pose when the export
re-centres a fixed link. The **MuJoCo** export turns each capsule's cylinder
+ spheres back into one native `capsule` geom. **Build variants** keep every
folded part's own collision, re-expressed in the variant link's frame and
named after the part; `mirror_limbs` reflects the primitives onto the
generated side (a `file` mesh cannot be mirrored, so a generated link of a
`file` link needs its own entry).

In the **editor**, the link panel's *Collision* section edits all of it for the
selected link: the source selector (with the CoACD settings or the file path),
*replace / add*, `+ box` / `+ cylinder` / `+ sphere` / `+ capsule`, and a list
of the primitives. Click one to edit it: a gizmo in the 3D view (move /
rotate / resize) and numeric fields in mm and degrees; copy it N times along a
line to an end offset, or round an axis through a point by an angle;
duplicate or delete. Primitives are drawn orange under their link (the
selected one blue) and a configured hull / CoACD / file mesh teal; the
toolbar's **⬭ prims** shows every link's, the selected link's always show.
Each change is one undo step, rebuilds the URDF, and is rolled back with the
reason if the build refuses it (a missing file, CoACD not installed).

**Fitting.** *Fit and add* in the same section fits primitives to the link's
mesh — or, after *pick region*, to the part of it within `r` of the clicked
point (that needs a watertight mesh, as the cut is capped) — and adds them as
ordinary primitives to tune by hand:

* **spheres** cover the solid the mesh encloses (scikit-robot's
  `compute_fitted_spheres` on the mesh itself, not its hull, so an inner arc
  stays open), to a *max error* (how far a sphere may reach past the part) or
  a target *count*;
* a **capsule chain** follows a curve-like part (a hook, a rod, a handle) in N
  *segments*, or with as many as a *max error* needs; each capsule encloses
  the surface nearest to it.

On the test hook (a 240° bend of an 8 mm-radius wire on a 50 mm radius) every
fit covers the whole surface; spheres at 2 mm max error take 60 spheres that
reach at most 4.8 mm past it, and 6 capsules reach at most 6.3 mm past it
(mostly at the flat wire ends, where a round cap has to overhang); the hook's
centre stays 34–38 mm clear of every primitive. The fits are also a Python
API: `sw2robot.exporter.collision_fit.fit_spheres` / `fit_capsule_chain` /
`crop_to_box` / `fit_report`.

**Fast re-extract while debugging.** Keep the assembly open in SolidWorks, then:

```powershell
# reuse the running SolidWorks (skips the multi-minute reopen)
py -3 -m sw2robot.exporter.extract path/to/assembly.sldasm --attach

# refresh ONLY coordinate systems / reference axes in graph.json (seconds)
py -3 -m sw2robot.exporter.extract output/<robot> --refresh frames --attach
```

### Switching assembly configurations offline

By default, extraction reads the saved-active configuration or the one named
by `--configuration NAME`. A successful single extraction removes any previous
offline index. The fork's `--single-configuration` and `single_configuration=True`
still select this mode. `SW2ROBOT_SINGLE_CONFIGURATION=1` is no longer needed.
An explicit selection may change the active configuration in an attached document.
If the selection fails, check the warning for the configuration actually used.

To save all configurations, close the assembly and pass `--all-configurations`
to either extraction CLI or `all_configurations=True` to `extract` or `export`.
This mode cannot be combined with `--attach` or `--single-configuration`.
For multiple configurations the exporter rebuilds disposable copies, records
each snapshot and starts on the selected or saved-active configuration.
A failed switch or rebuild stops publication.

Keep `configurations.yaml` and `.sw2robot-configurations/` with the package.
The YAML maps exact CAD names to snapshot folders. Edit only `active` and
rebuild, or use the dropdown beside the package name in the editor. Both
paths load the saved graph and meshes without SolidWorks. The editor exposes
the names as `offline_configurations` in `GET /api/info` and accepts
`POST /api/configuration` with JSON `{"configuration":"Default"}`.
A failed switch returns JSON with an `error` message. If the index is unreadable,
`/api/info` returns an empty list and a `configuration_warning` displayed
beside the model. Repair the index and reload to restore switching.

The shared settings and named overrides in `<robot>.joints.yaml` still apply.
New multi-configuration packages start with empty named layers so a wheel
missing in one configuration cannot inherit an invented joint from another.
Use **Joint configuration** to author configuration-specific joint rows.
Single-configuration assemblies keep the original package layout.

A build variant can be built from one of these configurations and carry joint
settings of its own, so one package writes the robot of every configuration
side by side:

```yaml
variants:
  three_wheels:                     # urdf/<robot>_three_wheels.urdf
    configuration: Three wheels     # the exact SolidWorks configuration name
    default: auto                   # sub-assembly modes, as for any variant
    settings:                       # joints.yaml keys replaced for this variant
      joint_names: {chassis_1__wheel_1: front_wheel}
      joints: [...]                 # its own tree
```

`configuration` reads that configuration's snapshot instead of the active one;
the package must contain saved configurations, and an
unknown name fails with the names the package has. `settings` takes any
top-level `joints.yaml` key except `variants`, merged over the shared ones:
a mapping (`joint_names:`, `colors:`) merges key by key, a list (`joints:`)
or a value (`density:`) replaces the shared one whole. Both are ordinary
variant keys: `build --variant three_wheels`, the editor's variant panels,
preview and export all read them, and the normal build never does. A
`joints.yaml` without them builds as before.

## Build outputs in v0.5.29

Starting with v0.5.29, a build writes `urdf/<robot>.links.json` so the editor
can match exported links to CAD parts and joint rows. When CAD provides no
range, the generated `<robot>.joints.yaml` template comments on the missing
range instead of writing the URDF placeholder as a measured limit. Both
changes are automatic and have no opt-out. Supply your existing file with
`--config` to build with your own limits.

## `graph.json` — the intermediate representation

Everything after `extract` reads only `graph.json` and the meshes beside it, so
any CAD can feed the build by writing that file.
[`sw2robot/exporter/graph.schema.json`](sw2robot/exporter/graph.schema.json)
is the contract as a JSON Schema, and the extractor does not need to import
sw2robot.

- Lengths are metres, angles are radians, and poses are in the top-level
  document's frame. `.3dxml` meshes are millimetres; every other mesh format
  is metres.
- `edges` hold raw constraints (mates), and the build infers joints from their
  geometry. `joints` hold joints the source declared — type, axis, limits, and
  `source` (`cad` / `inferred` / `user` / `ai`). The build uses a declared
  joint as given. Set `use_declared_joints: false` in the joint config to
  infer every joint from the mates instead.
- A component's `color` (RGBA, 0–1) paints a part whose mesh carries no colour,
  such as an STL written from code. It reaches the URDF as a `<material>` and
  every export built from it. A joint config `colors:` entry still wins, and
  a part with neither keeps its mesh's own colours.
- `schema_version` is 4. A file without it loads as version 1. A file newer
  than the installed sw2robot is refused.
- A component's `sw_inertia` is `(ixx, ixy, ixz, iyy, iyz, izz)` about its
  centre of mass, with URDF's products of inertia (−∫xy dm). Before version
  3 they were SolidWorks' (+∫xy dm); an older file is turned around as it
  loads.

```bash
python -m sw2robot.exporter.schema --validate output/<robot>/graph.json
python -m sw2robot.exporter.schema          # regenerate after changing state.py
```

### Robots written in code

`GraphBuilder` writes a package straight from code, such as build123d shapes,
trimesh meshes, or mesh files. The author states the joints, so there is
nothing to infer. `unit="mm"` scales meshes, poses, and axis points to
metres. A part's inertia comes from its mesh and its `density` or `mass`,
and `color` (`"#RRGGBB"` or 0–1 floats) is how it is drawn.

```python
from sw2robot.exporter.graph_builder import GraphBuilder

g = GraphBuilder("arm", unit="mm", cad="build123d")
g.add_part("base", base_shape, fixed=True, density=1200, color="#3b4252")
g.add_part("link1", link_shape, pose=T_link1, mass=0.12, color="#d08770")
g.add_joint("base", "link1", "revolute", axis_dir=[0, 0, 1],
            axis_point=[0, 0, 40], lower=-1.57, upper=1.57,
            name="shoulder", effort=2.0, velocity=3.0)
g.add_part("link2", link_shape, pose=T_link2, mass=0.12)
g.add_joint("base", "link2", "revolute", axis_dir=[0, 0, 1],
            axis_point=[0, 60, 40], lower=-1.57, upper=1.57,
            mimic=dict(joint="shoulder", multiplier=-1.0, offset=0.0))
pkg_dir = g.write("output")      # then sw2robot-check / build as usual
```

`effort`/`velocity` become the joint's `<limit effort= velocity=>` and
`mimic` its `<mimic>`, with the meaning the joint config's keys of the same
names have; `mimic.joint` is another declared joint's `name`. For a
prismatic joint, `velocity` and a mimic's `offset` are in `unit` and are
converted to metres. A joint config row that sets any of them wins over the
declared value, as its `lower`/`upper` do; a row without the key (or with
`null`) takes the declared value. `mimic: false` in a row says the joint
follows nothing although a mimic is declared (or the SW2URDF add-in's
configuration states one); the editor's "✕ unlink mimic" writes it for such a
joint, and a declared `effort`/`velocity` stays when its field is emptied. The joints.yaml the build writes
carries each declared joint's `name:`, so a `mimic:` added to it by hand can
name the joint.

When exactly one part is fixed, it becomes the graph's `base`, the root of the
tree. A graph without a `base` roots the tree at the part the most others
attach to. A `base:` in the joint config overrides both.

### Checking a package

`sw2robot-check` reports problems in a package. Each finding has a stable
`code`, a severity, and the names of the parts involved, so a script or an
agent can act on it. For example, `joint-motion-blocked` means the mates do not
allow a declared joint's motion. The command exits with 1 if any finding is an
error.

When the assembly has screws, the `screw-*` findings check them from their
meshes. They report a screw that has too little thread in the part it screws
into, or that runs into another part. They also report a screw whose name
disagrees with its geometry, or whose hole is for another size. For holes with
no screw in them, they give the screw size from the hole diameters. They also
suggest the fewest screw types (thread x length) that would fasten every
position. `--no-screws` skips them.

```bash
sw2robot-check output/<robot> --config output/<robot>/<robot>.joints.yaml
sw2robot-check output/<robot> --json      # the build's log goes to stderr
```

SolidWorks extraction writes `sw2robot_cad_source.json` beside `graph.json`.
It records one SHA-256 fingerprint per source file and every referenced
configuration in the working folder.
Exporting again preserves the last extraction's fingerprints. Re-extract from
SolidWorks to record a new CAD revision.

```bash
sw2robot-check output/<robot> --cad-source --json
```

The editor checks the package and its mounted sub-packages on open and before
rebuild and export. Working manifests also track new CAD files in directories
that supplied files at extraction. For older packages with a portable manifest
in `urdf/`, pass `--source-root /path/to/cad`. References outside that directory
are reported as unavailable.

`sw2robot-sim` loads an exported MJCF in MuJoCo and runs it for a moment,
starting from the `home` keyframe. It reports parts that start overlapping,
a model that blows up, and a base that falls through the floor, using the same
finding format. It needs `pip install "sw2robot[sim]"`.

```bash
sw2robot-sim output/<robot>_mjcf/mjcf/<robot>.xml --seconds 2 --json
```

`sw2robot-mcp` serves these checks, the build, and the schema as MCP tools
(`check_package`, `build_package`, `simulate_package`, `graph_schema`). It runs
over stdio and needs `pip install "sw2robot[mcp]"`, plus `[sim]` for
`simulate_package`. Without `config_path` the tools use the package's own
`<robot>.joints.yaml` (the file the editor saves to) and leave it as it is.

## Several agents on one PC

Every SolidWorks client normally gets the same SLDWORKS.exe, so agents running
side by side would edit each other's documents. Give each one its own:

```bash
pid=$(sw2robot-solidworks start) || exit 1   # safe to run many at once: starts queue up
export SOLIDWORKS_PID=$pid          # every sw2robot session now uses that process
sw2urdf-extract robot.SLDASM        # ... the agent's work
sw2robot-solidworks stop "$pid"     # refuses while a document has unsaved changes
```

Only one SolidWorks can be starting at a time (several launched at once exit
before they are ready), so `start` waits its turn and prints a line every 10 s
while it waits. Jobs in different processes then run in parallel; without
`SOLIDWORKS_PID` they share one SolidWorks and queue. `sw2robot-solidworks
list` shows which processes can be pinned this way.

The same in PowerShell. `start` reports its progress on stderr and prints only
the pid on stdout, so keep stderr out of the captured value:

```powershell
$swpid = sw2robot-solidworks start 2>$null | Select-Object -Last 1
if ($LASTEXITCODE -ne 0) { exit 1 }   # no pin: stop rather than share
$env:SOLIDWORKS_PID = $swpid.Trim()
sw2urdf-extract robot.SLDASM
sw2robot-solidworks stop $env:SOLIDWORKS_PID
```

In **Windows PowerShell 5.1** do not run these under
`$ErrorActionPreference = 'Stop'` with `2>&1`: 5.1 turns each stderr line of a
native command into an error record, so the first progress line ("starting
SolidWorks pid ...") stops the script while SolidWorks keeps starting.
PowerShell 7 does not do this.

## The author in exported meshes

SolidWorks writes the Windows login of whoever exported into each `.3dxml`
(`<Header><Author>`), so a package pushed to a public repository publishes it.
Set the name to use instead before extracting:

```bash
export SW2URDF_3DXML_AUTHOR="Your Name"   # empty string: no author at all
sw2urdf-extract robot.SLDASM
```

Every `.3dxml` in the package is stamped at the end of the extract, meshes
reused from the cache included. Unset, the login stays; `sw2robot-scrub clean
meshes/ --in-place` masks it afterwards. The exporter's temp
name `~sw2robot` in `<Title>` is replaced by the file's own name either way.

## Mass of parts modelled solid

A `densities:` override in the joints config multiplies the density by the
volume of the part as modelled: the SolidWorks solid's volume (its mass over
its material density), keeping that solid's centre of mass and scaling its
inertia, so the URDF says `inertia="solidworks_volume"`. Only a part with no
SolidWorks mass properties, or one whose mass was typed into Override Mass
Properties, is measured from its mesh instead. An object modelled as a solid block but hollow
in reality (an appliance, a cabinet, a housing whose walls were not modelled)
then gets the mass of a solid block of that material, easily ten or twenty
times too heavy. Give such a part its real weight with `masses:` instead:

```yaml
masses:
  cabinet_body: 0.84    # kg; the inertia is rescaled to match
```

### Checking mesh and inertia units

Each build compares the radius of gyration `k = sqrt((ixx + iyy + izz) / (2 * mass))`
with half the diagonal `h` of the bounding box of all visual meshes in the link
frame. Both lengths are in metres. A ratio below 0.01 or above 10 prints a
warning about a possible mm/m mismatch. Check both sources before correcting
either one. The build leaves the URDF unchanged. Scaling mass and inertia
together preserves the ratio. A shared length error in both sources is invisible.
With the tensor fixed, multiplying mass alone by 1000 divides the ratio by
√1000. The measured range of 0.45–0.69 becomes 0.014–0.022, so this error
is missed. Dividing mass alone by 1000 raises the ratio to 14–22 and warns.
The comparison cannot identify which input is wrong.

The adjacent `<name>.build_report.json` lists every link under `unit_checks`.
Measured rows contain `k_m`, `h_m`, `ratio` and a status of `checked` or
`warning`. For inertia, `likely_mesh_factor` is a possible mm/m conversion
factor, not a diagnosis. Missing or unusable inputs and primitive or mixed
visuals produce `not_checked` with a reason. The log summarizes skipped checks.

Each row's `collision` object independently compares the collision meshes'
combined half-diagonal (`collision_h_m`) to the visual half-diagonal (`h_m`).
The hook example's convex hull preserves the half-diagonal within 0.001%.
To allow simplified shapes to omit or extend geometry, the check tolerates
a tenfold difference either way. Outside 0.1–10 it reports the measured
collision/visual ratio. Primitive collisions are excluded. An oversized
visual by a factor of 25.4 can escape the inertia check when its collision
shares that scale. An isolated 25.4-fold collision error warns in either direction.

## Sharing repeated meshes

The ROS package options accept `--share-part-meshes` for compatibility.
This fork already shares repeated compatible parts by default. Scaled or
reflected instances keep separate files. With `--combine-link-meshes`, a
combined STL visual takes the first part’s colour and warns if colours differ.
Use DAE, OBJ or GLB to keep multiple colours.

## Measured mass, centre of mass and inertia

When a part's real mass properties are known (weighed, or a motor added that
the CAD does not model), give them with `inertial:`, or in the mass editor's
inertial fields. Any of `mass` (kg), `com` (`[x, y, z]`, metres) and
`ixx`, `iyy`, `izz`, `ixy`, `ixz`, `iyz` (kg·m², about the centre of mass):

```yaml
inertial:
  arm:
    mass: 0.005854
    com: [-0.016585, 0.011098, 0.009721]
    ixx: 4.366e-7
    iyy: 1.018e-6
    izz: 8.498e-7
```

- The values are in the **link frame of the URDF the build writes** (the
  frame the editor shows): after re-rooting and limb mirroring. They come out
  unchanged in the URDF. The ROS packages keep the centre of mass at the same
  physical point, also where they move a fixed link's frame. The editor's
  make-root re-expresses a stored centre of mass and inertia in the new link
  frame, as it does ports and sensors.
- A link made by `mirror_limbs:` takes the entry of its source, reflected
  through its plane like the rest of the copy: the same mass, the centre of
  mass mirrored and the products of inertia that cross the plane with their
  sign changed. As with `masses:` and `densities:`, a `masses:`,
  `densities:` or `inertial:` entry that names the copy wins, and then no
  weight entry of the source reaches it; an entry naming the copy is in the
  copy's frame and comes out unchanged.
- The products of inertia use URDF's sign convention: `ixy` is the tensor's
  off-diagonal entry, `-∫xy dm`.
- An omitted field keeps the value the build computes without the entry.
  A `mass` given without the tensor entries replaces the mass only: unlike
  `masses:`, it does not rescale the inertia tensor.
  Clearing the entry restores the computed values.
- This fork first applies `masses:` and rescales the tensor, then replaces
  only the fields supplied in `inertial:`. A centre-only entry keeps the
  target mass. Optional `rpy` angles (radians) specify the tensor axes.
- In CAD mode, POST `{"link":"arm","inertial":{"mass":0.25}}` to
  `/api/set_link_inertial` to replace the entry, or use `null` to clear it.
  The existing `/api/set_inertial` endpoint updates individual fields.
- A mass that is not positive, or an inertia that is not positive definite or
  breaks the triangle inequality, stops the build with an error naming the
  link.

## Layout

```
sw2robot/                one import package (pip install sw2robot)
  exporter/              SolidWorks -> graph.json -> URDF
  editor/                the browser editor (server + single-page web/index.html)
examples/fingertip/      a small pre-extracted package to try the editor offline
tests/                   pytest (sw2robot.exporter classification) + tests/e2e (puppeteer UI suite)
```

## Tests

Install all test extras and run the Python suite:

```bash
pip install -e ".[ui,test,coacd,mcp,sim,step]"
pytest -q --ignore=tests/e2e
```

Use `pytest -rs` to list skip reasons for missing extras.
Set `SW2ROBOT_REQUIRE_EXTRAS=fcl,...` to turn missing required extras into failures.

```bash
PYTHONPATH= pytest                       # sw2robot.exporter unit tests
cd tests/e2e && npm i && node run.mjs    # UI suite (needs a running sw2robot-web + Chrome)
```

Some pytest fixtures expect a cached `output/<pkg>/graph.json`; those skip when
absent.

## Contributing

Please read [CONTRIBUTING.md](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/blob/main/CONTRIBUTING.md) before opening an issue or pull
request. In short: discuss first via an issue, keep PRs small and focused,
attach a demo video for UI changes, and disclose any AI usage.

## License

[Apache License 2.0](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/blob/main/LICENSE) © 2026 Iori Yanokura
