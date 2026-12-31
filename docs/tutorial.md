# Tutorial: a quadruped from scratch

This tutorial builds a simple four-legged robot in SolidWorks and turns it into
a URDF with sw2robot. You don't author a kinematic tree anywhere: **you assemble
the robot with ordinary mates, and sw2robot reads the joints back from them.**

![The finished assembly](images/sw_assembly.png){ width="560" }

| | |
| --- | --- |
| Parts | 3 part files: `body`, `thigh`, `shin` (4 instances each of the legs) |
| Result | 9 links, 8 revolute joints (a hip and a knee per leg), 1.24 kg |
| Time | about 20 minutes by hand, or 15 seconds with the build script |

Everything shown here is in
[`examples/quadruped`](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/tree/main/examples/quadruped):
the SolidWorks files, the script that builds them, and the extracted package.

!!! tip "No SolidWorks?"
    Steps 1–3 need SolidWorks on Windows. The example folder already holds the
    extracted `graph.json`, so you can start at [step 4](#clean-up)
    on any OS.

## 0. Before you start

- **SolidWorks 2024 or later** on Windows (the example files are saved in
  SolidWorks 2024, which earlier major releases cannot open).
- **sw2robot**: either the prebuilt editor (see [Install](index.md#install))
  or the command-line tools (`pip install sw2robot`, or `uv run` inside a clone
  of this repository).

Model in **millimetres** with **Z up, X forward, Y left**, the ROS convention
([REP 103](https://www.ros.org/reps/rep-0103.html)). The URDF then needs no
extra rotation. SolidWorks' own named views assume Y up, so the robot will lie
on its back in the *Isometric* view. That only affects the view, not the model.

In the SolidWorks reference planes this means:

| Plane | Spans | Used here as |
| --- | --- | --- |
| Front Plane | X–Y | the ground plane (seen from above) |
| Top Plane | X–Z | the side view, where the legs are drawn |
| Right Plane | Y–Z | — |

## 1. Model the three parts

Each part is one or two extrusions. For each, set the material to **ABS**
(*Edit Material*): sw2robot takes mass, centre of mass and inertia straight from
SolidWorks, so the material is what makes the URDF's `<inertial>` right.

=== "body"

    ![body, step by step](images/build_body.gif){ width="380" align=right }

    1. Sketch a **centre rectangle** 220 × 120 mm on the **Front Plane**,
       centred on the origin.
    2. **Extrude Boss**, *Mid Plane*, 40 mm, so the box spans z = −20…20.
    3. Sketch two **Ø10 circles** on the +Y side face at x = +85 and x = −85,
       z = 0, and extrude them **8 mm** outward. These are the hip axles.
    4. Do the same on the −Y side face.

=== "thigh"

    ![thigh, step by step](images/build_thigh.gif){ width="200" align=right }

    1. On the **Top Plane**, sketch a **straight slot** 24 mm wide with its
       two centres 100 mm apart: one at the origin, the other at z = −100
       (below the origin).
    2. Add a **Ø10 circle** at each slot centre.
    3. **Extrude Boss** 8 mm, so the link spans y = 0…8. The circles become
       the hip hole and the knee hole.

=== "shin"

    ![shin, step by step](images/build_shin.gif){ width="200" align=right }

    Like the thigh, but **20 mm** wide and with **only the top hole**. The
    rounded bottom end is the foot.

Where you put a part's origin does not matter to sw2robot. Joint axes come
from the mates, not from part frames. The origins above only keep the
assembly step tidy.

## 2. Assemble with mates

Create an assembly and insert **`body` first**: the first component is fixed,
and it becomes the robot's root (`base_link`). Then insert four `thigh`s and
four `shin`s, in the order front-left, front-right, rear-left, rear-right.
SolidWorks numbers the instances `thigh-1` … `thigh-4`, and sw2robot names the
links `thigh_1` … `thigh_4` from them.

Each joint is **two mates**:

![Each leg part goes in, then the concentric mate puts it on the axle and the coincident mate seats it](images/build_assembly.gif){ width="560" }

| Joint | Concentric (the axis) | Coincident (the faces touching) |
| --- | --- | --- |
| hip | the thigh's top hole ↔ a body axle | the thigh's flat face ↔ the body's side face |
| knee | the shin's hole ↔ the thigh's lower hole | the shin's flat face ↔ the thigh's outer face |

Concentric leaves rotation about and sliding along the axis; coincident takes
the sliding away. **One rotational degree of freedom is left, and that is what
sw2robot exports as a `revolute` joint.** For the right-hand legs, use *Flip
mate alignment* so the link sits outside the body.

!!! check "Check before you save"
    Drag a leg with the mouse. It should swing about its axle and do nothing
    else. If it is stuck, an extra mate has fixed it: a *Parallel*, an *Angle*,
    or a second concentric on another axis. sw2robot would export that pair
    as `fixed`. If it moves in more ways than one, a mate is missing.

What sw2robot makes of other mate combinations:

- **Fully constrained**: the pair is welded together (`fixed`).
- **Concentric + coincident** (as here): `revolute`.
- **A limit mate** (an angle limit on a hinge, a distance limit on a slider):
  its range becomes the URDF `<limit>`.

Save the assembly as `quadruped.SLDASM`.

??? example "Shortcut: let the script build steps 1–2"
    [`build_cad.py`](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/blob/main/examples/quadruped/build_cad.py)
    does exactly the above over the SolidWorks API (sketch, extrude, insert,
    and the 16 mates):

    ```bash
    uv run python examples/quadruped/build_cad.py --out my_quadruped
    ```

    It refuses to overwrite existing files unless you pass `--overwrite`.
    `--record DIR` also saves a frame after every step and writes the
    animations on this page (`body.gif`, `thigh.gif`, `shin.gif`,
    `assembly.gif`); `--screenshots DIR` saves the stills.

## 3. Extract the URDF

=== "Editor"

    Start `sw2robot-web`, click **Open…**, and paste the full path of
    `quadruped.SLDASM`. The editor drives a hidden SolidWorks, then shows the
    robot.

=== "Command line"

    ```bash
    sw2urdf examples/quadruped/cad/quadruped.SLDASM -o examples -n quadruped
    ```

Your CAD file is never modified: sw2robot opens a throwaway copy read-only.
The run takes about 20 seconds and ends with:

```text
[build] model from graph ...
      base link: body_1
      joint types: 8 revolute, 0 prismatic, 0 fixed
      9 links, 8 joints
      inertia: 9 from solidworks
```

The package folder (`examples/quadruped/`) now holds:

```text
graph.json              everything read from SolidWorks (no SolidWorks needed after this)
quadruped.joints.yaml   the joint config: the kinematic tree you can edit
meshes/*.3dxml          one mesh per part
urdf/quadruped.urdf     the URDF
```

## 4. Check and clean up {#clean-up}

The mates gave the right *tree*, but three things still read like CAD rather
than like a robot:

1. **Names.** The links are `thigh_1` … `shin_4`, and the joints
   `body_1__thigh_1` and so on.
2. **Limits.** A free hinge exports as −π…π.
3. **Axis sense.** Each joint's axis is taken from its concentric mate. On the
   right-hand legs, the knee axis points +Y where every other joint's points
   −Y, so the same angle would bend the left and right knees opposite ways.

=== "Editor"

    ![The quadruped in the sw2robot editor](images/editor_en.jpg)

    Open the package (`sw2robot-web examples/quadruped`). Every joint gets a
    slider in the tree on the right; drag one to see it move.

    - **= rename** gives links and joints readable names. Non-ASCII names
      are transliterated (`測試零件` → `CeShiLingJian`) and clashes get
      `_2`, `_3`, etc. Mesh filenames follow the final link name on rebuild.
      Old `c_...` keys still work and print a note.
    - Select a right knee and press **`f`** to flip its axis.
    - Set each joint's limits in its row. On a robot whose links can hit
      each other, **auto joint limits** finds them from a self-collision sweep.

    Every change is saved into `quadruped.joints.yaml` (a flip as
    `flip_axis: true`), so it survives a rebuild or a re-extract.

=== "joints.yaml"

    Edit `quadruped.joints.yaml` by hand. This is the version in the example
    folder:

    ```yaml
    base: body_1
    joints:
      - parent: body_1
        child:  thigh_1
        type:   revolute
        lower: -1.57
        upper: 1.57
      # ... one entry per hip and knee ...
      - parent: thigh_2
        child:  shin_2
        type:   revolute
        lower: -2.5
        upper: 2.5
        axis_dir: [0, -1, 0]   # turn the right knee's axis to -Y

    link_names:
      thigh_1: front_left_thigh
      shin_1: front_left_shin
      # ...
    joint_names:
      body_1__thigh_1: front_left_hip
      thigh_1__shin_1: front_left_knee
      # ...
    ```

    Rebuild. This needs no SolidWorks; it only reads `graph.json`:

    ```bash
    python -m sw2robot.exporter.build examples/quadruped \
        --config examples/quadruped/quadruped.joints.yaml
    ```

!!! note "Re-extracting keeps the joint config"
    Running `sw2urdf` again without `--config` builds with the package's own
    `quadruped.joints.yaml` and leaves it as it is. Only `--fresh-config`
    writes a new template over it, starting again from the CAD defaults.

### Override CAD motion for an export

Open **CAD motion** in the editor for a CAD package. Under **Solve as**, choose
**Rigid** or **Flexible** for a sub-assembly instance. Under **Lock rotation**,
choose **Locked** or **Free** for a concentric mate. Each row shows its effective
value and whether it came from CAD or an override. **From CAD** clears the
override. The editor rebuilds after each change and saves the choices in
`joints.yaml`.

Choose **Rigid** on the **Top-level assembly** row to fix every exported joint
at the assembly's saved pose, including joints authored in `joints:`.
When a movable joint becomes fixed, its child link frame can move from the
joint axis to the part origin. Offsets defined relative to that link, such as
`ports:` entries with `xyz` coordinates, can move with the frame.
Choose **Normal solving** to restore normal export behavior using the existing
instance and mate settings. **Lock all concentric mates** sets a locked
override for every listed mate, including mates inside sub-assemblies, and
rebuilds once. These mate overrides affect inference. Explicit joint types
continue to apply when the top-level assembly uses normal solving.

Scripts can call `GET /api/cad_motion` for the open CAD package. It returns
`solving` and `lock_rotation` lists and a `top_level` row. Every row has a `key`, `cad` (which
may be `null` on older graphs), `effective`, and `source` (`"cad"` or
`"override"`). A solving key is the SolidWorks instance path. Copy the mate key
from the response for rotation edits. The mate key contains the owning instance,
the two connected components and the mate's ordinal in the extracted graph.
Fetch the list again after re-extracting CAD.

Send a JSON body with `POST /api/cad_motion` and `Content-Type: application/json`.
The following body sets an instance to rigid.

```json
{"kind": "solving", "key": "servo-1", "value": "rigid"}
```

The solving values are `"rigid"` and `"flexible"`. For `"kind": "lock_rotation"`,
send `true` for locked and `false` for free. Send `null` for either kind to use
CAD again. The endpoint returns the updated row or HTTP 400 with an `error`
message for an invalid edit. When editing the YAML directly, use the same keys
and values in the top-level `solving:` and `lock_rotation:` mappings and
remove the corresponding entry to use CAD.

Use the empty solving key for the top-level assembly. This is saved as
`solving: {"": rigid}` in YAML. Send `null` for the value to restore normal solving.

```json
{"kind": "solving", "key": "", "value": "rigid"}
```

To lock all concentric mates in one request, send the following body. The
response has the same shape as GET. Repeating the action with every override
already set skips the rebuild.

```json
{"action": "lock_all_concentric"}
```

Use `{"action": "reset_lock_rotation"}` or `{"action": "reset_solving"}` to
restore the corresponding section to CAD defaults. Each action deletes its
section from the joint configuration, including entries for missing CAD items.
Resetting solving also restores normal top-level assembly solving. Both
actions return the full inventory.

The joint, inertial, collision, CAD frame link, and root pose controls also
offer resets. Scripts can POST `{"section": "collision"}` to
`/api/reset_overrides` to remove all shared collision entries. Other supported
sections are `inertial`, `frame_links`, `root_pose`, `joints`, and
`ros_destination`. Resetting inertial values also clears mass and density
overrides. Resetting the ROS 2 destination clears the saved location and
leaves previously written packages on disk.
For `joints`, optionally include a displayed URDF `child` link name to limit
the reset to one joint. The reset preserves configured parent-child edges.
Rows without a type are fixed. Joint reset restores generated CAD defaults,
including inferred axes and mimic couplings. If the generated tree uses a
different edge, the reset row uses `type: from_cad` to infer that pair's type.
The response reports `changed`. The active configuration's separate override
layer can be reset directly from Joint configuration.

### Where the joint origin ends up {#joint-origin}

A revolute joint's origin is placed **on its axis, where the coincident mate's
faces touch**: for a hip, on the body's side face (y = ±0.060). To put it
somewhere else, set `axis_point: [x, y, z]` (metres, assembly frame) on that
joint in `quadruped.joints.yaml`.

## 5. The result

```xml
<joint name="front_left_hip" type="revolute">
  <origin xyz="0.085 0.06 0" rpy="0 0 0"/>
  <parent link="base_link"/>
  <child link="front_left_thigh"/>
  <axis xyz="0 -1 0"/>
  <limit lower="-1.57" upper="1.57" effort="10" velocity="3.14"/>
</joint>
```

All eight joints now turn about −Y, so one positive angle swings every foot
forward. The total mass is 1.241 kg: the ABS body (1.080 kg) plus four
22.0 g thighs and four 18.2 g shins, as SolidWorks computed them.

Export it for where it is going:

```bash
# a ROS 2 package (package:// URLs, .dae meshes, launch/ + rviz/)
python -m sw2robot.exporter.build examples/quadruped \
    --config examples/quadruped/quadruped.joints.yaml --ros2

# a MuJoCo model (MJCF + STL), with foot contacts and an IMU site
python -m sw2robot.exporter.build examples/quadruped \
    --config examples/quadruped/quadruped.joints.yaml --mujoco
```

The editor's **Export** panel has the same as buttons (**⬇ ROS2 package**,
**⬇ MuJoCo (MJCF)**).

For a ROS package with a single mesh per link, check **one mesh per link** in
the Export panel or add `--combine-link-meshes` to the build command. You can
also enable **merge fixed links** (CLI `--merge-fixed`) to combine the parts
of each rigid body. The exporter bakes the parts' placements into the link's
visual mesh and, with **Mesh copy** selected, its collision mesh. Mass and
inertia stay the same. OBJ writes the visual colours as material groups in one
companion MTL file. STL uses one colour for the entire visual, taken from the
first part's colour override or URDF material, with grey as the fallback.
The exporter warns when a combined STL visual loses different part colours.
Use DAE, OBJ or GLB to retain them.
Combined DAE and OBJ meshes bake texture colours into the mesh. Primitive
shapes and mesh collisions named by contact sensors keep their own geometry
entries.

The option defaults to off, which preserves sharing between repeated parts.
The fork already shares compatible meshes, so the upstream CLI flag
`--share-part-meshes` is optional. With both flags, combining takes precedence
and sharing still applies to separate blocks such as contact collisions.
To enable it through the HTTP API, pass `combine_link_meshes=1` to
`/api/export/zip` or `/api/export/zip/start`, for example
`/api/export/zip?ros=2&mergefixed=1&combine_link_meshes=1`.

### See it in RViz2

The **Export** panel also prints a one-liner under **🚀 build + launch on a
ROS 2 machine (curl | bash)**. Click it to copy it and run it in a terminal on
a machine with ROS 2, while the editor is running (WSL 2 on the same PC works).
It downloads the ROS 2 package from the editor, builds it with `colcon` and
starts `display.launch.py`: `robot_state_publisher`, the joint slider GUI and
RViz2.

For a remote ROS 2 machine or WSL with NAT, start the editor with
`--host` and a reachable IPv4 address on a trusted network. Open the editor
at that address before copying the command. The default is local access only.

```bash
bash -c 'for H in 127.0.0.1:8090 localhost:8090 $(ip route show default 2>/dev/null | cut -d" " -f3):8090; do curl -fs http://$H/api/launch_it.sh && break; done' | bash
```

(The port is the editor's; copy the line from the panel rather than typing it.)

![RViz2 started by the one-liner; dragging the joint sliders moves the legs](images/rviz_launch_it.gif){ width="720" }

RViz2 opens already framed on the robot. Dragging a slider moves its joint.
Measured on WSL 2 with ROS 2 Jazzy, the build took 3.4 s.


### Keep the working folder and ROS 2 description together

Keep both folders under one asset directory. Store the editable graph, joint
settings and source meshes in the working folder. Build and install the
description package with colcon.

```text
ros_ws/src/fingertip_asset/
  fingertip/                  # graph.json, fingertip.joints.yaml, source meshes
    COLCON_IGNORE
  fingertip_description/      # package.xml, urdf/, meshes/, launch/
```

For an existing working folder, run the following from the repository root
with the workspace paths adjusted for your machine.

```bash
uv run python -m sw2robot.exporter.build ros_ws/src/fingertip_asset/fingertip \
    --config ros_ws/src/fingertip_asset/fingertip/fingertip.joints.yaml \
    --ros2 --ros-pkg-dir ros_ws/src/fingertip_asset --colcon-ignore
colcon list --base-paths ros_ws/src/fingertip_asset
```

The full CAD `export` command takes the same options. The destination is the
**parent** of the generated package. The default CLI destination is beside the
working folder. `COLCON_IGNORE` is opt-in. It leaves the working folder's
manifest available for direct use and keeps colcon's discovery limited to the
description package. With the marker requested or already present, choose a
description package destination outside the working folder. Move any ROS 2
description package already written inside the working folder before enabling
the marker.

In the editor, enter the **ROS 2 destination** on the server (an absolute path,
or `..` for the working folder's parent), select **Write COLCON_IGNORE in the
working folder**, and export the ROS 2 package. You still receive the ZIP.
The editor remembers the destination in the working folder, using a relative
path when both folders are on the same drive. After editing,
export ROS 2 again to regenerate the description there. For a CLI rebuild, run
`build --ros2` with the same joint config and any custom package name, URDF
name or mesh options used in the original export.
Clear the destination and export to return to ZIP-only behavior in the editor.
Select **Model description only (URDF/xacro, keep meshes)** in the editor (or use `build --ros2
--description-only`) to reuse meshes at the selected destination. Run a full
ROS 2 export there first so the meshes are present.
The marker stays in place until you remove it from the working folder.
The checkbox starts unchecked each time you open the package. The marker only
affects colcon discovery. Parent exports can still mount the separate
description package through `packages:` or expand the original CAD sub-assembly.
For exports that write files on the server, open the editor using `localhost`,
the server's hostname, or its IP address.

## Where to go next

- [Make it walk in MuJoCo](walk.md): export this robot to MuJoCo and
  train it to trot with reinforcement learning, on a CPU.
- [Collision geometry for simulation](collision.md): replace a link's CAD
  mesh with primitives where its shape matters for contact, such as a hook
  that hangs on a bar.
- Real servos: put the servo body and its horn in the assembly and mate the
  horn concentric to the servo shaft. The same two-mate rule applies, and
  everything bolted together comes out `fixed`.
- Model one side only: the `mirror_limbs:` key in the joint config generates
  the mirrored legs.
- The [README](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2#readme)
  lists every editor feature and keyboard shortcut.


## Reuse a SW2URDF annotation in another assembly

For documents saved by the fork of the SolidWorks add-in that stores one
annotation per configuration, extraction reads the entry for the document's
active configuration from the `URDF Export Configuration` folder. If that
entry is missing or has no readable payload, extraction tries the shared
annotation. Select the desired configuration before extracting or refreshing
the document.

Annotate a sub-assembly or part in its own SolidWorks document with the SW2URDF
add-in. When you extract and build a parent assembly, each instance can reuse
those links and joints. Names include the instance path, for example
`cart_1__wheel` and `cart_2__wheel`. Joint axes retain their authored sign
when an instance is rotated. An annotation in the parent takes precedence if
it already assigns components inside the instance.

A parent link whose main component is the whole instance becomes the
module's root and keeps its own name and joint. In other cases the module
attaches with a fixed joint. The joint uses the module root's coordinate system,
the first `mount_link*` coordinate system if the root has none, or the instance
origin if neither datum exists.

With the default `sw2urdf_config: auto`, a parent with no annotation of its
own can now use the payload reconstruction route if its children carry
annotations. The exporter composes those annotations under a generated
`base_link` before trying reconstruction from reference geometry.

`sw2urdf_config: sw2urdf_compat` reproduces the add-in's output for the parent
assembly and requires an embedded annotation on that assembly. A graph with
only nested annotations raises an error in this mode. Use `auto` for that graph.

Include `--part-frames` in the initial extraction to collect part annotations.
Use `sw2urdf-extract <pkg_dir> --refresh frames` to reread annotations from
loaded documents. Set `sw2urdf_config: off` in the joint configuration to
disable SW2URDF annotation import.

### Map custom frame and axis names

When no embedded annotation can be reconstructed, set `sw2urdf_mapping`
in the joint config to use the assembly's own datum names:

```yaml
sw2urdf_mapping:
  root: {component: base-1, frame: 'base_link <base-1>'}
  joints:
    hinge: {child: sensor-1, frame: 'mount_link <sensor-1>', axis: 'axis <sensor-1>'}
```

Use top-level CAD instance names for `component` and `child`. Each joint
entry names the exported revolute joint and maps its child frame and axis. The
frame origin must lie on the axis, and exactly one mapped neighbor must have a
mate on that axis. The entries must form a tree rooted at the specified
component. Unlisted CAD features do not participate in this reconstruction.
If several mapped neighbors share the axis, add `parent` with the intended
CAD instance name. The exported joint follows the reference axis direction.

An unqualified frame or axis name refers to the assembly document. The
`datum <instance/path>` syntax refers to a datum in a component document.
Collect those datums with `--part-frames` so the same datum can be reused
across occurrences. A sensing datum intended as an extra fixed output frame
can be declared separately under `frames`.

The mapped root uses the entire authored pose, following the same root-frame
rule as embedded annotations. A repeated part stem keeps the CAD instance name
when multiple occurrences are links in the reconstructed tree. The explicit
table takes precedence over built-in name and geometric reconstruction.
Invalid mappings raise a configuration error. `sw2urdf_config: off` disables
the table as well as automatic reconstruction.

## CAD frame links in the editor

Open **CAD frame links** in a CAD package to search coordinate systems by name
or instance. Use **Highlight** to show a frame in the viewer and **Apply and
rebuild** to save the selection. When several instances share the same CAD
frame name, they share one selection because `coordinate_system_links` is a
list of names. **None** keeps frames required by other settings.

The editor also exposes this setting through JSON:

- `GET /api/frame_links` returns `names` (currently exported CAD frame names),
  `required` (names that must be included on save), and `frames`, with each
  entry's `name`, `instance`, `parent` URDF link, and parent-relative
  `xyz` (metres) and `rpy` (radians).
- `POST /api/frame_links` accepts `{"names":["MountA","MountB"]}` with
  `Content-Type: application/json`. Send the complete selection, including
  required names. An empty list clears optional frames when there are no
  required names. The editor validates the list, writes it to
  `coordinate_system_links` in the open package's `joints.yaml`, rebuilds
  the URDF, and returns the updated selection. Invalid input returns HTTP 400
  with an `error` message.

Opening the picker or reading the endpoint leaves the existing export settings
in effect.

## CAD root frame API

With a CAD package open in the editor, use **Root frame from CAD** to select
an authored coordinate system or return to **Model origin**, which restores the
package's default root. The optional root link name controls the generated
URDF link name.

`GET /api/root_cad_frame` reads the current `world_link` and `world_link_name`
from `joints.yaml`. It also returns `groups`, an array of objects with
`instance` (a CAD instance path or `null` for the top-level assembly) and
`frames` (objects with a display `name` and an exact `ref`).

`POST /api/root_cad_frame` takes a JSON object with one or both settings and
returns the same payload as GET after a successful rebuild. Omitted fields
retain their value unless the world link is cleared.

```json
{"world_link": "Mount <arm-1/bracket-2>", "world_link_name": "fixture_root"}
```

Use a `ref` from GET for an authored frame. Set `world_link` to `true` to
create a world link at the CAD assembly origin, or to `null` or `false` to
remove both keys and restore the model origin. A custom name requires a world
link. Set `world_link_name` to `null` to use the exporter's default link name.
Invalid settings return HTTP
400 with an `error` string and leave the config unchanged.
