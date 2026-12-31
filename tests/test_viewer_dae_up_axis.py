"""The web viewer displays generated DAE geometry in the URDF link frame."""

import pytest
import trimesh
from viewer_browser import _load_viewer  # noqa: F401

from sw2robot.exporter.ros_export import _mesh_to_dae_bytes

EXTENTS = (0.1, 0.2, 0.6)


def _write_package(root):
    (root / "urdf").mkdir(parents=True)
    (root / "meshes").mkdir()
    box = trimesh.creation.box(extents=EXTENTS)
    (root / "meshes" / "box.dae").write_bytes(_mesh_to_dae_bytes(None, mesh=box))
    (root / "urdf" / "dae_box.urdf").write_text(
        '<robot name="dae_box"><link name="box"><visual><geometry>'
        '<mesh filename="../meshes/box.dae"/></geometry></visual>'
        '<collision><!-- sw2robot: collision from joints.yaml --><geometry>'
        '<mesh filename="../meshes/box.dae"/></geometry></collision></link></robot>',
        encoding="utf-8",
    )


async def _read_extents(cdp):
    return await cdp.eval("""
    (async () => {
      const THREE = await import('three');
      const { collState, renderCollisionOverlay } = await import('./collision-edit.js');
      const { packageState } = await import('./state.js');
      const link = document.getElementById('viewer').robot.links.box;
      const urdf = await (await fetch(packageState.currentInfo.urdf)).text();
      const doc = new DOMParser().parseFromString(urdf, 'application/xml');
      collState.urdfUrl = packageState.currentInfo.urdf;
      collState.urdfLinks = { box: doc.querySelector('link[name="box"]') };
      collState.data = { links: { box: { entry: { mode: 'file' } } } };
      collState.shown = true;
      renderCollisionOverlay();
      const source = collState.sources.box;
      for (let i = 0; i < 100 && !source.children[0]?.children.length; i++) {
        await new Promise(resolve => setTimeout(resolve, 50));
      }
      link.updateWorldMatrix(true, true);
      const extents = obj => {
        const bounds = new THREE.Box3().setFromObject(obj);
        if (bounds.isEmpty()) throw new Error('DAE has no loaded geometry');
        // Undo the viewer's quarter-turn from URDF Z-up to three.js Y-up.
        bounds.applyMatrix4(link.matrixWorld.clone().invert());
        return bounds.getSize(new THREE.Vector3()).toArray();
      };
      return {
        visual: extents(link.children.find(obj => obj.isURDFVisual)),
        collision: extents(source),
      };
    })()
    """)


def test_generated_dae_keeps_z_long_in_the_link_frame(load_viewer):
    extents = load_viewer("dae_box", _write_package, _read_extents)
    assert extents["visual"] == pytest.approx(EXTENTS)
    assert extents["collision"] == pytest.approx(EXTENTS)
