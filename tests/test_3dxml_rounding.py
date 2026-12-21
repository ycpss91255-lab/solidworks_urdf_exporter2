"""Exact colour readback through the 3DXML loader (#398)."""
import xml.etree.ElementTree as ET
import zipfile

import pytest

from sw2robot.exporter.ros_export import _load_mesh_metres


def _part(path, channels=None, diffuse=None):
    colour = '' if channels is None else (
        f'<SurfaceAttributes><Color type="RGBAColorType" {channels}/></SurfaceAttributes>')
    with zipfile.ZipFile(path, "w") as z:
        z.writestr("Manifest.xml", "<Manifest><Root>P.3dxml</Root></Manifest>")
        z.writestr("P.3dxml", """<Model><ProductStructure root="1">
            <Reference3D id="1" name="part"/>
            <ReferenceRep id="2" format="TESSELLATED" associatedFile="urn:3DXML:T.3DRep"/>
            <InstanceRep id="9"><IsAggregatedBy>1</IsAggregatedBy>
            <IsInstanceOf>2</IsInstanceOf></InstanceRep></ProductStructure></Model>""")
        z.writestr("T.3DRep", f"""<Root><Rep>
            <Faces><Face triangles="0 1 2">{colour}</Face></Faces>
            <VertexBuffer><Positions>0 0 0,1 0 0,0 1 0</Positions>
            <Normals>0 0 1,0 0 1,0 0 1</Normals></VertexBuffer>
            <SurfaceAttributes><MaterialApplication>
            <MaterialId id="urn:3DXML:CATMaterialRef.3dxml#3"/>
            </MaterialApplication></SurfaceAttributes></Rep></Root>""")
        if diffuse is not None:
            z.writestr("CATMaterialRef.3dxml", """<Model>
                <MaterialDomain id="4" associatedFile="urn:3DXML:M.3DRep"/>
                <MaterialDomainInstance><IsInstanceOf>4</IsInstanceOf>
                <IsAggregatedBy>3</IsAggregatedBy></MaterialDomainInstance></Model>""")
            z.writestr("M.3DRep", f"""<Osm><Feature Alias="RenderingFeature">
                <Attr Name="DiffuseColor" Value="{diffuse}"/></Feature></Osm>""")


@pytest.mark.parametrize("channels, diffuse, expected", [
    pytest.param('red="0" green="0.3098039" blue="0.9882354"', None,
                 [0, 79, 252, 255], id="positive-398"),
    pytest.param(f'red="{78.49999/255}" green="{78.50001/255}" blue="1" alpha="0.5"',
                 None, [78, 79, 255, 128], id="positive-half"),
    pytest.param('red="0" green="1" blue="0" alpha="0"', "[1,0,1]",
                 [0, 255, 0, 0], id="negative-face-overrides-material"),
    pytest.param(None, "[0,0.3098039,0.9882354]", [0, 79, 252, 255], id="positive-material"),
    pytest.param(None, None, [128, 128, 128, 255], id="negative-no-colour"),
    pytest.param('red="-1" green="1.1" blue="0.5" alpha="-0.1"', None,
                 [0, 255, 128, 0], id="abnormal-clamp"),
    pytest.param('red="bad" green="NaN" blue="inf"', None,
                 [255, 255, 255, 255], id="abnormal-channels"),
    pytest.param(None, "bad", [128, 128, 128, 255], id="abnormal-material"),
    pytest.param(None, "[1,null,0]", [128, 128, 128, 255], id="abnormal-null"),
    pytest.param('green="0.5"', None, [255, 128, 255, 255], id="abnormal-missing"),
    pytest.param('red="0.3" green="0.7" blue="0.5"', None,
                 [76, 178, 128, 255], id="positive-even-ties"),
])
def test_3dxml_rounding(tmp_path, channels, diffuse, expected):
    src = tmp_path / "part.3dxml"
    _part(src, channels, diffuse)
    original = src.read_bytes()
    assert _load_mesh_metres(str(src)).visual.face_colors.tolist() == [expected]
    assert src.read_bytes() == original


def test_exported_materials(tmp_path):
    from sw2robot.exporter import ros_export as ros

    src = str(tmp_path / "part.3dxml")
    _part(src, 'red="0" green="0.3098039" blue="0.9882354"')
    obj, mtl = ros._mesh_to_obj_files(src)
    assert b"usemtl mesh_004FFC" in obj
    assert b"newmtl mesh_004FFC" in mtl
    assert b"Kd 0 0.309804 0.988235" in mtl
    dae = ET.fromstring(ros._mesh_to_dae_bytes(src))
    rgb = dae.find(".//{*}diffuse/{*}color").text.split()
    assert [round(float(c) * 255) for c in rgb[:3]] == [0, 79, 252]
    glb = tmp_path / "part.glb"
    glb.write_bytes(ros._mesh_to_glb_bytes(src))
    assert _load_mesh_metres(str(glb)).visual.face_colors.tolist() == [[0, 79, 252, 255]]


def test_composed_cache_requires_rounded_colours(tmp_path):
    from sw2robot.exporter import mesh

    path = tmp_path / "part.glb"
    (tmp_path / mesh._CACHE_MANIFEST).write_text(
        '{"part.glb":{"config":"A"}}', encoding="utf-8")
    assert not mesh._cache_holds_config(tmp_path, path, "A")
    mesh._manifest_record(tmp_path, path, "part", "A")
    assert mesh._cache_holds_config(tmp_path, path, "A")


def test_pre_rounding_export_cache_is_ignored(tmp_path, monkeypatch):
    from sw2robot.exporter import ros_export as ros

    src = str(tmp_path / "part.3dxml")
    _part(src, 'red="0" green="0.3098039" blue="0.9882354"')

    def convert():
        return ros._MeshCache(str(tmp_path)).convert(src, "obj", None, None, stem="part")

    with monkeypatch.context() as old:
        old.setattr(ros, "_MESH_CACHE_VERSION", 7)
        old.setitem(ros._CONVERT, "obj", lambda *a, **kw: (b"old", b"stale"))
        assert convert() == (b"old", b"stale")
    assert b"part_004FFC" in convert()[1]
