"""The collision-preview overlay in the web editor (issue #9).

The overlay GLBs load asynchronously and are parented to the robot's link
objects.  Three things go wrong today:

* the GLTFLoader success callback adds the group to the link but never asks the
  on-demand renderer for a frame, so the overlay stays invisible until the user
  happens to orbit the camera;
* a robot reload (joint edit rebuild, "merge fixed" view) builds new link
  objects, so the groups stay attached to the dead robot -- and because
  collPreviewGroups still holds them, collPreviewLoadLink refuses to load them
  again;
* clearing the viewer leaves the groups (and their GPU buffers) behind.

Node is not installed in every environment, so these are structural checks over
the JS source; the runtime behaviour is covered by tests/e2e when node and a
browser are available.
"""
import re
from pathlib import Path

WEB = Path("sw2robot/editor/web")


def _src(name):
    return (WEB / name).read_text(encoding="utf-8")


def _block_from(src, start):
    """Return the text of the brace-balanced block whose `{` is the first one
    at or after `start` (strings/comments are not special-cased; the editor's
    JS keeps braces balanced inside them)."""
    i = src.index("{", start)
    depth = 0
    for j in range(i, len(src)):
        c = src[j]
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                return src[i:j + 1]
    raise AssertionError(f"unbalanced braces after offset {start}")


def _function_body(src, name):
    """Body (including braces) of `function name(...) {...}`, exported or not."""
    m = re.search(r"(?:export\s+)?(?:async\s+)?function\s+" + re.escape(name) + r"\s*\(",
                  src)
    assert m, f"function {name} not found"
    # skip the parameter list so a default-object param cannot fool the match
    close = src.index(")", m.end())
    return _block_from(src, close)


def _squash(s):
    """Drop line comments and all whitespace, so assertions only see code."""
    s = re.sub(r"(?m)//[^\n]*$", "", s)
    s = re.sub(r"/\*.*?\*/", "", s, flags=re.S)
    return re.sub(r"\s+", "", s)


def test_overlay_load_callback_redraws():
    """Adding a freshly loaded collision group to its link must trigger a frame:
    the viewer renders on demand, so without a redraw the overlay stays unseen."""
    body = _function_body(_src("coacd-preview.js"), "collPreviewLoadLink")
    m = re.search(r"GLTFLoader\(\)\s*\.load\(", body)
    assert m, "collPreviewLoadLink no longer uses GLTFLoader().load"
    # the success callback is the first arrow function body after .load(
    cb = _block_from(body, body.index("=>", m.end()))
    flat = _squash(cb)
    add = flat.find("attachPreview(link,grp)")
    assert add >= 0, "load callback does not attach the group to the link"
    redraw = flat.find("viewer.redraw()", add)
    assert redraw > add, (
        "load callback attaches the collision group but never calls "
        "viewer.redraw(), so the on-demand renderer does not show it")


def test_overlay_reattached_on_robot_reload():
    """A robot reload replaces every link object; the overlay groups must be
    moved onto the new links (or dropped when the link is gone) and a frame
    requested, and load.js must do that once the new robot's geometry is in."""
    src = _src("coacd-preview.js")
    assert re.search(r"export\s+function\s+collPreviewReattach\s*\(", src), (
        "coacd-preview.js has no exported collPreviewReattach(): overlay groups "
        "stay parented to the previous robot's links after a reload")
    flat = _squash(_function_body(src, "collPreviewReattach"))
    assert "collPreviewGroups" in flat and re.search(
        r"for\(const\[\w+,\w+\]ofObject\.entries\(collPreviewGroups\)\)", flat), (
        "collPreviewReattach does not loop over collPreviewGroups")
    assert "attachPreview(link,grp)" in flat
    attach = _squash(_function_body(src, "attachPreview"))
    assert "collisionKey(target.urdfNode)===previewKeys.get(link)" in attach
    assert "viewer.robot?.links" in attach, (
        "collPreviewReattach does not look links up on the new robot")
    assert "target.add(grp)" in attach, "collPreviewReattach does not re-parent the groups"
    assert "deletecollPreviewGroups[" in attach, (
        "collPreviewReattach does not drop groups whose link disappeared")
    assert flat.endswith("viewer.redraw();}"), (
        "collPreviewReattach does not end with viewer.redraw()")

    load = _src("load.js")
    imp = re.search(r"import\s*\{([^}]*)\}\s*from\s*'\./coacd-preview\.js'", load)
    assert imp and "collPreviewReattach" in imp.group(1), (
        "load.js does not import collPreviewReattach from './coacd-preview.js'")
    ev = load.index("viewer.addEventListener('geometry-loaded'")
    raf = _block_from(load, load.index("requestAnimationFrame(", ev))
    flat_raf = _squash(raf)
    guard = flat_raf.find("viewer.robot!==loaded")
    assert guard >= 0, "geometry-loaded frame lost its stale-robot guard"
    assert flat_raf.find("setUpLoadedRobot(restore)") > guard
    setup = _squash(_function_body(load, "setUpLoadedRobot"))
    assert "collPreviewReattach()" in setup
    assert _squash(load).count("collPreviewReattach()") == 1


def test_overlay_cleared_with_viewer():
    """Clearing the viewer must also drop the collision overlay groups."""
    body = _squash(_function_body(_src("load.js"), "clearViewer"))
    assert "collPreviewClearOverlay()" in body, (
        "clearViewer() does not call collPreviewClearOverlay(): the overlay "
        "groups and their GPU buffers outlive the cleared robot")
