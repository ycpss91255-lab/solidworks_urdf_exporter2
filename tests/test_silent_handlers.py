"""No broad ``except`` hides a failure without saying why.

A handler that catches ``Exception`` (or everything) and then neither raises,
nor calls a reporting function (a logger's, or one that answers it), nor
hands the exception on as a result (returns it, or puts it in an answer or a
list of shown errors) turns a broken file or a bug into "there is none".
Only mentioning the exception (``_ = e``) is not reporting it, and ``print``
counts only in the files that talk to a live SolidWorks (PRINT_REPORTS).  The scan below finds every such handler in ``sw2robot/``;
each one left must be on the allow-list with the reason it may stay silent,
and an entry that no longer matches fails too, so the list only shrinks.
"""
import ast
import collections
import pathlib

PKG = pathlib.Path(__file__).resolve().parents[1] / "sw2robot"

# (file, function): (handlers there, why they may stay silent)
ALLOWED = {
    ("editor/core.py", "sw_session_status"): (1, 'attaching to SolidWorks is a status hint; failing means not attachable'),
    ("editor/webserver.py", "_make_start_menu_shortcut"): (1, 'the optional shortcut failure is printed to the user'),
    ("editor/webserver.py", "_relocate_to_install_dir"): (1, 'relocation reports the error and returns False'),
    ("editor/webserver.py", "_run_extract"): (1, 'cleanup after a cancelled extraction'),
    ("editor/webserver.py", "_run_extract.heartbeat"): (1, 'process count is optional and the heartbeat reports it as unavailable'),
    ("exporter/collision_fit.py", "fit_package_collisions"): (1, 'the per-link failure is returned in failed[name]'),
    ("exporter/inertia.py", "_declared_units"): (1, 'falls back to a loader that reports the bad mesh'),
    ("exporter/inertia.py", "_merged_solid_props"): (1, 'falls back to a loader that reports the bad mesh'),
    ("exporter/limb_mirror.py", "mirror_mesh_file"): (1, 'an open mesh has no volume to orient; nothing to fix'),
    ("exporter/ros_export.py", "build_ros_description._report"): (1, 'a progress callback must not stop an export'),
    ("exporter/ros_export.py", "build_ros_description._warm_coacd"): (1, 'cache warm-up only, the actual collision build reports errors'),
    ("exporter/ros_export.py", "build_ros_description._warm_prim"): (1, 'cache warm-up only, the actual expansion reports errors'),
    ("exporter/sw2urdf_import/bridge.py", "_orient_axis_to_payload"): (1, 'the following branch warns about the missing axis and canonical fallback'),
    ("exporter/swinstance.py", "stop_solidworks"): (1, 'cleanup when stopping; it tells the failure through progress()'),
}

_BROAD = {"Exception", "BaseException"}
# a call to one of these reports the failure: the logging methods, and the
# few functions that hand it to the user (an answer, a status, a finding)
_REPORTS = {"debug", "info", "warning", "error", "exception", "critical",
            "_send_failure", "_send_json", "_status_error", "_warn", "note",
            "record"}
# a list, key, keyword or name with one of these words holds failures that
# are shown (an answer's "error", a job's status, a finding's note)
_SHOWN = ("err", "finding", "problem", "warn", "issue", "note")
# these files talk to a live SolidWorks and still report with print: another
# change is in progress there, and they are not touched until it lands
PRINT_REPORTS = {
    "exporter/mesh.py", "exporter/mirror.py", "exporter/swcom.py",
    "exporter/swinstance.py", "exporter/model.py", "exporter/extract.py",
    "exporter/modelparts/com_document.py", "exporter/modelparts/com_parts.py",
}


def _is_broad(handler):
    t = handler.type
    if t is None:
        return True
    for n in (t.elts if isinstance(t, ast.Tuple) else [t]):
        name = n.id if isinstance(n, ast.Name) else getattr(n, "attr", None)
        if name in _BROAD:
            return True
    return False


def _name(node):
    """The last name of ``node`` (``a.b.c`` -> ``c``), "" for none."""
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        return node.attr
    if isinstance(node, ast.Subscript):
        key = node.slice
        if isinstance(key, ast.Constant) and isinstance(key.value, str):
            return key.value
        return _name(node.value)
    return ""


def _shown(node):
    return any(w in _name(node).lower() for w in _SHOWN)


def _mentions(node, var):
    return var is not None and node is not None and any(
        isinstance(n, ast.Name) and n.id == var for n in ast.walk(node))


def _reports(node, var, rel):
    """Whether ``node`` of a handler binding ``var`` reports the failure:
    raises, calls a reporting function, or hands the exception on as a
    result (returns it, or adds it to a list or key of shown failures)."""
    if isinstance(node, ast.Raise):
        return True
    if isinstance(node, ast.Call):
        name = _name(node.func)
        if name in _REPORTS or (name == "print" and rel in PRINT_REPORTS):
            return True
        if any(k.arg and _shown(ast.Name(k.arg)) and _mentions(k.value, var)
               for k in node.keywords):
            return True
        if name in ("append", "extend", "add", "insert") \
                and isinstance(node.func, ast.Attribute) \
                and _shown(node.func.value) \
                and any(_mentions(a, var) for a in node.args):
            return True
    if isinstance(node, (ast.Return, ast.Yield)):
        return _mentions(node.value, var)
    if isinstance(node, (ast.Assign, ast.AugAssign)):
        targets = node.targets if isinstance(node, ast.Assign) \
            else [node.target]
        pairs = [(t, node.value) for t in targets]
        pairs += [p for t in targets
                  if isinstance(t, ast.Tuple) and isinstance(node.value, ast.Tuple)
                  for p in zip(t.elts, node.value.elts)]
        return any(_mentions(v, var) and _shown(t) for t, v in pairs)
    if isinstance(node, ast.Dict):
        return any(_mentions(v, var) and isinstance(k, ast.Constant)
                   and _shown(ast.Subscript(value=ast.Name("_"), slice=k))
                   for k, v in zip(node.keys, node.values))
    return False


def _is_silent(handler, rel=""):
    """Whether a broad ``handler`` of the file ``rel`` reports nothing (the
    one place that decides it, see :func:`_reports`)."""
    return not any(
        _reports(node, handler.name, rel)
        for node in ast.walk(ast.Module(body=handler.body, type_ignores=[])))


def _walk(node, qual, rel, out):
    for child in ast.iter_child_nodes(node):
        if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef,
                              ast.ClassDef)):
            _walk(child, f"{qual}.{child.name}" if qual else child.name,
                  rel, out)
            continue
        if (isinstance(child, ast.ExceptHandler) and _is_broad(child)
                and _is_silent(child, rel)):
            out.append((rel, qual or "<module>"))
        _walk(child, qual, rel, out)


def silent_handlers():
    """``[(file, function)]`` of every silent broad handler, one per handler."""
    out = []
    for path in sorted(PKG.rglob("*.py")):
        rel = path.relative_to(PKG).as_posix()
        _walk(ast.parse(path.read_text(encoding="utf-8")), "", rel, out)
    return out


def test_every_silent_broad_handler_is_allowed():
    found = collections.Counter(silent_handlers())
    allowed = {k: n for k, (n, _why) in ALLOWED.items()}
    new = {k: n for k, n in found.items() if n > allowed.get(k, 0)}
    assert new == {}, (
        "a broad except that neither raises, nor reports, nor hands the "
        "exception on: catch the exception you expect, report the failure, or say "
        "why it may stay silent and add it to ALLOWED")


def test_no_allowed_entry_is_stale():
    found = collections.Counter(silent_handlers())
    stale = {k: (n, found.get(k, 0)) for k, (n, _why) in ALLOWED.items()
             if found.get(k, 0) < n}
    assert stale == {}, "drop or lower these ALLOWED entries"


def _scan(source, rel="x.py"):
    out = []
    _walk(ast.parse(source), "", rel, out)
    return [q for _r, q in out]


def _handler(name, body):
    return (f"def {name}():\n    try:\n        g()\n"
            f"    except Exception as e:\n        {body}\n")


def test_the_scan_sees_a_silent_handler():
    tree = ast.parse("def f():\n    try:\n        g()\n"
                     "    except Exception:\n        return None\n"
                     "def h():\n    try:\n        g()\n"
                     "    except Exception as e:\n        log.warning(e)\n"
                     "def k():\n    try:\n        g()\n"
                     "    except OSError:\n        return None\n")
    out = []
    _walk(tree, "", "x.py", out)
    assert out == [("x.py", "f")]


def test_mentioning_the_exception_is_not_reporting_it():
    silent = {"underscore": "_ = e", "str": "str(e)", "call": "g(e)",
              "kept": "last = e", "printed": "print(e)"}
    src = "".join(_handler(n, b) for n, b in silent.items())
    assert _scan(src) == list(silent)


def test_a_handler_that_hands_the_failure_on_reports_it():
    reporting = {"raised": "raise", "logged": "logger.error(e)",
                 "returned": "return e", "listed": "errors.append(str(e))",
                 "answered": "self._send_json({'error': str(e)}, 400)",
                 "status": "job.update(error=repr(e))",
                 "keyed": "out['error'] = str(e)"}
    src = "".join(_handler(n, b) for n, b in reporting.items())
    assert _scan(src) == []


def test_print_reports_only_in_the_files_that_talk_to_solidworks():
    src = _handler("p", "print(e)")
    assert _scan(src, "editor/core.py") == ["p"]
    assert _scan(src, sorted(PRINT_REPORTS)[0]) == []
