"""Opt-in transcript for the standalone command-line entry points."""

import sys
import traceback
from contextlib import contextmanager, redirect_stderr, redirect_stdout
from contextvars import ContextVar
from io import StringIO
from pathlib import Path

_check_package = ContextVar("export_log_check_package", default=None)


def check_export_log_package(path):
    check = _check_package.get()
    if check is not None:
        check(path)


class _Tee:
    def __init__(self, stream, transcript):
        self._stream = stream
        self._transcript = transcript

    def write(self, text):
        self._transcript.write(text)
        return self._stream.write(text)

    def __getattr__(self, name):
        return getattr(self._stream, name)


def add_export_log_arg(parser):
    parser.add_argument("--export-log", metavar="PATH", type=Path,
                        help="save the export transcript to a new file outside the packages")


def _is_export_package(directory):
    if any((directory / marker).is_file() for marker in (
            "package.xml", ".sw2robot-generated.json", "sw2robot-mesh-layout.json")):
        return True
    if any(model.is_file() for model in (directory / "mjcf").glob("*.xml")):
        return True
    if not (directory / "urdf").is_dir():
        return False
    if (directory / "graph.json").is_file():
        return True
    # Isaac Sim exports have a URDF and README but no ROS manifest.
    readme = directory / "README.md"
    if readme.is_file():
        with readme.open("rb") as stream:
            return b"A URDF for NVIDIA Isaac Sim, written by sw2robot." in stream.read(512)
    return False


@contextmanager
def export_transcript(parser, destination, working_package):
    if destination is None:
        yield
        return
    packages = []
    destination = destination.absolute()

    def validate_destination():
        resolved = destination.resolve()
        if (any(resolved.is_relative_to(path.resolve()) for path in packages)
                or any(_is_export_package(parent) for parent in resolved.parents)):
            raise ValueError("--export-log must be outside the export packages")
        if destination.exists() or destination.is_symlink():
            raise ValueError("--export-log must point to a new file")
        if not destination.parent.is_dir():
            raise ValueError("--export-log parent directory does not exist")

    def check_package(path):
        packages.append(Path(path))
        try:
            validate_destination()
        except ValueError as exc:
            parser.error(str(exc))

    check_package(working_package)
    token = _check_package.set(check_package)
    transcript = StringIO()
    failed = False
    try:
        with redirect_stdout(_Tee(sys.stdout, transcript)), redirect_stderr(
                _Tee(sys.stderr, transcript)):
            yield
    except BaseException as exc:
        failed = True
        if not isinstance(exc, SystemExit):
            traceback.print_exc(file=transcript)
        raise
    finally:
        _check_package.reset(token)
        try:
            validate_destination()
            with destination.open("x", encoding="utf-8", newline="\n") as log:
                log.write(transcript.getvalue())
        except (OSError, ValueError) as exc:
            message = f"Could not write export log: {exc}"
            if not failed:
                parser.exit(1, f"{message}\n")
            print(message, file=sys.stderr)
