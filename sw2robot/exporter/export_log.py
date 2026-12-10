"""Opt-in transcript for the standalone command-line entry points."""

import sys
from contextlib import contextmanager, redirect_stderr, redirect_stdout
from contextvars import ContextVar
from io import StringIO
from pathlib import Path

_packages = ContextVar("export_log_packages", default=None)


def record_export_packages(*paths):
    packages = _packages.get()
    if packages is not None:
        packages.extend(Path(path).resolve() for path in paths if path)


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


@contextmanager
def export_transcript(parser, destination, working_package):
    if destination is None:
        yield
        return
    packages = [Path(working_package).resolve()]
    destination = destination.absolute()

    def validate():
        resolved = destination.resolve()
        if any(resolved.is_relative_to(package) for package in packages):
            parser.error("--export-log must be outside the export packages")
        if destination.exists() or destination.is_symlink():
            parser.error("--export-log must point to a new file")
        if not destination.parent.is_dir():
            parser.error("--export-log parent directory does not exist")

    validate()
    token = _packages.set(packages)
    transcript = StringIO()
    try:
        with redirect_stdout(_Tee(sys.stdout, transcript)), redirect_stderr(
                _Tee(sys.stderr, transcript)):
            yield
    finally:
        _packages.reset(token)
        validate()
        try:
            with destination.open("x", encoding="utf-8", newline="\n") as log:
                log.write(transcript.getvalue())
        except OSError as exc:
            parser.exit(1, f"Could not write export log: {exc}\n")
