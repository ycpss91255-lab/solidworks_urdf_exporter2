"""_bind_free_port walks to the next free port instead of crashing.

A second editor instance used to die with WinError 10048 (address in use) on
the default port; now it just comes up on the next free one."""
import random
import socketserver

import pytest

from sw2robot.editor.webserver import _bind_free_port


class _H(socketserver.BaseRequestHandler):
    pass


# Below every OS's ephemeral range (Linux from 32768, Windows and macOS from
# 49152).  A port the OS picked for bind(("", 0)) is free again once closed,
# and the OS may hand it to the next outgoing connection or bind of another
# test worker before the test binds it, so it is not a port the test holds.
_FIXED_PORTS = range(20000, 32768)


@pytest.fixture
def listening_port():
    # Keep the successful bind. Closing a probe lets another process take
    # the port between the probe and the editor's first listen.
    for p in random.sample(_FIXED_PORTS, 200):
        try:
            httpd, bound = _bind_free_port(_H, p, tries=1)
        except OSError:
            continue
        with httpd:
            assert bound == httpd.server_address[1] == p
            yield p
        return
    raise OSError("no free port below the ephemeral range")


def test_uses_requested_port_when_free(monkeypatch):
    # Give the default search a successful first attempt at a known port.
    from sw2robot.editor import webserver

    calls = []

    def listen(handler, host, port):
        calls.append(port)
        return None, port

    monkeypatch.setattr(webserver, "_listen", listen)
    assert _bind_free_port(_H, 23955)[1] == 23955
    assert calls == [23955]


def test_advances_past_a_busy_port(listening_port):
    httpd, bound = _bind_free_port(_H, listening_port)
    with httpd:
        assert bound == httpd.server_address[1] > listening_port


def test_raises_when_no_free_port_in_range(listening_port):
    with pytest.raises(OSError):
        _bind_free_port(_H, listening_port, tries=1)
