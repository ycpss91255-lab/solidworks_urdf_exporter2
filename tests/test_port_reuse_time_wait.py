"""Closing the editor leaves its port free for the next one at once.

The page holds keep-alive connections; the server closes them on exit, and
the system keeps each closed connection in TIME_WAIT for 30-60 s.  The next
editor on that port must still bind it -- while a port another socket really
listens on is still refused when named and skipped when not.
"""

import os
import socket

import pytest

from sw2robot.editor import webserver


def _server_with_time_wait_connections(n=6):
    """Bind an editor server, accept ``n`` connections and close them from
    the server side first (as the editor does on exit), then close the
    server.  Returns the port, now with connections in TIME_WAIT."""
    httpd, port = webserver._bind_free_port(webserver._Handler, 0)
    port = httpd.server_address[1]
    clients = []
    try:
        for _ in range(n):
            c = socket.create_connection(("127.0.0.1", port))
            clients.append(c)
            conn, _addr = httpd.socket.accept()
            conn.close()            # server closes first -> its TIME_WAIT
        for c in clients:
            c.recv(1)               # see the FIN, so the close completes
    finally:
        httpd.server_close()
        for c in clients:
            c.close()
    return port


@pytest.mark.skipif(os.name == "nt",
                    reason="SO_REUSEADDR stays off on Windows; it binds a "
                           "port in TIME_WAIT without it")
def test_named_port_is_bound_again_right_after_close():
    port = _server_with_time_wait_connections()
    httpd, bound = webserver._bind(webserver._Handler, port, explicit=True,
                                   reclaim_port=False)
    httpd.server_close()
    assert bound == port


@pytest.mark.skipif(os.name == "nt", reason="see above")
def test_unnamed_port_does_not_drift_after_close():
    port = _server_with_time_wait_connections()
    httpd, bound = webserver._bind(webserver._Handler, port, explicit=False,
                                   reclaim_port=False)
    httpd.server_close()
    assert bound == port


# The default editor owns only its IPv4 loopback endpoint (#430).
def _listener(reuse):
    s = socket.socket()
    if reuse:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("127.0.0.1", 0))
    s.listen(1)
    return s, s.getsockname()[1]


_reuse = pytest.mark.parametrize("reuse", [False, True],
                                 ids=["plain", "SO_REUSEADDR"])


@_reuse
def test_live_listener_still_refused_when_named(reuse):
    held, port = _listener(reuse)
    try:
        with pytest.raises(webserver.PortInUse):
            httpd, _ = webserver._bind(webserver._Handler, port,
                                       explicit=True, reclaim_port=False)
            httpd.server_close()
    finally:
        held.close()


@_reuse
def test_live_listener_still_skipped_when_unnamed(reuse):
    held, port = _listener(reuse)
    try:
        httpd, bound = webserver._bind(webserver._Handler, port,
                                       explicit=False, reclaim_port=False)
        httpd.server_close()
    finally:
        held.close()
    assert bound != port


def test_default_server_binds_only_ipv4_loopback():
    with webserver._bind_free_port(webserver._Handler, 0)[0] as server:
        assert server.socket.getsockname()[0] == "127.0.0.1"
        assert server.server_address[0] == "127.0.0.1"


def test_explicit_zero_is_not_a_named_port():
    with pytest.raises(ValueError, match="between 1 and 65535"):
        webserver._bind(webserver._Handler, 0, explicit=True, reclaim_port=False)
