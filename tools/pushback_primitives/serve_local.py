"""Run the sw2robot editor bound to 127.0.0.1 only (it binds "" by default)."""
import runpy
import socketserver
import sys

_Orig = socketserver.ThreadingTCPServer


class _Local(_Orig):
    def __init__(self, addr, *a, **kw):
        super().__init__(("127.0.0.1", addr[1]), *a, **kw)


socketserver.ThreadingTCPServer = _Local
sys.argv = ["sw2robot.editor.webserver"] + sys.argv[1:]
runpy.run_module("sw2robot.editor.webserver", run_name="__main__", alter_sys=True)
