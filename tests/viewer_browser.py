"""Load a synthetic package in Chromium and sample the rendered editor."""
import asyncio
import json
import os
import shutil
import subprocess
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

import pytest


def _chromium():
    cands = [os.environ.get("CHROME_PATH")]
    for name in ("google-chrome", "google-chrome-stable", "chromium",
                 "chromium-browser", "chrome", "msedge"):
        cands.append(shutil.which(name))
    cands += [
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
        "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
    ]
    for c in cands:
        if c and Path(c).is_file():
            return c
    return None


def _free_port():
    import socket
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


class _Cdp:
    def __init__(self, ws):
        self.ws, self.n = ws, 0

    async def call(self, method, **params):
        self.n += 1
        await self.ws.send(json.dumps({"id": self.n, "method": method, "params": params}))
        while True:
            msg = json.loads(await self.ws.recv())
            if msg.get("id") == self.n:
                if "error" in msg:
                    raise RuntimeError(msg["error"])
                return msg["result"]

    async def eval(self, expr):
        r = await self.call("Runtime.evaluate", expression=expr,
                            awaitPromise=True, returnByValue=True)
        if "exceptionDetails" in r:
            raise RuntimeError(r["exceptionDetails"])
        return r["result"].get("value")


STARTUP_S = 60


def _devtools_page(proc, profile, log):
    """Wait for the DevTools target of Chrome's first page.

    Chrome is started with ``--remote-debugging-port=0``: it binds a free port
    itself and writes it to ``DevToolsActivePort`` in its profile, so no port
    is picked here and released before Chrome can take it.

    Parameters
    ----------
    proc : subprocess.Popen
        The Chrome process.
    profile : str
        Its ``--user-data-dir``.
    log : file object
        The file Chrome's stderr goes to.

    Returns
    -------
    dict
        The ``/json`` entry of the page, with its ``webSocketDebuggerUrl``.
    """
    active = Path(profile) / "DevToolsActivePort"
    start = time.monotonic()
    while time.monotonic() - start < STARTUP_S and proc.poll() is None:
        try:
            port = int(active.read_text(encoding="utf-8").split()[0])
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/json", timeout=5) as r:
                return next(t for t in json.load(r) if t["type"] == "page")
        except (OSError, ValueError, IndexError, StopIteration):
            # no port file yet, a half-written one, the endpoint not
            # answering yet, or no page target yet
            time.sleep(0.2)
    log.seek(0)
    stderr = log.read().decode("utf-8", "replace").strip()[-2000:]
    raise AssertionError(
        f"browser did not start: no DevTools page after"
        f" {time.monotonic() - start:.0f} s (limit {STARTUP_S} s,"
        f" exit code {proc.poll()}); its stderr:\n{stderr}")


async def _render(base, browser, read_page):
    import websockets

    profile = tempfile.mkdtemp(prefix="sw2robot-colour-")
    args = [browser, "--headless=new", "--remote-debugging-port=0",
            f"--user-data-dir={profile}", "--remote-allow-origins=*",
            "--no-first-run", "--window-size=1000,700", "--disable-gpu",
            "--enable-unsafe-swiftshader", "--use-gl=angle",
            "--use-angle=swiftshader", "about:blank"]
    if os.name != "nt":
        args[1:1] = ["--no-sandbox", "--disable-setuid-sandbox"]
    log = tempfile.TemporaryFile()
    proc = subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=log)
    try:
        page = _devtools_page(proc, profile, log)
        async with websockets.connect(page["webSocketDebuggerUrl"], max_size=2**26) as ws:
            cdp = _Cdp(ws)
            await cdp.call("Page.enable")
            await cdp.call("Page.navigate", url=base + "/?lang=en")
            fitted = False
            for _ in range(240):
                fitted = await cdp.eval(
                    "[...document.querySelectorAll('#log div')]"
                    ".some(d => d.textContent.includes('camera fitted'))")
                if fitted:
                    break
                await asyncio.sleep(0.5)
            assert fitted, "the viewer never finished loading the package"
            await asyncio.sleep(1.0)
            return await read_page(cdp)
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
        log.close()
        shutil.rmtree(profile, ignore_errors=True)


@pytest.fixture(scope="module", name="load_viewer")
def _load_viewer(tmp_path_factory):
    browser = _chromium()
    if not browser:
        pytest.skip("no Chrome/Chromium/Edge found (set CHROME_PATH)")
    pytest.importorskip("websockets")

    from sw2robot.editor import vendor_fetch, webserver

    missing = vendor_fetch.missing_files()
    assert not missing, (f"vendored web libraries missing ({missing[:3]} ...): "
                         f"{vendor_fetch.FETCH_HINT}")

    def load(name, write_package, read_page):
        pkg = tmp_path_factory.mktemp(name) / name
        write_package(pkg)
        httpd, port = webserver._bind_free_port(webserver._Handler, _free_port())
        httpd.daemon_threads = True
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        base = f"http://127.0.0.1:{port}"
        try:
            with urllib.request.urlopen(f"{base}/api/open?path={pkg}") as r:
                assert json.load(r).get("name") == name
            return asyncio.run(_render(base, browser, read_page))
        finally:
            httpd.shutdown()
            httpd.server_close()
            webserver._um["state"] = None

    return load
