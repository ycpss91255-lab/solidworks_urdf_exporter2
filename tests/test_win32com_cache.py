"""Windows pytest processes need independent pywin32 generation caches."""

import sys
import tempfile
from pathlib import Path

import pytest


@pytest.mark.skipif(sys.platform != "win32", reason="Windows COM cache")
def test_pytest_uses_a_private_com_cache():
    gencache = pytest.importorskip("win32com.client.gencache")
    import win32com

    cache_dir = Path(gencache.GetGeneratePath())
    assert cache_dir.parent == Path(tempfile.gettempdir())
    assert cache_dir.name.startswith("sw2robot-pytest-gen-py-")
    assert list(win32com.gen_py.__path__) == [str(cache_dir)]
    assert (cache_dir / "dicts.dat").is_file()
