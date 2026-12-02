"""The display-language control is one drop-down, not a row of buttons.

A button per language grows the panel header with every added language, so
``#langbar`` is a single ``<select>`` whose options ``i18n.js`` builds from
``LANGS``.  Picking an option fires ``change`` -> ``setLang``; ``setLang``
writes the code back to the select so ``?lang=``, the saved choice and
programmatic calls all show the right option.  These checks read the web
files as text, so they run without node or a browser.
"""
import re
from html.parser import HTMLParser
from pathlib import Path

WEB = Path(__file__).resolve().parents[1] / "sw2robot" / "editor" / "web"


def _read(name):
    return (WEB / name).read_text(encoding="utf-8")


class _LangbarTag(HTMLParser):
    def __init__(self):
        super().__init__()
        self.tag = None
        self.attrs = {}

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if self.tag is None and attrs.get("id") == "langbar":
            self.tag = tag
            self.attrs = attrs


def _langbar_block(src):
    """The statement in i18n.js that fills #langbar from LANGS."""
    start = src.find("getElementById('langbar')")
    assert start >= 0, "i18n.js no longer fills #langbar"
    end = src.find("}));", start)
    assert end >= 0, "could not find the end of the #langbar fill"
    return src[start:end + 4]


def _set_lang_body(src):
    start = src.find("function setLang(")
    assert start >= 0, "i18n.js has no setLang"
    end = src.find("\n  }\n", start)
    assert end >= 0, "could not find the end of setLang"
    return src[start:end]


def test_langbar_is_single_select():
    parser = _LangbarTag()
    parser.feed(_read("index.html"))
    assert parser.tag is not None, "index.html has no #langbar"
    assert parser.tag == "select", (
        f"#langbar is a <{parser.tag}>, expected a single <select>")
    assert parser.attrs.get("data-i18n-title") == "lang.title"


def test_options_generated_from_langs():
    block = _langbar_block(_read("i18n.js"))
    assert "LANGS.map" in block, "the #langbar options are not built from LANGS"
    assert "createElement('button')" not in block, (
        "#langbar is still filled with one button per language")
    assert "createElement('option')" in block, (
        "#langbar is not filled with <option> elements")
    assert "l.code" in block and "l.label" in block, (
        "options must take value from l.code and text from l.label")
    assert "selected" in block and "window.__lang" in block, (
        "the option for window.__lang must be marked selected")


def test_no_button_wiring_left():
    for name in ("i18n.js", "boot.js", "diagnostics.js"):
        assert "#langbar button" not in _read(name), (
            f"{name} still wires '#langbar button'")
    assert not re.search(r"#langbar\s+button", _read("style.css")), (
        "style.css still has a '#langbar button' rule")


def _langbar_refs(src):
    """``document.getElementById('langbar')`` plus any name bound to it."""
    names = [re.escape("getElementById('langbar')")]
    names += [re.escape(n) for n in re.findall(
        r"(?:const|let|var)\s+(\w+)\s*=\s*document\.getElementById\('langbar'\)",
        src)]
    return "(?:" + "|".join(names) + ")"


def test_change_event_calls_setLang():
    diag = _read("diagnostics.js")
    m = re.search(
        _langbar_refs(diag) + r"\??\.addEventListener\(\s*'change'"
        r"(?P<body>.{0,200}?)\)\s*;", diag, re.S)
    assert m, "diagnostics.js adds no 'change' listener to #langbar"
    assert re.search(r"setLang\(\s*[\w.]+\.value\s*\)", m.group("body")), (
        "the #langbar change listener does not call setLang(<select>.value)")
    i18n = _read("i18n.js")
    body = _set_lang_body(i18n)
    assert re.search(
        _langbar_refs(i18n) + r"\s*\.value\s*=\s*lang\b", body), (
        "setLang does not set #langbar.value = lang")
