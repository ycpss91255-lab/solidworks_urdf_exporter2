"""Structural guards for the display-language selector.

These static checks read the web files as text. Browser behavior is covered
by tests/e2e/run.mjs.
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
    opening = src.find("{", start)
    assert opening >= 0, "could not find the start of the setLang body"
    depth = 1
    for pos in range(opening + 1, len(src)):
        if src[pos] == "{":
            depth += 1
        elif src[pos] == "}":
            depth -= 1
            if depth == 0:
                return src[opening + 1:pos]
    raise AssertionError("could not find the end of setLang")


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
    assert re.search(r"\.selected\s*=\s*l\.code\s*===\s*window\.__lang\b", block), (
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
