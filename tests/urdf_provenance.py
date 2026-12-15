"""Comparison helpers for URDFs captured before link keys."""
import re


def without_link_key_stamps(urdf):
    """Compare pre-v0.5.15 bytes independently of the new link provenance key."""
    urdf = re.sub(rb'(?m)^ *<!-- sw2robot key="[^"\r\n]*" -->\r?\n', b"", urdf)
    return re.sub(rb'(<!-- sw2robot) key="[^"\r\n]*" ', rb'\1 ', urdf)
