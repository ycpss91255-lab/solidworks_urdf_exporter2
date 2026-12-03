import os

import pytest

from sw2robot.editor.autoinit import is_fcl_available

FCL_REQUIRED = "fcl" in os.environ.get("SW2ROBOT_REQUIRE_EXTRAS", "").split(",")

requires_fcl = pytest.mark.skipif(
    not FCL_REQUIRED and not is_fcl_available(),
    reason="needs the optional python-fcl package (pip install python-fcl, "
    'or the [ui] extra: pip install -e ".[ui,test]")',
)
