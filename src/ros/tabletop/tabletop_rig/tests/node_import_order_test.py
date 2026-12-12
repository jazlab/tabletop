"""Check the node package exports without relying on earlier test imports."""

import subprocess
import sys
from textwrap import dedent

import pytest


@pytest.mark.parametrize(
    "imports",
    [
        pytest.param(
            """
            import sys
            from tabletop_rig.interfaces.base import BaseInterface
            assert 'tabletop_rig.nodes.commander' not in sys.modules
            from tabletop_rig.nodes import Commander
            """,
            id="interface-first",
        ),
        pytest.param(
            """
            from tabletop_rig.nodes import Commander
            from tabletop_rig.interfaces.base import BaseInterface
            """,
            id="commander-first",
        ),
    ],
)
def test_commander_import_is_order_independent(imports):
    code = dedent(imports) + dedent(
        """
        from tabletop_rig.nodes.commander import Commander as DirectCommander
        assert BaseInterface.__name__ == 'BaseInterface'
        assert Commander is DirectCommander
        """
    )
    result = subprocess.run(
        [sys.executable, "-c", code],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
