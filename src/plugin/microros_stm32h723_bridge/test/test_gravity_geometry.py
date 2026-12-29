"""Recompute the full swept finger boxes and mesh identities in CI."""
from pathlib import Path
import subprocess
import sys


def test_gravity_table_export_matches_all_stock_collision_meshes():
    package = Path(__file__).resolve().parents[1]
    generated = subprocess.check_output(
        [sys.executable, package / 'scripts/export_gravity_table.py'], text=True)
    checked_in = package / 'include' / package.name / 'gravity_table_geometry.hpp'
    assert generated == checked_in.read_text()
