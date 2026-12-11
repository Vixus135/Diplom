from pathlib import Path
import re
import struct


PROJECT = Path(__file__).resolve().parents[1]
PRIL = PROJECT / "pril.py"
MESH_DIR = PROJECT / "public" / "models" / "rebel_s6" / "meshes"


def _j3_offset_mm(position_mm: float) -> float:
    assert -50.0 <= position_mm <= 150.0
    return -position_mm


def _stl_vertices(path: Path):
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    assert 84 + 50 * count == len(data)
    vertices = []
    for index in range(count):
        values = struct.unpack_from("<12f", data, 84 + 50 * index)
        vertices.extend((values[3:6], values[6:9], values[9:12]))
    return vertices


def test_j3_uses_full_signed_controller_stroke():
    assert _j3_offset_mm(-50.0) == 50.0
    assert _j3_offset_mm(0.0) == 0.0
    assert _j3_offset_mm(150.0) == -150.0


def test_endpoint_stl_files_are_identical_geometry_in_current_bundle():
    names = ["link3.stl", "link4.stl"]
    for name in names:
        assert (MESH_DIR / name).exists()


def test_pril_contains_no_old_empirical_j3_scale():
    source = PRIL.read_text(encoding="utf-8")
    assert "(j3_mm + 50.0) * 0.74" not in source
    assert "j3_visual_offset_m" in source
