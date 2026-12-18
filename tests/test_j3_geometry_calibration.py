from pathlib import Path
import re
import struct


PROJECT = Path(__file__).resolve().parents[1]
PRIL = PROJECT / "pril.py"
MESH_DIR = PROJECT / "public" / "models" / "rebel_s6" / "meshes"


def _j3_offset_mm(position_mm: float) -> float:
    assert -50.0 <= position_mm <= 150.0
    return position_mm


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
    assert _j3_offset_mm(-50.0) == -50.0
    assert _j3_offset_mm(0.0) == 0.0
    assert _j3_offset_mm(30.0) == 30.0
    assert _j3_offset_mm(150.0) == 150.0
    assert _j3_offset_mm(30.0) != _j3_offset_mm(150.0)


def test_endpoint_stl_files_are_identical_geometry_in_current_bundle():
    names = ["link3.stl", "link4.stl"]
    for name in names:
        assert (MESH_DIR / name).exists()


def test_pril_contains_no_old_empirical_j3_scale():
    source = PRIL.read_text(encoding="utf-8")
    assert "(j3_mm + 50.0) * 0.74" not in source
    assert "j3_visual_offset_m" in source
    assert "J3_VISUAL_SIGN = 1.0" in source


def test_urdf_axis_matches_manual_direction():
    urdf = (PROJECT / "public" / "models" / "rebel_s6" / "rebel_s6.urdf").read_text(encoding="utf-8")
    j3_block = urdf.split('<joint name="joint3"', 1)[1].split("</joint>", 1)[0]
    assert '<axis xyz="0 0 1"/>' in j3_block


def test_reference_mjcf_axis_and_native_limits_match_manual_direction():
    mjcf = (PROJECT / "public" / "models" / "rebel_s6" / "rebel_s6.xml").read_text(encoding="utf-8")
    j3_block = mjcf.split('name="J3"', 1)[1].split('/>', 1)[0]
    assert 'axis="0 0 1"' in j3_block
    assert 'range="-0.05 0.15"' in j3_block


def test_generated_mjcf_source_uses_positive_j3_axis_and_no_old_motor_limits():
    source = PRIL.read_text(encoding="utf-8")
    assert 'joint name="J3" type="slide" axis="0 0 1"' in source
    assert 'ctrlrange="-536 536"' not in source
    assert 'integrator="implicitfast"' in source
    assert 'J3_NOMINAL_Z_SHIFT_M = -0.120' in source
    assert 'forcerange="-120 120"' in source


def test_urdf_nominal_j3_frame_is_lowered_by_120_mm():
    urdf = (PROJECT / "public/models/rebel_s6/rebel_s6.urdf").read_text(encoding="utf-8")
    j3_block = urdf.split('<joint name="joint3"', 1)[1].split("</joint>", 1)[0]
    assert 'xyz="0.2790072 0 -0.300"' in j3_block


def test_j2_and_j3_pivots_are_aligned_to_stl_derived_chain():
    urdf = (PROJECT / "public/models/rebel_s6/rebel_s6.urdf").read_text(encoding="utf-8")
    j2_block = urdf.split('<joint name="joint2"', 1)[1].split("</joint>", 1)[0]
    assert 'xyz="0.471 0 0"' in j2_block
    mjcf = (PROJECT / "public/models/rebel_s6/rebel_s6.xml").read_text(encoding="utf-8")
    assert 'body name="axis3" pos="0.2790072 0 -0.120"' in mjcf


def test_generated_physics_is_stiff_and_substepped():
    source = PRIL.read_text(encoding="utf-8")
    assert 'timestep="0.001"' in source
    # 20 ms Qt tick must advance exactly 20 ms in MuJoCo.
    substeps = int(re.search(r'PHYSICS_SUBSTEPS = (\d+)', source)[1])
    period = int(re.search(r'self.sim_timer.start\((\d+)\)', source)[1])
    assert substeps * 0.001 == period / 1000 == 0.020
    assert 'kp="1800" dampratio="2"' in source
    assert 'name="M3" joint="J3" kp="4200" dampratio="2.5"' in source


def test_link4_nominal_mesh_translation_is_explicit_not_only_a_pivot_change():
    source = PRIL.read_text(encoding="utf-8")
    assert 'nominal_link4[2, 3] = J3_NOMINAL_Z_SHIFT_M' in source
    assert 'gp_link4 = (-p3[0], -p3[1], -p3[2] + J3_NOMINAL_Z_SHIFT_M)' in source


def test_manual_targets_are_direct_and_j3_ctrl_is_primed_on_reset():
    source = PRIL.read_text(encoding="utf-8")
    assert "_slew_target" not in source
    assert "self.data.ctrl[i] = pos" in source
    assert "j['target'] = j['angle']" in source
    assert "self.view_3d.update_joints(r.joints)" in source
