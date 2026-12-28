"""Safe local mesh-resource resolution for URDF collision geometry."""
import math
import struct

import pytest

from rg_robot.kinematics import (
    Kinematics,
    UrdfError,
    build_chain,
    inspect_scene_clearance,
    parse_urdf,
)


def _mesh_urdf(filename: str) -> str:
    return f"""<robot name="mesh-arm">
  <link name="base">
    <collision name="base-sphere"><geometry><sphere radius="0.01"/></geometry></collision>
  </link>
  <link name="tool">
    <collision name="tool-mesh">
      <origin xyz="0.1 0 0" rpy="0 0 1.5707963267948966"/>
      <geometry><mesh filename="{filename}" scale="2 1 1"/></geometry>
    </collision>
  </link>
  <joint name="fixed-tool" type="fixed">
    <parent link="base"/><child link="tool"/>
  </joint>
</robot>"""


def _obj_triangle() -> str:
    return """# local collision mesh
v 1 0 0
v 2 0 0
v 1 2 0
f 1 2 3
"""


def test_relative_obj_mesh_is_resolved_from_urdf_directory_and_scaled(tmp_path):
    mesh_dir = tmp_path / "meshes"
    mesh_dir.mkdir()
    (mesh_dir / "tool.obj").write_text(_obj_triangle(), encoding="utf-8")
    urdf_path = tmp_path / "arm.urdf"
    urdf_path.write_text(_mesh_urdf("meshes/tool.obj"), encoding="utf-8")

    chain = build_chain(parse_urdf(urdf_path), "base", "tool")
    mesh = chain.link_collisions["tool"][0]

    assert mesh.mesh_filename == "meshes/tool.obj"
    assert mesh.bounding_center == pytest.approx((3.0, 1.0, 0.0))
    assert mesh.bounding_radius == pytest.approx(math.sqrt(2.0))

    # The collision origin rotates the mesh's off-centre proxy by 90 degrees.
    result = inspect_scene_clearance(
        Kinematics(chain),
        [],
        [("fixture", (-0.9, 3.0, 0.0), 0.0)],
        margin_m=0.0,
    )
    assert result.model_complete
    mesh_hits = [pair for pair in result.collisions if pair.geometry_name == "tool-mesh"]
    assert len(mesh_hits) == 1
    assert mesh_hits[0].separation_m == pytest.approx(0.0)
    assert mesh_hits[0].required_separation_m == pytest.approx(math.sqrt(2.0))


def test_package_uri_requires_explicit_package_allowlist(tmp_path):
    package_root = tmp_path / "arm_description"
    mesh_dir = package_root / "meshes"
    mesh_dir.mkdir(parents=True)
    (mesh_dir / "tool.obj").write_text(_obj_triangle(), encoding="utf-8")

    chain = build_chain(
        parse_urdf(
            _mesh_urdf("package://arm_description/meshes/tool.obj"),
            package_dirs={"arm_description": package_root},
        ),
        "base",
        "tool",
    )
    mesh = chain.link_collisions["tool"][0]
    assert mesh.bounding_radius == pytest.approx(math.sqrt(2.0))


def test_relative_mesh_for_xml_text_requires_explicit_root(tmp_path):
    mesh_dir = tmp_path / "meshes"
    mesh_dir.mkdir()
    (mesh_dir / "tool.obj").write_text(_obj_triangle(), encoding="utf-8")

    unresolved = build_chain(parse_urdf(_mesh_urdf("meshes/tool.obj")), "base", "tool")
    assert unresolved.link_collisions["tool"][0].bounding_radius is None

    resolved = build_chain(
        parse_urdf(
            _mesh_urdf("meshes/tool.obj"),
            mesh_resource_root=tmp_path,
        ),
        "base",
        "tool",
    )
    assert resolved.link_collisions["tool"][0].bounding_radius == pytest.approx(
        math.sqrt(2.0)
    )


def test_package_uri_path_traversal_is_rejected(tmp_path):
    package_root = tmp_path / "package"
    package_root.mkdir()
    outside = tmp_path / "outside.obj"
    outside.write_text(_obj_triangle(), encoding="utf-8")

    source = _mesh_urdf("package://arm/../outside.obj")
    with pytest.raises(UrdfError, match="escapes its allow-listed roots"):
        parse_urdf(source, package_dirs={"arm": package_root})


def test_symlink_cannot_escape_mesh_resource_root(tmp_path):
    root = tmp_path / "trusted"
    root.mkdir()
    outside = tmp_path / "outside.obj"
    outside.write_text(_obj_triangle(), encoding="utf-8")
    link = root / "escape.obj"
    try:
        link.symlink_to(outside)
    except (OSError, NotImplementedError):
        pytest.skip("symlinks are not available on this platform")

    with pytest.raises(UrdfError, match="escapes its allow-listed roots"):
        parse_urdf(_mesh_urdf("escape.obj"), mesh_resource_root=root)


def test_absolute_mesh_path_is_rejected_outside_the_allowlisted_root(tmp_path):
    trusted_root = tmp_path / "trusted"
    trusted_root.mkdir()
    outside = tmp_path / "outside.obj"
    outside.write_text(_obj_triangle(), encoding="utf-8")
    source = _mesh_urdf(str(outside))

    with pytest.raises(UrdfError, match="escapes its allow-listed roots"):
        parse_urdf(source, mesh_resource_root=trusted_root)


def test_mesh_file_size_limit_is_enforced(tmp_path):
    (tmp_path / "tool.obj").write_text(_obj_triangle(), encoding="utf-8")
    with pytest.raises(UrdfError, match="file size"):
        parse_urdf(
            _mesh_urdf("tool.obj"),
            mesh_resource_root=tmp_path,
            max_mesh_file_bytes=16,
        )


def test_obj_rejects_invalid_face_indices(tmp_path):
    (tmp_path / "bad.obj").write_text(
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 4\n",
        encoding="utf-8",
    )
    with pytest.raises(UrdfError, match="missing vertex"):
        parse_urdf(_mesh_urdf("bad.obj"), mesh_resource_root=tmp_path)


def test_obj_vertex_limit_is_enforced(tmp_path):
    (tmp_path / "tool.obj").write_text(_obj_triangle(), encoding="utf-8")
    with pytest.raises(UrdfError, match="vertex count"):
        parse_urdf(
            _mesh_urdf("tool.obj"),
            mesh_resource_root=tmp_path,
            max_mesh_vertices=2,
        )


def test_ascii_stl_mesh_is_loaded(tmp_path):
    stl = """solid triangle
facet normal 0 0 1
outer loop
vertex 0 0 0
vertex 1 0 0
vertex 0 1 0
endloop
endfacet
endsolid triangle
"""
    (tmp_path / "tool.stl").write_text(stl, encoding="ascii")
    chain = build_chain(
        parse_urdf(_mesh_urdf("tool.stl"), mesh_resource_root=tmp_path),
        "base",
        "tool",
    )
    assert chain.link_collisions["tool"][0].bounding_center == pytest.approx(
        (1.0, 0.5, 0.0)
    )


def test_binary_stl_mesh_is_loaded(tmp_path):
    header = b"recovergraph binary mesh".ljust(80, b"\0")
    triangle_count = struct.pack("<I", 1)
    triangle = struct.pack(
        "<12fH",
        0.0, 0.0, 1.0,  # normal
        0.0, 0.0, 0.0,
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0,
    )
    (tmp_path / "tool.stl").write_bytes(header + triangle_count + triangle)
    chain = build_chain(
        parse_urdf(_mesh_urdf("tool.stl"), mesh_resource_root=tmp_path),
        "base",
        "tool",
    )
    assert chain.link_collisions["tool"][0].bounding_radius == pytest.approx(
        math.sqrt(1.25)
    )


def test_unknown_mesh_uri_scheme_is_rejected_when_resolving(tmp_path):
    with pytest.raises(UrdfError, match="network resources are disabled"):
        parse_urdf(
            _mesh_urdf("https://example.invalid/tool.obj"),
            mesh_resource_root=tmp_path,
        )


def test_mesh_resource_root_must_be_a_directory(tmp_path):
    not_a_directory = tmp_path / "not-a-directory"
    not_a_directory.write_text("file", encoding="utf-8")
    with pytest.raises(UrdfError, match="not a directory"):
        parse_urdf(_mesh_urdf("tool.obj"), mesh_resource_root=not_a_directory)
