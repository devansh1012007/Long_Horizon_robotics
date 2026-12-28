"""Safe, bounded ingestion of local URDF mesh collision resources.

Only local STL and OBJ files are accepted. URI resolution is confined to
explicit roots, mesh files are size/count limited, and no network fetching or
implicit package discovery is performed. The returned bounds enclose every
vertex after URDF scale is applied.
"""
from __future__ import annotations

import math
import os
import stat
import struct
from dataclasses import dataclass
from pathlib import Path
from urllib.parse import unquote, urlsplit


class MeshResourceError(ValueError):
    """A mesh resource is missing, unsafe, malformed, or too large."""


@dataclass(frozen=True)
class MeshBounds:
    center_xyz: tuple[float, float, float]
    radius_m: float


class MeshResourceResolver:
    """Resolve URDF mesh URIs within explicitly trusted local directories."""

    def __init__(
        self,
        *,
        base_dir: str | Path | None = None,
        mesh_resource_root: str | Path | None = None,
        package_dirs: dict[str, str | Path] | None = None,
        max_file_bytes: int = 64 * 1024 * 1024,
        max_vertices: int = 1_000_000,
        max_faces: int = 500_000,
    ) -> None:
        for name, value in (
            ("max_file_bytes", max_file_bytes),
            ("max_vertices", max_vertices),
            ("max_faces", max_faces),
        ):
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise MeshResourceError(f"{name} must be a positive integer")

        self.max_file_bytes = max_file_bytes
        self.max_vertices = max_vertices
        self.max_faces = max_faces
        self.base_dir = self._directory(base_dir, "URDF base directory")
        self.mesh_resource_root = self._directory(
            mesh_resource_root, "mesh resource root"
        )
        self.package_dirs: dict[str, Path] = {}
        if package_dirs is not None:
            if not isinstance(package_dirs, dict):
                raise MeshResourceError("package_dirs must be a package-to-path mapping")
            for package, directory in package_dirs.items():
                if (
                    not isinstance(package, str)
                    or not package.strip()
                    or package.strip() != package
                    or "/" in package
                    or "\\" in package
                ):
                    raise MeshResourceError("package names must be simple non-empty identifiers")
                if package in self.package_dirs:
                    raise MeshResourceError(f"duplicate package mapping {package!r}")
                resolved_directory = self._directory(
                    directory, f"package directory {package!r}"
                )
                if resolved_directory is None:
                    raise MeshResourceError(
                        f"package directory {package!r} must be a valid directory path"
                    )
                self.package_dirs[package] = resolved_directory

    @staticmethod
    def _directory(value: str | Path | None, label: str) -> Path | None:
        if value is None:
            return None
        if isinstance(value, str) and not value.strip():
            raise MeshResourceError(f"{label} must not be empty")
        try:
            path = Path(value).expanduser().resolve(strict=True)
        except (OSError, RuntimeError, TypeError, ValueError) as exc:
            raise MeshResourceError(f"{label} cannot be resolved: {value!r}") from exc
        if not path.is_dir():
            raise MeshResourceError(f"{label} is not a directory: {path}")
        return path

    @staticmethod
    def _is_within(path: Path, root: Path) -> bool:
        try:
            path.relative_to(root)
            return True
        except ValueError:
            return False

    def _trusted_roots(self) -> tuple[Path, ...]:
        roots = [
            root
            for root in (
                self.base_dir,
                self.mesh_resource_root,
                *self.package_dirs.values(),
            )
            if root is not None
        ]
        # Preserve order while removing duplicate roots.
        return tuple(dict.fromkeys(roots))

    def resolve(self, filename: str) -> Path:
        """Resolve package://, file://, absolute, or relative local resources."""
        if not isinstance(filename, str) or not filename.strip() or "\x00" in filename:
            raise MeshResourceError("mesh filename must be a non-empty string")

        raw = filename.strip()
        try:
            parsed = urlsplit(raw)
        except ValueError as exc:
            raise MeshResourceError("mesh resource URI is malformed") from exc
        if parsed.query or parsed.fragment:
            raise MeshResourceError("mesh resource URIs cannot contain query or fragment data")

        if parsed.scheme == "package":
            package = parsed.netloc
            relative = unquote(parsed.path).lstrip("/")
            if not package or not relative:
                raise MeshResourceError("package URI must be package://name/path")
            root = self.package_dirs.get(package)
            if root is None:
                raise MeshResourceError(f"URDF package {package!r} is not allow-listed")
            candidate = root / relative
            roots = (root,)
        elif parsed.scheme == "file":
            if parsed.netloc not in ("", "localhost"):
                raise MeshResourceError("remote file URI hosts are not allowed")
            candidate = Path(unquote(parsed.path))
            if not candidate.is_absolute():
                raise MeshResourceError("file URI must contain an absolute local path")
            roots = self._trusted_roots()
        elif parsed.scheme:
            raise MeshResourceError(
                f"unsupported mesh URI scheme {parsed.scheme!r}; network resources are disabled"
            )
        else:
            candidate = Path(unquote(raw)).expanduser()
            if candidate.is_absolute():
                roots = self._trusted_roots()
            else:
                root = self.base_dir or self.mesh_resource_root
                if root is None:
                    raise MeshResourceError(
                        "relative mesh path requires a URDF file or explicit mesh_resource_root"
                    )
                candidate = root / candidate
                roots = self._trusted_roots()

        try:
            resolved = candidate.resolve(strict=True)
        except (OSError, RuntimeError, ValueError) as exc:
            raise MeshResourceError(f"mesh resource does not exist: {filename!r}") from exc

        if not roots:
            raise MeshResourceError(
                "absolute mesh paths require an explicit trusted resource root"
            )
        if not any(self._is_within(resolved, root) for root in roots):
            raise MeshResourceError(
                f"mesh resource escapes its allow-listed roots: {filename!r}"
            )
        if not resolved.is_file():
            raise MeshResourceError(f"mesh resource is not a regular file: {filename!r}")
        if resolved.suffix.lower() not in {".stl", ".obj"}:
            raise MeshResourceError("only local .stl and .obj collision meshes are supported")
        try:
            size = resolved.stat().st_size
        except OSError as exc:
            raise MeshResourceError(f"cannot stat mesh resource {filename!r}") from exc
        if size <= 0 or size > self.max_file_bytes:
            raise MeshResourceError(
                f"mesh file size must be between 1 and {self.max_file_bytes} bytes"
            )
        return resolved

    def load_bounds(
        self,
        filename: str,
        scale: tuple[float, float, float],
    ) -> MeshBounds:
        """Load a local mesh and compute an enclosing sphere after URDF scale."""
        path = self.resolve(filename)
        flags = os.O_RDONLY | getattr(os, "O_BINARY", 0) | getattr(os, "O_NOFOLLOW", 0)
        try:
            descriptor = os.open(path, flags)
        except OSError as exc:
            raise MeshResourceError(f"cannot safely open mesh resource {filename!r}") from exc
        try:
            metadata = os.fstat(descriptor)
            if not stat.S_ISREG(metadata.st_mode):
                raise MeshResourceError("mesh resource must be a regular file")
            if metadata.st_size <= 0 or metadata.st_size > self.max_file_bytes:
                raise MeshResourceError("mesh file grew beyond the configured size limit")
            with os.fdopen(descriptor, "rb") as stream:
                descriptor = -1
                data = stream.read(self.max_file_bytes + 1)
        finally:
            if descriptor >= 0:
                os.close(descriptor)
        if len(data) > self.max_file_bytes:
            raise MeshResourceError("mesh file grew beyond the configured size limit")

        if path.suffix.lower() == ".obj":
            vertices = self._read_obj(data)
        else:
            vertices = self._read_stl(data)

        if len(vertices) > self.max_vertices:
            raise MeshResourceError("mesh vertex count exceeds the configured limit")

        scaled: list[tuple[float, float, float]] = []
        for vertex in vertices:
            point = tuple(float(vertex[i]) * float(scale[i]) for i in range(3))
            if not all(math.isfinite(value) for value in point):
                raise MeshResourceError("scaled mesh contains non-finite coordinates")
            scaled.append(point)

        if not scaled:
            raise MeshResourceError("mesh contains no vertices")
        mins = tuple(min(point[i] for point in scaled) for i in range(3))
        maxs = tuple(max(point[i] for point in scaled) for i in range(3))
        center = tuple((mins[i] + maxs[i]) / 2.0 for i in range(3))
        radius = math.sqrt(max(
            sum((point[i] - center[i]) ** 2 for i in range(3))
            for point in scaled
        ))
        if not math.isfinite(radius) or radius <= 0:
            raise MeshResourceError("mesh bounds are degenerate or non-finite")
        return MeshBounds(center_xyz=center, radius_m=radius)

    def _read_obj(self, data: bytes) -> list[tuple[float, float, float]]:
        try:
            source = data.decode("utf-8")
        except UnicodeDecodeError as exc:
            raise MeshResourceError("OBJ mesh must be UTF-8 text") from exc

        vertices: list[tuple[float, float, float]] = []
        face_count = 0
        for line_number, raw_line in enumerate(source.splitlines(), start=1):
            line = raw_line.partition("#")[0].strip()
            if not line:
                continue
            fields = line.split()
            if fields[0] == "v":
                if len(fields) < 4:
                    raise MeshResourceError(f"OBJ vertex on line {line_number} is incomplete")
                try:
                    point = tuple(float(value) for value in fields[1:4])
                except ValueError as exc:
                    raise MeshResourceError(
                        f"OBJ vertex on line {line_number} is not numeric"
                    ) from exc
                if not all(math.isfinite(value) for value in point):
                    raise MeshResourceError(
                        f"OBJ vertex on line {line_number} is non-finite"
                    )
                vertices.append(point)
                if len(vertices) > self.max_vertices:
                    raise MeshResourceError("mesh vertex count exceeds the configured limit")
            elif fields[0] == "f":
                if len(fields) < 4:
                    raise MeshResourceError(f"OBJ face on line {line_number} has fewer than 3 vertices")
                for field in fields[1:]:
                    token = field.split("/", 1)[0]
                    try:
                        index = int(token)
                    except ValueError as exc:
                        raise MeshResourceError(
                            f"OBJ face on line {line_number} has an invalid vertex index"
                        ) from exc
                    resolved_index = index - 1 if index > 0 else len(vertices) + index
                    if index == 0 or resolved_index < 0 or resolved_index >= len(vertices):
                        raise MeshResourceError(
                            f"OBJ face on line {line_number} references a missing vertex"
                        )
                face_count += len(fields) - 3
                if face_count > self.max_faces:
                    raise MeshResourceError("mesh face count exceeds the configured limit")
            elif fields[0] in {"o", "g", "s", "usemtl", "mtllib", "vt", "vn"}:
                # Metadata and shading records do not change collision vertices.
                continue
            else:
                raise MeshResourceError(
                    f"unsupported OBJ record {fields[0]!r} on line {line_number}"
                )

        if len(vertices) < 3 or face_count < 1:
            raise MeshResourceError("OBJ mesh must contain vertices and at least one face")
        return vertices

    def _read_stl(self, data: bytes) -> list[tuple[float, float, float]]:
        if len(data) >= 84:
            triangle_count = struct.unpack_from("<I", data, 80)[0]
            expected_size = 84 + triangle_count * 50
            if triangle_count > 0 and expected_size == len(data):
                if triangle_count > self.max_faces:
                    raise MeshResourceError("mesh face count exceeds the configured limit")
                vertices: list[tuple[float, float, float]] = []
                offset = 84
                for _ in range(triangle_count):
                    values = struct.unpack_from("<12fH", data, offset)
                    for index in (3, 6, 9):
                        point = tuple(float(value) for value in values[index:index + 3])
                        if not all(math.isfinite(value) for value in point):
                            raise MeshResourceError("binary STL contains non-finite coordinates")
                        vertices.append(point)
                    offset += 50
                    if len(vertices) > self.max_vertices:
                        raise MeshResourceError("mesh vertex count exceeds the configured limit")
                return vertices

        try:
            source = data.decode("ascii")
        except UnicodeDecodeError as exc:
            raise MeshResourceError("STL is neither valid binary STL nor ASCII STL") from exc

        vertices = []
        facet_open = False
        outer_loop_seen = False
        end_loop_seen = False
        facet_vertices = 0
        facet_count = 0
        for line_number, raw_line in enumerate(source.splitlines(), start=1):
            fields = raw_line.strip().lower().split()
            if not fields:
                continue
            token = fields[0]
            if token == "facet":
                if facet_open or len(fields) != 5 or fields[1] != "normal":
                    raise MeshResourceError(f"ASCII STL facet on line {line_number} is malformed")
                facet_open = True
                outer_loop_seen = False
                end_loop_seen = False
                facet_vertices = 0
            elif token == "outer":
                if not facet_open or fields != ["outer", "loop"] or outer_loop_seen:
                    raise MeshResourceError(f"ASCII STL outer loop on line {line_number} is malformed")
                outer_loop_seen = True
            elif token == "vertex":
                if not facet_open or not outer_loop_seen or end_loop_seen or facet_vertices >= 3:
                    raise MeshResourceError(f"ASCII STL vertex on line {line_number} is out of place")
                if len(fields) != 4:
                    raise MeshResourceError(f"ASCII STL vertex on line {line_number} is malformed")
                try:
                    point = tuple(float(value) for value in fields[1:4])
                except ValueError as exc:
                    raise MeshResourceError(
                        f"ASCII STL vertex on line {line_number} is not numeric"
                    ) from exc
                if not all(math.isfinite(value) for value in point):
                    raise MeshResourceError("ASCII STL contains non-finite coordinates")
                vertices.append(point)
                facet_vertices += 1
                if len(vertices) > self.max_vertices:
                    raise MeshResourceError("mesh vertex count exceeds the configured limit")
            elif token == "endloop":
                if not facet_open or not outer_loop_seen or facet_vertices != 3:
                    raise MeshResourceError(f"ASCII STL endloop on line {line_number} is malformed")
                end_loop_seen = True
            elif token == "endfacet":
                if not facet_open or not end_loop_seen or facet_vertices != 3:
                    raise MeshResourceError(f"ASCII STL endfacet on line {line_number} is malformed")
                facet_open = False
                facet_count += 1
                if facet_count > self.max_faces:
                    raise MeshResourceError("mesh face count exceeds the configured limit")
            elif token in {"solid", "endsolid"}:
                continue
            else:
                raise MeshResourceError(f"unsupported ASCII STL record on line {line_number}")

        if facet_open or facet_count < 1:
            raise MeshResourceError("ASCII STL must contain complete facets")
        return vertices
