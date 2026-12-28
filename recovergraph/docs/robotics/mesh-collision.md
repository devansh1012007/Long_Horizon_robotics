# URDF mesh collision resources

RecoverGraph can resolve local STL and OBJ assets used by URDF <collision> elements and turn their actual vertex coordinates into conservative collision proxies.

## Resource resolution

Mesh loading is deliberately local-only. RecoverGraph does not download resources, search the host filesystem, or infer ROS package locations.

- For a URDF supplied as a filesystem path, a relative mesh filename is resolved beneath the URDF file's directory.
- For URDF XML supplied as a string, relative filenames require an explicit \`mesh_resource_root\`.
- A \`package://package_name/path/to/mesh.obj\` URI requires an explicit \`package_dirs\` entry for that package.
- Absolute paths and \`file://\` URIs are accepted only when the resolved file remains beneath an allow-listed root.
- Symlinks are resolved before the root check. A symlink that escapes the configured root is rejected.
- Network URI schemes, remote file hosts, query strings, fragments and formats other than \`.obj\` and \`.stl\` are rejected.

Example using a URDF file:

\`\`\`python
from rg_robot.kinematics import load_chain

chain = load_chain("robot_description/urdf/arm.urdf", "base_link", "tool0")
\`\`\`

Example using an XML string with an explicit root and package mapping:

\`\`\`python
from rg_robot.kinematics import load_chain

chain = load_chain(
    urdf_xml,
    "base_link",
    "tool0",
    mesh_resource_root="/opt/robot_assets",
    package_dirs={
        "my_arm_description": "/opt/ros_ws/src/my_arm_description",
    },
)
\`\`\`

\`parse_urdf\` accepts the same resource options when callers need the parsed joint list rather than a \`UrdfChain\`. XML-string input without a resolver retains mesh declarations as unresolved; the safety checker reports them as unsupported and blocks motion rather than treating them as clear.

## Bounds and collision behavior

The loader applies the URDF mesh \`scale\` to every vertex. It computes the axis-aligned bounding-box midpoint in mesh-local coordinates, then finds the maximum Euclidean distance from that midpoint to any scaled vertex. This produces a sphere that contains every vertex and therefore encloses the polygonal mesh. The local proxy centre is transformed by the URDF collision origin and link transform; it is not assumed to be at the collision origin.

Default resource limits are:

| Limit | Default |
|---|---:|
| Mesh file size | 64 MiB |
| Vertices | 1,000,000 |
| Faces / triangles | 500,000 |

Callers may lower or raise these limits through \`parse_urdf\` or \`load_chain\`. Values must be positive integers.

The same conservative proxy is used by M11 self-collision and M12 scene-clearance checks. An unresolved, malformed, unsupported, oversized or out-of-root mesh is a URDF loading error when a resolver is configured. Without a resolver, the mesh remains unresolved and the safety supervisor fails closed.

## Important limitations

This is **mesh asset ingestion plus conservative sphere collision checking**, not triangle-accurate mesh collision detection. A long or concave component can have a loose sphere and cause false rejections. Scene objects are still spherical, adjacent parent/child links remain excluded from self-collision, and attached payload geometry is not yet represented as a moving body.

The trajectory checker remains sampled software analysis, not a continuous-time proof or safety-rated protective function. Accurate collision meshes, link transforms, attached tools and payloads, scene-obstacle radii, calibration and controller protections remain necessary. Physical arm validation has not been performed. Keep the robot's hardware emergency stop and rated controller safeguards active.
