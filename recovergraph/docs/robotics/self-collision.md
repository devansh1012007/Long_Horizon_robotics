# URDF Collision Geometry and Self-Collision Review

**Milestone:** M11 — link-level self-collision  
**Status:** Software implementation merged in PR #22; physical validation remains pending  
**Scope:** RecoverGraph's articulated runtime and Robot Studio safety review

## What is evaluated

RecoverGraph reads collision primitives attached to links in the selected URDF base-to-tool chain. It preserves each primitive's collision-frame origin and supports:

- **Sphere:** its declared radius.
- **Cylinder:** a conservative enclosing sphere with radius sqrt(radius² + (length / 2)²).
- **Box:** a conservative enclosing sphere with radius equal to half the box diagonal.

The collision-frame translation and rotation are composed with the current link transform. The collision check tests every pair of primitives on non-adjacent links. Primitive pairs on the same link and directly parent/child link pairs are excluded because their collision volumes commonly overlap by design around a joint.

The check is performed over a densified piecewise-linear trajectory at intervals no greater than 20 ms. The sample count is capped at 50,000; a trajectory that exceeds the cap is rejected rather than partially inspected.

## Fail-closed model requirements

A complete self-collision check requires at least one supported collision primitive on every link in the selected chain.

- A chain with no collision geometry is blocked by default because self-collision cannot be evaluated.
- A partially modelled chain is blocked and identifies links without geometry.
- URDF mesh primitives are parsed and preserved, but mesh extents are not inferred from scale metadata. A mesh-containing model is therefore reported as unsupported and blocked rather than approximated or silently ignored.
- Invalid dimensions, non-finite origins, duplicate link names and unknown/multiple geometry primitives are rejected during URDF parsing.

The supervisor has an explicit `require_collision_geometry=False` compatibility option. It leaves a visible `not_evaluated` warning for old fixtures or controlled diagnostic workflows. It must not be used for physical robot motion.

## Approximation limits

Bounding spheres enclose each supported primitive. This makes the test conservative: it can reject a safe configuration when the enclosing spheres overlap even though the actual shapes do not. It is not a mesh-accurate distance query, continuous-time proof, contact dynamics model or substitute for a robot manufacturer's safety-rated controller.

The result also depends on the supplied URDF collision geometry being accurate and complete. A geometrically incorrect URDF can still produce an incorrect assessment. Physical validation against the real robot, its tool, payload and workspace remains required.

## Operator interpretation

Robot Studio safety verdicts identify:

- the self-colliding link pair and their geometry names;
- the time sample where overlap was detected;
- measured separation and the required separation including the configured margin;
- incomplete or unsupported collision geometry, including missing chain links and mesh primitives;
- a sampling-limit rejection where the full requested path could not be inspected.

A rejected trajectory must be replanned and reviewed. The safety layer does not alter the trajectory, bypass a rejection or attempt automatic recovery motion.

## Verification boundary

Unit and integration tests exercise URDF primitive parsing, link transforms, conservative bounds, adjacent-link exclusions, non-adjacent overlap, incomplete models, unsupported meshes and bounded trajectory sampling. These tests do not constitute physical collision validation. No physical arm, tool, payload or safety-rated controller certification is claimed by this milestone.