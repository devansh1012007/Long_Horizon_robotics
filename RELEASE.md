# Release process

1. Merge the intended changes to `main`; confirm engine tests, research-core tests, and dashboard build pass.
2. For algorithm changes, update the experiment protocol, results, ablations, and research notes. Keep the formal test split frozen.
3. Update `CHANGELOG.md`.
4. Push an annotated SemVer tag:

   ```bash
   git tag -a v0.1.0 -m "RecoverGraph v0.1.0"
   git push origin v0.1.0
   ```

The release workflow reruns the Python and dashboard gates, publishes `recovergraph-engine` and `recovergraph-dashboard` to GHCR, and creates a GitHub Release with package coordinates.

A release does not qualify the application for physical robot control. Simulation evaluation, hardware validation, and an independent safety case are separate activities.
