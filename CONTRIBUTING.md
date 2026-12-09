# Contributing to RecoverGraph

Contributions are welcome across the research core, simulation backends, engine service, and operator console. Changes should preserve reproducibility and keep research claims aligned with the evidence in the repository.

## Before making a change

Open an issue before large changes to the recovery algorithm, simulator interfaces, experiment protocol, worker model, or dashboard architecture. Keep pull requests focused and update the corresponding experiment or design documentation.

## Local checks

Follow the current setup in the README, then run the relevant suites:

```bash
python3 -m pytest recovergraph/tests
python3 -m pytest engine/tests
bun run build
make smoke
bash scripts/e2e.sh
```

Record which commands were executed and the environment used. Do not describe a build or test as passing unless it was run.

## Research and safety expectations

- Preserve pre-registration, test-split boundaries, and baseline comparability.
- Keep simulation results separate from physical-robot claims.
- Add tests for new fault mechanisms, unsafe action candidates, loop guards, and task-graph invalidation.
- Preserve the independent safety-supervisor boundary.
- Never present simulator constraints as proof of real-world robot safety.
- Update results, ablations, and analysis when an algorithmic change affects the research outcome.

## Data and artifacts

Do not commit private datasets, credentials, user/job data, or unreviewed model artifacts. Document the origin and license of any new external dataset or dependency.

## Pull requests

Explain the problem, algorithm or architecture change, affected interfaces, tests and experiments run, observed metric changes, and limitations. Include plots or tables only when they are generated from reproducible artifacts.