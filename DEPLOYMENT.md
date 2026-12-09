# Deployment guide

## Deployment topology

The repository contains a Compose stack with three services: the FastAPI engine, the Next.js dashboard, and Nginx. It is designed for a single-host deployment with a shared SQLite data volume. See [`docs/PRODUCTION.md`](docs/PRODUCTION.md) for scaling and hardening notes.

A tagged release publishes two versioned images:

- `ghcr.io/devansh1012007/recovergraph-engine:<version>`
- `ghcr.io/devansh1012007/recovergraph-dashboard:<version>`

## Before deployment

- Use a dedicated Linux host and pin both images to the same release version.
- Configure HTTPS at a reverse proxy and set `COOKIE_SECURE=1` when HTTPS is enabled.
- Keep the engine on an internal network; expose it only through the intended proxy.
- Persist the dashboard database, engine job registry, and experiment artifacts.
- Configure worker and per-user job limits for the available CPU/memory.
- Back up the volume before upgrades and test restore procedures.
- Keep the research data and operator accounts protected.

## Health and rollback

Verify dashboard sign-in, engine health, job submission, job completion, and episode persistence after a release. Retain the previous pair of image tags and the corresponding database backup. Roll back both images together if the API/dashboard contract changed.

## Safety boundary

The application is intended for simulation and research. It must not be connected to physical robot actuators on the basis of this deployment guide. Hardware integration requires a separate safety case, validated interfaces, and independent supervision.
