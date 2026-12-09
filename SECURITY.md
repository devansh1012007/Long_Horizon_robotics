# Security Policy

RecoverGraph includes a web application, job-management API, worker processes, simulation code, and action-selection logic. Reports involving authentication, tenant isolation, job authorization, resource exhaustion, artifact access, unsafe recovery actions, or dependency vulnerabilities are security relevant.

## Reporting

Do not publish exploit details, credentials, private job data, or user information in public issues.

Use GitHub **Private vulnerability reporting / Security Advisories** when enabled. If it is not enabled, contact the maintainer through the GitHub profile to arrange a private reporting channel before sharing details.

Include the affected commit, deployment topology, impact, a minimal reproduction with synthetic data, and any mitigation you have identified.

## Safety and deployment boundaries

- The current research evidence is simulation-based; do not use this repository to control physical robots without a separate safety case and hardware validation.
- Preserve tenant boundaries, per-user quotas, job authorization, bounded worker execution, and artifact access checks.
- Keep secrets out of the repository, experiment logs, screenshots, and issue attachments.
- Treat model and simulation outputs as untrusted until independently checked.

## Supported versions

The default branch is the active development line. No formal release-support or response-time SLA is currently published.