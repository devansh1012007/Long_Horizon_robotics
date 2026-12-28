# RecoverGraph M7: execution-ledger integrity and replay

## Goal

Make the existing per-robot JSONL execution record verifiable after the fact
and inspectable through a safe, read-only command. This is a ledger-integrity
feature, not a motion-replay engine and not a hardware commissioning claim.

## Record format

New rows include:
- integrity_version: currently 1.
- integrity_sequence: one-based physical row number.
- previous_hash: SHA-256 digest of the prior sealed row, or a digest anchor
  derived from the exact prior legacy row bytes. The first row of a new log
  uses 64 zeroes as the genesis value.
- entry_hash: SHA-256 over canonical UTF-8 JSON of all row fields except
  entry_hash itself. Canonicalization sorts object keys, uses compact JSON
  separators, preserves Unicode and rejects NaN/Infinity.

This binds row content and append order. A changed field, removed row,
reordered row, invalid sequence, partial final line or invalid previous-hash
link is reported as invalid. Append operations refuse to extend invalid logs.

## Legacy migration

Existing JSONL rows without integrity metadata continue to load. They are
reported as legacy_unsealed, never as fully verified. When new rows are
appended after a legacy prefix, the first sealed row commits to the SHA-256
anchor of the exact legacy line bytes. This protects the sealed suffix against
subsequent edits to that prefix, but cannot retroactively prove that historical
rows were authentic before the anchor was written.

Legacy rows after a sealed row, partial integrity metadata and unsupported
integrity versions are rejected.

## Commands

\`\`\`bash
recovergraph-ledger verify path/to/execution.jsonl
recovergraph-ledger replay path/to/execution.jsonl
recovergraph-ledger replay path/to/execution.jsonl --execution-id EXECUTION_ID
\`\`\`

- verify reads the file and prints a structured verification report.
- replay prints matching events in ledger order. It does not load a robot
  adapter, open a transport, issue a command or execute a trajectory.

Exit codes: 0 for a sealed/verified file or an empty file, 2 for a valid but
legacy-unsealed file, and 1 for malformed, corrupt or unreadable input.

## Trust boundary

SHA-256 chaining is tamper-evident only relative to a trusted copy of the
expected chain tip. A party able to rewrite the entire file can recompute every
hash. This milestone does not add digital signatures, trusted timestamps,
remote anchoring, WORM retention or multi-process locking. Operators requiring
stronger non-repudiation must export/sign the chain tip into an independently
controlled system.

The hash chain protects append-only bytes; it does not prove that sensor
observations were truthful, that a device physically executed a command, or
that a task outcome was correct.
