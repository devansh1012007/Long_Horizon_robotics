# RecoverGraph M8: signed execution-ledger checkpoints

## Goal

Add an independently verifiable signature over one exact, already sealed
execution-ledger snapshot. M7's SHA-256 chain detects edits inside the chain;
M8 adds an Ed25519 signature whose public key can be held separately from the
ledger host. This is an offline trust anchor, not a hosted key-management
service or trusted timestamp authority.

## Key generation

Generate an Ed25519 keypair with OpenSSL:

    openssl genpkey -algorithm Ed25519 -out ledger-signing-private.pem
    openssl pkey -in ledger-signing-private.pem -pubout -out ledger-signing-public.pem

Keep the private key out of the repository, ledger directory, runtime container
and browser-accessible configuration. Restrict its filesystem permissions and
keep a protected backup. The public key may be distributed to independent
verifiers. The checkpoint records a SHA-256 fingerprint of the raw public key
as key_id; key rotation therefore produces a distinct identity.

Install the optional signing dependency:

    pip install -e "recovergraph[audit-signing]"

## Create and verify a checkpoint

Create a checkpoint for a non-empty, fully sealed ledger:

    recovergraph-ledger checkpoint create execution.jsonl --private-key ledger-signing-private.pem --output execution.checkpoint.json

Verify the signature and ensure that the current ledger is exactly the
snapshot that was signed:

    recovergraph-ledger checkpoint verify execution.jsonl --checkpoint execution.checkpoint.json --public-key ledger-signing-public.pem

The checkpoint binds the SHA-256 chain tip, row count, sealed-entry count,
algorithm, key fingerprint and UTC creation time. The signature is Ed25519 over
canonical JSON. The checkpoint file is written atomically and is not
overwritten unless --force is supplied.

A checkpoint is valid only for that precise ledger snapshot. Appending new
rows changes the chain tip and requires a new checkpoint. Keep exported
checkpoints in an independently controlled location (for example, read-only
backup storage or a separate audit system). A checkpoint stored only beside
the ledger does not protect against an attacker who can replace both files.

## Failure and compatibility behaviour

- Empty and legacy-unsealed ledgers cannot be signed.
- Duplicate JSON keys, unknown fields, invalid digests, malformed timestamps,
  unsupported algorithms, mismatched key fingerprints and invalid signatures
  are rejected.
- A changed, truncated, appended or otherwise different ledger fails the
  ledger-match check even when the checkpoint signature itself is valid.
- Existing M7 verify/replay commands remain available and do not require the
  optional signing dependency.
- The signing library is imported lazily; installations without the optional
  extra receive an actionable error only when a checkpoint command is used.

## Security boundary

Ed25519 proves that the checkpoint was signed by the private key corresponding
to the supplied public key and that the signed fields have not changed. It
does not prove who physically operated a robot, whether sensor measurements
were truthful, or when the checkpoint was created according to an independent
clock. It does not protect against compromise of the signing key or an
attacker who can replace both the ledger and all independently stored
checkpoints/public keys. Key custody, rotation, backup and external retention
remain operator responsibilities.

This milestone does not alter robot motion, adapter behaviour, or physical
hardware commissioning.
