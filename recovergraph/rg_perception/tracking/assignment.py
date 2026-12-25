"""Optimal assignment for data association (platform spec §5.5).

A compact O(n^3) Hungarian algorithm (shortest augmenting path variant,
Jonker-Volgenant style). Crowded scenes use this global assignment
instead of pure greedy nearest-neighbour association (§5.5) — the unit
tests include a crossing case where greedy picks a strictly worse
pairing. Dependency-free: numpy only, deterministic on every machine.
"""
from __future__ import annotations

import numpy as np

INF = float("inf")


def solve_assignment(cost: np.ndarray) -> list:
    """Minimum-cost one-to-one assignment.

    ``cost[i, j]`` pairs row i with column j. Returns [(row, col)].
    Pairs whose cost is infinite/NaN are never assigned.
    """
    C = np.asarray(cost, float)
    if C.size == 0:
        return []
    n, m = C.shape
    if n > m:                                 # rows must be the smaller side
        flipped = True
        C = C.T
        n, m = m, n
    else:
        flipped = False
    BIG = 1e12
    C = np.where(np.isfinite(C), C, BIG)
    # Dual potentials (Jonker-Volgenant style augmenting paths).
    u = np.zeros(n + 1)
    v = np.zeros(m + 1)
    p = np.zeros(m + 1, dtype=int)            # p[j] = row matched to col j
    way = np.zeros(m + 1, dtype=int)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        dist = np.full(m + 1, INF)
        used = np.zeros(m + 1, dtype=bool)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = INF
            j1 = -1
            for j in range(1, m + 1):
                if used[j]:
                    continue
                cur = C[i0 - 1, j - 1] - u[i0] - v[j]
                if cur < dist[j]:
                    dist[j] = cur
                    way[j] = j0
                if dist[j] < delta:
                    delta = dist[j]
                    j1 = j
            for j in range(m + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    dist[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while j0 != 0:                        # augment along the path
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
    pairs = []
    for j in range(1, m + 1):
        if p[j] != 0 and C[p[j] - 1, j - 1] < BIG:
            pairs.append((p[j] - 1, j - 1) if not flipped else (j - 1, p[j] - 1))
    return pairs


def greedy_assignment(cost: np.ndarray) -> list:
    """Greedy fallback used for degenerate cases in tests (§5.5: global
    assignment must beat pure greedy in crossings — see tests)."""
    C = np.asarray(cost, float)
    pairs = []
    used_rows: set[int] = set()
    used_cols: set[int] = set()
    order = np.dstack(np.unravel_index(np.argsort(C, axis=None),
                                       C.shape))[0]
    for i, j in order:
        if i in used_rows or j in used_cols or not np.isfinite(C[i, j]):
            continue
        used_rows.add(int(i))
        used_cols.add(int(j))
        pairs.append((int(i), int(j)))
    return pairs
