#!/usr/bin/env python3
"""Register an isolated demo operator, run RecoverGraph's real demo batch,
and capture the authenticated operator workspace for the README.

All state lives in the disposable CI SQLite databases. No shared/demo account
or credential is written to the repository.
"""
from __future__ import annotations

import secrets
import sys
import time
from pathlib import Path

from playwright.sync_api import TimeoutError as PlaywrightTimeoutError
from playwright.sync_api import sync_playwright


def watermark(page) -> None:
    page.evaluate(
        """() => {
          const old = document.getElementById("recovergraph-demo-watermark");
          if (old) old.remove();
          const label = document.createElement("div");
          label.id = "recovergraph-demo-watermark";
          label.textContent = "SYNTHETIC SIMULATION  •  CI DEMO";
          Object.assign(label.style, {
            position: "fixed",
            top: "12px",
            right: "16px",
            zIndex: "999999",
            padding: "8px 13px",
            borderRadius: "999px",
            background: "rgba(15, 23, 42, .94)",
            border: "1px solid rgba(16, 185, 129, .55)",
            color: "#a7f3d0",
            font: "700 12px/1.1 ui-sans-serif, system-ui, sans-serif",
            letterSpacing: ".07em",
            boxShadow: "0 8px 26px rgba(0,0,0,.18)",
            pointerEvents: "none"
          });
          document.body.appendChild(label);
        }"""
    )


def save(page, output: Path) -> None:
    watermark(page)
    page.wait_for_timeout(800)
    page.screenshot(path=str(output), full_page=True, animations="disabled")
    if not output.exists() or output.stat().st_size < 25_000:
        raise RuntimeError(f"Screenshot missing or unexpectedly small: {output}")
    print(f"Captured {output.name} ({output.stat().st_size:,} bytes)")


def wait_for_batch(page, timeout_seconds: int = 600) -> dict:
    deadline = time.monotonic() + timeout_seconds
    last_status = "unknown"
    while time.monotonic() < deadline:
        job = page.evaluate(
            """async () => {
              const response = await fetch("/api/jobs", { cache: "no-store" });
              if (!response.ok) return { status: "http_" + response.status };
              const payload = await response.json();
              const jobs = payload.jobs || [];
              return jobs.find(j => j.label === "Demo: RG vs all baselines") || jobs[0] || null;
            }"""
        )
        if job:
            last_status = str(job.get("status", "unknown"))
            print(f"Demo batch status: {last_status} ({job.get('progress', 0)}/{job.get('total', 0)})")
            if last_status == "done":
                return job
            if last_status == "failed":
                raise RuntimeError(f"RecoverGraph demo batch failed: {job.get('error') or 'unknown error'}")
        time.sleep(2)
    raise TimeoutError(f"RecoverGraph demo batch did not finish within {timeout_seconds}s; last status={last_status}")


def navigate(page, label: str) -> None:
    page.get_by_role("button", name=label, exact=True).click()
    page.wait_for_timeout(1800)


def main() -> None:
    if len(sys.argv) != 3:
        raise SystemExit("usage: capture_operator_dashboard.py URL OUTPUT_DIR")
    url, output_arg = sys.argv[1:]
    output_dir = Path(output_arg)
    output_dir.mkdir(parents=True, exist_ok=True)

    email = f"readme.operator.{secrets.token_hex(5)}@demo.invalid"
    password = secrets.token_urlsafe(24)

    with sync_playwright() as playwright:
        browser = playwright.chromium.launch()
        context = browser.new_context(
            viewport={"width": 1840, "height": 1320},
            device_scale_factor=1,
            color_scheme="light",
        )
        page = context.new_page()
        page.goto(url, wait_until="domcontentloaded", timeout=120_000)
        page.get_by_role("heading", name="RecoverGraph Console").wait_for(
            state="visible", timeout=90_000
        )

        page.get_by_role("button", name="Sign in / Register", exact=True).click()
        page.get_by_role("button", name="Need an account? Register").click()
        page.locator("#auth-name").fill("Alex Morgan")
        page.locator("#auth-email").fill(email)
        page.locator("#auth-password").fill(password)
        page.get_by_role("button", name="Create account", exact=True).click()
        page.get_by_text("Alex Morgan", exact=True).wait_for(state="visible", timeout=30_000)

        # Exercise the application's own preset: 6 systems × 2 horizons × 8
        # episodes = 96 kinematic simulator episodes, fully synthetic.
        page.get_by_role("button", name="Load demo comparison").click()
        job = wait_for_batch(page)
        print(f"Completed {job.get('total')} synthetic simulator episodes.")
        page.wait_for_timeout(3_000)

        # Control Room — actual registered operator and completed batch.
        save(page, output_dir / "recovergraph-control-room.png")

        navigate(page, "Leaderboard")
        page.get_by_text("System scoreboard", exact=True).wait_for(
            state="visible", timeout=30_000
        )
        page.get_by_text("Success rate by system", exact=False).wait_for(
            state="visible", timeout=30_000
        )
        save(page, output_dir / "recovergraph-leaderboard.png")

        navigate(page, "Episodes")
        page.get_by_text("Episode database", exact=True).wait_for(
            state="visible", timeout=30_000
        )
        page.get_by_text("No episodes match", exact=False).wait_for(
            state="hidden", timeout=30_000
        )
        save(page, output_dir / "recovergraph-episodes.png")

        navigate(page, "Ops")
        page.get_by_text("Engine service", exact=False).first.wait_for(
            state="visible", timeout=30_000
        )
        page.get_by_text("Gateway platform", exact=False).first.wait_for(
            state="visible", timeout=30_000
        )
        page.get_by_text("ok", exact=True).wait_for(state="visible", timeout=30_000)
        save(page, output_dir / "recovergraph-ops.png")

        browser.close()


if __name__ == "__main__":
    main()
