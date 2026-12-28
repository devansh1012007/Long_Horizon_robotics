import { NextResponse } from "next/server";
import { currentUser, unauthorized } from "@/lib/session";
import { rateLimit, RULES } from "@/lib/rate-limit";

type Context = { params: Promise<{ path: string[] }> };

async function readBodyLimited(req: Request, maxBytes: number): Promise<ArrayBuffer> {
  const reader = req.body?.getReader();
  if (!reader) return new Uint8Array(0).buffer;

  const chunks: Uint8Array[] = [];
  let total = 0;
  try {
    while (true) {
      const { done, value } = await reader.read();
      if (done) break;
      total += value.byteLength;
      if (total > maxBytes) {
        await reader.cancel();
        throw new Error("request_body_too_large");
      }
      chunks.push(value);
    }
  } finally {
    reader.releaseLock();
  }

  const merged = new Uint8Array(total);
  let offset = 0;
  for (const chunk of chunks) {
    merged.set(chunk, offset);
    offset += chunk.byteLength;
  }
  return merged.buffer;
}

async function proxy(req: Request, context: Context) {
  const user = await currentUser(req);
  if (!user) return unauthorized();

  const method = req.method.toUpperCase();
  if (!["GET", "POST", "DELETE"].includes(method)) {
    return NextResponse.json({ error: "Method not supported." }, { status: 405 });
  }

  if (method !== "GET") {
    const origin = req.headers.get("origin");
    const fetchSite = req.headers.get("sec-fetch-site");
    const contentType = req.headers.get("content-type")?.toLowerCase() ?? "";
    let sameOrigin = false;
    try {
      sameOrigin = Boolean(origin) && new URL(origin!).origin === new URL(req.url).origin;
    } catch {
      sameOrigin = false;
    }
    if (
      !sameOrigin ||
      fetchSite === "cross-site" ||
      !contentType.startsWith("application/json")
    ) {
      return NextResponse.json(
        { error: "Robot Studio mutations require a same-origin JSON request." },
        { status: 403 },
      );
    }
  }

  const { path: segments } = await context.params;
  const profileValidationEndpoint =
    method === "POST" &&
    segments.length === 2 &&
    segments[0] === "profiles" &&
    segments[1] === "validate";
  if (
    !segments.length ||
    (!profileValidationEndpoint && segments[0] !== "robots") ||
    segments.some((segment) => !segment || segment === "." || segment === "..")
  ) {
    return NextResponse.json({ error: "Unknown Robot Studio endpoint." }, { status: 404 });
  }

  const jogEndpoint = method === "POST" && segments[segments.length - 1] === "jog-step";
  const readEndpoint = segments.length === 1
    ? "registry"
    : segments.length === 2
      ? "robot-detail"
      : segments[2] ?? "other";
  const rateKey = jogEndpoint
    ? "jog"
    : method === "GET"
      ? `read:${readEndpoint}`
      : "mutation";
  // Hold-to-run sends short bounded slices at a few requests per second.
  // Give that single endpoint a dedicated 8 req/s bucket; normal control
  // mutations remain at the stricter 60 req/min limit.
  const rateRule = jogEndpoint
    ? { capacity: 360, refillPerSec: 8 }
    : method === "GET"
      ? RULES.read
      : RULES.heavy;
  const limit = rateLimit(
    `robot-studio:${user.id}:${rateKey}`,
    rateRule,
  );
  if (!limit.ok) {
    return NextResponse.json(
      { error: "Robot Studio request rate exceeded." },
      { status: 429, headers: { "Retry-After": String(limit.retryAfterS) } },
    );
  }

  const baseUrl = process.env.ROBOT_STUDIO_RUNTIME_URL ?? "http://127.0.0.1:8765";
  const gatewayToken = process.env.ROBOT_STUDIO_GATEWAY_TOKEN;
  if (!gatewayToken || gatewayToken.length < 32) {
    return NextResponse.json(
      { error: "Local Robot Studio gateway is not configured on this application host." },
      { status: 503 },
    );
  }

  let configuredBase: URL;
  try {
    configuredBase = new URL(baseUrl);
  } catch {
    return NextResponse.json({ error: "Invalid local runtime URL configuration." }, { status: 500 });
  }
  // The local runtime is intentionally a loopback-only service. Do not turn
  // this authenticated proxy into an arbitrary internal-network HTTP proxy.
  if (
    !["http:", "https:"].includes(configuredBase.protocol) ||
    !["127.0.0.1", "localhost", "::1"].includes(configuredBase.hostname) ||
    configuredBase.username ||
    configuredBase.password
  ) {
    return NextResponse.json(
      { error: "Robot Studio runtime URL must point to a loopback address." },
      { status: 500 },
    );
  }

  let target: URL;
  try {
    target = new URL(`/api/v1/${segments.map(encodeURIComponent).join("/")}${new URL(req.url).search}`, configuredBase);
    if (!["http:", "https:"].includes(target.protocol)) {
      throw new Error("Unsupported gateway protocol");
    }
  } catch {
    return NextResponse.json({ error: "Invalid local runtime URL configuration." }, { status: 500 });
  }

  const headers = new Headers({
    Accept: "application/json",
    "X-RG-Gateway-Token": gatewayToken,
    "X-RG-Operator-ID": user.id,
  });
  let body: ArrayBuffer | undefined;
  if (method !== "GET") {
    const maxBodyBytes =
      method === "POST" &&
      segments.length === 3 &&
      segments[0] === "robots" &&
      segments[2] === "tasks"
        ? 1024 * 1024
        : 64 * 1024;
    try {
      body = await readBodyLimited(req, maxBodyBytes);
    } catch {
      return NextResponse.json(
        { error: `Robot Studio request body exceeds the ${Math.round(maxBodyBytes / 1024)} KiB limit.` },
        { status: 413 },
      );
    }
    headers.set("Content-Type", req.headers.get("content-type") ?? "application/json");
  }

  try {
    const upstream = await fetch(target, {
      method,
      headers,
      body,
      redirect: "error",
      cache: "no-store",
      signal: AbortSignal.timeout(12_000),
    });
    const responseBody = await upstream.text();
    return new NextResponse(responseBody, {
      status: upstream.status,
      headers: {
        "Content-Type": upstream.headers.get("content-type") ?? "application/json",
        "Cache-Control": "no-store",
      },
    });
  } catch {
    return NextResponse.json(
      { error: "The local robot runtime cannot be reached. Check that the loopback gateway is running." },
      { status: 503 },
    );
  }
}

export const GET = proxy;
export const POST = proxy;
export const DELETE = proxy;
