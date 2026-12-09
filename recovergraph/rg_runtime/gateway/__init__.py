"""Local runtime gateway boundary (platform spec §11.1, §3.2).

This module pins the deployment topology as an architectural decision; the
service implementation lands with Milestone 2+:

    Browser --HTTPS/WebSocket--> Application Gateway
          --authenticated session / command relay--> Local Robot Runtime
          --local serial / TCP / ROS 2--> ESP32 or robot controller

Rules encoded here (§11.1, §11.3):

* the local runtime establishes an OUTBOUND authenticated connection for
  remote operation — the robot controller never exposes a public inbound
  port;
* remote commands carry authenticated operator, robot id, session id,
  command id, sequence, expiration and requested control mode, and are
  validated independently by the local runtime (§11.3);
* remote high-frequency teleoperation must not depend on cloud round
  trips — motion execution and low-level control stay local (§11.1);
* emergency-stop reset must NOT be an unrestricted remote endpoint
  (§12.2).

The gateway service composes ``rg_runtime.sessions`` (leases and device
sessions), ``rg_runtime.execution`` (ledger) and the API surface listed
in §12.2.
"""
