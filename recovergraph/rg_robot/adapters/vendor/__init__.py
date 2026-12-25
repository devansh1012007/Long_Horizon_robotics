"""Vendor SDK extension point (platform spec §4.1, Milestone 6).

Industrial arms integrate here: a vendor adapter wraps the manufacturer's
SDK behind the standard ``RobotAdapter`` contract plus a robot profile
(§4.3). Nothing in the task planner, perception or recovery pipeline may
reference a vendor SDK directly — that is the core design principle of
the platform (§1.2): changing the robot must not require rewriting the
RecoverGraph pipeline.

Conformance: a new adapter must pass the adapter conformance suite
(§17) — capability honesty, rejection of unsupported operations, joint
ordering fidelity and stop behaviour — before it can be registered in the
default registry.
"""
