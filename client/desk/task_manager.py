"""Offline plan validation only. No dispatch, permission grant or control connection.

Adapted from HorizonRobotics/HoloAgent 4a050fb (Apache-2.0),
agentic_robot/agentOS/sandbox_test/long_horizon_text_runner.py.
Replaced persistence and execution with pure validation and versioned receipts.
"""

import itertools
import json
from copy import deepcopy
from uuid import uuid4


def virtual_validate(nodes, robot_id, registry):
    if not isinstance(nodes, list) or not 0 < len(nodes) <= 128:
        raise ValueError("empty or oversized plan")
    graph = {}
    for n in nodes:
        if not isinstance(n, dict) or set(n) != {
            "task_id",
            "action_id",
            "robot_id",
            "skill_id",
            "depends_on",
            "args",
        }:
            raise ValueError("node schema")
        for key in ("task_id", "action_id", "robot_id", "skill_id"):
            if not isinstance(n[key], str) or not n[key].strip():
                raise ValueError("invalid identifier")
        key = n["action_id"]
        deps = n["depends_on"]
        if (
            key in graph
            or n["robot_id"] != robot_id
            or n["skill_id"] not in registry
            or not isinstance(n["args"], dict)
            or not isinstance(deps, list)
            or not all(isinstance(d, str) for d in deps)
            or len(set(deps)) != len(deps)
        ):
            raise ValueError("duplicate id, robot, skill or parameters")
        json.dumps(n["args"], allow_nan=False)
        graph[key] = deps

    visiting, closure = set(), {}

    def visit(key):
        if key not in graph or key in visiting:
            raise ValueError("unknown dependency or cycle")
        if key not in closure:
            visiting.add(key)
            deps = set(graph[key])
            for dep in graph[key]:
                deps.update(visit(dep))
            closure[key] = deps
            visiting.remove(key)
        return closure[key]

    for key in graph:
        visit(key)
    # All nodes belong to one robot. Incomparable actions compete for its owner.
    order = sorted(graph, key=lambda k: len(closure[k]))
    if any(prev not in closure[cur] for prev, cur in itertools.pairwise(order)):
        raise ValueError("parallel actions on one robot")
    return order


class TaskManager:
    """Per-session, single GUI thread. Ready means dependency-ready only."""

    def __init__(self, robot_id, registry):
        self.robot_id = robot_id
        self.registry = registry
        self.session = uuid4().hex
        self.revision = 0
        self._nodes = {}
        self._receipts = {}
        self.active = None
        self.cancelled = False

    def revise(self, changes):
        if self.cancelled or not changes:
            raise ValueError("closed or empty revision")
        candidate = deepcopy(self._nodes)
        touched = set()
        for n in deepcopy(changes):
            if not isinstance(n, dict) or not isinstance(n.get("action_id"), str):
                raise TypeError("invalid action")
            key = n["action_id"]
            if key in self._receipts or key in touched or self.active and key == self.active[2]:
                raise ValueError("immutable or duplicate action")
            touched.add(key)
            candidate[key] = n
        order = virtual_validate(list(candidate.values()), self.robot_id, self.registry)
        self._nodes = {k: candidate[k] for k in order}
        self.revision += 1
        return self.revision

    def steps(self):
        rows = []
        for key, n in self._nodes.items():
            status, receipt, rev = self._receipts.get(key, ("ready", None, self.revision))
            reason = ""
            if self.active and self.active[2] == key:
                status = "stopping" if self.cancelled else "running"
                rev = self.active[1]
            elif status == "ready":
                unmet = [
                    d for d in n["depends_on"] if self._receipts.get(d, (None,))[0] != "verified"
                ]
                if self.cancelled:
                    status, reason = "cancelled", "session closed"
                elif unmet:
                    status, reason = "blocked", "waiting: " + ", ".join(unmet)
            rows.append(
                dict(
                    deepcopy(n),
                    status=status,
                    receipt=deepcopy(receipt),
                    plan_revision=rev,
                    reason=reason,
                )
            )
        return rows

    def begin_preview(self, key, revision):
        if (
            self.active
            or self.cancelled
            or revision != self.revision
            or not any(n["action_id"] == key and n["status"] == "ready" for n in self.steps())
        ):
            raise ValueError("stale or blocked")
        self.active = (self.session, revision, key)
        return self.active

    def finish(self, ticket, status, receipt):
        if (
            not self.active
            or ticket != self.active
            or not receipt
            or status not in ("verified", "unknown", "failed", "stopped")
            or self.cancelled
            and status != "stopped"
        ):
            return False
        self._receipts[ticket[2]] = (status, deepcopy(receipt), ticket[1])
        self.active = None
        return True

    def cancel(self):
        self.cancelled = True
        return self.active  # requires separate stop confirmation from the owner

    def events(self, turn, ts):
        for i, n in enumerate(self.steps(), 1):
            phase = {
                "running": "running",
                "verified": "feedback",
                "failed": "failed",
                "unknown": "unknown",
                "stopped": "stopped",
            }.get(n["status"], "scope_preview")
            yield {
                "turn": turn,
                "ts": ts,
                "step": i,
                "phase": phase,
                "title": f"预演 · {n['action_id']} · {n['skill_id']} · {n['status']} {n['reason']}",
                "summary": n["status"] + " " + n["reason"],
                "detail": json.dumps(n, ensure_ascii=False, default=str),
            }
