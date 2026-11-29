#!/usr/bin/env python3
"""Generate Mermaid state diagrams FROM THE JAVA SOURCE, so the diagram always matches the code.

  python3 tools/frosty/state_diagrams.py            # writes docs/frosty/diagrams/*.mmd and prints them

How it works: inside each `case STATE:` block of the state machine's update method it finds every
`to(State.NEXT, "reason"...)` and `fault("reason"...)` call; it also adds the transitions that are
checked before the switch (release/override/cancel/budget). Edit the Java, re-run, re-commit.
"""
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
SRC = os.path.join(ROOT, "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/frosty")
OUT = os.path.join(ROOT, "docs/frosty/diagrams")

TO = re.compile(r'to\(State\.(\w+),\s*([^;]*?)\s*,\s*now\)')
FAULT = re.compile(r'fault\(\s*("(?:[^"\\]|\\.)*")')
CASE = re.compile(r'^\s*case (\w+):', re.M)


def label(s):
    q = re.search(r'"((?:[^"\\]|\\.)*)"', s)      # first string literal in the reason expression
    s = q.group(1) if q else s.strip()
    s = re.sub(r'\s*\+.*', '', s)          # drop concatenated runtime parts
    return s.replace(":", " ").replace('"', "'")[:48]


def from_switch(java, method_prefix):
    """Transitions inside `case X:` blocks, and inside helper methods named after states."""
    edges = set()
    body = java
    # case blocks
    positions = [(m.start(), m.group(1)) for m in CASE.finditer(body)]
    for i, (pos, state) in enumerate(positions):
        end = positions[i + 1][0] if i + 1 < len(positions) else body.find("default:", pos)
        block = body[pos:end if end > 0 else pos + 4000]
        for m in TO.finditer(block):
            edges.add((state, m.group(1), label(m.group(2))))
        for m in FAULT.finditer(block):
            edges.add((state, "FAULT", label(m.group(1))))
    return edges


def from_helpers(java, mapping):
    """For controllers that dispatch `case X: return helper(...)`, scan each helper method."""
    edges = set()
    for state, helper in mapping.items():
        m = re.search(r'private \w+(?:\.\w+)? %s\(' % helper, java)
        if not m:
            continue
        start = java.find("{", m.end())
        depth, i = 0, start
        while i < len(java):
            depth += {"{": 1, "}": -1}.get(java[i], 0)
            if depth == 0:
                break
            i += 1
        block = java[start:i]
        for t in TO.finditer(block):
            edges.add((state, t.group(1), label(t.group(2))))
        if "fail(" in block:
            edges.add((state, "SELECT", "failed attempt (retry or abandon)"))
        if "success(" in block:
            edges.add((state, "SELECT", "confirmed pickup (or DONE at limit)"))
    return edges


def mermaid(title, edges, extra):
    lines = ["---", "title: %s (generated from source)" % title, "---", "stateDiagram-v2"]
    for a, b, lab in sorted(edges | extra):
        lines.append("    %s --> %s : %s" % (a, b, lab))
    return "\n".join(lines) + "\n"


def read(rel):
    with open(os.path.join(SRC, rel)) as f:
        return f.read()


def shooting():
    java = read("shooting/ShootingAssist.java")
    edges = from_switch(java, "update")
    extra = {("[*]", "MANUAL", "start")}
    for s in ("ACQUIRE", "ALIGN", "READY", "FEED", "RECOVER", "FAULT"):
        extra.add((s, "MANUAL", "released / driver_override / cancel"))
    extra.add(("MANUAL", "ACQUIRE", "requested"))
    return mermaid("ShootingAssist", edges, extra)


def collection():
    java = read("collection/CollectionController.java")
    helpers = {"SEARCH": "search", "SELECT": "selectAndPlan", "APPROACH": "approach", "FINAL": "finalApproach",
               "COLLECT": "collect", "VERIFY": "verify"}
    edges = from_helpers(java, helpers)
    extra = {("[*]", "IDLE", "constructed"), ("IDLE", "SEARCH", "start")}
    for s in ("SEARCH", "SELECT", "APPROACH", "FINAL", "COLLECT", "VERIFY"):
        extra.add((s, "CANCELLED", "cancel"))
        extra.add((s, "DONE", "time_budget_used"))
    for s in ("APPROACH", "FINAL", "COLLECT"):
        extra.add((s, "SEARCH", "stale_pose"))
    return mermaid("CollectionController", edges, extra)


def main():
    os.makedirs(OUT, exist_ok=True)
    for name, text in (("shooting_assist", shooting()), ("collection_controller", collection())):
        path = os.path.join(OUT, name + ".mmd")
        with open(path, "w") as f:
            f.write(text)
        print("== %s\n%s" % (path, text))
    return 0


if __name__ == "__main__":
    sys.exit(main())
