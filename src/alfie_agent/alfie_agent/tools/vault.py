"""
vault — obsidian vault read/write tools.

Ported (minimal slice) from lloyd's agent_mcp/vault.py. Exposes two tools to the
agent, `vault_read` and `vault_write`, backed by a plain directory on disk (the
shared-with-lloyd obsidian vault, or a placeholder folder until it's hooked up).

The vault root is configured once via ``configure(vault_root)`` before the tools
are used (the ROS node passes its ``vault_root`` parameter). Every tool takes a
single ``params: dict`` and returns a plain ``dict`` — a ``{"error": ...}`` dict
on failure rather than raising, so the agent loop can feed the result straight
back to the model.

Security model (the first two kept verbatim from lloyd):
  * Every path is resolved and checked to stay within the vault root, so the
    model can never read or write outside it (``..`` escapes are rejected).
  * Writes are logged, append-only, to ``<vault>/memory/audit/writes.jsonl``.
  * The ``vault_write`` tool may not touch what Alfie is built from
    (``PROTECTED``): his character (``alfie/SOUL.md``), his curated memory
    (``alfie/MEMORY.md``, which has its own screened ``memory_*`` tools) and
    everything under ``memory/`` (episode notes, facts, the audit log). All of
    those are read back into later prompts, so one bad write would stay. The
    agent's own code writes them through ``write()``.
"""
import os
import json
from datetime import datetime, timezone
from pathlib import Path

# Set by configure(); until then the tools return a clear "not configured" error
# instead of silently touching some default location.
_VAULT = None

# Refused once web content has entered the turn (tools.guard).
KEEPING_TOOLS = frozenset({"vault_write"})

# Vault-relative files and folders the vault_write tool refuses (lower case).
PROTECTED = ("alfie/soul.md", "alfie/memory.md", "memory")


def configure(vault_root):
    """Point the vault tools at ``vault_root`` (str or Path). Expands ~."""
    global _VAULT
    _VAULT = Path(vault_root).expanduser()


def root():
    """The configured vault root (a Path), or None before ``configure``."""
    return _VAULT


def _err(msg):
    return {"error": msg}


def _resolve_case_insensitive(rel_path):
    """
    Best-effort case-insensitive lookup of ``rel_path`` under the vault.

    Obsidian links are often typed with the wrong case; walk the path segment by
    segment matching case-insensitively. Returns a resolved Path or None.
    """
    current = _VAULT
    for part in Path(rel_path).parts:
        if not current.is_dir():
            return None
        match = None
        for child in current.iterdir():
            if child.name.lower() == part.lower():
                match = child
                break
        if match is None:
            return None
        current = match
    return current


def _in_vault(target):
    """Return True if ``target`` resolves inside the vault root."""
    try:
        return target.resolve().is_relative_to(_VAULT.resolve())
    except (OSError, ValueError):
        return False


def _audit_write(rel_path, byte_count):
    """Append a write record to the vault's audit log (best effort)."""
    try:
        audit_dir = _VAULT / "memory" / "audit"
        audit_dir.mkdir(parents=True, exist_ok=True)
        record = {
            "ts": datetime.now(timezone.utc).isoformat(),
            "action": "write",
            "path": rel_path,
            "bytes": byte_count,
        }
        with (audit_dir / "writes.jsonl").open("a", encoding="utf-8") as fh:
            fh.write(json.dumps(record) + "\n")
    except OSError:
        pass  # auditing must never break a write


def _vault_read(params):
    if _VAULT is None:
        return _err("vault not configured")
    rel = (params.get("path") or "").strip()
    if not rel:
        return _err("path is required")
    target = _VAULT / rel
    if not _in_vault(target):
        return _err("path escapes vault root")
    if not target.exists():
        resolved = _resolve_case_insensitive(rel)
        if resolved is None:
            return _err(f"file not found: {rel}")
        target = resolved
    if target.is_dir():
        return _err(f"path is a directory: {rel}")
    try:
        text = target.read_text(encoding="utf-8", errors="replace")
    except OSError as e:
        return _err(f"could not read {rel}: {e}")

    start = params.get("start_line")
    num = params.get("num_lines")
    if start is not None or num is not None:
        lines = text.splitlines()
        s = max(int(start or 1), 1) - 1  # 1-indexed inclusive
        e = s + int(num) if num is not None else len(lines)
        text = "\n".join(lines[s:e])

    return {"path": rel, "text": text or "(empty file)"}


def _protected(target):
    """The PROTECTED entry ``target`` is, or lies under, else None."""
    try:
        rel = target.resolve().relative_to(_VAULT.resolve())
    except (OSError, ValueError):
        return None
    parts = [p.lower() for p in rel.parts]
    for entry in PROTECTED:
        want = entry.split("/")
        if parts[:len(want)] == want:
            return entry
    return None


def _vault_write(params):
    """The model's tool: ``write`` minus the protected paths."""
    if _VAULT is None:
        return _err("vault not configured")
    rel = (params.get("path") or "").strip()
    if rel and _in_vault(_VAULT / rel) and _protected(_VAULT / rel):
        if _protected(_VAULT / rel) == "alfie/memory.md":
            return _err("that file is your memory: change it with memory_add, "
                        "memory_replace or memory_remove")
        return _err(f"{rel} is not yours to overwrite; write notes somewhere "
                    "else, such as notes/")
    return write(rel, params.get("content"))


def _write_whole(target, data):
    """Put ``data`` at ``target`` so a reader sees the old file or the new one.

    Written beside the target, synced, then renamed over it. Writing in place
    truncates first: a power cut then (the Orin lost power without a shutdown
    on 2026-12-17) leaves a shorter file, and a cut ``memory/entities.yaml``
    still parses as a smaller table 12 times out of 16, which the next save
    makes permanent. The temporary name does not end in ``.md``, so the search
    index never picks it up.
    """
    tmp = target.with_name(f".{target.name}.tmp")
    with open(tmp, "w", encoding="utf-8") as fh:
        fh.write(data)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, target)


def write(rel, content):
    """Write ``content`` to the vault-relative path ``rel`` (the agent's own
    writes: memory, facts, episode notes). Result dict as the tool's."""
    if _VAULT is None:
        return _err("vault not configured")
    rel = (rel or "").strip()
    if not rel:
        return _err("path is required")
    if content is None:
        return _err("content is required")
    target = _VAULT / rel
    if not _in_vault(target):
        return _err("path escapes vault root")
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        data = str(content)
        _write_whole(target, data)
    except OSError as e:
        return _err(f"could not write {rel}: {e}")
    byte_count = len(data.encode("utf-8"))
    _audit_write(rel, byte_count)
    return {"success": True, "path": rel, "bytes": byte_count}


# --- MCP-shaped module interface (sync, in-process) ---
# Mirrors lloyd's agent_mcp modules so these tools can be lifted behind an MCP
# server later without a rewrite: same list_tools()/call_tool(name, args) shape.

_TOOLS = [
    {
        "name": "vault_read",
        "description": (
            "Read a note from the vault by its vault-relative path (e.g. "
            "'notes/todo.md'); start_line/num_lines read just a slice."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "path": {"type": "string",
                         "description": "Path relative to the vault root."},
                "start_line": {"type": "integer",
                               "description": "1-indexed first line (optional)."},
                "num_lines": {"type": "integer",
                              "description": "Number of lines to read (optional)."},
            },
            "required": ["path"],
        },
    },
    {
        "name": "vault_write",
        "description": (
            "Create or overwrite a note at a vault-relative path with the full "
            "file content; parent folders are created as needed."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "path": {"type": "string",
                         "description": "Path relative to the vault root."},
                "content": {"type": "string",
                            "description": "Full text content to write."},
            },
            "required": ["path", "content"],
        },
    },
]

_HANDLERS = {
    "vault_read": _vault_read,
    "vault_write": _vault_write,
}


def list_tools():
    return list(_TOOLS)


def call_tool(name, arguments):
    handler = _HANDLERS.get(name)
    if handler is None:
        return _err(f"unknown tool: {name}")
    return handler(arguments or {})
