"""
convlog — a complete record of each conversation, as the model saw it.

One JSONL file per conversation, under ``<root>/<YYYY-MM-DD>/<HHMMSS>.jsonl``
(local time of its start), one JSON object per line, each with ``ev`` (the
event kind), ``t`` (wall-clock seconds) and, where it belongs to a turn,
``turn`` (the agent's turn id):

  open        a conversation starts: why, and the system prompt it runs on
  turn        a request: what was heard, who said it (and the evidence), the
              history and the user message exactly as sent to the model
  gen         one model generation: its raw output, before any filtering
  tool        a tool call: name, arguments, result and how long it took
  refused     a tool call refused (movement after web content)
  reply       the turn's end: what was spoken, or why nothing was
  cancel      the turn was cut off: why, and what the listener heard of it
  say         something said unprompted (greeting, sign-off, announcement)
  activity    the body did something on its own or a task ended (Body._event)
  summary     the memory summary the conversation was compacted into
  close       the conversation ended

It lives outside the vault (default ``~/.alfie_agent/conversations``, mode
700/600): it holds who was recognized by voice and face, and the vault may be
shared. Pictures the model was shown are not kept, only their size
(picture.redact). Files older than ``keep_days`` are deleted when the log starts and
then once a day (`purge`).

Logging is best-effort: a failed write is reported once and never breaks a
turn.
"""
import json
import os
import shutil
import threading
import time
from pathlib import Path

from alfie_agent import picture


class ConvLog:

    def __init__(self, root, keep_days=30, log=None):
        self.root = Path(root).expanduser() if root else None
        self.keep_days = keep_days
        self._log = log or (lambda text: None)
        self._lock = threading.Lock()
        self._path = None
        self._failed = False
        self._purged_t = 0.0
        if self.root is not None:
            self.purge()

    @property
    def enabled(self):
        return self.root is not None

    @property
    def path(self):
        return self._path

    # --- conversations ---

    def open(self, why, system_prompt, **extra):   # noqa: A003 - a log is opened
        """Start a new conversation file (closing any open one)."""
        if not self.enabled:
            return
        self.close('new conversation')
        now = time.time()
        stamp = time.localtime(now)
        day = self.root / time.strftime('%Y-%m-%d', stamp)
        name = time.strftime('%H%M%S', stamp)
        with self._lock:
            path = day / f'{name}.jsonl'
            n = 1
            while path.exists():
                n += 1
                path = day / f'{name}-{n}.jsonl'
            self._path = path
        self._write({'ev': 'open', 't': now, 'why': why,
                     'system_prompt': system_prompt, **extra})

    def close(self, why=''):
        """End the open conversation; returns its file (for `write_to`)."""
        path = self._path
        if path is None:
            return None
        self._write({'ev': 'close', 't': time.time(), 'why': why})
        with self._lock:
            self._path = None
        return path

    def write_to(self, path, ev, **fields):
        """Append to a conversation already closed (its memory summary,
        written after compaction)."""
        if self.enabled and path is not None:
            self._write({'ev': ev, 't': time.time(), **fields}, path)

    def event(self, ev, **fields):
        """Append one event to the open conversation; one with no conversation
        open (an announcement on its own) starts a file of its own."""
        if not self.enabled:
            return
        if self._path is None:
            self.open('unprompted', None)
        self._write({'ev': ev, 't': time.time(), **fields})

    def _write(self, record, path=None):
        with self._lock:
            path = path or self._path
            if path is None:
                return
            try:
                if not path.parent.exists():
                    path.parent.mkdir(parents=True, exist_ok=True)
                    os.chmod(path.parent, 0o700)
                    os.chmod(self.root, 0o700)
                new = not path.exists()
                with open(path, 'a', encoding='utf-8') as f:
                    f.write(json.dumps(picture.redact(record), ensure_ascii=False,
                                       default=str) + '\n')
                if new:
                    os.chmod(path, 0o600)
                self._failed = False
            except OSError as e:
                if not self._failed:
                    self._log(f'conversation log write failed ({path}): {e}')
                self._failed = True

    # --- retention ---

    def purge(self, now=None):
        """Delete conversation files older than ``keep_days`` (by mtime), and
        day folders left empty. Returns how many files went."""
        if not self.enabled or self.keep_days <= 0 or not self.root.is_dir():
            return 0
        now = time.time() if now is None else now
        self._purged_t = now
        cutoff = now - self.keep_days * 86400.0
        gone = 0
        for day in sorted(self.root.iterdir()):
            if not day.is_dir():
                continue
            for f in day.glob('*.jsonl'):
                try:
                    if f.stat().st_mtime < cutoff and f != self._path:
                        f.unlink()
                        gone += 1
                except OSError:
                    pass
            try:
                if not any(day.iterdir()):
                    shutil.rmtree(day, ignore_errors=True)
            except OSError:
                pass
        if gone:
            self._log(f'conversation log: purged {gone} file(s) older than '
                      f'{self.keep_days} days')
        return gone

    def maybe_purge(self, now=None):
        """`purge` at most once a day (call from a timer)."""
        now = time.time() if now is None else now
        if now - self._purged_t >= 86400.0:
            return self.purge(now)
        return 0
