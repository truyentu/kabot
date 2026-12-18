#!/usr/bin/env bash
# USER-APPROVED ONLY: human or Codex delegated under AGENTS.md section 4.
# Archive an existing manifest under a unique name first; never reset audit history/budget.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
PYTHON=${PYTHON:-python}
command -v "$PYTHON" >/dev/null || { printf 'Python 3 required\n' >&2; exit 1; }
"$PYTHON" - <<'PY'
import hashlib, pathlib, sys
PROTECTED = ('CLAUDE.md', 'AGENTS.md', '.claude/rules/safety.md', '.claude/rules/rt-path.md',
             '.claude/prompts/auditor_system.md', 'scripts/gate_local.sh',
             'scripts/audit_claude.sh', 'scripts/lock_rules.sh',
             'repo-docs/roadmap/M1_core_data_plane/M1_ACCEPTANCE.md')

def main():
    root = pathlib.Path.cwd().resolve()
    entries = []
    for rel in PROTECTED:
        path = root / rel
        if not path.is_file() or not path.resolve().is_relative_to(root):
            raise RuntimeError('Missing/outside protected file: ' + rel)
        entries.append(hashlib.sha256(path.read_bytes()).hexdigest() + '  ' + rel + '\n')
    directory = root / '.audit'
    directory.mkdir(exist_ok=True)
    # Exclusive create: never silently replace a baseline or reset review rounds.
    with (directory / 'protected_checksums.sha256').open('x', encoding='utf-8', newline='\n') as handle:
        handle.writelines(entries)
    print('SEALED: .audit/protected_checksums.sha256 (9 protected files)')

if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, OSError) as error:
        print('LOCK FAILED: ' + str(error), file=sys.stderr)
        sys.exit(2)
PY
