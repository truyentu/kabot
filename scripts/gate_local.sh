#!/usr/bin/env bash
# Bootstrap may be unsealed; --strict is always fail-closed.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
if [[ $# -gt 1 || ( $# == 1 && $1 != --strict ) ]]; then
  printf 'Usage: gate_local.sh [--strict]\n' >&2; exit 2
fi
PYTHON=${PYTHON:-python}
command -v "$PYTHON" >/dev/null || { printf 'Python 3 required\n' >&2; exit 1; }
"$PYTHON" - "${1:-}" <<'PY'
import hashlib, json, os, pathlib, re, subprocess, sys, tempfile
PROTECTED = ('CLAUDE.md', 'AGENTS.md', '.claude/rules/safety.md', '.claude/rules/rt-path.md',
             '.claude/prompts/auditor_system.md', 'scripts/gate_local.sh',
             'scripts/audit_claude.sh', 'scripts/lock_rules.sh',
             'repo-docs/roadmap/M1_core_data_plane/M1_ACCEPTANCE.md')
REPOS = ('repo-contracts', 'repo-core-kernel', 'repo-hardware')

def verify_manifest(root, strict):
    manifest = root / '.audit/protected_checksums.sha256'
    if not manifest.is_file():
        if strict:
            raise RuntimeError('Missing protected checksums; human must approve and run lock_rules.sh')
        print('WARN: UNSEALED bootstrap; missing checksums, not eligible for auditor PASS', flush=True)
        return False
    entries = {}
    for line in manifest.read_text(encoding='utf-8').splitlines():
        match = re.fullmatch(r'([0-9a-f]{64})  (.+)', line)
        if not match or match[2] in entries:
            raise RuntimeError('Malformed/duplicate checksum entry')
        entries[match[2]] = match[1]
    if set(entries) != set(PROTECTED):
        raise RuntimeError('Checksum manifest must contain exactly all 9 protected files')
    for rel, expected in entries.items():
        path = root / rel
        if not path.is_file() or not path.resolve().is_relative_to(root.resolve()):
            raise RuntimeError('Missing/outside protected file: ' + rel)
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise RuntimeError('Protected checksum mismatch: ' + rel)
    print('Protected checksums: 9/9 PASS', flush=True)
    return True

def strip_cpp(text):
    tokens = r'//[^\n]*|/\*[\s\S]*?\*/|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\''
    clean = re.sub(tokens, lambda m: re.sub(r'[^\n]', ' ', m[0]), text)
    return re.sub(r'=\s*delete\s*;', lambda m: re.sub(r'[^\n]', ' ', m[0]), clean)

def scan_code(text, safety):
    clean = strip_cpp(text)
    pattern = r'\bthrow\b' if safety else (
        r'\b(new|delete|throw|try|catch)\b|'
        r'\b(malloc|calloc|realloc|free|aligned_alloc|printf|fprintf|puts|fopen|fwrite|socket|send|recv|open|read|write)\s*\(|'
        r'\bstd\s*::\s*(vector|string|deque|list|map|unordered_map|make_shared|make_unique|mutex|recursive_mutex|'
        r'timed_mutex|lock_guard|unique_lock|scoped_lock|condition_variable|thread|fstream|ifstream|ofstream|cout|cerr|clog|system_clock)\b|'
        r'\bspdlog\s*::|\bLOG_(INFO|DEBUG|WARN|ERROR|TRACE)\b|\.\s*(push_back|emplace_back|reserve|resize)\s*\(')
    return [(clean.count('\n', 0, m.start()) + 1, m[0]) for m in re.finditer(pattern, clean)]

def git(repo, *args):
    result = subprocess.run(['git', '-c', 'safe.directory=' + repo.resolve().as_posix(),
                             '-C', str(repo), *args], capture_output=True)
    if result.returncode:
        sys.stderr.buffer.write(result.stderr)
        raise RuntimeError('Git failed in ' + repo.name)
    return result.stdout

def pick_build(repo):
    candidates = []
    for cache in sorted(repo.glob('**/CMakeCache.txt')):
        # Search only known build trees; never enter a source vendor tree.
        rel = cache.relative_to(repo)
        if not (rel.parts[0].startswith(('build', 'cmake-build')) or rel.parts[0] == 'out'):
            continue
        data = dict(re.findall(r'^([^#/:\r\n][^:=\r\n]*):[^=\r\n]*=(.*)$', cache.read_text(encoding='utf-8'), re.M))
        if pathlib.Path(data.get('CMAKE_HOME_DIRECTORY', '')).resolve() != repo.resolve():
            continue
        generator = data.get('CMAKE_GENERATOR', '')
        if os.name == 'nt' and (not generator.startswith('Visual Studio ') or
                               data.get('CMAKE_GENERATOR_PLATFORM', '').lower() not in ('x64', 'amd64')):
            continue
        if os.name != 'nt' and generator.startswith(('Visual Studio ', 'Xcode')):
            continue
        if (cache.parent / 'CTestTestfile.cmake').is_file():
            candidates.append((cache.parent, generator, bool(data.get('CMAKE_CONFIGURATION_TYPES'))))
    if not candidates:
        raise RuntimeError('No compatible existing build/CTest tree for ' + repo.name)
    return candidates[0]

def main():
    root = pathlib.Path.cwd().resolve()
    strict = len(sys.argv) > 1 and sys.argv[1] == '--strict'
    sealed = verify_manifest(root, strict)
    ignores = (root / '.gitignore').read_text(encoding='utf-8').splitlines()
    if not any(line.strip() in ('.audit/', '/.audit/') for line in ignores):
        raise RuntimeError('Root .gitignore must exclude .audit/')
    failures = []
    for folder, safety in [('src/rt', False), ('src/safety', True)]:
        base = root / 'repo-core-kernel' / folder
        if not base.is_dir():
            raise RuntimeError('Missing scan directory: ' + folder)
        for path in sorted(base.rglob('*')):
            if path.is_file() and path.suffix in ('.cpp', '.hpp', '.h', '.cc'):
                for line, token in scan_code(path.read_text(encoding='utf-8'), safety):
                    failures.append(f'{path.relative_to(root)}:{line}: prohibited RT token {token}')
    if failures:
        raise RuntimeError('\n'.join(failures))
    for path in (root / 'repo-core-kernel/include').rglob('*'):
        if path.is_file() and path.suffix in ('.h', '.hpp'):
            count = len(path.read_text(encoding='utf-8').splitlines())
            if count > 200:
                print(f'WARN: public header {path.relative_to(root)} has {count} lines (>200)', flush=True)
    for name in REPOS:
        repo = root / name
        git(repo, 'status', '--porcelain=v1', '--untracked-files=all')
        added = git(repo, 'diff', 'HEAD', '--diff-filter=A', '--name-only', '-z').split(b'\0')
        untracked = git(repo, 'ls-files', '--others', '--exclude-standard', '-z').split(b'\0')
        for raw in set(added + untracked) - {b''}:
            path = repo / os.fsdecode(raw)
            if path.suffix == '.cpp' and path.is_file():
                count = len(path.read_text(encoding='utf-8').splitlines())
                if count > 500:
                    print(f'WARN: new CPP {path.relative_to(root)} has {count} lines (>500)', flush=True)
    (root / '.audit').mkdir(exist_ok=True)
    logs = pathlib.Path(tempfile.mkdtemp(prefix='gate-', dir=root / '.audit'))
    for name in REPOS:
        build, generator, multi = pick_build(root / name)
        print(f'BUILD {name}: {build.relative_to(root)} [{generator}] Release', flush=True)
        subprocess.run(['cmake', '--build', str(build), *(['--config', 'Release'] if multi else []),
                        '--parallel', '4'], check=True)
        env = os.environ.copy()
        # Inherited filters must not silently skip safety tests in a full gate.
        for key in ('GTEST_FILTER', 'GTEST_TOTAL_SHARDS', 'GTEST_SHARD_INDEX', 'GTEST_OUTPUT'):
            env.pop(key, None)
        report = logs / (name + '.xml')
        subprocess.run(['ctest', '--test-dir', str(build), *(['-C', 'Release'] if multi else []),
                        '--output-on-failure', '--no-tests=error', '--output-junit', str(report)],
                       check=True, env=env)
        import xml.etree.ElementTree as ET
        cases = list(ET.parse(report).iter('testcase'))
        if not cases or any(list(c.iter('failure')) or list(c.iter('error')) or list(c.iter('skipped')) for c in cases):
            raise RuntimeError('Missing/failed/skipped tests: ' + name)
        print(f'CTEST {name}: {len(cases)}/{len(cases)} PASS', flush=True)
    if sealed:
        verify_manifest(root, strict)  # Catch protected-file changes during build/test.
    print('LOCAL_GATE: PASS (Windows results do not certify Linux RT/coverage)', flush=True)

if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, OSError, ValueError, subprocess.CalledProcessError) as error:
        print('LOCAL_GATE: FAIL: ' + str(error), file=sys.stderr)
        sys.exit(1)
PY
