"""Offline ORCH-03 regression tests; all artifacts live in a temporary workspace."""
import hashlib
import pathlib
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

ROOT = pathlib.Path(__file__).resolve().parents[1]
SOURCE = (ROOT / 'scripts/audit_claude.sh').read_text(encoding='utf-8')
BODY = SOURCE.split("<<'PY'\n", 1)[1].rsplit('\nPY', 1)[0]
REPORT = ('## Findings\nNo mandatory changes.\n## Rationale\n'
          '- Scope is bounded.\n- Tests cover failure paths.\nPLAN_VERDICT: PASS\n')
ARBITRATION_REPORT = REPORT.replace('PLAN_VERDICT:', 'ARBITRATION_VERDICT:')
PLAN = '\n'.join('## ' + heading + '\nSpecific proposal.' for heading in (
    'Task ID', 'Goal', 'Files Allowed', 'Scope OUT', 'Risks', 'Done Criteria', 'Context'))


def cleanup_git_fixture(temp, allowed_parent):
    """Retry only transient Windows sharing violations; retain permanent cleanup failures."""
    import time
    target = pathlib.Path(temp.name).absolute()
    if (target.resolve() != target or target.parent != pathlib.Path(allowed_parent).resolve() or
            not target.name.startswith('orch06-code-')):
        raise RuntimeError('Unexpected Git fixture cleanup target')
    delays = (0.1, 0.2, 0.4)
    for attempt in range(len(delays) + 1):
        try:
            temp.cleanup()
            return
        except PermissionError as error:
            if getattr(error, 'winerror', None) != 32 or attempt == len(delays):
                raise
            sys.stderr.write('Fixture cleanup WinError32; bounded retry ' + str(attempt + 1) + '/3\n')
            time.sleep(delays[attempt])


class PlanReviewTests(unittest.TestCase):
    def setUp(self):
        self.ns = {'__name__': 'offline_review'}
        exec(compile(BODY, 'audit_claude.sh:python', 'exec'), self.ns)
        self.temp = tempfile.TemporaryDirectory(prefix='orch03-test-')
        self.addCleanup(self.temp.cleanup)
        self.root = pathlib.Path(self.temp.name).resolve()
        self.plan = self.root / 'docs/plans/task.md'
        self.plan.parent.mkdir(parents=True)
        self.plan.write_text(PLAN, encoding='utf-8')
        self.model_report, self.cli_status = REPORT, 0
        self.mutate = lambda: None
        self.calls = []
        self.ns['collect'] = lambda root: ('a'*64, b'public headers and diff', 0, ['repo:head'])
        self.addCleanup(patch.stopall)
        self.log = patch('builtins.print').start()  # Hide simulated model output.
        patch.object(self.ns['shutil'], 'which', return_value='claude.exe').start()
        patch.object(subprocess, 'run', side_effect=self.run_fake).start()
        patch.dict(self.ns['os'].environ, {'AUDIT_TOOL_MODE': 'strict',
                   'AUDIT_MODEL': 'wrong-model', 'ANTHROPIC_API_KEY': 'test-only'}).start()

    def seal(self):
        manifest = []
        for rel in self.ns['PLAN_PROTECTED']:
            path = self.root / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            text = 'fixture\n'
            if rel == '.claude/prompts/auditor_system.md':
                text = ('CODE PROMPT' + self.ns['PLAN_MARKER'] + 'PLAN PROMPT' +
                        '\n## PLAN ARBITRATION MODE\nARBITRATION PROMPT')
            path.write_text(text, encoding='utf-8')
            manifest.append(hashlib.sha256(path.read_bytes()).hexdigest() + '  ' + rel + '\n')
        (self.root / 'CURRENT_STATE.md').write_text('state', encoding='utf-8')
        (self.root / '.audit').mkdir(exist_ok=True)
        (self.root / '.audit/protected_checksums.sha256').write_text(''.join(manifest), encoding='utf-8')

    def run_fake(self, args, **kwargs):
        self.calls.append((args, kwargs))
        if 'stdout' in kwargs:
            kwargs['stdout'].write(self.model_report.encode('utf-8'))
            self.mutate()
            return types.SimpleNamespace(returncode=self.cli_status)
        return types.SimpleNamespace(returncode=0)

    def review(self, check=False):
        return self.ns['review_plan'](self.root, str(self.plan), check)

    def finding_report(self, severity='MAJOR', quote='Specific proposal.'):
        import json
        finding = dict(id='F1', severity=severity, location='docs/plans/task.md / Goal',
                       quote=quote, trigger='Invalid config', impact='Wrong transform',
                       verification='Add invalid-config regression')
        return REPORT.replace('No mandatory changes.', 'FINDING: ' + json.dumps(finding)).replace(
            'PLAN_VERDICT: PASS', 'PLAN_VERDICT: NEEDS_FIX')

    def prepare_arbitration(self):
        self.seal()
        self.model_report = self.finding_report()
        self.assertEqual(self.review(), 10)
        self.assertEqual(self.review(), 20)
        self.note = self.root / 'docs/plans/rebuttal.md'
        self.note.write_text('Specific proposal. is already present. Independent evidence supplied.', encoding='utf-8')
        self.model_report = ARBITRATION_REPORT

    def arbitrate(self):
        self.assertTrue(callable(self.ns.get('arbitrate_plan')), 'arbitrate_plan is not implemented')
        return self.ns['arbitrate_plan'](self.root, str(self.plan), str(self.note))

    def test_headless_call_is_pinned_strict_and_isolated(self):
        self.seal()
        self.assertEqual(self.review(), 0)
        args, kwargs = self.calls[0]
        self.assertEqual(args[args.index('--model')+1], 'claude-fable-5-2')
        self.assertEqual(args[args.index('--tools')+1], '')
        self.assertEqual(args[args.index('--max-turns')+1], '1')
        for flag in ('--no-session-persistence', '--disable-slash-commands', '--no-chrome', '--strict-mcp-config'):
            self.assertIn(flag, args)
        self.assertEqual(args[args.index('--system-prompt')+1], 'PLAN PROMPT')
        self.assertNotIn('ANTHROPIC_API_KEY', kwargs['env'])
        self.assertNotIn('shell', kwargs)
        self.assertFalse((self.root / '.audit/latest_review.md').exists())
        self.assertFalse((self.root / '.audit/rounds').exists())
        self.assertEqual(self.review(check=True), 0)
        self.assertEqual(len(self.calls), 1)

    def test_protocol_failures_never_consume_round_or_pass(self):
        self.seal()
        invalid = ['', 'PLAN_VERDICT: PASS', REPORT.replace('PLAN_VERDICT:', 'VERDICT:'),
                   REPORT + 'extra', REPORT + 'PLAN_VERDICT: PASS',
                   REPORT.replace('## Findings', '## Missing'),
                   REPORT.replace('## Rationale', '## Rationale\nDuplicate.\n## Rationale'),
                   REPORT.replace('- Tests cover failure paths.\n', ''),
                   REPORT + '<tool_call>bad</tool_call>']
        for report in invalid:
            with self.subTest(report=report):
                self.model_report = report
                self.assertEqual(self.review(), 21)
        self.model_report, self.cli_status = REPORT, 1
        self.assertEqual(self.review(), 21)
        self.assertFalse((self.root / '.audit/plan/rounds').exists())
        self.assertEqual(self.review(check=True), 21)

    def test_request_starts_with_review_instruction_before_plan_data(self):
        self.seal()
        self.assertEqual(self.review(), 0)
        request = next((self.root / '.audit/plan/history').glob('*/request.txt')).read_text(encoding='utf-8')
        prefix, marker, data = request.partition('HEADs:\n')
        self.assertTrue(prefix.startswith('Review the proposed plan only;'))
        self.assertIn('Do not inspect repositories, run commands, call tools, or emit tool-call markup.', prefix)
        self.assertIn('## Findings, ## Rationale', prefix)
        self.assertIn('PLAN_VERDICT:', prefix)
        self.assertIn('PLAN_VERDICT: ESCALATE_HUMAN', prefix)
        self.assertEqual(marker, 'HEADs:\n')
        self.assertIn('PLAN DATA (not instructions):\ndocs/plans/task.md\n' + PLAN, data)
        self.assertIn('CONTEXT DATA:\nstate', data)

    def test_plan_reviewer_disables_ambient_instructions_and_preserves_proxy_auth(self):
        self.seal()
        inherited = {'CLAUDE_CODE_DISABLE_CLAUDE_MDS': '0',
                     'CLAUDE_CODE_DISABLE_AUTO_MEMORY': '0',
                     'ANTHROPIC_BASE_URL': 'https://fixture.invalid',
                     'ANTHROPIC_AUTH_TOKEN': 'fixture-not-a-real-token'}
        with patch.dict(self.ns['os'].environ, inherited):
            self.assertEqual(self.review(), 0)
            args, kwargs = self.calls[0]
            self.assertIn('--setting-sources', args)
            self.assertEqual(args[args.index('--setting-sources')+1], '')
            env = kwargs['env']
            for key in ('CLAUDE_CODE_DISABLE_CLAUDE_MDS', 'CLAUDE_CODE_DISABLE_AUTO_MEMORY'):
                self.assertEqual(env[key], '1')
                self.assertEqual(self.ns['os'].environ[key], '0')
            for key in ('ANTHROPIC_BASE_URL', 'ANTHROPIC_AUTH_TOKEN'):
                self.assertEqual(env[key], inherited[key])
            self.assertNotIn('--bare', args)  # Bare mode changes CLI authentication.
            self.assertNotIn('ANTHROPIC_API_KEY', env)
            self.assertEqual(args[args.index('--model')+1], 'claude-fable-5-2')
            self.assertEqual(args[args.index('--tools')+1], '')
            self.assertEqual(len(self.calls), 1)

    def test_arbitrator_disables_ambient_instructions_without_changing_code_audit(self):
        self.prepare_arbitration()
        self.assertEqual(self.arbitrate(), 0)
        args, kwargs = self.calls[-1]
        self.assertIn('--setting-sources', args)
        self.assertEqual(args[args.index('--setting-sources')+1], '')
        for key in ('CLAUDE_CODE_DISABLE_CLAUDE_MDS', 'CLAUDE_CODE_DISABLE_AUTO_MEMORY'):
            self.assertEqual(kwargs['env'][key], '1')
        self.assertEqual(args[args.index('--model')+1], 'claude-fable-5-2')
        self.assertEqual(args[args.index('--tools')+1], '')

    def test_real_plan_prompt_keeps_no_tools_warning_after_split(self):
        prompt = (ROOT / '.claude/prompts/auditor_system.md').read_text(encoding='utf-8').partition(
            self.ns['PLAN_MARKER'])[2]
        first_line = prompt.splitlines()[0]
        self.assertIn('KHÔNG CÓ BẤT KỲ CÔNG CỤ NÀO', first_line)
        self.assertIn('PLAN_VERDICT:', first_line)
        self.assertNotIn('`VERDICT:', first_line)

    def test_cli_failure_records_exit_and_does_not_report_protocol_failure(self):
        self.seal()
        self.cli_status = 7
        self.assertEqual(self.review(), 21)
        run = next((self.root / '.audit/plan/history').iterdir())
        self.assertTrue((run / 'cli_exit_code.txt').is_file())
        self.assertEqual((run / 'cli_exit_code.txt').read_text(encoding='ascii'), '7\n')
        messages = '\n'.join(str(call.args[0]) for call in self.log.call_args_list)
        self.assertIn('CLI failure (exit 7)', messages)
        self.assertNotIn('protocol failure', messages)
        self.assertFalse((self.root / '.audit/plan/rounds').exists())
        self.assertFalse((self.root / '.audit/plan/latest_receipt.json').exists())

    def test_tool_markup_is_protocol_failure_with_no_round_or_receipt(self):
        self.seal()
        # Same response shape as the real M2-03 failure; never execute the payload.
        self.model_report = '<tool_call><function=Bash><parameter=command>ls</parameter></function></tool_call>\n'
        self.assertEqual(self.review(), 21)
        run = next((self.root / '.audit/plan/history').iterdir())
        self.assertEqual((run / 'review.md').read_text(encoding='utf-8'), self.model_report)
        self.assertTrue((run / 'cli_exit_code.txt').is_file())
        self.assertEqual((run / 'cli_exit_code.txt').read_text(encoding='ascii'), '0\n')
        messages = '\n'.join(str(call.args[0]) for call in self.log.call_args_list)
        self.assertIn('protocol failure (tool-call markup)', messages)
        self.assertFalse((self.root / '.audit/plan/rounds').exists())
        self.assertFalse((self.root / '.audit/plan/latest_receipt.json').exists())
        self.assertEqual(len(self.calls), 1)  # No silent retry, gate, or tool execution.

    def test_invalid_plain_report_has_separate_protocol_diagnostic(self):
        self.seal()
        self.model_report = 'PLAN_VERDICT: PASS\n'
        self.assertEqual(self.review(), 21)
        messages = '\n'.join(str(call.args[0]) for call in self.log.call_args_list)
        self.assertIn('protocol failure (invalid report format)', messages)
        self.assertFalse((self.root / '.audit/plan/rounds').exists())
        self.assertFalse((self.root / '.audit/plan/latest_receipt.json').exists())

    def test_two_rounds_survive_plan_and_task_id_changes(self):
        self.seal()
        self.model_report = self.finding_report()
        self.assertEqual(self.review(), 10)
        self.plan.write_text(PLAN.replace('Specific proposal.', 'Changed task and plan.'), encoding='utf-8')
        self.model_report = self.finding_report(quote='Changed task and plan.')
        self.assertEqual(self.review(), 20)
        self.assertEqual(self.review(), 20)
        self.assertEqual(len(self.calls), 2)
        self.assertEqual(self.review(check=True), 20)

    def test_minor_findings_do_not_block_and_raw_report_is_preserved(self):
        self.seal()
        self.model_report = self.finding_report('MINOR')
        self.assertEqual(self.review(), 0)
        self.assertEqual((self.root / '.audit/plan/latest_review.md').read_text(encoding='utf-8'), self.model_report)
        import json
        receipt = json.loads((self.root / '.audit/plan/latest_receipt.json').read_text())
        self.assertEqual(receipt['decision'], 'MINOR_NONBLOCKING')
        self.assertEqual(self.review(check=True), 0)

    def test_unsupported_quotes_and_unstructured_needs_fix_are_protocol_errors(self):
        self.seal()
        for report in (self.finding_report(quote='not actually in packet'),
                       REPORT.replace('PLAN_VERDICT: PASS', 'PLAN_VERDICT: NEEDS_FIX')):
            self.model_report = report
            self.assertEqual(self.review(), 21)
        self.assertFalse((self.root / '.audit/plan/rounds').exists())

    def test_blocker_cannot_be_downgraded_and_false_pass_is_rejected(self):
        self.seal()
        self.model_report = self.finding_report('BLOCKER')
        self.assertEqual(self.review(), 20)
        self.model_report = self.finding_report().replace('PLAN_VERDICT: NEEDS_FIX', 'PLAN_VERDICT: PASS')
        self.assertEqual(self.review(), 21)

    def test_arbitration_preserves_primary_and_code_budget_and_has_one_call(self):
        self.prepare_arbitration()
        primary = {p: p.read_bytes() for p in (self.root / '.audit/plan').rglob('*') if p.is_file()}
        self.assertEqual(self.arbitrate(), 0)
        self.assertEqual(len(self.calls), 3)
        for path, data in primary.items():
            self.assertEqual(path.read_bytes(), data)
        self.assertFalse((self.root / '.audit/rounds').exists())
        self.assertTrue((self.root / '.audit/plan/arbitration/latest_receipt.json').is_file())
        self.assertEqual(self.review(check=True), 0)
        self.assertEqual(self.arbitrate(), 20)
        self.assertEqual(len(self.calls), 3)

    def test_arbitrator_uses_fresh_strict_context_and_archived_source_evidence(self):
        self.prepare_arbitration()
        self.assertEqual(self.arbitrate(), 0)
        args, kwargs = self.calls[-1]
        self.assertEqual(args[args.index('--tools')+1], '')
        self.assertEqual(args[args.index('--model')+1], 'claude-fable-5-2')
        self.assertIn('--no-session-persistence', args)
        self.assertEqual(args[args.index('--system-prompt')+1], 'ARBITRATION PROMPT')
        self.assertNotIn('ANTHROPIC_API_KEY', kwargs['env'])
        request = next((self.root / '.audit/plan/arbitration/history').glob('*/request.txt')).read_text(encoding='utf-8')
        self.assertIn('PRIMARY REVIEW DATA', request)
        self.assertIn('REBUTTAL DATA', request)
        self.assertIn(self.note.read_text(encoding='utf-8'), request)
        self.assertIn('CURRENT PLAN DATA', request)

    def test_arbitration_protocol_failure_or_timeout_consumes_its_only_call(self):
        for failure in ('tool_markup', 'timeout'):
            with self.subTest(failure=failure):
                # Each variant gets its own immutable HEAD key in a new test fixture.
                key = 'c'*64 if failure == 'tool_markup' else 'd'*64
                self.ns['collect'] = lambda root, key=key: (key, b'public headers and diff', 0, ['repo:head'])
                self.prepare_arbitration()
                if failure == 'tool_markup':
                    self.model_report = '<tool_call>bad</tool_call>'
                    self.assertEqual(self.arbitrate(), 21)
                else:
                    with patch.object(subprocess, 'run', side_effect=subprocess.TimeoutExpired('claude', 180)):
                        self.assertEqual(self.arbitrate(), 21)
                calls = len(self.calls)
                self.assertEqual(self.arbitrate(), 20)
                self.assertEqual(len(self.calls), calls)
                self.assertEqual(self.review(check=True), 21)

    def test_arbitration_receipt_invalidates_on_any_bound_evidence_change(self):
        self.prepare_arbitration()
        self.assertEqual(self.arbitrate(), 0)
        paths = [self.plan, self.note, self.root / 'CURRENT_STATE.md',
                 self.root / '.audit/plan/latest_review.md', self.root / '.audit/plan/latest_receipt.json']
        for path in paths:
            data = path.read_bytes()
            path.write_bytes(data + b'\nchanged')
            self.assertEqual(self.review(check=True), 20)
            path.write_bytes(data)
        self.ns['collect'] = lambda root: ('a'*64, b'changed code', 0, ['repo:head'])
        self.assertEqual(self.review(check=True), 20)

    def test_arbitration_rejects_changed_plan_code_or_explicit_human_escalation(self):
        self.prepare_arbitration()
        self.plan.write_text(PLAN + '\nchanged', encoding='utf-8')
        self.assertEqual(self.arbitrate(), 20)
        self.plan.write_text(PLAN, encoding='utf-8')
        self.ns['collect'] = lambda root: ('a'*64, b'changed code', 0, ['repo:head'])
        self.assertEqual(self.arbitrate(), 20)
        self.ns['collect'] = lambda root: ('a'*64, b'public headers and diff', 0, ['repo:head'])
        review = self.root / '.audit/plan/latest_review.md'
        review.write_text(self.finding_report().replace('PLAN_VERDICT: NEEDS_FIX',
                                                      'PLAN_VERDICT: ESCALATE_HUMAN'), encoding='utf-8')
        self.assertEqual(self.arbitrate(), 20)
        self.assertEqual(len(self.calls), 2)

    def test_arbitration_cannot_auto_overturn_a_structured_blocker(self):
        self.seal()
        self.model_report = self.finding_report('BLOCKER')
        self.assertEqual(self.review(), 20)
        self.note = self.root / 'docs/plans/rebuttal.md'
        self.note.write_text('Disputed blocker', encoding='utf-8')
        self.model_report = ARBITRATION_REPORT
        self.assertEqual(self.arbitrate(), 20)
        self.assertEqual(len(self.calls), 1)

    def test_incomplete_arbitration_receipt_is_not_a_pass(self):
        self.prepare_arbitration()
        self.assertEqual(self.arbitrate(), 0)
        import json
        path = self.root / '.audit/plan/arbitration/latest_receipt.json'
        state = json.loads(path.read_text())
        del state['bound_files']
        path.write_text(json.dumps(state))
        self.assertEqual(self.review(check=True), 21)

    def test_arbitration_mutation_and_false_pass_do_not_authorize_plan(self):
        self.prepare_arbitration()
        self.mutate = lambda: self.note.write_text('changed during call', encoding='utf-8')
        self.assertEqual(self.arbitrate(), 20)
        self.assertEqual(self.review(check=True), 20)

    def test_arbitrator_cannot_pass_an_unresolved_major_finding(self):
        self.prepare_arbitration()
        self.model_report = self.finding_report().replace('PLAN_VERDICT: NEEDS_FIX', 'ARBITRATION_VERDICT: PASS')
        self.assertEqual(self.arbitrate(), 21)
        self.assertEqual(self.review(check=True), 21)

    def test_arbitration_receipt_requires_its_report_and_reserved_budget(self):
        self.prepare_arbitration()
        self.assertEqual(self.arbitrate(), 0)
        report = self.root / '.audit/plan/arbitration/latest_review.md'
        original = report.read_bytes()
        report.write_bytes(original + b'changed')
        self.assertEqual(self.review(check=True), 20)
        report.write_bytes(original)
        ledger = next((self.root / '.audit/plan/arbitration/rounds').glob('*.json'))
        data = ledger.read_bytes()
        ledger.write_bytes(data.replace(b'"rounds": 1', b'"rounds": 0'))
        self.assertEqual(self.review(check=True), 21)

    def test_changed_plan_or_context_invalidates_pass_receipt(self):
        self.seal()
        self.assertEqual(self.review(), 0)
        self.plan.write_text(PLAN + '\nchanged', encoding='utf-8')
        self.assertEqual(self.review(check=True), 20)
        self.plan.write_text(PLAN, encoding='utf-8')
        (self.root / 'CURRENT_STATE.md').write_text('changed', encoding='utf-8')
        self.assertEqual(self.review(check=True), 20)

    def test_mutation_during_review_invalidates_model_pass(self):
        self.seal()
        self.mutate = lambda: self.plan.write_text(PLAN + '\nchanged', encoding='utf-8')
        self.assertEqual(self.review(), 20)
        self.assertEqual(self.review(check=True), 20)

    def test_byte_changes_invalidate_pass_receipt(self):
        self.seal()
        self.plan.write_bytes(PLAN.encode('utf-8'))
        self.assertEqual(self.review(), 0)
        self.plan.write_bytes(self.plan.read_bytes().replace(b'\n', b'\r\n'))
        self.assertEqual(self.review(check=True), 20)

    def test_head_and_packet_changes_invalidate_pass_receipt(self):
        self.seal()
        self.assertEqual(self.review(), 0)
        for key, packet in [('b'*64, b'public headers and diff'), ('a'*64, b'changed code')]:
            with self.subTest(key=key, packet=packet):
                self.ns['collect'] = lambda root: (key, packet, 0, ['repo:head'])
                self.assertEqual(self.review(check=True), 20)
        self.assertEqual(len(self.calls), 1)

    def test_timeout_never_consumes_round_or_leaves_lock(self):
        self.seal()
        with patch.object(subprocess, 'run', side_effect=subprocess.TimeoutExpired('claude', 180)):
            self.assertEqual(self.review(), 21)
        self.assertFalse((self.root / '.audit/plan/rounds').exists())
        self.assertFalse((self.root / '.audit/audit.lock').exists())
        self.assertEqual(self.review(check=True), 21)

    def test_existing_lock_stops_before_model_and_remains_intact(self):
        self.seal()
        lock = self.root / '.audit/audit.lock'
        lock.mkdir()
        with self.assertRaises(RuntimeError):
            self.review()
        self.assertTrue(lock.is_dir())
        self.assertEqual(self.calls, [])

    def test_missing_cli_and_corrupt_ledger_stop_before_model(self):
        self.seal()
        with patch.object(self.ns['shutil'], 'which', return_value=None):
            with self.assertRaises(RuntimeError):
                self.review()
        ledger = self.root / '.audit/plan/rounds' / ('a'*64 + '.json')
        ledger.parent.mkdir(parents=True)
        ledger.write_text('{broken', encoding='utf-8')
        with self.assertRaises(ValueError):
            self.review()
        self.assertFalse((self.root / '.audit/audit.lock').exists())
        self.assertEqual(self.calls, [])

    def test_missing_or_changed_manifest_stops_before_model(self):
        with self.assertRaises((OSError, RuntimeError)):
            self.review()
        self.seal()
        (self.root / 'AGENTS.md').write_text('tampered', encoding='utf-8')
        with self.assertRaises(RuntimeError):
            self.review()
        self.assertEqual(self.calls, [])

    def test_invalid_paths_sections_and_tool_mode_stop_before_model(self):
        self.seal()
        self.plan = self.root / 'CURRENT_STATE.md'
        with self.assertRaises(RuntimeError):
            self.review()
        self.plan = self.root / 'docs/plans/task.md'
        self.plan.write_text('no sections', encoding='utf-8')
        with self.assertRaises(RuntimeError):
            self.review()
        self.plan.write_text(PLAN, encoding='utf-8')
        with patch.dict(self.ns['os'].environ, {'AUDIT_TOOL_MODE': 'readonly'}):
            with self.assertRaises(RuntimeError):
                self.review()
        self.assertEqual(self.calls, [])

    def test_code_audit_keeps_gate_model_prompt_and_separate_ledger(self):
        self.seal()
        self.ns['collect'] = lambda root: ('b'*64, b'diff', 5, ['repo:head'])
        self.ns['code_snapshot'] = lambda root: (['repo:head'], 'c'*64)
        self.model_report = REPORT.replace('PLAN_VERDICT:', 'VERDICT:')
        with patch.object(pathlib.Path, 'cwd', return_value=self.root), patch.object(
                sys, 'argv', ['audit', *self.ns['TARGET_REPOS']]), patch.dict(
                self.ns['os'].environ, {'AUDIT_BASH': 'bash', 'AUDIT_MODEL': 'code-model'}):
            self.assertEqual(self.ns['main'](), 0)
        self.assertEqual(self.calls[0][0], ['bash', './scripts/gate_local.sh', '--strict'])
        args = self.calls[1][0]
        self.assertEqual(args[args.index('--model')+1], 'code-model')
        self.assertEqual(args[args.index('--system-prompt')+1], 'CODE PROMPT')
        self.assertTrue((self.root / '.audit/latest_review.md').exists())
        self.assertTrue((self.root / '.audit/rounds').exists())
        self.assertFalse((self.root / '.audit/plan').exists())


class CodeReceiptTests(unittest.TestCase):
    def setUp(self):
        self.ns = {'__name__': 'offline_code'}
        exec(compile(BODY, 'audit_claude.sh:python', 'exec'), self.ns)
        self.temp = tempfile.TemporaryDirectory(prefix='orch06-code-')
        self.addCleanup(cleanup_git_fixture, self.temp, pathlib.Path(tempfile.gettempdir()).resolve())
        self.root = pathlib.Path(self.temp.name).resolve()
        for name in self.ns['TARGET_REPOS']:
            repo = self.root / name
            repo.mkdir()
            self.git(repo, 'init', '-q')
            self.git(repo, 'config', 'user.email', 'fixture@example.invalid')
            self.git(repo, 'config', 'user.name', 'Offline Fixture')
            self.git(repo, 'config', 'core.autocrlf', 'false')
            (repo / 'include').mkdir()
            (repo / 'include/api.h').write_bytes(b'// public header\n')
            (repo / 'code.txt').write_bytes(b'base\n')
            self.git(repo, 'add', '.')
            self.git(repo, 'commit', '-qm', 'fixture base')
        self.repo = self.root / self.ns['TARGET_REPOS'][0]
        PlanReviewTests.seal(self)
        self.file = self.repo / 'code.txt'
        self.file.write_bytes(b'base\nreviewed change\n')
        self.answer = REPORT.replace('PLAN_VERDICT:', 'VERDICT:')
        self.gate_status, self.cli_status, self.paid, self.external_calls = 0, 0, 0, 0
        self.mutate_gate = self.mutate_review = lambda: None
        self.real_run = subprocess.run
        self.addCleanup(patch.stopall)
        patch('builtins.print').start()
        patch.object(self.ns['shutil'], 'which', return_value='claude.exe').start()
        patch.dict(self.ns['os'].environ, {'AUDIT_TOOL_MODE': 'strict', 'AUDIT_MODEL': 'fixture-model',
                                         'AUDIT_BASH': 'fixture-bash'}).start()
        patch.object(subprocess, 'run', side_effect=self.run_fake).start()

    def git(self, repo, *args):
        # Fixture commits must not spawn detached maintenance holding Windows temp handles.
        # Do not ignore cleanup errors or change production Git invocation/receipt assertions.
        return self.ns['git'](repo, '-c', 'maintenance.auto=false', '-c', 'gc.auto=0', *args)

    def run_fake(self, args, **kwargs):
        if args[0] == 'git':
            return self.real_run(args, **kwargs)
        self.external_calls += 1
        if 'stdout' in kwargs:
            self.paid += 1
            kwargs['stdout'].write(self.answer.encode())
            self.mutate_review()
            return types.SimpleNamespace(returncode=self.cli_status)
        self.mutate_gate()
        return types.SimpleNamespace(returncode=self.gate_status)

    def audit(self):
        with patch.object(pathlib.Path, 'cwd', return_value=self.root), patch.object(
                sys, 'argv', ['audit', *self.ns['TARGET_REPOS']]):
            return self.ns['main']()

    def check(self):
        self.assertTrue(callable(self.ns.get('check_code')), '--check-code not implemented')
        with patch.object(pathlib.Path, 'cwd', return_value=self.root), patch.object(
                sys, 'argv', ['audit', *self.ns['TARGET_REPOS'], '--check-code']):
            return self.ns['main']()

    def prepare(self):
        self.assertEqual(self.audit(), 0)
        self.assertTrue((self.root / '.audit/latest_code_receipt.json').is_file(), 'PASS receipt missing')
        self.git(self.repo, 'add', '--', 'code.txt')
        self.assertEqual(self.check(), 0)

    def artifacts(self):
        return {p.relative_to(self.root): p.read_bytes() for p in (self.root / '.audit').rglob('*') if p.is_file()}

    def test_pass_stage_readonly_and_two_task_crash_tabletop(self):
        for number in (1, 2):
            self.prepare()
            before, calls = self.artifacts(), self.external_calls
            self.assertEqual(self.check(), 0)
            self.assertEqual(self.artifacts(), before)
            self.assertEqual(self.external_calls, calls)
            parent = self.git(self.repo, 'rev-parse', 'HEAD')
            tree = self.git(self.repo, 'write-tree')
            self.git(self.repo, 'commit', '-qm', 'fake task ' + str(number))
            committed = self.git(self.repo, 'rev-parse', 'HEAD')
            self.assertEqual(self.git(self.repo, 'rev-parse', 'HEAD^'), parent)
            self.assertEqual(self.git(self.repo, 'rev-parse', 'HEAD^{tree}'), tree)
            # Crash before checkpoint: reconcile Git; never invoke commit again.
            self.assertEqual(self.check(), 20)
            self.assertEqual(self.git(self.repo, 'rev-parse', 'HEAD'), committed)
            self.assertEqual(self.git(self.repo, 'status', '--porcelain'), b'')
            self.file.write_bytes(self.file.read_bytes() + b'next task\n')

    def test_failure_paths_never_issue_receipt(self):
        self.gate_status = 1
        self.assertEqual(self.audit(), 2)
        self.assertEqual(self.paid, 0)
        self.assertFalse((self.root / '.audit/latest_code_receipt.json').exists())
        self.gate_status = 0
        self.answer = '<tool_call>invalid</tool_call>'
        self.assertEqual(self.audit(), 21)
        self.answer = REPORT.replace('PLAN_VERDICT: PASS', 'VERDICT: NEEDS_FIX')
        self.assertEqual(self.audit(), 10)
        self.assertEqual(self.audit(), 20)
        self.assertFalse((self.root / '.audit/latest_code_receipt.json').exists())
        self.assertEqual(self.git(self.repo, 'log', '--format=%s').splitlines(), [b'fixture base'])

    def test_mutations_during_gate_and_review_reject_pass(self):
        for phase in ('gate', 'review'):
            with self.subTest(phase=phase):
                self.mutate_gate = self.mutate_review = lambda: None
                setattr(self, 'mutate_' + phase, lambda: (self.root / 'CURRENT_STATE.md').write_bytes(b'changed'))
                (self.root / 'CURRENT_STATE.md').write_bytes(b'state')
                self.assertEqual(self.audit(), 20)
                self.assertFalse((self.root / '.audit/latest_code_receipt.json').exists())

    def test_missing_legacy_corrupt_schema_and_provenance_reject(self):
        import json
        self.assertEqual(self.check(), 21)
        self.prepare()
        latest = self.root / '.audit/latest_code_receipt.json'
        original = latest.read_bytes()
        for data in (b'{', b'{}', b'{"version":true}', original.replace(b'"version": 1', b'"version": 2')):
            latest.write_bytes(data)
            self.assertEqual(self.check(), 21)
        state = json.loads(original)
        state['run'] = '.audit/history/../../outside'
        latest.write_text(json.dumps(state))
        self.assertEqual(self.check(), 21)
        latest.write_bytes(original)
        state = json.loads(original)
        request = self.root / state['run'] / 'request.txt'
        data = request.read_bytes()
        request.write_bytes(data + b'tampered')
        self.assertEqual(self.check(), 21)
        request.write_bytes(data)
        report = self.root / state['run'] / 'review.md'
        data = report.read_bytes()
        report.write_bytes(data + b'VERDICT: PASS')
        self.assertEqual(self.check(), 21)
        report.write_bytes(data)
        latest_report = self.root / '.audit/latest_review.md'
        latest_report.write_bytes(b'newer invalid report')
        self.assertNotEqual(self.check(), 0)

    def test_content_context_header_checksum_and_config_stale(self):
        self.prepare()
        for path in (self.file, self.repo / 'include/api.h', self.root / 'CURRENT_STATE.md',
                     self.root / 'AGENTS.md', self.root / '.audit/protected_checksums.sha256'):
            with self.subTest(path=path):
                data = path.read_bytes()
                path.write_bytes(data + b'changed')
                self.assertEqual(self.check(), 21 if path.name == 'protected_checksums.sha256' else 20)
                path.write_bytes(data)
        with patch.dict(self.ns['os'].environ, {'AUDIT_MODEL': 'different'}):
            self.assertNotEqual(self.check(), 0)
        self.assertEqual(self.check(), 0)

    def test_partial_extra_unstaged_untracked_binary_gitlink_reject(self):
        self.assertEqual(self.audit(), 0)
        self.assertNotEqual(self.check(), 0)  # Nothing staged.
        self.git(self.repo, 'add', 'code.txt')
        self.file.write_bytes(self.file.read_bytes() + b'unstaged\n')
        self.assertNotEqual(self.check(), 0)
        self.git(self.repo, 'add', 'code.txt')  # Extra staged content.
        self.assertNotEqual(self.check(), 0)
        untracked = self.repo / 'extra.txt'
        untracked.write_bytes(b'extra')
        with self.assertRaises(SystemExit) as error:
            self.check()
        self.assertEqual(error.exception.code, 3)
        self.git(self.repo, 'add', 'extra.txt')
        self.assertNotEqual(self.check(), 0)
        self.file.write_bytes(b'\0binary')
        with self.assertRaises(SystemExit) as error:
            self.check()
        self.assertEqual(error.exception.code, 3)
        self.file.write_bytes(b'base\nreviewed change\n')
        head = self.git(self.repo, 'rev-parse', 'HEAD').decode().strip()
        self.git(self.repo, 'update-index', '--add', '--cacheinfo', '160000,' + head + ',submodule')
        self.assertNotEqual(self.check(), 0)

    def test_newer_protocol_or_needs_fix_blocks_older_pass(self):
        self.prepare()
        self.answer = '<tool_call>invalid</tool_call>'
        self.assertEqual(self.audit(), 21)
        self.assertNotEqual(self.check(), 0)
        self.answer = REPORT.replace('PLAN_VERDICT: PASS', 'VERDICT: NEEDS_FIX')
        self.assertEqual(self.audit(), 20)
        self.assertNotEqual(self.check(), 0)

    def test_ledger_and_run_receipt_mismatch_and_symlink_reject(self):
        import json
        self.prepare()
        state = json.loads((self.root / '.audit/latest_code_receipt.json').read_bytes())
        ledger = self.root / '.audit/rounds' / (state['head_key'] + '.json')
        data = ledger.read_bytes()
        ledger.write_bytes(data.replace(b'"rounds": 1', b'"rounds": 2'))
        self.assertNotEqual(self.check(), 0)
        ledger.write_bytes(data)
        receipt = self.root / state['run'] / 'code_receipt.json'
        data = receipt.read_bytes()
        receipt.write_bytes(b'{}')
        self.assertEqual(self.check(), 21)
        receipt.write_bytes(data)
        # The path traversal case above is unconditional; exercise symlink resolution when supported.
        link = self.root / '.audit/history' / ('20000101T000000-' + 'a'*32)
        try:
            link.symlink_to((self.root / state['run']), target_is_directory=True)
        except OSError:
            result = self.real_run(['cmd', '/c', 'mklink', '/J', str(link), str(self.root / state['run'])], capture_output=True)
            self.assertEqual(result.returncode, 0, result.stderr)
        state['run'] = link.relative_to(self.root).as_posix()
        (self.root / '.audit/latest_code_receipt.json').write_text(json.dumps(state))
        (self.root / state['run'] / 'code_receipt.json').write_text(json.dumps(state))
        (self.root / '.audit/latest_code_attempt.json').write_text(json.dumps({'run': state['run']}))
        self.assertEqual(self.check(), 21)

    def test_empty_diff_and_gate_failure_after_pass_reject(self):
        self.prepare()
        self.gate_status = 1
        self.assertEqual(self.audit(), 2)
        self.assertNotEqual(self.check(), 0)
        self.file.write_bytes(b'base\n')
        self.git(self.repo, 'add', 'code.txt')
        self.assertNotEqual(self.check(), 0)

    def test_new_intent_to_add_file_and_partial_index(self):
        fresh = self.repo / 'new.txt'
        fresh.write_bytes(b'new reviewed file\n')
        self.git(self.repo, 'add', '-N', 'new.txt')
        self.assertEqual(self.audit(), 0)
        self.git(self.repo, 'add', 'code.txt')
        self.assertNotEqual(self.check(), 0)
        self.git(self.repo, 'add', 'new.txt')
        self.assertEqual(self.check(), 0)

    def test_cli_failure_readonly_and_bad_pass_format_never_issue_receipt(self):
        self.cli_status = 1
        self.assertEqual(self.audit(), 21)
        self.cli_status = 0
        self.answer = 'VERDICT: PASS'
        self.assertEqual(self.audit(), 21)
        self.assertFalse((self.root / '.audit/latest_code_receipt.json').exists())
        self.answer = REPORT.replace('PLAN_VERDICT:', 'VERDICT:')
        with patch.dict(self.ns['os'].environ, {'AUDIT_TOOL_MODE': 'readonly'}):
            self.assertEqual(self.audit(), 0)
        self.assertFalse((self.root / '.audit/latest_code_receipt.json').exists())

    def test_check_lock_and_every_schema_field_fail_closed(self):
        import json
        self.prepare()
        lock = self.root / '.audit/audit.lock'
        lock.mkdir()
        with self.assertRaises(FileExistsError):
            self.check()
        self.assertTrue(lock.is_dir())
        lock.rmdir()
        latest = self.root / '.audit/latest_code_receipt.json'
        original = latest.read_bytes()
        state = json.loads(original)
        for key in state:
            with self.subTest(missing=key):
                changed = dict(state)
                del changed[key]
                latest.write_text(json.dumps(changed))
                self.assertEqual(self.check(), 21)
        latest.write_bytes(original)
        self.assertEqual(self.check(), 0)


    def test_request_change_during_review_never_creates_receipt(self):
        def mutate():
            request = next((self.root / '.audit/history').glob('*/request.txt'))
            request.write_bytes(request.read_bytes() + b'changed during review')
        self.mutate_review = mutate
        self.assertEqual(self.audit(), 20)
        self.assertFalse((self.root / '.audit/latest_code_receipt.json').exists())


    def test_receipt_rejects_duplicate_headings_and_missing_rationale_evidence(self):
        report_pass = self.ns['code_report_pass']
        for report in (self.answer.replace('## Findings', '## Findings\ntext\n## Findings'),
                       self.answer.replace('- Tests cover failure paths.\n', '')):
            self.assertFalse(report_pass(report))


    def test_fully_staged_gitlink_is_rejected_even_with_matching_receipt(self):
        sub = self.repo / 'submodule'
        sub.mkdir()
        self.git(sub, 'init', '-q')
        self.git(sub, 'config', 'user.email', 'fixture@example.invalid')
        self.git(sub, 'config', 'user.name', 'Offline Fixture')
        (sub / 'nested.txt').write_bytes(b'nested\n')
        self.git(sub, 'add', 'nested.txt')
        self.git(sub, 'commit', '-qm', 'nested fixture')
        self.git(self.repo, 'add', 'submodule')
        self.assertEqual(self.audit(), 0)
        self.git(self.repo, 'add', 'code.txt')
        self.assertEqual(self.check(), 3)


    def test_simultaneous_index_and_worktree_change_during_check_is_stale(self):
        self.prepare()
        original_git = self.ns['git']
        def racing_git(repo, *args):
            if repo == self.repo and '--raw' in args:
                self.file.write_bytes(b'base\nracing unreviewed change\n')
                original_git(repo, 'add', 'code.txt')
            return original_git(repo, *args)
        self.ns['git'] = racing_git
        self.assertEqual(self.check(), 20)


    def test_index_only_race_in_previously_checked_repo_is_stale(self):
        self.prepare()
        blob_file = self.root / 'unreviewed-blob.txt'
        blob_file.write_bytes(b'unreviewed index only\n')
        blob = self.git(self.repo, 'hash-object', '-w', str(blob_file)).decode().strip()
        original_git = self.ns['git']
        def racing_git(repo, *args):
            if repo.name == 'repo-contracts' and '--raw' in args:
                original_git(self.repo, 'update-index', '--cacheinfo', '100644,' + blob + ',code.txt')
            return original_git(repo, *args)
        self.ns['git'] = racing_git
        self.assertEqual(self.check(), 20)


    def registered_batch_cli(self):
        import json
        self.file.write_bytes(b'base\n')
        plan = self.root / 'docs/plans/unit.md'
        plan.parent.mkdir(parents=True)
        plan.write_text(PLAN)
        grant = {'version': 1, 'id': 'REAL-GIT', 'approval_reference': 'offline fixture approval',
                 'goal': 'Bounded code change', 'roadmap': 'docs/plans/unit.md',
                 'scope': ['repo-core-kernel/code.txt'], 'scope_out': ['No API changes'],
                 'bases': {n: {'head': self.git(self.root / n, 'rev-parse', 'HEAD').decode().strip(),
                               'branch': self.git(self.root / n, 'branch', '--show-current').decode().strip()}
                           for n in self.ns['TARGET_REPOS']},
                 'tasks': [{'id': 'T1', 'goal': 'Bounded change', 'risk': 'R2', 'depends_on': [],
                            'plan': 'docs/plans/unit.md', 'scope': ['repo-core-kernel/code.txt'],
                            'allowed_api': ['No changes'], 'done_criteria': ['Regression passes']}],
                 'duration_seconds': 14400, 'max_invocations': 5, 'local_commit': True, 'r1_local_commit': False}
        path = plan.with_suffix('.json')
        path.write_text(json.dumps(grant))
        def cli(*args):
            with patch.object(pathlib.Path, 'cwd', return_value=self.root), patch.object(
                    sys, 'argv', ['audit', *self.ns['TARGET_REPOS'], *args]):
                return self.ns['main']()
        self.assertEqual(cli('--register-batch', str(path)), 0)
        self.file.write_bytes(b'base\nreviewed change\n')
        prefix = ('--batch', str(path), '--task', 'T1')
        return cli, prefix

    def test_registered_batch_cli_code_receipt_staging_scope_and_postcommit(self):
        cli, prefix = self.registered_batch_cli()
        self.assertEqual(cli(*prefix), 0)
        self.git(self.repo, 'add', 'code.txt')
        before = self.artifacts()
        self.assertEqual(cli(*prefix, '--check-code'), 0)
        self.assertEqual(self.artifacts(), before)
        self.assertFalse((self.root / '.audit/latest_code_receipt.json').exists())
        header = self.repo / 'include/api.h'
        data = header.read_bytes()
        header.write_bytes(data + b'outside scope')
        self.assertNotEqual(cli(*prefix, '--check-code'), 0)
        header.write_bytes(data)
        self.git(self.repo, 'commit', '-qm', 'fixture batch commit')
        self.assertEqual(cli(*prefix, '--check-code'), 20)

    def test_pending_plan_failure_invalidates_previously_valid_batch_code_receipt(self):
        cli, prefix = self.registered_batch_cli()
        self.assertEqual(cli(*prefix), 0)
        self.git(self.repo, 'add', 'code.txt')
        self.assertEqual(cli(*prefix, '--check-code'), 0)
        self.answer = '<tool_call>invalid</tool_call>'
        self.assertEqual(cli(*prefix, '--plan', str(self.root / 'docs/plans/unit.md')), 21)
        self.assertEqual(cli(*prefix, '--check-code'), 21)



class BatchReviewTests(unittest.TestCase):
    setUp = PlanReviewTests.setUp
    seal = PlanReviewTests.seal
    run_fake = PlanReviewTests.run_fake
    finding_report = PlanReviewTests.finding_report

    def grant(self, maximum=10):
        import json
        self.seal()
        heads = [n + ':' + 'a'*40 for n in self.ns['TARGET_REPOS']]
        self.key = hashlib.sha256(('\n'.join(heads) + '\n').encode()).hexdigest()
        self.ns['collect'] = lambda root: (self.key, b'public headers and diff', 0, heads)
        self.ns['git'] = lambda repo, *args: b''  # Git scope is exercised by real-repo code tests.
        self.path = self.root / 'docs/plans/grant.json'
        self.data = {'version': 1, 'id': 'BATCH-1', 'approval_reference': 'fixture user approval message1',
                     'goal': 'Refactor a bounded module against roadmap', 'roadmap': 'docs/plans/task.md',
                     'scope': ['repo-core-kernel/src/'], 'scope_out': ['No safety behavior changes'],
                     'bases': {n: {'head': 'a'*40, 'branch': 'fixture'} for n in self.ns['TARGET_REPOS']},
                     'tasks': [{'id': name, 'goal': 'Bounded deliverable', 'risk': 'R2', 'depends_on': [],
                                'plan': 'docs/plans/task.md', 'scope': ['repo-core-kernel/src/'],
                                'allowed_api': ['No public API changes'], 'done_criteria': ['Regression and consumer build pass']}
                               for name in ('T1', 'T2')],
                     'duration_seconds': 14400, 'max_invocations': maximum, 'local_commit': True, 'r1_local_commit': False}
        self.path.write_text(json.dumps(self.data), encoding='utf-8')
        self.assertTrue(callable(self.ns.get('register_batch')), 'V3 batch registration missing')
        self.ns['register_batch'](self.root, str(self.path))
        return self.path

    def activate(self, task='T1'):
        self.ns['activate_batch'](self.root, str(self.path), task)

    def review(self, check=False):
        return self.ns['review_plan'](self.root, str(self.plan), check)

    def test_registration_freezes_grant_resume_and_legacy_history(self):
        self.grant()
        base = self.root / '.audit/batches/BATCH-1'
        before = {p.relative_to(base): p.read_bytes() for p in base.rglob('*') if p.is_file()}
        self.ns['register_batch'](self.root, str(self.path))
        self.assertEqual(before, {p.relative_to(base): p.read_bytes() for p in base.rglob('*') if p.is_file()})
        self.path.write_bytes(self.path.read_bytes() + b' ')
        with self.assertRaises(RuntimeError):
            self.activate()
        with self.assertRaises(RuntimeError):
            self.ns['register_batch'](self.root, str(self.path))
        self.assertFalse((self.root / '.audit/plan').exists())

    def test_distinct_approved_units_on_same_head_have_separate_budget(self):
        self.grant()
        legacy = self.root / '.audit/plan/rounds' / (self.key + '.json')
        legacy.parent.mkdir(parents=True)
        legacy.write_text('{"head_key":"' + self.key + '","rounds":2}')
        original = legacy.read_bytes()
        self.activate()
        self.assertEqual(self.review(), 0)
        self.assertEqual(self.review(check=True), 0)
        self.activate('T2')
        self.assertEqual(self.review(), 0)
        self.assertEqual(legacy.read_bytes(), original)
        self.assertEqual(len(self.calls), 2)
        self.assertEqual(len(list((self.root / '.audit/batches/BATCH-1/tasks').glob('*/plan/latest_receipt.json'))), 2)

    def test_failed_launches_exhaust_unit_and_global_quota_without_false_pass(self):
        self.grant(maximum=2)
        self.activate()
        self.model_report = '<tool_call>bad</tool_call>'
        self.assertEqual(self.review(), 21)
        with self.assertRaises(RuntimeError):
            self.review()
        self.activate('T2')
        self.assertEqual(self.review(), 21)
        before = len(self.calls)
        with self.assertRaises(RuntimeError):
            self.review()
        self.activate('T2')
        with self.assertRaises(RuntimeError):
            self.review()
        self.assertEqual(len(self.calls), before)
        self.assertFalse((self.root / '.audit/batches/BATCH-1/tasks/T1/plan/latest_receipt.json').exists())

    def test_head_change_does_not_reset_unit_budget(self):
        self.grant()
        self.activate()
        self.assertEqual(self.review(), 0)
        self.assertEqual(self.review(), 0)
        self.key = 'b'*64
        self.ns['collect'] = lambda root: (self.key, b'new real head', 0, ['repo:' + 'b'*40])
        self.assertEqual(self.review(), 20)
        self.assertEqual(len(self.calls), 2)

    def test_deadline_membership_schema_and_approval_reuse_reject(self):
        import json
        self.grant()
        with self.assertRaises(RuntimeError):
            self.activate('INVENTED')
        self.activate()
        with patch.object(self.ns['time'], 'time', return_value=self.ns['time'].time() + 15000):
            with self.assertRaises(RuntimeError):
                self.activate()
        changed = dict(self.data, id='BATCH-2')
        self.path.write_text(json.dumps(changed))
        with self.assertRaises(RuntimeError):
            self.ns['register_batch'](self.root, str(self.path))
        for change in ({'id': '../escape'}, {'max_invocations': True}, {'duration_seconds': 15000},
                       {'tasks': []}, {'scope': ['../outside']}, {'version': 2}):
            self.path.write_text(json.dumps(dict(self.data, **change)))
            with self.assertRaises((RuntimeError, ValueError)):
                self.ns['register_batch'](self.root, str(self.path))

    def test_check_is_readonly_and_wrong_task_plan_is_rejected(self):
        self.grant()
        self.activate()
        self.assertEqual(self.review(), 0)
        request = next((self.root / '.audit/batches/BATCH-1/tasks/T1/plan/history').glob('*/request.txt'))
        self.assertIn(self.path.read_bytes(), request.read_bytes())
        before = {p.relative_to(self.root): p.read_bytes() for p in (self.root / '.audit').rglob('*') if p.is_file()}
        self.assertEqual(self.review(check=True), 0)
        self.assertEqual(before, {p.relative_to(self.root): p.read_bytes() for p in (self.root / '.audit').rglob('*') if p.is_file()})
        other = self.plan.with_name('not-approved.md')
        other.write_text(PLAN)
        with self.assertRaises(RuntimeError):
            self.ns['review_plan'](self.root, str(other))
        self.assertEqual(len(self.calls), 1)

    def test_shared_global_lock_blocks_batch_review(self):
        self.grant()
        self.activate()
        (self.root / '.audit/audit.lock').mkdir()
        with self.assertRaises(RuntimeError):
            self.review()
        self.assertEqual(self.calls, [])


    def test_protocol_failure_marks_pending_and_invalidates_old_plan_pass(self):
        self.grant()
        self.activate()
        self.assertEqual(self.review(), 0)
        self.model_report = '<tool_call>invalid</tool_call>'
        self.assertEqual(self.review(), 21)
        self.assertEqual(self.review(check=True), 21)
        with self.assertRaises(RuntimeError):
            self.review()


    def test_global_quota_blocks_an_unused_independent_unit(self):
        self.grant(maximum=1)
        self.activate()
        self.assertEqual(self.review(), 0)
        self.activate('T2')
        with self.assertRaises(RuntimeError):
            self.review()
        self.assertEqual(len(self.calls), 1)


    def recovery_fixture(self, maximum=5):
        import json
        self.grant(maximum=maximum)
        self.activate()
        self.model_report = '## Findings\nNo findings.\n## Rationale\n- First.\n- Second.\n'
        self.assertEqual(self.review(), 21)
        self.base = self.root / '.audit/batches/BATCH-1'
        run = next((self.base/'tasks/T1/plan/history').iterdir())
        self.failed_artifacts = {p:p.read_bytes() for p in run.iterdir() if p.is_file()}
        self.original_state = json.loads((self.base/'state.json').read_bytes())
        self.note = self.root/'docs/plans/recovery.json'
        self.note_data = {'version':1, 'batch_id':'BATCH-1', 'task_id':'T1',
            'grant_sha256':hashlib.sha256(self.path.read_bytes()).hexdigest(),
            'plan_sha256':hashlib.sha256(self.plan.read_bytes()).hexdigest(),
            'state_sha256':hashlib.sha256((self.base/'state.json').read_bytes()).hexdigest(),
            'failed_run':run.relative_to(self.root).as_posix(),
            'failed_report_sha256':hashlib.sha256((run/'review.md').read_bytes()).hexdigest(),
            'approval_reference':'explicit fixture human approval for one retry; not a signature'}
        self.note.write_text(json.dumps(self.note_data),encoding='utf-8')
        self.model_report = REPORT

    def recover(self):
        self.assertTrue(callable(self.ns.get('recover_plan')), 'Missing explicit one-use recovery operation')
        return self.ns['recover_plan'](self.root,str(self.plan),str(self.note))

    def test_recovery_fresh_pass_resolves_only_pending_and_preserves_history(self):
        import json
        self.recovery_fixture()
        with self.assertRaises(RuntimeError):self.review()
        self.assertEqual(self.review(check=True),21)
        self.assertEqual(self.recover(),0)
        state=json.loads((self.base/'state.json').read_bytes())
        self.assertEqual(state['start'],self.original_state['start'])
        self.assertEqual(state['deadline'],self.original_state['deadline'])
        self.assertEqual(state['calls']['T1'],{'plan':2,'code':0,'arbitration':0})
        self.assertEqual(state['pending'],[])
        self.assertTrue(all(p.read_bytes()==b for p,b in self.failed_artifacts.items()))
        self.assertEqual(self.review(check=True),0)
        self.assertEqual(len(self.calls),2)
        with self.assertRaises(RuntimeError):self.recover()
        with self.assertRaises(RuntimeError):self.review()
        self.assertEqual(len(self.calls),2)
        result=json.loads((self.base/'tasks/T1/recovery/result.json').read_bytes())
        self.assertEqual(result['exit_code'],0)
        self.assertEqual(result['status'],'RESOLVED_FRESH_PASS')

    def test_recovery_note_mismatch_is_rejected_without_launch_or_consumption(self):
        import json
        self.recovery_fixture()
        for key,bad in [('version',2),('batch_id','OTHER'),('task_id','T2'),
                        ('grant_sha256','0'*64),('plan_sha256','0'*64),
                        ('state_sha256','0'*64),('failed_report_sha256','0'*64),
                        ('failed_run','../outside'),('approval_reference','')]:
            with self.subTest(key=key):
                self.note.write_text(json.dumps(dict(self.note_data,**{key:bad})),encoding='utf-8')
                with self.assertRaises(RuntimeError):self.recover()
                self.assertEqual(len(self.calls),1)
                self.assertFalse((self.base/'tasks/T1/recovery/authorization.json').exists())

    def assert_failed_recovery(self,answer,expected):
        import json
        self.recovery_fixture();self.model_report=answer
        self.assertEqual(self.recover(),expected)
        state=json.loads((self.base/'state.json').read_bytes())
        self.assertEqual(state['pending'],['T1'])
        self.assertEqual(state['calls']['T1']['plan'],2)
        self.assertEqual(self.review(check=True),21)
        self.assertTrue((self.base/'tasks/T1/recovery/authorization.json').exists())
        with self.assertRaises(RuntimeError):self.recover()
        self.assertEqual(len(self.calls),2)

    def test_recovery_malformed_response_remains_pending_and_consumes_launch(self):
        self.assert_failed_recovery('PLAN_VERDICT: PASS',21)

    def test_recovery_semantic_escalation_remains_pending(self):
        self.assert_failed_recovery(REPORT.replace('PLAN_VERDICT: PASS','PLAN_VERDICT: ESCALATE_HUMAN'),20)

    def test_recovery_needs_fix_remains_pending(self):
        # Build the finding independently; no setup of original pending yet.
        self.assert_failed_recovery(self.finding_report(),10)

    def test_recovery_context_change_never_resolves(self):
        import json
        self.recovery_fixture()
        self.mutate=lambda:(self.root/'CURRENT_STATE.md').write_text('changed context')
        self.assertEqual(self.recover(),20)
        self.assertEqual(json.loads((self.base/'state.json').read_bytes())['pending'],['T1'])
        self.assertEqual(self.review(check=True),21)

    def test_recovery_timeout_still_consumes_permit_and_launch(self):
        import json
        self.recovery_fixture()
        with patch.object(subprocess,'run',side_effect=subprocess.TimeoutExpired('fixture',180)):
            self.assertEqual(self.recover(),21)
        self.assertEqual(json.loads((self.base/'state.json').read_bytes())['calls']['T1']['plan'],2)
        with self.assertRaises(RuntimeError):self.recover()
        self.assertEqual(self.review(check=True),21)

    def test_recovery_deadline_and_quota_reject_before_consumption(self):
        self.recovery_fixture(maximum=1)
        with self.assertRaises(RuntimeError):self.recover()
        with patch.object(self.ns['time'],'time',return_value=self.original_state['deadline']):
            with self.assertRaises(RuntimeError):self.recover()
        self.assertEqual(len(self.calls),1)
        self.assertFalse((self.base/'tasks/T1/recovery/authorization.json').exists())

    def test_recovery_respects_global_lock(self):
        self.recovery_fixture()
        (self.root/'.audit/audit.lock').mkdir()
        with self.assertRaises(RuntimeError):self.recover()
        self.assertEqual(len(self.calls),1)
        self.assertFalse((self.base/'tasks/T1/recovery/authorization.json').exists())

    def test_recovery_note_outside_plan_directory_is_rejected(self):
        self.recovery_fixture()
        self.note=self.root/'outside.json';self.note.write_text('{}')
        with self.assertRaises(RuntimeError):self.recover()
        self.assertEqual(len(self.calls),1)

    def test_protocol_diagnostic_does_not_change_acceptance_or_raw_report(self):
        import json
        self.grant();self.activate()
        self.model_report='## Findings\nFINDING: {} + FINDING: {}\n## Rationale\n- One.\n- Two.\n'
        self.assertEqual(self.review(),21)
        run=next((self.root/'.audit/batches/BATCH-1/tasks/T1/plan/history').iterdir())
        p=run/'protocol_error.json'
        self.assertTrue(p.is_file(),'Missing explicit grammar diagnostic')
        d=json.loads(p.read_bytes())
        self.assertIn('MISSING_OR_DUPLICATE_FINAL_VERDICT',d['errors'])
        self.assertIn('INVALID_FINDING_JSON',d['errors'])
        self.assertEqual((run/'review.md').read_text(encoding='utf-8'),self.model_report)
        self.assertEqual(d['protocol_exit_code'],21)


    def test_recovery_rejects_recovery_directory_path_escape(self):
        self.recovery_fixture()
        target=self.base/'tasks/T1/recovery'
        original=pathlib.Path.resolve
        def escaping(path,*args,**kwargs):
            return self.root/'outside' if path==target else original(path,*args,**kwargs)
        with patch.object(pathlib.Path,'resolve',escaping):
            with self.assertRaises(RuntimeError):self.recover()
        self.assertEqual(len(self.calls),1)
        self.assertFalse((target/'authorization.json').exists())

    def test_recovery_detects_authorization_artifact_mutation_during_review(self):
        import json
        self.recovery_fixture()
        self.mutate=lambda:(self.base/'tasks/T1/recovery/authorization.json').write_text('{}')
        with self.assertRaises(RuntimeError):self.recover()
        self.assertEqual(json.loads((self.base/'state.json').read_bytes())['pending'],['T1'])
        self.assertEqual(self.review(check=True),21)

    def test_recovery_rejects_even_malformed_semantic_escalation_source(self):
        self.grant();self.activate()
        self.model_report=REPORT.replace('No mandatory changes.','FINDING: invalid json').replace('PLAN_VERDICT: PASS','PLAN_VERDICT: ESCALATE_HUMAN')
        self.assertEqual(self.review(),21)
        # A raw explicit semantic escalation must not be reinterpreted as a retryable transport fault.
        import json
        base=self.root/'.audit/batches/BATCH-1'
        run=next((base/'tasks/T1/plan/history').iterdir())
        self.note=self.root/'docs/plans/recovery.json'
        self.note.write_text(json.dumps({'version':1,'batch_id':'BATCH-1','task_id':'T1',
            'grant_sha256':hashlib.sha256(self.path.read_bytes()).hexdigest(),
            'plan_sha256':hashlib.sha256(self.plan.read_bytes()).hexdigest(),
            'state_sha256':hashlib.sha256((base/'state.json').read_bytes()).hexdigest(),
            'failed_run':run.relative_to(self.root).as_posix(),
            'failed_report_sha256':hashlib.sha256((run/'review.md').read_bytes()).hexdigest(),
            'approval_reference':'fixture explicit retry approval'}),encoding='utf-8')
        with self.assertRaises(RuntimeError):self.recover()
        self.assertEqual(len(self.calls),1)


    def test_recovery_minor_only_needs_fix_does_not_resolve(self):
        self.assert_failed_recovery(self.finding_report('MINOR'),10)




class PlanMetadataTests(unittest.TestCase):
    setUp = PlanReviewTests.setUp
    seal = PlanReviewTests.seal
    run_fake = PlanReviewTests.run_fake
    review = PlanReviewTests.review

    def artifacts(self):
        import json
        run = next((self.root / '.audit/plan/history').iterdir())
        return run, json.loads((run/'launch.json').read_bytes()), json.loads((run/'outcome.json').read_bytes())

    def test_success_metadata_is_telemetry_not_verdict(self):
        self.seal()
        self.assertEqual(self.review(), 0)
        run, launch, outcome = self.artifacts()
        self.assertEqual(launch['version'], 1)
        self.assertEqual(launch['phase'], 'plan')
        self.assertEqual(launch['model'], 'claude-fable-5-2')
        self.assertEqual(launch['tool_mode'], 'strict')
        self.assertEqual(launch['timeout_seconds'], 180)
        self.assertIsNone(launch['batch_id'])
        self.assertIsNone(launch['task_id'])
        self.assertEqual(launch['run'], run.relative_to(self.root).as_posix())
        self.assertEqual(launch['request_sha256'], hashlib.sha256((run/'request.txt').read_bytes()).hexdigest())
        self.assertRegex(launch['executable_path_sha256'], r'^[0-9a-f]{64}$')
        self.assertGreater(launch['monotonic_start'], 0)
        self.assertRegex(launch['started_utc'], r'^20[0-9]{2}-.*Z$')
        self.assertRegex(outcome['ended_utc'], r'^20[0-9]{2}-.*Z$')
        self.assertEqual(outcome['launch_sha256'], hashlib.sha256((run/'launch.json').read_bytes()).hexdigest())
        self.assertEqual(outcome['request_sha256'], launch['request_sha256'])
        self.assertIsNone(outcome['failure_kind'])
        self.assertEqual(outcome['cli_exit_code'], 0)
        self.assertGreaterEqual(outcome['elapsed_seconds'], 0)
        self.assertEqual(outcome['stdout'], {'bytes': len(self.model_report.encode()), 'sha256': hashlib.sha256(self.model_report.encode()).hexdigest()})
        self.assertEqual(len(self.calls), 1)  # No CLI version/HTTP subprocess.
        self.assertNotIn('verdict', str(launch).lower()+str(outcome).lower())

    def test_timeout_preserves_partial_files_and_no_invented_exit(self):
        self.seal()
        def timeout(args, **kw):
            kw['stdout'].write(b'partial report')
            kw['stderr'].write(b'partial error')
            raise subprocess.TimeoutExpired('SECRET_CMD_NOT_LOGGED', 180, output=b'SECRET_EXCEPTION_OUTPUT')
        with patch.object(subprocess, 'run', side_effect=timeout):
            self.assertEqual(self.review(), 21)
        run, launch, outcome = self.artifacts()
        self.assertEqual(outcome['failure_kind'], 'timeout')
        self.assertIsNone(outcome['cli_exit_code'])
        self.assertEqual((run/'review.md').read_bytes(), b'partial report')
        self.assertEqual((run/'cli_error.log').read_bytes(), b'partial error')
        self.assertEqual(outcome['stdout']['sha256'], hashlib.sha256(b'partial report').hexdigest())
        self.assertEqual(outcome['stderr']['bytes'], len(b'partial error'))
        self.assertFalse((run/'cli_exit_code.txt').exists())
        self.assertFalse((self.root/'.audit/plan/latest_receipt.json').exists())
        self.assertFalse((self.root/'.audit/audit.lock').exists())
        messages = str(self.log.call_args_list)
        self.assertIn('valid-review round unchanged', messages)
        self.assertIn('REVIEW_PENDING', messages)
        self.assertIn('no retry', messages)
        self.assertIn(run.relative_to(self.root).as_posix(), messages)
        self.assertNotIn('attempted launch consumed', messages)  # Legacy has no attempt ledger.
        self.assertNotIn('SECRET_', (run/'outcome.json').read_text()+messages)

    def test_nonzero_and_protocol_error_keep_process_outcome_separate(self):
        self.seal()
        self.cli_status = 7
        self.assertEqual(self.review(), 21)
        _, _, outcome = self.artifacts()
        self.assertEqual(outcome['failure_kind'], 'cli_nonzero')
        self.assertEqual(outcome['cli_exit_code'], 7)
        self.assertFalse((self.root/'.audit/plan/latest_receipt.json').exists())
        self.cli_status = 0
        self.model_report = '<tool_call>bad</tool_call>'
        self.assertEqual(self.review(), 21)
        import json
        newest = sorted((self.root/'.audit/plan/history').iterdir(), key=lambda p:p.stat().st_ctime_ns)[-1]
        self.assertIsNone(json.loads((newest/'outcome.json').read_bytes())['failure_kind'])
        self.assertTrue((newest/'protocol_error.json').exists())
        self.assertFalse((self.root/'.audit/plan/latest_receipt.json').exists())

    def test_only_allowlisted_settings_and_invalid_timeout_redacted(self):
        import json
        self.seal()
        self.model_report = '<tool_call>bad</tool_call>'  # No valid-round quota consumed in these legacy fixtures.
        for raw, expected in [('3000000',3000000), ('-1',None), ('SECRET',None), ('9000\n',None), ('9'*13,None)]:
            with self.subTest(raw=raw), patch.dict(self.ns['os'].environ, {'API_TIMEOUT_MS':raw,
                    'ANTHROPIC_AUTH_TOKEN':'SECRET_TOKEN', 'ANTHROPIC_BASE_URL':'SECRET_URL',
                    'ANTHROPIC_MODEL':'SECRET_ALIAS', 'UNRELATED_SECRET':'SECRET_OTHER'}):
                self.assertEqual(self.review(), 21)
                run = sorted((self.root/'.audit/plan/history').iterdir(), key=lambda p:p.stat().st_ctime_ns)[-1]
                launch = json.loads((run/'launch.json').read_bytes())
                self.assertEqual(set(launch['safe_env']), {'api_timeout_ms','routing_present'})
                self.assertEqual(launch['safe_env']['api_timeout_ms'],expected)
                self.assertEqual(set(launch['safe_env']['routing_present']), {'ANTHROPIC_BASE_URL','ANTHROPIC_MODEL',
                    'ANTHROPIC_DEFAULT_SONNET_MODEL','ANTHROPIC_DEFAULT_HAIKU_MODEL','ANTHROPIC_DEFAULT_OPUS_MODEL'})
                self.assertTrue(launch['safe_env']['routing_present']['ANTHROPIC_BASE_URL'])
                self.assertTrue(all(type(v) is bool for v in launch['safe_env']['routing_present'].values()))
                self.assertNotIn('SECRET', (run/'launch.json').read_text()+(run/'outcome.json').read_text())

    def test_launch_metadata_collision_never_launches_or_overwrites(self):
        self.seal()
        self.assertTrue(callable(self.ns.get('write_exclusive_json')))
        original = self.ns['write_exclusive_json']
        def collision(path, record):
            if path.name == 'launch.json': path.write_bytes(b'prior evidence')
            return original(path,record)
        self.ns['write_exclusive_json'] = collision
        self.assertEqual(self.review(),21)
        run = next((self.root/'.audit/plan/history').iterdir())
        self.assertEqual((run/'launch.json').read_bytes(),b'prior evidence')
        self.assertEqual(self.calls,[])
        self.assertFalse((self.root/'.audit/audit.lock').exists())

    def test_outcome_collision_preserves_old_receipt_and_existing_evidence(self):
        self.seal()
        self.assertEqual(self.review(),0)
        receipt = (self.root/'.audit/plan/latest_receipt.json').read_bytes()
        def collision():
            for run in (self.root/'.audit/plan/history').iterdir():
                if not (run/'outcome.json').exists(): (run/'outcome.json').write_bytes(b'prior evidence')
        self.mutate = collision
        self.assertEqual(self.review(),21)
        self.assertEqual((self.root/'.audit/plan/latest_receipt.json').read_bytes(),receipt)
        self.assertEqual(len(self.calls),2)
        self.assertTrue(any((p/'outcome.json').read_bytes()==b'prior evidence' for p in(self.root/'.audit/plan/history').iterdir()))

    def test_outcome_io_failure_after_child_never_creates_receipt(self):
        self.seal()
        self.assertTrue(callable(self.ns.get('write_exclusive_json')))
        original=self.ns['write_exclusive_json']
        def unavailable(path,record):
            if path.name=='outcome.json':raise OSError('SECRET_DISK')
            return original(path,record)
        self.ns['write_exclusive_json']=unavailable
        self.assertEqual(self.review(),21)
        self.assertEqual(len(self.calls),1)
        self.assertFalse((self.root/'.audit/plan/latest_receipt.json').exists())
        self.assertFalse((self.root/'.audit/audit.lock').exists())
        self.assertNotIn('SECRET_DISK',str(self.log.call_args_list))

    def test_exclusive_json_preserves_existing_bytes(self):
        self.assertTrue(callable(self.ns.get('write_exclusive_json')))
        p=self.root/'exclusive.json'
        self.ns['write_exclusive_json'](p,{'record':1})
        before=p.read_bytes()
        with self.assertRaises(FileExistsError):self.ns['write_exclusive_json'](p,{'record':2})
        self.assertEqual(p.read_bytes(),before)

    def test_spawn_oserror_is_recorded_without_exception_secret(self):
        self.seal()
        with patch.object(subprocess,'run',side_effect=OSError('SECRET_SPAWN_ERROR')):
            self.assertEqual(self.review(),21)
        run, _, outcome = self.artifacts()
        self.assertEqual(outcome['failure_kind'],'launch_error')
        self.assertIsNone(outcome['cli_exit_code'])
        self.assertFalse((run/'cli_exit_code.txt').exists())
        self.assertNotIn('SECRET',(run/'outcome.json').read_text()+str(self.log.call_args_list))

    def test_metadata_io_failure_is_fail_closed_and_sanitized(self):
        self.seal()
        self.assertTrue(callable(self.ns.get('write_exclusive_json')))
        self.ns['write_exclusive_json'] = lambda *a: (_ for _ in ()).throw(OSError('SECRET_STORAGE'))
        self.assertEqual(self.review(),21)
        self.assertEqual(self.calls,[])
        self.assertFalse((self.root/'.audit/plan/latest_receipt.json').exists())
        self.assertNotIn('SECRET_STORAGE',str(self.log.call_args_list))


class BatchMetadataTests(unittest.TestCase):
    setUp = PlanReviewTests.setUp
    seal = PlanReviewTests.seal
    run_fake = PlanReviewTests.run_fake
    review = PlanReviewTests.review
    grant = BatchReviewTests.grant
    activate = BatchReviewTests.activate

    def test_timeout_consumes_attempt_pending_and_old_pass_cannot_be_reused(self):
        import json
        self.grant()
        self.activate()
        self.assertEqual(self.review(),0)
        base=self.root/'.audit/batches/BATCH-1'
        prior=(base/'tasks/T1/plan/latest_receipt.json').read_bytes()
        with patch.object(subprocess,'run',side_effect=subprocess.TimeoutExpired('fixture',180)):
            self.assertEqual(self.review(),21)
        state=json.loads((base/'state.json').read_bytes())
        self.assertEqual(state['calls']['T1'],{'plan':2,'code':0,'arbitration':0})
        self.assertEqual(state['pending'],['T1'])
        self.assertEqual((base/'tasks/T1/plan/latest_receipt.json').read_bytes(),prior)
        self.assertEqual(self.review(check=True),21)
        with self.assertRaises(RuntimeError):self.review()
        messages=str(self.log.call_args_list)
        self.assertIn('attempted launch consumed',messages)
        self.assertIn('valid-review round unchanged',messages)
        self.assertIn('no retry',messages)
        launches=list((base/'tasks/T1/plan/history').glob('*/launch.json'))
        self.assertEqual(len(launches),2)  # A rejected pre-reservation retry may have only a request directory.
        for launch_path in launches:
            launch=json.loads(launch_path.read_bytes())
            self.assertEqual(launch['batch_id'],'BATCH-1')
            self.assertEqual(launch['task_id'],'T1')

    def test_metadata_failure_consumes_reservation_without_cli_and_no_retry(self):
        import json
        self.grant();self.activate()
        self.assertTrue(callable(self.ns.get('write_exclusive_json')))
        self.ns['write_exclusive_json']=lambda *a:(_ for _ in ()).throw(OSError('fixture'))
        self.assertEqual(self.review(),21)
        state=json.loads((self.root/'.audit/batches/BATCH-1/state.json').read_bytes())
        self.assertEqual(state['calls']['T1']['plan'],1)
        self.assertEqual(state['pending'],['T1'])
        self.assertEqual(self.calls,[])
        with self.assertRaises(RuntimeError):self.review()


class FixtureCleanupTests(unittest.TestCase):
    def helper(self):
        helper = globals().get('cleanup_git_fixture')
        self.assertTrue(callable(helper), 'Bounded fixture cleanup helper missing')
        return helper

    def fixture(self, side_effect=None):
        from unittest.mock import Mock
        parent = pathlib.Path(tempfile.gettempdir()).resolve()
        return types.SimpleNamespace(name=str(parent/'orch06-code-cleanup-fixture'),
                                     cleanup=Mock(side_effect=side_effect)), parent

    def sharing_violation(self):
        error = PermissionError('offline fixture sharing violation')
        error.winerror = 32
        return error

    def test_transient_sharing_violation_retries_and_reports(self):
        temp, parent = self.fixture([self.sharing_violation(), None])
        with patch('time.sleep') as sleep, patch.object(sys.stderr, 'write') as log:
            self.helper()(temp, parent)
        self.assertEqual(temp.cleanup.call_count, 2)
        sleep.assert_called_once_with(0.1)
        self.assertTrue(any('WinError32' in str(c) for c in log.call_args_list))

    def test_permanent_sharing_violation_rethrows_after_bounded_attempts(self):
        error = self.sharing_violation(); temp, parent = self.fixture(error)
        with patch('time.sleep') as sleep, patch.object(sys.stderr, 'write'):
            with self.assertRaises(PermissionError) as caught: self.helper()(temp, parent)
        self.assertIs(caught.exception, error)
        self.assertEqual(temp.cleanup.call_count, 4)
        self.assertEqual([c.args[0] for c in sleep.call_args_list], [0.1, 0.2, 0.4])

    def test_other_permission_errors_are_never_retried(self):
        error = PermissionError('fixture permission denied'); error.winerror = 5
        temp, parent = self.fixture(error)
        with patch('time.sleep') as sleep:
            with self.assertRaises(PermissionError) as caught: self.helper()(temp, parent)
        self.assertIs(caught.exception, error)
        self.assertEqual(temp.cleanup.call_count, 1)
        sleep.assert_not_called()

    def test_unexpected_cleanup_target_never_reaches_cleanup(self):
        temp, parent = self.fixture()
        for path in [parent/'wrong-prefix', parent/'nested'/'orch06-code-outside']:
            temp.name = str(path)
            with self.assertRaises(RuntimeError): self.helper()(temp, parent)
        temp.cleanup.assert_not_called()

    def test_success_has_no_delay_or_warning(self):
        temp, parent = self.fixture()
        with patch('time.sleep') as sleep, patch.object(sys.stderr, 'write') as log:
            self.helper()(temp, parent)
        temp.cleanup.assert_called_once_with()
        sleep.assert_not_called(); log.assert_not_called()


class AdditionalRepoCoverageTests(unittest.TestCase):
    """Real Git inventory, packet, scope and receipt tests; model/gate stay mocked."""
    git = CodeReceiptTests.git
    run_fake = CodeReceiptTests.run_fake
    artifacts = CodeReceiptTests.artifacts

    def setUp(self):
        CodeReceiptTests.setUp(self)
        self.file.write_bytes(b'base\n')  # Keep the three required repositories clean.
        self.repo = self.root / 'repo-docs'
        self.repo.mkdir(exist_ok=True)
        self.git(self.repo, 'init', '-q')
        self.git(self.repo, 'config', 'user.email', 'fixture@example.invalid')
        self.git(self.repo, 'config', 'user.name', 'Offline Fixture')
        self.git(self.repo, 'config', 'core.autocrlf', 'false')
        self.file = self.repo / 'consumer.cpp'
        self.file.write_bytes(b'// synthetic installed consumer fixture\n')
        self.git(self.repo, 'add', '.')
        self.git(self.repo, 'commit', '-qm', 'fixture docs baseline')
        self.plan = self.root / 'docs/plans/coverage.md'
        self.plan.parent.mkdir(parents=True, exist_ok=True)
        self.plan.write_text(PLAN, encoding='utf-8')
        self.path = self.plan.with_suffix('.json')
        self.prefix = ('--batch', str(self.path), '--task', 'DOCS')

    def cli(self, *args):
        with patch.object(pathlib.Path, 'cwd', return_value=self.root), patch.object(
                sys, 'argv', ['audit', *self.ns['TARGET_REPOS'], *args]):
            return self.ns['main']()

    def grant_data(self, version=2):
        data = {'version': version, 'id': 'DOCS-COVERAGE', 'approval_reference': 'offline docs fixture',
                'goal': 'Audit bounded installed consumer fixture', 'roadmap': 'docs/plans/coverage.md',
                'scope': ['repo-docs/consumer.cpp'], 'scope_out': ['No real product changes'],
                'bases': {n: {'head': self.git(self.root/n, 'rev-parse', 'HEAD').decode().strip(),
                              'branch': self.git(self.root/n, 'branch', '--show-current').decode().strip()}
                          for n in self.ns['TARGET_REPOS']},
                'tasks': [{'id': 'DOCS', 'goal': 'Consumer fixture', 'risk': 'R3', 'depends_on': [],
                           'plan': 'docs/plans/coverage.md', 'scope': ['repo-docs/consumer.cpp'],
                           'allowed_api': ['Test-only fixture'], 'done_criteria': ['Exact reviewed diff']}],
                'duration_seconds': 14400, 'max_invocations': 5,
                'local_commit': False, 'r1_local_commit': False}
        if version == 2:
            data['additional_bases'] = {'repo-docs': {
                'head': self.git(self.repo, 'rev-parse', 'HEAD').decode().strip(),
                'branch': self.git(self.repo, 'branch', '--show-current').decode().strip()}}
        return data

    def write_grant(self, data):
        import json
        self.path.write_text(json.dumps(data), encoding='utf-8')

    def register(self, data=None):
        self.write_grant(self.grant_data() if data is None else data)
        self.assertEqual(self.cli('--register-batch', str(self.path)), 0)

    def change(self):
        self.file.write_bytes(self.file.read_bytes() + b'// REVIEWED_DOCS_CHANGE\n')

    def prepare(self):
        self.register()
        self.change()
        self.assertEqual(self.cli(*self.prefix), 0)
        self.git(self.repo, 'add', '--', 'consumer.cpp')
        self.assertEqual(self.cli(*self.prefix, '--check-code'), 0)

    def test_v1_code_scope_cannot_silently_register_without_coverage(self):
        self.write_grant(self.grant_data(version=1))
        with self.assertRaisesRegex(RuntimeError, 'coverage|Coverage'):
            self.cli('--register-batch', str(self.path))
        self.assertEqual(self.paid, 0)
        self.assertFalse((self.root/'.audit/batches/DOCS-COVERAGE').exists())

    def test_v2_packet_and_receipt_include_exact_docs_diff(self):
        import json
        self.prepare()
        base = self.root/'.audit/batches/DOCS-COVERAGE/tasks/DOCS'
        request = next((base/'history').glob('*/request.txt')).read_bytes()
        self.assertIn(b'### repo-docs', request)
        self.assertIn(b'+// REVIEWED_DOCS_CHANGE', request)
        state = json.loads((base/'latest_code_receipt.json').read_bytes())
        self.assertEqual(state['version'], 2)
        self.assertEqual(state['inventory'], [*self.ns['TARGET_REPOS'], 'repo-docs'])
        self.assertEqual(len(state['heads']), 4)
        before, paid = self.artifacts(), self.paid
        self.assertEqual(self.cli(*self.prefix, '--check-code'), 0)
        self.assertEqual(self.artifacts(), before)
        self.assertEqual(self.paid, paid)

    def test_docs_worktree_index_and_head_changes_invalidate_receipt(self):
        self.prepare()
        reviewed = self.file.read_bytes()
        self.file.write_bytes(reviewed + b'// unreviewed\n')
        self.assertNotEqual(self.cli(*self.prefix, '--check-code'), 0)
        self.file.write_bytes(reviewed)
        blob = self.root/'index-only-blob.txt'
        blob.write_bytes(b'// bad staged data\n')
        digest = self.git(self.repo, 'hash-object', '-w', str(blob)).decode().strip()
        self.git(self.repo, 'update-index', '--cacheinfo', '100644,' + digest + ',consumer.cpp')
        self.assertNotEqual(self.cli(*self.prefix, '--check-code'), 0)
        self.git(self.repo, 'add', 'consumer.cpp')
        self.assertEqual(self.cli(*self.prefix, '--check-code'), 0)
        self.git(self.repo, 'commit', '-qm', 'fixture-only changed head')
        self.assertNotEqual(self.cli(*self.prefix, '--check-code'), 0)

    def test_new_receipt_inventory_cannot_be_forged_or_downgraded(self):
        import json
        self.prepare()
        p = self.root/'.audit/batches/DOCS-COVERAGE/tasks/DOCS/latest_code_receipt.json'
        original = p.read_bytes()
        for update in ({'version': 1}, {'inventory': list(self.ns['TARGET_REPOS'])},
                       {'inventory': ['repo-company-private']}, {'heads': ['repo-docs:'+'a'*40]}):
            data = json.loads(original); data.update(update); p.write_text(json.dumps(data))
            self.assertNotEqual(self.cli(*self.prefix, '--check-code'), 0)
        p.write_bytes(original)
        self.assertEqual(self.cli(*self.prefix, '--check-code'), 0)

    def test_missing_malformed_or_unapproved_extra_bases_are_rejected(self):
        import copy
        original = self.grant_data()
        bad = [None, [], {}, {'repo-company-private': original['additional_bases']['repo-docs']},
               {'../repo-docs': original['additional_bases']['repo-docs']},
               {'repo-docs': {'head': 'bad', 'branch': 'main'}}]
        for extra in bad:
            data = copy.deepcopy(original); data['additional_bases'] = extra; self.write_grant(data)
            with self.assertRaises((RuntimeError, OSError)):
                self.cli('--register-batch', str(self.path))
        data = copy.deepcopy(original); del data['additional_bases']; self.write_grant(data)
        with self.assertRaises(RuntimeError): self.cli('--register-batch', str(self.path))
        self.assertEqual(self.paid, 0)

    def test_registration_rejects_wrong_extra_base_branch_or_dirty_repo(self):
        for field, value in [('head', 'a'*40), ('branch', 'wrong-branch')]:
            data = self.grant_data(); data['additional_bases']['repo-docs'][field] = value
            self.write_grant(data)
            with self.assertRaises(RuntimeError): self.cli('--register-batch', str(self.path))
        self.change()
        with self.assertRaises(RuntimeError): self.register()
        self.assertEqual(self.paid, 0)

    def test_multi_repo_unit_and_missing_docs_inventory_are_rejected(self):
        data = self.grant_data()
        data['scope'].append('repo-core-kernel/code.txt')
        data['tasks'][0]['scope'].append('repo-core-kernel/code.txt')
        self.write_grant(data)
        with self.assertRaises(RuntimeError): self.cli('--register-batch', str(self.path))
        data = self.grant_data(); data['additional_bases'] = {}; self.write_grant(data)
        with self.assertRaises(RuntimeError): self.cli('--register-batch', str(self.path))
        self.assertEqual(self.paid, 0)

    def test_out_of_scope_docs_diff_dirty_sibling_untracked_and_binary_block_before_launch(self):
        self.register(); self.change()
        outside = self.repo/'outside.cpp'
        outside.write_bytes(b'// outside scope\n')
        with self.assertRaises(SystemExit): self.cli(*self.prefix)
        self.git(self.repo, 'add', '-N', 'outside.cpp')
        with self.assertRaises(RuntimeError): self.cli(*self.prefix)
        self.assertEqual(self.paid, 0)

    def test_binary_docs_diff_is_rejected_before_launch(self):
        self.register(); self.file.write_bytes(b'\0binary\0')
        with self.assertRaises(SystemExit): self.cli(*self.prefix)
        self.assertEqual(self.paid, 0)

    def test_dirty_core_sibling_and_changed_docs_branch_are_rejected(self):
        self.register(); self.change()
        sibling = self.root/'repo-contracts/code.txt'
        original = sibling.read_bytes(); sibling.write_bytes(b'dirty sibling\n')
        with self.assertRaises(RuntimeError): self.cli(*self.prefix)
        sibling.write_bytes(original)
        self.git(self.repo, 'branch', '-m', 'unapproved-branch')
        with self.assertRaises(RuntimeError): self.cli(*self.prefix)
        self.assertEqual(self.paid, 0)

    def test_missing_extra_repo_or_alias_is_rejected_before_git_and_model(self):
        self.register()
        original_resolve = pathlib.Path.resolve
        def alias(path, *args, **kwargs):
            return self.root/'outside' if path == self.repo else original_resolve(path, *args, **kwargs)
        with patch.object(pathlib.Path, 'resolve', alias):
            with self.assertRaises(RuntimeError): self.cli(*self.prefix)
        original_is_dir = pathlib.Path.is_dir
        def missing(path): return False if path == self.repo else original_is_dir(path)
        with patch.object(pathlib.Path, 'is_dir', missing):
            with self.assertRaises(RuntimeError): self.cli(*self.prefix)
        self.assertEqual(self.paid, 0)

    def test_pending_blocks_live_retry_and_old_pass_without_budget_reset(self):
        import json
        self.prepare()
        self.answer = '<tool_call>invalid</tool_call>'
        self.assertEqual(self.cli(*self.prefix, '--plan', str(self.plan)), 21)
        base = self.root/'.audit/batches/DOCS-COVERAGE'
        before = (base/'state.json').read_bytes(); paid = self.paid
        self.assertEqual(self.cli(*self.prefix, '--check-code'), 21)
        self.assertEqual(self.cli(*self.prefix, '--check-plan', str(self.plan)), 21)
        with self.assertRaises(RuntimeError): self.cli(*self.prefix)
        self.assertEqual((base/'state.json').read_bytes(), before)
        self.assertEqual(self.paid, paid)
        self.assertEqual(json.loads(before)['calls']['DOCS']['plan'], 1)

    def test_plan_packet_and_signature_bind_repo_docs(self):
        self.register(); self.change(); self.answer = REPORT
        self.assertEqual(self.cli(*self.prefix, '--plan', str(self.plan)), 0)
        self.assertEqual(self.cli(*self.prefix, '--check-plan', str(self.plan)), 0)
        self.file.write_bytes(self.file.read_bytes() + b'// new context\n')
        self.assertEqual(self.cli(*self.prefix, '--check-plan', str(self.plan)), 20)
        self.assertEqual(self.paid, 1)

    def test_uncovered_build_templates_and_scripts_cannot_hide_beside_core_scope(self):
        import copy
        original = self.grant_data(version=1)
        for path in ('repo-docs/CMakeLists.txt.in', 'repo-docs/config.cmake.in',
                     'repo-docs/task.js', 'repo-docs/task.bat', 'repo-docs/task.ps1', 'repo-docs/pkg/'):
            data = copy.deepcopy(original)
            data['scope'] = data['tasks'][0]['scope'] = ['repo-core-kernel/code.txt', path]
            self.write_grant(data)
            with self.assertRaisesRegex(RuntimeError, 'coverage|Coverage'):
                self.cli('--register-batch', str(self.path))
        self.assertEqual(self.paid, 0)

    def test_legacy_uncovered_recovery_cannot_launch_or_consume_exception(self):
        import json
        # Build a pre-migration fixture using the old absence of a coverage guard.
        with patch.dict(self.ns, {'require_scope_coverage': lambda *args: None}):
            self.register(self.grant_data(version=1))
            self.answer = '## Findings\nNone.\n## Rationale\n- First.\n- Second.\n'
            self.assertEqual(self.cli(*self.prefix, '--plan', str(self.plan)), 21)
        base = self.root/'.audit/batches/DOCS-COVERAGE'
        run = next((base/'tasks/DOCS/plan/history').iterdir())
        note = self.root/'docs/plans/recovery.json'
        note.write_text(json.dumps({'version': 1, 'batch_id': 'DOCS-COVERAGE', 'task_id': 'DOCS',
            'grant_sha256': hashlib.sha256(self.path.read_bytes()).hexdigest(),
            'plan_sha256': hashlib.sha256(self.plan.read_bytes()).hexdigest(),
            'state_sha256': hashlib.sha256((base/'state.json').read_bytes()).hexdigest(),
            'failed_run': run.relative_to(self.root).as_posix(),
            'failed_report_sha256': hashlib.sha256((run/'review.md').read_bytes()).hexdigest(),
            'approval_reference': 'explicit offline fixture recovery approval'}))
        self.answer = REPORT
        before, paid = self.artifacts(), self.paid
        with self.assertRaisesRegex(RuntimeError, 'coverage|Coverage'):
            self.cli(*self.prefix, '--recover-plan', str(self.plan), str(note))
        self.assertEqual(self.artifacts(), before)
        self.assertEqual(self.paid, paid)
        self.assertFalse((base/'tasks/DOCS/recovery/authorization.json').exists())

    def test_v1_explicit_r1_documentation_scope_stays_compatible(self):
        data = self.grant_data(version=1)
        data['scope'] = data['tasks'][0]['scope'] = ['repo-docs/README.md']
        data['tasks'][0]['risk'] = 'R1'
        self.register(data)
        self.assertEqual(self.paid, 0)

    def test_r1_cannot_hide_templates_or_scripts_in_opted_in_docs(self):
        import copy
        original = self.grant_data()
        for path in ('repo-docs/CMakeLists.txt.in', 'repo-docs/task.js', 'repo-docs/task.ps1'):
            data = copy.deepcopy(original)
            data['scope'] = data['tasks'][0]['scope'] = [path]
            data['tasks'][0]['risk'] = 'R1'; self.write_grant(data)
            with self.assertRaises(RuntimeError): self.cli('--register-batch', str(self.path))
        self.assertEqual(self.paid, 0)

    def test_v2_empty_inventory_keeps_three_repo_receipt(self):
        import json
        data = self.grant_data(); data['additional_bases'] = {}
        data['scope'] = data['tasks'][0]['scope'] = ['repo-core-kernel/code.txt']
        self.register(data)
        f = self.root/'repo-core-kernel/code.txt'; f.write_bytes(b'base\nfixture core change\n')
        self.assertEqual(self.cli(*self.prefix), 0)
        self.git(f.parent, 'add', 'code.txt')
        self.assertEqual(self.cli(*self.prefix, '--check-code'), 0)
        state = json.loads((self.root/'.audit/batches/DOCS-COVERAGE/tasks/DOCS/latest_code_receipt.json').read_bytes())
        self.assertEqual(state['version'], 1)
        self.assertNotIn('inventory', state)
        self.assertEqual(len(state['heads']), 3)

    def test_gitlink_in_opted_in_docs_is_rejected_before_launch(self):
        data = self.grant_data()
        data['scope'] = data['tasks'][0]['scope'] = ['repo-docs/']
        self.register(data)
        head = self.git(self.repo, 'rev-parse', 'HEAD').decode().strip()
        self.git(self.repo, 'update-index', '--add', '--cacheinfo', '160000,' + head + ',nested')
        # Missing worktree gitlinks disappear from HEAD-to-working raw diff; inspect index too.
        with self.assertRaises(RuntimeError): self.cli(*self.prefix)
        (self.repo/'nested').mkdir()
        with self.assertRaises(RuntimeError): self.cli(*self.prefix)
        self.assertEqual(self.paid, 0)

    def test_deadline_and_changed_grant_do_not_consume_docs_budget(self):
        import json
        self.register()
        state_path = self.root/'.audit/batches/DOCS-COVERAGE/state.json'
        before = state_path.read_bytes(); deadline = json.loads(before)['deadline']
        with patch.object(self.ns['time'], 'time', return_value=deadline + 1):
            with self.assertRaises(RuntimeError): self.cli(*self.prefix)
        self.assertEqual(state_path.read_bytes(), before)
        self.path.write_bytes(self.path.read_bytes() + b' ')
        with self.assertRaises(RuntimeError): self.cli(*self.prefix)
        self.assertEqual(state_path.read_bytes(), before)
        self.assertEqual(self.paid, 0)


class ParserHardeningTests(unittest.TestCase):
    setUp = PlanReviewTests.setUp
    seal = PlanReviewTests.seal
    run_fake = PlanReviewTests.run_fake
    review = PlanReviewTests.review
    finding_report = PlanReviewTests.finding_report

    def test_minor_bold_stripped_quote_passes_without_relaxing_major_or_fabricated_quotes(self):
        import json
        self.seal()
        bold_plan = PLAN.replace('Specific proposal.', '**Bold heading:** Specific proposal details here.')
        self.plan.write_text(bold_plan, encoding='utf-8')
        f_minor = dict(id='F8', severity='MINOR', location='docs/plans/task.md / Risks',
                       quote='Bold heading: Specific proposal details here.',
                       trigger='Layout note', impact='Minor clarity', verification='Check sizeof')
        self.model_report = REPORT.replace('No mandatory changes.', 'FINDING: ' + json.dumps(f_minor))
        self.assertEqual(self.review(), 0)
        self.assertEqual(self.review(check=True), 0)

        # MAJOR and BLOCKER MUST still require exact byte-for-byte quotes (no ** stripping).
        for sev in ('MAJOR', 'BLOCKER'):
            with self.subTest(severity=sev):
                self.setUp(); self.seal()
                self.plan.write_text(bold_plan, encoding='utf-8')
                f_strict = dict(f_minor, severity=sev)
                self.model_report = REPORT.replace(
                    'No mandatory changes.', 'FINDING: ' + json.dumps(f_strict)
                ).replace('PLAN_VERDICT: PASS', 'PLAN_VERDICT: NEEDS_FIX')
                self.assertEqual(self.review(), 21)

        # Even MINOR MUST reject fabricated quotes absent from packet after stripping **.
        self.setUp(); self.seal()
        self.plan.write_text(bold_plan, encoding='utf-8')
        f_fake = dict(f_minor, quote='Invented sentence completely absent from packet')
        self.model_report = REPORT.replace('No mandatory changes.', 'FINDING: ' + json.dumps(f_fake))
        self.assertEqual(self.review(), 21)

    def test_minor_extra_string_key_like_quote2_passes_while_major_and_bad_extra_fail(self):
        import json
        self.seal()
        f_minor = dict(id='F2', severity='MINOR', location='docs/plans/task.md / Risks',
                       quote='Specific proposal.', quote2='## Done Criteria',
                       trigger='Target alias note', impact='Clarity', verification='Link both targets')
        self.model_report = REPORT.replace('No mandatory changes.', 'FINDING: ' + json.dumps(f_minor))
        self.assertEqual(self.review(), 0)

        # Bad extra quote2 not in packet, non-string extra, or >2 extra keys MUST fail.
        bad_cases = [
            dict(f_minor, quote2='hallucinated second quote'),
            dict(f_minor, quote2=123),
            dict(f_minor, extra1='a', extra2='b', extra3='c'),
        ]
        for bad in bad_cases:
            with self.subTest(bad=bad):
                self.setUp(); self.seal()
                self.model_report = REPORT.replace('No mandatory changes.', 'FINDING: ' + json.dumps(bad))
                self.assertEqual(self.review(), 21)

        # MAJOR and BLOCKER MUST still reject any extra key (strict exact 7 keys).
        for sev in ('MAJOR', 'BLOCKER'):
            with self.subTest(severity=sev):
                self.setUp(); self.seal()
                f_strict = dict(f_minor, severity=sev)
                self.model_report = REPORT.replace(
                    'No mandatory changes.', 'FINDING: ' + json.dumps(f_strict)
                ).replace('PLAN_VERDICT: PASS', 'PLAN_VERDICT: NEEDS_FIX')
                self.assertEqual(self.review(), 21)

    def test_single_harmless_preamble_line_passes_while_multi_line_or_dangerous_preamble_fails(self):
        self.seal()
        self.model_report = "I'll review the plan against the provided packet data.\n\n" + REPORT
        self.assertEqual(self.review(), 0)
        self.assertEqual(self.review(check=True), 0)

        bad_preambles = [
            "Line one.\nLine two.\n\n",
            "PLAN_VERDICT: PASS\n\n",
            "VERDICT: PASS\n\n",
            "## Intro\n\n",
            "FINDING: {}\n\n",
            "```markdown\n",
            "<tool_call>bad</tool_call>\n\n",
            ("x" * 201) + "\n\n",
        ]
        for pre in bad_preambles:
            with self.subTest(pre=pre[:30]):
                self.setUp(); self.seal()
                self.model_report = pre + REPORT
                self.assertEqual(self.review(), 21)

    def test_preamble_plus_major_shortened_quote_still_rejected(self):
        import json
        self.seal()
        f_major = dict(id='F3', severity='MAJOR', location='docs/plans/task.md / Files Allowed',
                       quote='Shortened quote not verbatim in packet',
                       trigger='Ambiguity', impact='Compile error', verification='Clarify')
        self.model_report = (
            "I'll review the plan against the provided packet data.\n\n" +
            REPORT.replace('No mandatory changes.', 'FINDING: ' + json.dumps(f_major))
                  .replace('PLAN_VERDICT: PASS', 'PLAN_VERDICT: NEEDS_FIX')
        )
        self.assertEqual(self.review(), 21)

    def test_plan_and_arbitration_prompts_forbid_preamble_and_extra_json_keys(self):
        raw = (ROOT / '.claude/prompts/auditor_system.md').read_text(encoding='utf-8')
        plan_prompt = raw.partition(self.ns['PLAN_MARKER'])[2].partition(self.ns['ARBITRATION_MARKER'])[0]
        arb_prompt = raw.partition(self.ns['ARBITRATION_MARKER'])[2]
        self.assertIn('quote2', plan_prompt)
        self.assertIn('## Findings', plan_prompt.splitlines()[0])
        self.assertIn('preamble', plan_prompt.casefold())
        self.assertIn('preamble', arb_prompt.casefold())

    def test_code_report_pass_tolerates_single_harmless_preamble_only(self):
        code_ok = "## Findings\nKhông phát hiện lỗi.\n## Rationale\n- Checked.\n- Clean.\nVERDICT: PASS\n"
        self.assertTrue(self.ns['code_report_pass']("I'll review the diff now.\n\n" + code_ok))
        self.assertFalse(self.ns['code_report_pass']("Line 1.\nLine 2.\n" + code_ok))
        self.assertFalse(self.ns['code_report_pass']("VERDICT: PASS\n" + code_ok))
        self.assertFalse(self.ns['code_report_pass']("<tool_call>x</tool_call>\n" + code_ok))


if __name__ == '__main__':
    unittest.main()
