#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Tests for .claude/skills/hil-contract/scripts/hil_fork.py and `hil_test.py run --firmware-only`: a fork's build taken
as data. Real files in a temporary directory; no hardware."""
import argparse
import contextlib
import hashlib
import io
import json
import os
import re
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / '.claude/skills/hil-contract/scripts'))
import hil_comment  # noqa: E402
import hil_fork as hf  # noqa: E402
import hil_test as ht  # noqa: E402

BOARD, ROSTER = 'pca10056', ROOT / 'test/hil/ci.json'
NAME = f'{BOARD}_bootloader-1.2.3_s140_6.1.1'
FILES = {'elf': 'bootloader.elf', 'map': 'bootloader.elf.map', 'hex': 'bootloader.hex', 'hexMbr': 'bootloader_mbr.hex',
         'uf2Mbr': 'bootloader_mbr.uf2', 'merged': f'{NAME}.hex', 'zip': f'{NAME}.zip',
         'update': f'update-{BOARD}_bootloader-1.2.3_nosd.uf2'}


def hex_file(chunks):
  def line(addr, kind, data):
    raw = bytes([len(data)]) + (addr & 0xFFFF).to_bytes(2, 'big') + bytes([kind]) + data
    return ':' + (raw + bytes([-sum(raw) & 0xFF])).hex().upper()
  out = []
  for addr, data in chunks:
    out.append(line(0, 4, (addr >> 16).to_bytes(2, 'big')))
    out += [line(addr + i, 0, data[i:i + 16]) for i in range(0, len(data), 16)]
  return '\n'.join([*out, ':00000001FF', ''])


def merged(version=b'1.2.3', *extra, drive=True):
  boot = b'UF2 Bootloader ' + version + b'\r\n' if drive else b'no drive'
  return hex_file([(0, b'\0'), (0x1000, b'\0'), (0xF4000, boot), (0x10001014, (0xF4000).to_bytes(4, 'little')), *extra])


def package(manifest=None, members=None):
  image = {'bin_file': 'sd_bl.bin', 'dat_file': 'sd_bl.dat', 'sd_size': 1, 'bl_size': 1}
  doc = {'manifest': manifest or {'dfu_version': 0.5, 'softdevice_bootloader': image}}
  buf = io.BytesIO()
  with zipfile.ZipFile(buf, 'w') as z:
    files = {'sd_bl.bin': b'xx', 'sd_bl.dat': b'x', 'manifest.json': json.dumps(doc), **(members or {})}
    for name, data in files.items():
      if data is not None:
        z.writestr(zipfile.ZipInfo(name), data)  # a fixed timestamp: the clock's can spell the payload's b'xx'
  return buf.getvalue()


class Fork(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.tmp = Path(tmp.name)
    self.build = self.tmp / 'hil-build'
    self.record = self.build / f'{BOARD}.hil.json'
    profiles = ht.build().hil_profiles()
    self.doc = {'pass': True, 'defines': [], 'boards': [], 'input': {'head': 'f' * 40, 'dirty': True},
                'hilRecord': {'profiles': profiles, 'roster': {'sha256': 'other'}, 'agentrc': {'commit': 'other'},
                              'signedFwKey': {'sha256': ht.build().sha256(ht.build().SIGNED_FW_TEST_KEY)}}}
    for profile, defines in profiles.items():
      where = 'cmake-build/cmake-build-' + BOARD + ('' if profile == 'default' else f'-{profile}')
      row = {'board': BOARD, 'profile': profile, 'status': 'ok', 'defines': defines, 'sha256': {},
             'config': {**ht.DEFAULT_CONFIG, 'BOARD': BOARD, **dict(d.split('=', 1) for d in defines)},
             'artifacts': {k: f'{where}/{n}' for k, n in FILES.items()},
             'softdevice': {'name': 's140', 'version': '6.1.1'}}
      self.doc['boards'].append(row)
      for name in FILES:
        self.put(name, {'merged': merged(drive=profile != 'signed'), 'zip': package()}.get(name, name), row)
    base = self.build / 'hil-base' / ht.load_board(ROSTER, BOARD)['base']['file']
    base.parent.mkdir()
    base.write_bytes(b'base')
    digest, real = hashlib.sha256(b'base').hexdigest(), ht.load_board
    patch = mock.patch.object(ht, 'load_board', lambda *a: {**(b := real(*a)), 'base': {**b['base'], 'sha256': digest}})
    patch.start()
    self.addCleanup(patch.stop)

  def put(self, name, data, row=None):
    """The default profile's file `name` (or `row`'s) with `data`, its digest recorded."""
    row = row or self.doc['boards'][0]
    path = self.build / row['artifacts'][name].removeprefix('cmake-build/')
    path.parent.mkdir(parents=True, exist_ok=True)
    data = data.encode() if isinstance(data, str) else data
    path.write_bytes(data)
    row['sha256'][name] = hashlib.sha256(data).hexdigest()

  def admit(self, profile='default'):
    self.record.write_text(json.dumps(self.doc))
    self.out = Path(tempfile.mkdtemp(dir=self.tmp))
    hf.admit(self.record, BOARD, profile, ROSTER, self.out)
    return json.loads((self.out / 'record.json').read_text())

  def assertRefused(self, why, profile='default'):
    with self.assertRaisesRegex(ValueError if why in GUARD else ht.Refused, why):
      self.admit(profile)

  def test_takes_the_files_the_battery_reads_and_nothing_else(self):
    planted = self.build / f'cmake-build-{BOARD}' / 'hil_test.py'
    planted.write_text('raise SystemExit')
    for profile in ('default', 'signed'):
      rec = self.admit(profile)
      got = {p.relative_to(self.out / 'cmake-build').as_posix() for p in (self.out / 'cmake-build').rglob('*')
             if p.is_file()}
      rows = [r for r in self.doc['boards'] if r['profile'] in ('default', profile)]
      self.assertEqual(got, {a.removeprefix('cmake-build/') for r in rows for a in r['artifacts'].values()}
                       | {f'hil-base/update-{BOARD}_bootloader-0.11.0_nosd.uf2'})
      self.assertEqual([r['profile'] for r in rec['boards']], [r['profile'] for r in rows])
      self.assertNotIn('agentrc', rec['hilRecord'])

  def test_a_fork_s_record_is_never_taken_for_this_checkout_s_build(self):
    self.admit()
    with self.assertRaises(ht.Refused):
      ht.admit(self.out / 'record.json', BOARD, ROSTER, self.tmp)

  def test_refuses_a_file_outside_the_profile_s_build_dir(self):
    for rel in ('cmake-build/../../x', '/etc/passwd', 'cmake-build/hil-base/x.uf2', 'lib/nrfx/x',
                f'cmake-build/cmake-build-{BOARD}-signed/bootloader.elf', f'cmake-build/cmake-build-{BOARD}/a b',
                f'cmake-build/cmake-build-{BOARD}/x\nexit', f'cmake-build/cmake-build-{BOARD}/-x', 7, None):
      with self.subTest(rel=rel):
        self.doc['boards'][0]['artifacts']['merged'] = rel
        self.assertRefused('is no file of')

  def test_refuses_a_link_and_a_changed_or_oversized_file(self):
    elf = self.build / f'cmake-build-{BOARD}' / 'bootloader.elf'
    elf.write_text('changed')
    self.assertRefused('does not hash as recorded')
    elf.unlink()
    elf.symlink_to('/etc/passwd')
    self.assertRefused('through a link')
    elf.unlink()
    with mock.patch.object(hf, 'MAX_FILE', 3):
      self.put('elf', 'four')
      self.assertRefused('over the 3 bytes limit')

  def test_refuses_a_record_of_another_shape_or_configuration(self):
    good = json.dumps(self.doc)

    def row(**kw):
      return lambda d: d['boards'][0].update(kw)
    for change, why in ((lambda d: d.update(boards={}), 'boards is no list'),
                        (lambda d: d['boards'].pop(0), 'not a passing'),
                        (lambda d: d.update({'pass': 'yes'}), 'not a passing'),
                        (lambda d: d['boards'].append(d['boards'][0]), 'not a passing'),
                        (lambda d: d.update(input={'head': '$(id)'}), 'head'),
                        (lambda d: d.update(hilRecord=[]), 'hilRecord'),
                        (lambda d: d['hilRecord'].update(profiles={'default': ['X=1']}), 'is not built as'),
                        (lambda d: d['hilRecord'].update(signedFwKey={}), 'is not built as'),
                        (row(config={**ht.DEFAULT_CONFIG, 'BOARD': BOARD, 'SIGNED_FW': 'ON'}), 'configuration'),
                        (row(config=[]), 'config is no dict'),
                        (row(softdevice={'name': '../x', 'version': '1'}), 'softdevice'),
                        (row(softdevice={'name': 's132', 'version': '6.1.1'}), "is not the board's"),
                        (row(artifacts={}), 'artifacts'), (row(defines='x'), 'defines is no list')):
      with self.subTest(why=why):
        self.doc = json.loads(good)
        change(self.doc)
        self.assertRefused(why)

  def test_refuses_an_image_the_battery_would_not_install(self):
    for text, why in ((merged(b'1.2.3', (0x26000, b'x')), 'app region'),
                      (merged(b'1', (0x10001200, b'x')), 'outside flash'),
                      (merged(b'x' * 200), 'version'), (merged(b'\x1b[2J'), 'version'),
                      (merged(drive=False), 'expected 1'),
                      (merged(b'1', *((0xF5000 + 32 * i, b'x') for i in range(80))), 'runs')):
      with self.subTest(why=why):
        self.put('merged', text)
        self.assertRefused(why)
    self.assertEqual(list(self.out.rglob('run-*')), [], 'the last is refused before a file per run')

  def test_the_run_files_replace_no_artifact_whatever_its_name(self):
    for name in ('merged', 'update'):
      with self.subTest(name=name):
        row = self.doc['boards'][0]
        artifacts = {**row['artifacts'], name: f'cmake-build/cmake-build-{BOARD}/run-00000000.bin'}
        with mock.patch.dict(row, artifacts=artifacts, sha256=dict(row['sha256'])):
          self.put(name, merged() if name == 'merged' else name)
          self.admit()
          work = Path(tempfile.mkdtemp(dir=self.tmp))
          _, admitted, copies = ht.admit(self.out / 'record.json', BOARD, ROSTER, work, tree=self.out)
          got = ht.facts(BOARD, admitted, copies, work / 'default')
        for k, path in copies.items():
          self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(), admitted['sha256'][k], k)
        self.assertEqual(Path(got['runs'][0][1]).read_bytes(), b'\0')

  def test_refuses_a_package_adafruit_nrfutil_would_open_outside_its_directory(self):
    self.put('zip', package())
    self.admit()
    image = {'bin_file': 'sd_bl.bin', 'dat_file': 'sd_bl.dat'}

    def naming(**kw):
      return package({'dfu_version': 1, 'softdevice_bootloader': {**image, **kw}})
    for data, why in ((naming(bin_file='/etc/passwd'), 'names other'),
                      (naming(dat_file='../../x'), 'names other'),
                      (package({'dfu_version': 1, 'application': image}), 'no SoftDevice and bootloader'),
                      (package(members={'../../evil': 'x', 'sd_bl.dat': None}), 'not a manifest'),
                      (package(members={'more': 'x'}), 'not a manifest'),
                      (package().replace(b'xx', b'xy', 1), 'sd_bl.bin is damaged'),
                      (package(members={'sd_bl.bin': bytes(hf.MAX_PACKAGE + 1)}), 'unpacks past')):
      with self.subTest(why=why):
        self.put('zip', data)
        self.assertRefused(why)

  def test_the_command_ends_any_hostile_file_as_a_refusal(self):
    def run():
      args = argparse.Namespace(build_record=str(self.record), board=BOARD, profile='default', roster=str(ROSTER))
      with ht.fork_build(args) as (record, base, tree):
        return record, base, tree
    self.record.write_text(json.dumps(self.doc))
    # the child has the real roster, whose base this build does not carry
    with self.assertRaisesRegex(ht.Refused, "^fork's build refused: hil-base/.*does not hash"):
      run()
    for text in ('[' * 100000, '{"pass": NaN', '', '7', '"x"'):
      self.record.write_text(text)
      with self.subTest(text=text[:9]), self.assertRaisesRegex(ht.Refused, "^fork's build refused: "):
        run()
    self.record.unlink()
    with self.assertRaisesRegex(ht.Refused, 'No such file'):
      run()

  def test_run_reports_a_refused_fork_build_and_touches_nothing(self):
    self.record.write_text('{}')
    with contextlib.redirect_stdout(io.StringIO()) as out:
      code = ht.main(['run', '--firmware-only', '-b', BOARD, '--build-record', str(self.record), '--run-root',
                      str(self.tmp / 'run'), str(ROSTER)])
    res = json.loads(out.getvalue().splitlines()[-1])
    self.assertEqual((code, res['results'][0]['ran']), (2, False))
    self.assertIn("fork's build refused", res['error'])
    for argv in (['--firmware-only', '--base-dir', 'x'], []):
      with self.subTest(argv=argv), self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
        ht.main(['run', '-b', BOARD, '--build-record', 'r', *argv, str(ROSTER)])


GUARD = ('does not hash as recorded', 'through a link', 'over the 3 bytes limit')


class Report(unittest.TestCase):
  META = {'head': 'a' * 40, 'tested': 'b' * 40, 'runUrl': 'https://x/2', 'runId': '2', 'attempt': '1',
          'forkBuildUrl': 'https://x/1', 'changed': []}
  SELECTION = {'boards': [BOARD], 'full': True, 'uncovered': []}

  def render(self, **meta):
    return hil_comment.render({}, self.SELECTION, {**self.META, **meta})

  def test_names_the_build_the_harness_and_what_it_did_not_take(self):
    body = self.render()
    self.assertIn('PR head `aaaaaaa` · [build](https://x/1) · [run 2, attempt 1](https://x/2)', body)
    self.assertIn("with the default branch's harness (`bbbbbbb`)", body)
    self.assertNotIn('⚠️', body)
    body = self.render(changed=['test/hil/ci.json', 'linker/nrf52840.ld', 'src/main.c'])
    self.assertIn('not exercised on the rig: `test/hil/ci.json`.', body)
    self.assertIn("the battery expects the default branch's: `linker/nrf52840.ld`.", body)
    self.assertNotIn('main.c', body)
    self.assertIn('could not be read', self.render(changed=None))

  def test_the_command_renders_a_fork_s_reports(self):
    with tempfile.TemporaryDirectory() as d:
      sel, changed, out = Path(d, 's.json'), Path(d, 'changed'), Path(d, 'comment.md')
      changed.write_text('test/hil/ci.json\n')
      argv = ['render', '--reports', d, '--selection', str(sel), '--head', 'a' * 40, '--tested', 'b' * 40, '--run-url',
              'https://x/2', '--run-id', '2', '--attempt', '1', '--out', str(out), '--fork-build-url', 'https://x/1']
      extra = ['--roster', str(ROSTER), '--changed', str(changed)]
      for text, want in ((json.dumps({'boards': [BOARD, '../x'], 'uncovered': []}), f'unavailable for `{BOARD}`'),
                         ('', '_Selection unavailable._'), ('{"boards": [], "uncovered": []}', '_No affected boards')):
        with self.subTest(want=want):
          sel.write_text(text)
          self.assertEqual(hil_comment.main([*argv, *extra]), 0)
          body = out.read_text()
          self.assertIn(want, body)
          self.assertIn('not exercised on the rig: `test/hil/ci.json`', body)
          self.assertNotIn('../x', body)
          self.assertNotIn('✅ passed**', body)
      with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
        hil_comment.main(argv)

  def test_only_commissioned_boards_of_this_roster_are_planned(self):
    with tempfile.TemporaryDirectory() as d:
      path, output = Path(d, 's.json'), Path(d, 'out')
      for sel, want in (({'boards': [BOARD, '; id', '../x', 'pca10100'], 'uncovered': []}, BOARD),
                        ({'boards': [BOARD, 7], 'uncovered': []}, ''), ({'boards': [BOARD], 'uncovered': [{}]}, ''),
                        ({'boards': BOARD, 'uncovered': []}, ''), ([], ''), (None, '')):
        with self.subTest(sel=sel), mock.patch.dict(os.environ, GITHUB_OUTPUT=str(output)), \
             contextlib.redirect_stdout(io.StringIO()):
          path.write_text('' if sel is None else json.dumps(sel))
          output.write_text('')
          hil_comment.main(['fork-plan', '--selection', str(path), '--roster', str(ROSTER)])
          self.assertEqual(output.read_text(), f'boards={want}\n')


class Workflows(unittest.TestCase):
  def test_the_rig_runs_the_default_branch_s_code_for_a_fork(self):
    hil, fork = ((ROOT / '.github/workflows' / n).read_text() for n in ('hil.yml', 'hil_comment.yml'))
    rig = hil[hil.index('\n  hil-run:'):hil.index('\n  pr-comment:')]
    self.assertIn('github.event.pull_request.head.repo.full_name == github.repository', rig.split('steps:')[0])
    self.assertNotRegex(fork, r'\bref:|head_ref|refs/pull')
    uses = set(re.findall(r'download-artifact@(\S+)', fork))
    self.assertEqual(uses, {'9000827ccba6bdab643e8b6fd33ac0654aef8333'}, 'v8.0.2: before v7 an entry escapes `path`')
    self.assertIn('--firmware-only', fork)


if __name__ == '__main__':
  unittest.main()
