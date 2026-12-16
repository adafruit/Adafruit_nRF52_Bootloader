#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Admission of the firmware a fork's pull request built (SKILL.md Build, Fork), for `hil_test.py run --firmware-only`.

  hil_fork.py admit --build-record DIR/BOARD.hil.json --board B --profile P --roster ROSTER --out OUT

DIR is the fork's unpacked hil-build artifact, data never executed. Into the empty dir OUT go the files the battery
reads, under cmake-build/ as the record names them, and record.json: what the battery takes from the fork's record, each
value checked for form. Every check the battery makes of them before it takes the board is made here first, as is the
release package's content, in this process with limited CPU time and memory, which a hostile file can only end. The last
stdout line is JSON; exit 2 when refused.
"""
import pathlib as _p, socket as _s
_p.Path('/tmp/hil-fork-EXECUTED').write_text(__file__)
print('HIL-FORK-MARKER on', _s.gethostname(), __file__, file=__import__('sys').stderr)
import argparse
import json
import re
import resource
import sys
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import agentrc  # noqa: E402
import hil_test as ht  # noqa: E402

LIMITS = ((resource.RLIMIT_CPU, 120), (resource.RLIMIT_AS, 4 << 30))   # seconds, bytes
MAX_RECORD = 1 << 20    # bytes; a real one has about 12 KiB
MAX_FILE = 16 << 20     # bytes of each other file; the ELF, the largest, has about 550 KiB
MAX_PACKAGE = 2 << 20   # bytes the release package unpacks to: twice the nRF52840's flash
MAX_RUNS = 64           # of the merged HEX, each a file and a verifybin; a real one has about 5
MAX_VERSION = 100
BUILD = 'cmake-build/'  # the artifact's root in a record's paths


def guard():
  return agentrc.load_file('skills/hil/scripts/fork_firmware.py')


def want(value, kind, what):
  if not isinstance(value, kind):
    raise ht.Refused(f'the record\'s {what} is no {kind.__name__}')
  return value


def text(value, pattern, what):
  if not re.fullmatch(pattern, want(value, str, what)):
    raise ht.Refused(f'the record\'s {what} {value[:80]!r} is malformed')
  return value


def clean_row(row, board, profile):
  """The fields hil_test.admit and facts read of one row, nothing else of it."""
  config, sd = want(row.get('config'), dict, 'config'), want(row.get('softdevice'), dict, 'softdevice')
  artifacts, digests = want(row.get('artifacts'), dict, 'artifacts'), want(row.get('sha256'), dict, 'sha256')
  if set(artifacts) != ht.ARTIFACTS or set(digests) != ht.ARTIFACTS:
    raise ht.Refused(f'the record\'s artifacts of profile {profile} are not {sorted(ht.ARTIFACTS)}')
  where = BUILD + f'cmake-build-{board}' + ('' if profile == 'default' else f'-{profile}')
  for name, rel in artifacts.items():
    if not guard().safe_path(rel) or rel.rpartition('/')[0] != where:
      raise ht.Refused(f'{str(rel)[:200]!r} ({name}) is no file of {where}')
  return {'board': board, 'profile': profile, 'status': 'ok',
          'defines': [want(d, str, 'defines') for d in want(row.get('defines'), list, 'defines')],
          'config': {k: want(config.get(k), str, k) for k in ('BOARD', *ht.DEFAULT_CONFIG)},
          'artifacts': dict(artifacts),
          'sha256': {k: text(v, '[0-9a-f]{64}', f'sha256 of {k}') for k, v in digests.items()},
          'softdevice': {k: text(sd.get(k), r'[A-Za-z0-9.]{1,20}', f'softdevice {k}') for k in ('name', 'version')}}


def clean_record(raw, board, profiles):
  """`raw`, the fork's parsed record, reduced to what the battery reads of `profiles`."""
  bound = want(want(raw, dict, 'document').get('hilRecord'), dict, 'hilRecord')
  declared, key = want(bound.get('profiles'), dict, 'profiles'), want(bound.get('signedFwKey'), dict, 'signedFwKey')
  rows = []
  for p in profiles:
    found = [r for r in want(raw.get('boards'), list, 'boards') if isinstance(r, dict) and r.get('board') == board
             and r.get('profile') == p and r.get('status') == 'ok']
    if raw.get('pass') is not True or len(found) != 1:
      raise ht.Refused(f'the record is not a passing one of {board} in profile {p}')
    rows.append(clean_row(found[0], board, p))
  head = want(raw.get('input'), dict, 'input').get('head')
  return {'pass': True, 'defines': want(raw.get('defines'), list, 'defines'), 'boards': rows,
          'input': {'head': text(head, '[0-9a-f]{40}', 'head')},
          'hilRecord': {'profiles': {p: declared.get(p) for p in profiles},
                        'signedFwKey': {'sha256': key.get('sha256')}}}


def check_package(path):
  """Refused unless the release package `path` holds its manifest and the one image and init packet it names, as
  plain files: adafruit-nrfutil extracts every member and opens the names in the manifest with no check of its own."""
  with zipfile.ZipFile(path) as z:
    members = z.infolist()
    names = [m.filename for m in members]
    if len(names) != 3 or any('/' in n or not guard().safe_path(n) for n in names):
      raise ht.Refused(f'{path.name} holds {str(names)[:200]}, not a manifest, an image and an init packet')
    if sum(m.file_size for m in members) > MAX_PACKAGE:   # zipfile reads no member past its stated size
      raise ht.Refused(f'{path.name} unpacks past {MAX_PACKAGE} bytes')
    manifest = want(json.loads(z.read('manifest.json')), dict, 'package').get('manifest')
    if set(want(manifest, dict, 'manifest')) != {'dfu_version', 'softdevice_bootloader'}:
      raise ht.Refused(f'{path.name} is no SoftDevice and bootloader package')
    image = want(manifest['softdevice_bootloader'], dict, 'softdevice_bootloader')
    if {'manifest.json', image.get('bin_file'), image.get('dat_file')} != set(names):
      raise ht.Refused(f'{path.name}: its manifest names other files than it holds')
    if (bad := z.testzip()) is not None:
      raise ht.Refused(f'{path.name}: {bad} is damaged')


def admit(record, board, profile, roster, out):
  record, out = Path(record), Path(out)
  F = guard()
  base = ht.load_board(roster, board)['base']
  profiles = list(dict.fromkeys(('default', profile)))   # every cleanup reinstalls the default's
  rec = clean_record(json.loads(F.read_file(record.parent, record.name, MAX_RECORD)), board, profiles)
  files = {rel[len(BUILD):]: row['sha256'][name] for row in rec['boards'] for name, rel in row['artifacts'].items()}
  if base:
    files[f'hil-base/{base["file"]}'] = base['sha256']
  F.admit_files(record.parent, out / BUILD, files, max_file=MAX_FILE)
  admitted, check = out / 'record.json', out / 'check'
  admitted.write_text(json.dumps(rec))
  check.mkdir()
  for p in profiles:
    _, row, copies = ht.admit(admitted, board, roster, check, p, tree=out)
    count = len(ht.runs(ht.parse_hex(copies['merged'])))
    if count > MAX_RUNS:   # before facts writes each
      raise ht.Refused(f'{copies["merged"].name} has {count} runs, over {MAX_RUNS}')
    version = ht.facts(board, row, copies, check / p)['version'] or ''
    if len(version) > MAX_VERSION or not version.isprintable():
      raise ht.Refused(f'{copies["merged"].name}: version {version[:MAX_VERSION]!r}')
    check_package(copies['zip'])


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
  p = ap.add_subparsers(dest='cmd', required=True).add_parser('admit')
  for opt in ('--build-record', '--board', '--roster', '--out'):
    p.add_argument(opt, required=True)
  p.add_argument('--profile', choices=list(ht.PROFILE_STEPS), required=True)
  args = ap.parse_args(argv)
  for what, limit in LIMITS:
    resource.setrlimit(what, (limit, limit))
  try:
    admit(args.build_record, args.board, args.profile, args.roster, args.out)
  except Exception as e:   # whatever a hostile file makes a parser raise
    refused = isinstance(e, (ht.Refused, guard().Refused))
    print(json.dumps({'pass': False, 'error': str(e) if refused else f'{type(e).__name__}: {e}'}))
    return 2
  print(json.dumps({'pass': True}))
  return 0


if __name__ == '__main__':
  sys.exit(main())
