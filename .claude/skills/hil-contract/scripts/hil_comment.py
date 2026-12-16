#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""The HIL workflow's sticky pull request comment: the rig's hil_report.json and the select job's selection rendered
as Markdown, and the check that this run is still the newest for the PR's head before it is posted.

  hil_comment.py render --reports DIR --selection PATH --head SHA --tested SHA --run-url URL --run-id N --attempt N
                        --out FILE [--fork-build-url URL --roster PATH [--changed PATH]]
  hil_comment.py fresh --repo R --pr N --head SHA --run-id N --attempt N
  hil_comment.py fork-plan --selection PATH --roster PATH

`--reports` is the rig job's run root, one `<board>/<profile>/run-*/` per battery: each board's newest report of each
profile (hil_run_report.PROFILE_STEPS) is read through agentrc's report core and judged by its shared run rules, so an
aborted run, a caveat or an unreadable newest report is never a pass and never falls back to an older one. A board or
profile without a run, or a missing or unreadable `--selection`, renders as such, never as a pass or as no affected
boards.
`--fork-build-url`: the PR is a fork's, built by the run at URL and tested by run N with this checkout's harness, the
commit `--tested`, and `--roster`; `--changed` lists the PR's files, one per line. `fork-plan` writes `boards=`, the
commissioned boards of this roster that a fork's selection names, to $GITHUB_OUTPUT.
`fresh` exits 0 when the run is the newest attempt of the PR's newest HIL run for its current head, 1 when it is
stale (the reason on stdout), 2 when the API cannot tell. `render` loads the report core through agentrc.py (in CI
the pin, after `agentrc.py fetch`).
"""
import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hil_run_report as run_report  # noqa: E402

TITLE = '## Hardware-in-the-loop (HIL) Test Report'
PROFILES = run_report.PROFILE_STEPS
VERDICT = {'pass': '✅ passed', 'fail': '❌ failed', 'blocker': '⛔ blocked', 'not-run': '⚪ not run'}
LEGEND = '✅ passed · ❌ failed · blank not run · cleanup: the candidate reinstalled and a benign app proven running'
RUN_NAME = 'HIL PR #{}'   # hil.yml's run-name: a run's pull_requests lists every PR on its head, not the one it is for

# the default branch's, whatever a fork's PR changes in them: what runs on the rig, and the sources it takes a board's
# facts from (hil_test.facts)
HARNESS = ('.claude/skills/hil-contract/scripts/', '.claude/skills/build/scripts/', '.github/workflows/hil',
           'test/hil/')
FACTS = ('CMakeLists.txt', 'linker/', 'lib/nrfx', 'lib/softdevice/', 'src/boards/')


def literal(v, table=False):
  """Report text on one line as an inline code span, so no Markdown, HTML, link or image in it renders; in a table
  cell its pipes are escaped, which GFM unescapes inside the span."""
  text = ' '.join(str(v).splitlines())
  if not text:
    return ''
  fence = '`' * (max(map(len, re.findall('`+', text)), default=0) + 1)
  pad = ' ' if text[0] in '` ' or text[-1] in '` ' else ''   # one space each side is stripped (CommonMark 6.1)
  if table:
    text = text.replace('|', '\\|')
  return f'{fence}{pad}{text}{pad}{fence}'


def board_result(core, run_root, board, profile):
  """(verdict, detail, native body or None) of `board`'s newest `profile` run under run_root/<board>/<profile>, by the
  shared run rules; None when it has no run."""
  runs = sorted(Path(run_root, board, profile).glob('run-*'))   # run-<time>-<pid>: oldest first
  if not runs:
    return None
  reading = core.read_document(runs[-1] / 'hil_report.json', run_report.schema(core))
  body = reading.body if reading.outcome in core.READABLE else None
  row = run_report.shared_run(core, run_report.exit_of(body) if body else None, reading, [board])['rows'][0]
  return row['verdict'], row['detail'], body


def board_lines(result, board, profile):
  verdict, detail, report = result
  title = f'**{VERDICT[verdict]}** · profile {literal(profile)}'
  if report is None:
    return [title, '', f'- {literal(board)}: {literal(detail)}', '']
  row = run_report.row_of(report, board) or {}
  marks = {s.get('step'): run_report.STEP_MARK[bool(s.get('pass'))] for s in row.get('steps') or []
           if isinstance(s, dict)}
  cleanup = row.get('cleanup') or {}
  clean = run_report.STEP_MARK[bool(cleanup.get('pass'))] if cleanup.get('state') not in (None, 'untouched') else ''
  seconds = sum(s.get('seconds') or 0 for s in row.get('steps') or [] if isinstance(s, dict))
  fw = row.get('firmware') or {}
  steps = PROFILES[profile]
  lines = [title + (f' · bootloader {literal(fw["version"])}' if fw.get('version') else ''), '',
           '| Board | ' + ' | '.join(steps) + ' | cleanup | steps |',
           '| --- | ' + ' | '.join(':-:' for _ in steps) + ' | :-: | --: |',
           '| ' + ' | '.join([literal(board, table=True), *(marks.get(s, '') for s in steps), clean,
                              f'{seconds:.0f}s']) + ' |', '']
  if verdict != 'pass':   # a failed cleanup's detail says whether the board's cleanup log took it
    lines += [f'- {literal(board)}: {literal(detail)}', '']
  if earlier := run_report.previous_failure(row):
    lines += [f'- {literal(earlier)}', '']
  return lines


def uncovered(selection, report=None):
  """The selection's uncovered boards and MCU variants, then what the battery itself cannot establish."""
  items = [*((selection or {}).get('uncovered') or []), *((report or {}).get('uncovered') or [])]
  return ['Not covered on this rig:', *(f'- {literal(u)}' for u in items), ''] if items else []


def fork_note(harness, changed):
  """What a fork's report says of the harness: whose it was, and what of the PR's changes (`changed`, None: not known)
  it did not take."""
  lines = [f'From a fork: its firmware, tested with the default branch\'s harness (`{harness[:7]}`).']
  if changed is None:
    lines += ['', '⚠️ Whether this pull request changes that harness could not be read.']
  for paths, what in ((HARNESS, 'Changed by this pull request, not exercised on the rig'),
                      (FACTS, 'Changed by this pull request, the battery expects the default branch\'s')):
    own = [f for f in changed or () if f.startswith(paths)]
    if own:
      more = f' and {len(own) - 5} more' if len(own) > 5 else ''
      lines += ['', f'⚠️ {what}: {", ".join(map(literal, own[:5]))}{more}.']
  return [*lines, '']


def render(results, selection, meta):
  """The comment body. `results` maps (board, profile) to board_result()'s; `selection` is the parsed file or None;
  `meta` is {head, tested, runUrl, runId, attempt}, for a fork's PR also {forkBuildUrl, changed}."""
  fork = meta.get('forkBuildUrl')
  built = f'[build]({fork})' if fork else f'tested `{meta["tested"][:7]}`'
  lines = [TITLE, '', '### ci.json (ci.lan)', '',
           f'_PR head `{meta["head"][:7]}` · {built} · '
           f'[run {meta["runId"]}, attempt {meta["attempt"]}]({meta["runUrl"]})_', '']
  if fork:
    lines += fork_note(meta['tested'], meta['changed'])
  boards = None if selection is None else selection.get('boards') or []
  if boards is None:
    lines += ['_Selection unavailable._', '']
  elif not boards:
    return finish(lines + ['_No affected boards on this rig; no HIL run for this push._', ''] + uncovered(selection))
  else:
    lines += ['_The boards the fork\'s run selected._' if fork   # its own claim of what its change reaches
              else '_Every roster board: the HIL contract or the roster changed._' if selection.get('full')
              else '_Boards the change reaches._', '']
    for board in boards:
      for profile in PROFILES:
        lines += (board_lines(results[board, profile], board, profile) if results.get((board, profile))
                  else [f'**HIL report unavailable for {literal(board)}, profile {literal(profile)}: no run of it '
                        '(run incomplete).**', ''])
  report = next((r[2] for r in results.values() if r and r[2]), None)
  if report:   # once, under every table
    lines += [LEGEND, '']
  return finish(lines + uncovered(selection, report) + [f'_[Reports and logs]({meta["runUrl"]})_'])


def finish(lines):
  """The body with every @mention neutralised: report text never pings anyone."""
  while lines and not lines[-1]:
    lines.pop()
  return re.sub(r'@(?=\w)', '@​', '\n'.join(lines)) + '\n'


def fresh(api, repo, pr, head, run_id, attempt):
  """(fresh, reason): this run is the newest attempt of the PR's newest HIL run for its current head. `api(path)`
  returns the parsed JSON of a GitHub REST GET; its errors propagate."""
  now = api(f'repos/{repo}/pulls/{pr}')['head']['sha']
  if now != head:
    return False, f'PR #{pr} head moved to {now[:7]}; this run tested {head[:7]}'
  runs = api(f'repos/{repo}/actions/workflows/hil.yml/runs?event=pull_request&head_sha={head}&per_page=100')
  runs = [r for r in runs['workflow_runs'] if r.get('display_title') == RUN_NAME.format(pr)]   # newest first
  if not runs:
    return False, f'no HIL run of PR #{pr} listed for {head[:7]}'
  if int(runs[0]['id']) != int(run_id):
    return False, f'run {runs[0]["id"]} is newer than run {run_id} for {head[:7]}'
  latest = runs[0]['run_attempt']
  if int(latest) != int(attempt):
    return False, f'run {run_id} attempt {latest} is newer than attempt {attempt}'
  return True, 'fresh'


def gh_api(path):
  r = subprocess.run(['gh', 'api', path], capture_output=True, text=True)
  if r.returncode:
    raise RuntimeError(f'gh api {path}: exit {r.returncode}: {r.stderr.strip()}')
  return json.loads(r.stdout)


def read_selection(path):
  try:
    sel = json.loads(Path(path).read_text(encoding='utf-8'))
  except (OSError, ValueError):
    return None
  # a fork's is untrusted: anything but its shape is no selection
  ok = isinstance(sel, dict) and all(isinstance(sel.get(k), list) and all(isinstance(v, str) for v in sel[k])
                                     for k in ('boards', 'uncovered'))
  return sel if ok else None


def fork_plan(selection, roster):
  """The commissioned boards of `roster` that the fork's `selection` (read_selection's) names."""
  named = (selection or {}).get('boards') or []
  entries = json.loads(Path(roster).read_text(encoding='utf-8'))['boards']
  return [b['name'] for b in entries if b['name'] in named and (b.get('nrf52') or {}).get('reentry')]


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
  sub = ap.add_subparsers(dest='cmd', required=True)
  r = sub.add_parser('render', help='write the comment body')
  r.add_argument('--reports', required=True,
                 help="the rig job's run root (<board>/<profile>/run-*/), which may be missing")
  r.add_argument('--selection', required=True, help="the select job's hil-selection.json, which may be missing")
  r.add_argument('--head', required=True, help="the PR's head SHA")
  r.add_argument('--tested', required=True, help='the merge commit the rig tested')
  r.add_argument('--run-url', required=True)
  r.add_argument('--run-id', required=True)
  r.add_argument('--attempt', required=True)
  r.add_argument('--out', required=True)
  r.add_argument('--fork-build-url', help="a fork's PR: the run that built it")
  r.add_argument('--roster', help="a fork's PR: the roster it was tested with")
  r.add_argument('--changed', type=Path, help="the fork PR's files, one per line")
  p = sub.add_parser('fork-plan', help="the rig job's boards for a fork's PR")
  p.add_argument('--selection', required=True)
  p.add_argument('--roster', required=True)
  f = sub.add_parser('fresh', help='exit 0 when this run may post, 1 stale, 2 API error')
  f.add_argument('--repo', required=True)
  f.add_argument('--pr', required=True)
  f.add_argument('--head', required=True)
  f.add_argument('--run-id', required=True)
  f.add_argument('--attempt', required=True)
  args = ap.parse_args(argv)
  if args.cmd == 'render' and bool(args.fork_build_url) != bool(args.roster):
    ap.error('--fork-build-url and --roster go together')
  if args.cmd == 'fork-plan':
    boards = ' '.join(fork_plan(read_selection(args.selection), args.roster))
    with open(os.environ['GITHUB_OUTPUT'], 'a', encoding='utf-8') as out:
      out.write(f'boards={boards}\n')
    print('boards:', boards or 'none')
    return 0
  if args.cmd == 'render':
    meta = {'head': args.head, 'tested': args.tested, 'runUrl': args.run_url, 'runId': args.run_id,
            'attempt': args.attempt}
    if args.fork_build_url:
      meta.update(forkBuildUrl=args.fork_build_url,
                  changed=args.changed.read_text(encoding='utf-8').splitlines() if args.changed else None)
    import agentrc
    core = agentrc.load_file('skills/hil/scripts/hil_report_core.py')
    selection = read_selection(args.selection)
    if args.fork_build_url and selection:   # its names become paths under --reports
      selection['boards'] = fork_plan(selection, args.roster)
    boards = (selection or {}).get('boards') or []
    results = {(b, p): board_result(core, args.reports, b, p) for b in boards for p in PROFILES}
    Path(args.out).write_text(render(results, selection, meta), encoding='utf-8')
    return 0
  try:
    ok, why = fresh(gh_api, args.repo, args.pr, args.head, args.run_id, args.attempt)
  except (RuntimeError, OSError, ValueError, KeyError, TypeError, IndexError) as e:
    print(f'cannot tell whether run {args.run_id} is fresh: {type(e).__name__}: {e}', file=sys.stderr)
    return 2
  print(why)
  return 0 if ok else 1


if __name__ == '__main__':
  sys.exit(main())
