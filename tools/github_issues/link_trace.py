"""요구사항 ↔ 변경 요청(CR)·문제(PR)·리스크(RSK) ↔ 커밋 ↔ 시험을 GitHub 이슈 링크로 묶는다.

이슈 등록(sync_requirements.py, create_process_issues.py)을 끝낸 뒤 레포 폴더 안에서 실행한다.
  1) 각 이슈에 '추적' 댓글을 단다: 관련 이슈(#번호), 관련 커밋(SHA), 관련 시험 파일
     → GitHub가 상대 이슈에도 "mentioned this" 표시를 자동으로 달아 양방향 링크가 된다
  2) docs/TRACEABILITY.md (추적 매트릭스)를 만든다 → 직접 커밋·push
여러 번 돌려도 같은 댓글은 다시 달지 않는다. 관계는 trace_map.csv 에서 고친다.

    python tools/github_issues/link_trace.py --repo A2Balist/KNU-project --dry-run
    python tools/github_issues/link_trace.py --repo A2Balist/KNU-project
"""
import argparse, csv, json, os, re, subprocess, sys, time
from collections import defaultdict

MARK = '<!-- trace-2026-12 -->'
HERE = os.path.dirname(os.path.abspath(__file__))

TESTS = {  # 시험 파일 → 검증하는 ID
    'parking_nav/tests/test_aeb_ttc.py': 'DEC-F-05 DEC-F-06 DEC-NF-02 DEC-NF-03 CR-11',
    'parking_nav/tests/test_entry_switch.py': 'DEC-F-10 CR-14 PR-10 PR-15',
    'parking_nav/tests/test_rotation_clearance.py': 'DEC-F-09 CR-14 PR-09',
    'parking_nav/tests/test_slot_keepout.py': 'DEC-NF-01 CR-13 PR-11',
    'parking_nav/tests/test_heading_sync.py': 'PR-02 PR-03 DEC-F-04',
    'parking_nav/tests/test_lidar_map.py': 'PER-F-06 CR-09',
    'parking_nav/tests/test_perception_link.py': 'CR-04 PR-01 PER-F-09',
    'parking_nav/tests/test_planner.py': 'DEC-F-02',
    'parking_nav/tests/test_navigator.py': 'DEC-F-04',
    'parking_nav/tests/test_grid_map.py': 'PER-F-04 DEC-F-02',
    'parking_nav/tests/test_hw_adapter.py': 'CR-03 C-F-06 C-F-07 C-F-09',
    'perception/시험/test_lidar.py': 'PER-F-06 PR-14',
    'perception/시험/test_integration.py': 'PER-F-06 CR-09',
    'mega_pi/sim/tests.cpp': 'C-F-03 C-F-04 C-F-05 C-F-06 C-F-07 C-F-08 C-F-09 C-F-11 C-F-12 C-F-17 C-F-18 PR-04',
}

ID_RE = re.compile(r'\b(CR|PR|RSK)-(\d{2})((?:[·~,]\s?\d{2})*)')


def expand(m):
    kind, first, rest = m.group(1), int(m.group(2)), m.group(3)
    out, prev = [first], first
    for sep, num in re.findall(r'([·~,])\s?(\d{2})', rest):
        n = int(num)
        out += list(range(prev + 1, n + 1)) if sep == '~' else [n]
        prev = n
    return [f'{kind}-{n:02d}' for n in out]


def ids_in(text):
    found = []
    for m in ID_RE.finditer(text):
        found += expand(m)
    return found


def gh(args, dry):
    if dry:
        return ''
    r = subprocess.run(['gh', *args], capture_output=True, text=True, encoding='utf-8')
    if r.returncode != 0:
        print('    ! ' + r.stderr.strip())
        return None
    return r.stdout.strip()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--repo', required=True)
    ap.add_argument('--map', default=os.path.join(HERE, 'trace_map.csv'))
    ap.add_argument('--out', default='docs/TRACEABILITY.md')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()

    # 이슈 번호
    out = gh(['issue', 'list', '--repo', a.repo, '--state', 'all', '--limit', '500', '--json', 'number,title,state'], False)
    if out is None:
        sys.exit('이슈 목록을 못 읽었습니다 (gh auth login, --repo 확인).')
    num, title, state = {}, {}, {}
    for it in json.loads(out or '[]'):
        t = it['title']
        if t.startswith('[') and ']' in t:
            k = t[1:t.index(']')]
            num[k], title[k], state[k] = it['number'], t[t.index(']') + 1:].strip(), it['state']
    print(f'ID 이슈 {len(num)}건')

    # 관계 (양방향)
    rel = defaultdict(set)
    for r in csv.DictReader(open(a.map, encoding='utf-8')):
        for o in r['related'].split():
            rel[r['id']].add(o); rel[o].add(r['id'])

    # 커밋
    log = subprocess.run(['git', 'log', '--format=%H%x1f%s%x1f%b%x1e'], capture_output=True, text=True, encoding='utf-8').stdout
    commits = defaultdict(list)
    for rec in log.split('\x1e'):
        if '\x1f' not in rec:
            continue
        parts = rec.lstrip('\n').split('\x1f')
        sha, subj, body = parts[0].strip(), parts[1], (parts[2] if len(parts) > 2 else '')
        for i in set(ids_in(subj + ' ' + body)):
            commits[i].append((sha, subj))
    # 요구사항 ID는 관련 CR·PR의 커밋을 물려받음
    tests = defaultdict(list)
    for f, s in TESTS.items():
        if os.path.exists(f):
            for i in s.split():
                tests[i].append(f)

    link = lambda i: f'#{num[i]}' if i in num else i
    print('댓글 달기' + (' (미리보기)' if a.dry_run else ''))
    n_done = n_skip = 0
    for i in sorted(num):
        related = sorted(rel.get(i, ()))
        cs = commits.get(i, [])
        ts = tests.get(i, [])
        if not (related or cs or ts):
            continue
        lines = ['**추적 (traceability)**', '']
        if related:
            lines.append('- 관련 항목: ' + ', '.join(f'{link(r)} ({r})' if r in num else r for r in related))
        if cs:
            lines.append('- 관련 커밋: ' + ', '.join(f'{sha[:7]}' for sha, _ in cs))
        if ts:
            lines.append('- 시험: ' + ', '.join(f'`{t}`' for t in ts))
        lines += ['', MARK]
        if a.dry_run:
            print(f'  {i} (#{num[i]}): 관련 {len(related)} · 커밋 {len(cs)} · 시험 {len(ts)}')
            n_done += 1
            continue
        cm = gh(['issue', 'view', str(num[i]), '--repo', a.repo, '--json', 'comments'], False) or ''
        if MARK in cm:
            n_skip += 1
            continue
        if gh(['issue', 'comment', str(num[i]), '--repo', a.repo, '--body', '\n'.join(lines)], False) is not None:
            n_done += 1
            print(f'  ✓ {i} (#{num[i]})')
        time.sleep(1)
    print(f'댓글 {n_done}건, 이미 있어 건너뜀 {n_skip}건')

    # 매트릭스 (레포 안 .md 파일에서는 #번호·SHA가 자동 링크되지 않아 전체 주소로 쓴다)
    base = f'https://github.com/{a.repo}'
    mlink = lambda i: f'[#{num[i]}]({base}/issues/{num[i]})' if i in num else i
    mc = lambda shas: ' '.join(f'[{x}]({base}/commit/{x})' for x in shas) or '-'
    reqs = sorted([k for k in num if not re.match(r'(CR|PR|RSK)-', k)], key=lambda s: (s.split('-')[0], s))
    md = ['# 추적 매트릭스 (Traceability)', '',
          '요구사항 → 변경 요청(CR)·문제(PR) → 커밋 → 시험. 번호를 누르면 GitHub 이슈로 이동한다. `tools/github_issues/link_trace.py`로 생성.', '',
          '| 요구사항 | 상태 | 변경 요청·문제 | 커밋 | 시험 |', '|---|---|---|---|---|']
    for r in reqs:
        cp = sorted(x for x in rel.get(r, ()) if re.match(r'(CR|PR)-', x))
        shas = sorted({sha[:7] for x in cp for sha, _ in commits.get(x, [])})
        ts = sorted(set(tests.get(r, [])) | {t for x in cp for t in tests.get(x, [])})
        md.append(f"| {mlink(r)} {r} | {'완료' if state.get(r) == 'CLOSED' else '열림'} | "
                  f"{', '.join(mlink(x) + ' ' + x for x in cp) or '-'} | {mc(shas)} | "
                  f"{'<br>'.join(os.path.basename(t) for t in ts) or '-'} |")
    md += ['', '## 변경 요청·문제·리스크 → 커밋', '', '| ID | 제목 | 커밋 |', '|---|---|---|']
    for k in sorted([k for k in num if re.match(r'(CR|PR|RSK)-', k)]):
        md.append(f"| {mlink(k)} {k} | {title[k]} | {mc(sorted({s[:7] for s, _ in commits.get(k, [])}))} |")
    if not a.dry_run:
        os.makedirs(os.path.dirname(a.out), exist_ok=True)
        open(a.out, 'w', encoding='utf-8').write('\n'.join(md) + '\n')
        print(f'{a.out} 작성 → git add {a.out} && git commit -m "[추적] 추적 매트릭스" && git push')
    else:
        print(f'매트릭스 {len(reqs)}행 (미리보기라 파일은 안 씀)')


if __name__ == '__main__':
    main()
