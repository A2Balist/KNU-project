"""process_items.csv의 변경 요청(CR)·문제(PR)·리스크(RSK)를 GitHub 이슈로 등록한다.

사용법 (gh 설치 + `gh auth login` 완료 후, 이 폴더에서):
    python create_process_issues.py --repo 팀계정/저장소이름 --dry-run   # 미리보기
    python create_process_issues.py --repo 팀계정/저장소이름             # 실제 등록
이미 같은 ID로 시작하는 이슈가 있으면 건너뛴다. 상태가 끝난 항목(closed=1)은 등록 후 닫는다.
"""
import argparse, csv, json, subprocess, sys, time

KIND = {  # 종류: (라벨, 색상, 설명, 기록 문서)
    'CR': ('change-request', 'E99695', 'SUP.10 변경 요청', 'docs/process 의 SUP.10 변경 관리 기록'),
    'PR': ('bug', 'D73A4A', 'SUP.9 문제 해결', 'docs/process 의 SUP.9 문제 해결 기록'),
    'RSK': ('risk', 'FBCA04', 'MAN.5 리스크', 'docs/process 의 MAN.5 리스크 관리'),
}
PART = {'인지': '1D76DB', '판단': '5319E7', '제어': '0E8A16', '통합': 'FBCA04'}


def gh(args, dry, capture=True):
    if dry:
        print('  $ gh ' + ' '.join(a if ' ' not in a else repr(a) for a in args[:6]) + (' ...' if len(args) > 6 else ''))
        return ''
    r = subprocess.run(['gh', *args], capture_output=True, text=True, encoding='utf-8', errors='replace')
    if r.returncode != 0:
        print('    ! ' + r.stderr.strip())
        return None
    return r.stdout.strip()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--repo', required=True)
    ap.add_argument('--csv', default='process_items.csv')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()

    print('[1/3] 라벨')
    for lab, color, desc, _ in KIND.values():
        gh(['label', 'create', lab, '--repo', a.repo, '--color', color, '--description', desc, '--force'], a.dry_run)
    for p, color in PART.items():
        gh(['label', 'create', p, '--repo', a.repo, '--color', color, '--force'], a.dry_run)

    print('[2/3] 이미 있는 이슈 확인')
    have = set()
    if not a.dry_run:
        out = gh(['issue', 'list', '--repo', a.repo, '--state', 'all', '--limit', '500', '--json', 'title'], False)
        for it in json.loads(out or '[]'):
            t = it['title']
            if t.startswith('[') and ']' in t:
                have.add(t[1:t.index(']')])

    print('[3/3] 이슈 등록')
    rows = list(csv.DictReader(open(a.csv, encoding='utf-8')))
    made = skipped = 0
    for r in rows:
        if r['id'] in have:
            skipped += 1
            continue
        lab, _, desc, where = KIND[r['kind']]
        body = (f"**ID:** {r['id']} ({desc})\n**상태:** {r['status']}\n**관련:** {r['refs']}\n\n"
                f"{r['detail']}\n\n자세한 내용: {where}")
        labels = lab + (',' + r['part'] if r['part'] in PART else '')
        url = gh(['issue', 'create', '--repo', a.repo, '--title', f"[{r['id']}] {r['title']}",
                  '--body', body, '--label', labels], a.dry_run)
        if url is None:
            continue
        made += 1
        if r['closed'] == '1':
            gh(['issue', 'close', url or '(새 이슈)', '--repo', a.repo, '--comment', f"상태: {r['status']}"], a.dry_run)
        if not a.dry_run:
            time.sleep(1)
    print(f'완료: 새로 {made}건, 이미 있어 건너뜀 {skipped}건 (전체 {len(rows)}건)')


if __name__ == '__main__':
    sys.exit(main())
