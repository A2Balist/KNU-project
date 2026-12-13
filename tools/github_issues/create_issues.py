"""requirements.csv의 요구사항을 GitHub 이슈로 한 번에 등록한다.

사용법 (gh 설치 + `gh auth login` 완료 후):
    python create_issues.py --repo 팀계정/저장소이름            # 실제 등록
    python create_issues.py --repo 팀계정/저장소이름 --dry-run  # 등록 없이 미리보기
"""
import argparse, csv, subprocess, sys, time

# 파트별 담당자 GitHub 아이디 — 비워두면 담당자 없이 등록됨
ASSIGNEE = {
    '인지': '',   # 김건우
    '판단': '',   # 정성진
    '제어': '',   # 신승빈
}

LABELS = {  # 이름: (색상, 설명)
    '인지': ('1D76DB', '인지 파트'), '판단': ('5319E7', '판단 파트'),
    '제어': ('0E8A16', '제어 파트'), '통합': ('FBCA04', '통합 모듈'),
    '요구사항': ('C5DEF5', 'SYS.2 요구사항'),
    'SWE.3': ('BFDADC', '상세 설계·구현'), 'SWE.4': ('BFDADC', '단위 검증'),
    'SWE.5': ('BFDADC', '통합 시험'), 'SWE.6': ('BFDADC', '적격성 시험'),
    'bug': ('D73A4A', 'SUP.9 문제 해결'), 'change-request': ('E99695', 'SUP.10 변경 요청'),
}

def gh(args, dry):
    print('  $ gh ' + ' '.join(args[:4]) + (' ...' if len(args) > 4 else ''))
    if dry:
        return True
    r = subprocess.run(['gh', *args], capture_output=True, text=True)
    if r.returncode != 0:
        print('    ! ' + r.stderr.strip())
    else:
        out = r.stdout.strip()
        if out: print('    → ' + out)
    return r.returncode == 0

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--repo', required=True, help='팀계정/저장소이름')
    ap.add_argument('--csv', default='requirements.csv')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()

    print('[1/2] 라벨 생성')
    for name, (color, desc) in LABELS.items():
        gh(['label', 'create', name, '--repo', a.repo, '--color', color, '--description', desc, '--force'], a.dry_run)

    print('[2/2] 이슈 생성')
    with open(a.csv, encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    ok = 0
    for row in rows:
        title = f"[{row['id']}] {row['text']}"
        body = (f"**요구사항 ID:** {row['id']}\n"
                f"**파트:** {row['layer']}\n"
                f"**담당 컴포넌트:** {row['component']}\n\n"
                f"**요구사항**\n{row['text']}\n\n"
                f"**완료 기준**\n- [ ] 구현 (SWE.3)\n- [ ] 단위 검증 통과 (SWE.4)\n- [ ] PR 리뷰·머지\n")
        args = ['issue', 'create', '--repo', a.repo, '--title', title, '--body', body,
                '--label', f"{row['layer']},요구사항,{row['stage']}"]
        if ASSIGNEE.get(row['layer']):
            args += ['--assignee', ASSIGNEE[row['layer']]]
        if gh(args, a.dry_run):
            ok += 1
        if not a.dry_run:
            time.sleep(1)  # GitHub API 연속 요청 제한 회피
    print(f'완료: {ok}/{len(rows)}건')

if __name__ == '__main__':
    sys.exit(main())
