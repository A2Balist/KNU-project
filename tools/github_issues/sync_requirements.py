"""이미 올라가 있는 요구사항 이슈 40건에 12월 실차 통합 결과를 반영한다. 여러 번 돌려도 중복되지 않는다.

하는 일
  1) new_requirements.csv 의 요구사항(수동 조작 5건, DEC-F-09·10)을 이슈로 추가 — 같은 ID 제목이 있으면 건너뜀
  2) 상태가 바뀐 요구사항 이슈에 '상태: …' 라벨과 변경 내용 댓글(관련 CR·PR)을 단다 — 이미 단 댓글은 다시 안 닮
  3) --close-excluded 를 주면 범위에서 빠진 요구사항(DEC-F-01, PER-F-08)을 '계획 안 함'으로 닫는다

사용법 (gh 설치 + gh auth login 후, 이 폴더에서):
    python sync_requirements.py --repo A2Balist/KNU-project --dry-run
    python sync_requirements.py --repo A2Balist/KNU-project
"""
import argparse, csv, json, subprocess, sys, time

MARK = '<!-- sync-2026-12 -->'

STATUS_LABELS = {  # 라벨: 색상
    '상태: 구현': '0E8A16', '상태: 변경': 'FBCA04', '상태: 제외': 'BFBFBF', '상태: 확인 필요': 'D93F0B',
}

# 요구사항 ID → (상태 라벨, 댓글 내용)
UPDATES = {
    'DEC-F-01': ('상태: 제외', '평행 주차 후보는 범위에서 제외. 부품 오배송으로 실차 기간이 줄어 직각 주차와 AEB에 집중 (CR-01, RSK-01).'),
    'DEC-F-03': ('상태: 제외', '후보 목록 반환·ID 선택 흐름 없음. 인지가 칸 하나를 골라 주고, 웹의 자동주차 버튼이 run_hw를 실행 (CR-10 제안, 팀 결정 필요).'),
    'PER-F-08': ('상태: 제외', '카메라·LiDAR 결합 없이 카메라 단독, 출발 때 3장 중앙값으로 칸 확정. LiDAR는 차 위 수평면만 봐서 바닥 칸 확인 불가 (CR-08).'),
    'PER-F-06': ('상태: 변경', 'LiDAR는 정지 후 새로 돈 2바퀴의 장애물 점만 넘기고, 판단은 두 바퀴 모두 찍힌 셀만 OCCUPIED로 기록(FREE는 안 씀). 3번 연속 실패하면 초음파만 사용 (CR-09).'),
    'PER-F-07': ('상태: 변경', 'Canny + Hough/LSD 주차선 검출 → 인지2 BEV 밝은 사각형 검출 + 차량 좌표 변환, calib_cam·diag_cam 추가. A4·절연테이프 칸 0/20 → 20/20 (CR-07, PR-06·07).'),
    'PER-F-09': ('상태: 변경', '주차 유형은 직각만 (CR-01). 칸 크기 범위 필터로 상자 오인식 방지 (PR-13).'),
    'DEC-NF-01': ('상태: 변경', "'한 변만 통과' 하드 제약 → 칸(+차 반대각선) 셀 경로 비용 ×10, 칸 밖 진입점에서 후진 진입. 시뮬레이션 칸 밟은 판 33 → 1 / 60, 실차 칸 밟은 거리 47/0/31 → 0/0/0 cm (CR-13, PR-11)."),
    'DEC-F-05': ('상태: 구현', '12-05 판단 AEB-L1 구현: 이동 중 상태 보고(20 ms)마다 TTC = 거리/속도, 1.0 s 이하이고 계획 정지점 + 100 mm 안이면 2번 연속 확인 후 제동, 장애물이 비키면 재계획 (CR-11). 실차 검증 남음.'),
    'DEC-F-06': ('상태: 구현', '12-05 판단 AEB-L1 구현 — TTC 조건 충족 시 brake 명령, 결과 AEB_STOPPED 처리 후 최대 3 s 대기·재계획 (CR-11). 실차 검증 남음.'),
    'DEC-NF-02': ('상태: 구현', '12-05 판단 AEB-L1 구현 (CR-11). 시뮬레이션에서 하위 AEB-L0보다 먼저 정지(약 145 mm), TTC 계산 최대 수십 µs.'),
    'DEC-NF-03': ('상태: 구현', '12-05 판단 AEB-L1 구현 (CR-11). 실차 검증 남음.'),
    'C-NF-04': ('상태: 확인 필요', '실차 최종 위치: 좌우 오차 거의 없음, 깊이 방향으로 덜 들어감. 회전 중심(0.65 cm)·직진(+3~5%)은 원인에서 제외, 12-08 --park-offset 기본 0.06 m 적용. 두 출발 방향 확인 남음 (PR-16, RSK-04).'),
    'C-NF-06': ('상태: 확인 필요', '2 m 직진 헤딩 오차 5° 측정 기록 필요 (PR-16).'),
    'PER-NF-01': ('상태: 확인 필요', '초음파 처리 40 ms 측정 기록 필요.'),
    'PER-F-10': ('상태: 확인 필요', '기록 기능의 구현·측정 여부 확인 필요.'),
    'PER-F-11': ('상태: 확인 필요', '기록 기능의 구현·측정 여부 확인 필요.'),
    'PER-F-12': ('상태: 확인 필요', '기록 기능의 구현·측정 여부 확인 필요.'),
}
CLOSE_EXCLUDED = ['DEC-F-01', 'PER-F-08']


def gh(args, dry, quiet=False):
    if dry:
        if not quiet:
            print('  $ gh ' + ' '.join(args[:5]) + (' ...' if len(args) > 5 else ''))
        return ''
    r = subprocess.run(['gh', *args], capture_output=True, text=True, encoding='utf-8')
    if r.returncode != 0:
        print('    ! ' + r.stderr.strip())
        return None
    return r.stdout.strip()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--repo', required=True)
    ap.add_argument('--new', default='new_requirements.csv')
    ap.add_argument('--close-excluded', action='store_true')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()

    print('[1/4] 기존 이슈 읽기')
    out = gh(['issue', 'list', '--repo', a.repo, '--state', 'all', '--limit', '500', '--json', 'number,title,state'], False)
    if out is None:
        sys.exit('이슈 목록을 못 읽었습니다. gh auth login, 저장소 이름을 확인하세요.')
    by_id = {}
    for it in json.loads(out or '[]'):
        t = it['title']
        if t.startswith('[') and ']' in t:
            by_id[t[1:t.index(']')]] = it
    print(f'  ID가 붙은 이슈 {len(by_id)}건')

    print('[2/4] 라벨')
    for lab, color in STATUS_LABELS.items():
        gh(['label', 'create', lab, '--repo', a.repo, '--color', color, '--force'], a.dry_run)
    for lab, color in {'요구사항': 'C5DEF5', '제안(안)': 'D4C5F9', 'SWE.3': 'BFDADC', '판단': '5319E7', '제어': '0E8A16'}.items():
        gh(['label', 'create', lab, '--repo', a.repo, '--color', color, '--force'], a.dry_run, quiet=True)

    print('[3/4] 새 요구사항 추가')
    added = 0
    for r in csv.DictReader(open(a.new, encoding='utf-8')):
        if r['id'] in by_id:
            print(f"  - {r['id']} 이미 있음 (#{by_id[r['id']]['number']})")
            continue
        body = (f"**요구사항 ID:** {r['id']} (제안, 12월 실차 통합 중 추가)\n**파트:** {r['layer']}\n"
                f"**담당 컴포넌트:** {r['component']}\n\n**요구사항**\n{r['text']}\n\n{MARK}")
        url = gh(['issue', 'create', '--repo', a.repo, '--title', f"[{r['id']}] {r['text']}", '--body', body,
                  '--label', f"{r['layer']},요구사항,제안(안),{r['stage']},상태: {r['status']}"], a.dry_run)
        if url is not None:
            added += 1
            print(f"  + {r['id']} {url}")
        if not a.dry_run:
            time.sleep(1)

    print('[4/4] 기존 요구사항 상태 반영')
    done = missing = skipped = 0
    for rid, (label, text) in UPDATES.items():
        it = by_id.get(rid)
        if not it:
            missing += 1
            print(f'  ? {rid} 이슈가 없음 (건너뜀)')
            continue
        n = str(it['number'])
        if not a.dry_run:
            cm = gh(['issue', 'view', n, '--repo', a.repo, '--json', 'comments'], False) or '{}'
            if MARK in cm:
                skipped += 1
                continue
        gh(['issue', 'edit', n, '--repo', a.repo, '--add-label', label], a.dry_run, quiet=True)
        gh(['issue', 'comment', n, '--repo', a.repo, '--body', f"**12월 실차 통합 반영 — {label}**\n\n{text}\n\n{MARK}"], a.dry_run)
        if a.close_excluded and rid in CLOSE_EXCLUDED and it['state'] == 'OPEN':
            gh(['issue', 'close', n, '--repo', a.repo, '--reason', 'not planned'], a.dry_run)
        done += 1
        print(f'  ✓ {rid} (#{n}) {label}')
        if not a.dry_run:
            time.sleep(1)
    print(f'\n완료: 새 요구사항 {added}건, 상태 반영 {done}건, 이미 반영돼 건너뜀 {skipped}건, 이슈 없음 {missing}건')


if __name__ == '__main__':
    main()
