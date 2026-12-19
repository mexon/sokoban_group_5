"""
把路徑轉成 plan.h（給 Pocketbot 韌體），可選擇直接編譯燒錄
  python make_plan.py --id 1 --heading N --moves "N N pE wait1 W sig2"
  python make_plan.py --id 1 --cam 0 --tag 42 --moves "..." --flash
      --cam / --image：拍一張照片，用視覺系統讀出車子的起點和朝向（不用手動給 --heading）

moves 的寫法（空白隔開）：
  N E S W       往該方向走一個交叉點（N = 畫面上方，跟視覺的格子座標一樣：y 往下變大）
  pN pE pS pW   往該方向推瓶蓋一格（車子走到瓶蓋所在的交叉點，瓶蓋被推到下一個）
  sigK          IR 廣播「我完成進度 K」（K = 1~255）
  waitK         停下來等另一台廣播進度 >= K
  spinlog       除錯：原地右轉 3 秒並記錄感測器讀值（之後用 read_spinlog.py 讀回）
  drivelog      除錯：循線直走 3 秒並記錄感測器原始讀值（之後用 read_spinlog.py 讀回）
"""
import argparse, os, sys, subprocess
HERE = os.path.dirname(os.path.abspath(__file__))
DIRS = {'N': (0, -1), 'E': (1, 0), 'S': (0, 1), 'W': (-1, 0)}
ORDER = 'NESW'

def parse(moves):
    steps = []
    for tok in moves.split():
        t = tok.strip()
        if t.upper() in DIRS:                         steps.append(('MOVE', t.upper()))
        elif len(t) == 2 and t[0] == 'p' and t[1].upper() in DIRS: steps.append(('PUSH', t[1].upper()))
        elif t.lower().startswith('sig'):             steps.append(('SIGNAL', int(t[3:])))
        elif t.lower().startswith('wait'):            steps.append(('WAIT', int(t[4:])))
        elif t.lower() == 'spinlog':                  steps.append(('SPINLOG', 0))
        elif t.lower() == 'drivelog':                 steps.append(('DRIVELOG', 0))
        else: sys.exit(f'看不懂的步驟：{tok}')
    return steps

def simulate(steps, start, caps, cols, rows, heading='N'):
    """在電腦上先走一遍：檢查有沒有走出場地、推的方向前面有沒有瓶蓋、180 度迴轉數不數得到線"""
    x, y = start; caps = set(caps); ok = True
    print(f'起點 ({x},{y})，朝 {heading}')
    for i, (op, a) in enumerate(steps):
        if op in ('MOVE', 'PUSH'):
            if (ORDER.index(a) - ORDER.index(heading)) % 4 == 2:
                # 車子 180 度是往右轉、數 2 條線，所以右手邊那條路必須存在（場地邊緣可能沒有）
                mx, my = DIRS[ORDER[(ORDER.index(heading) + 1) % 4]]
                if not (0 <= x + mx < cols and 0 <= y + my < rows):
                    print(f'  第 {i+1} 步：在 ({x},{y}) 迴轉 180 度，但右手邊沒有路，車子會數錯線；請改走別的路線'); ok = False
            heading = a
            dx, dy = DIRS[a]; nx, ny = x + dx, y + dy
            if not (0 <= nx < cols and 0 <= ny < rows):
                print(f'  第 {i+1} 步 {op} {a}：走出場地了！'); ok = False
            if op == 'PUSH':
                if (nx, ny) not in caps and caps: print(f'  第 {i+1} 步：({nx},{ny}) 沒有瓶蓋可推'); ok = False
                bx, by = nx + dx, ny + dy
                if not (0 <= bx < cols and 0 <= by < rows): print(f'  第 {i+1} 步：瓶蓋會被推出場地'); ok = False
                if (nx, ny) in caps: caps.discard((nx, ny)); caps.add((bx, by))
            elif (nx, ny) in caps:
                print(f'  第 {i+1} 步：({nx},{ny}) 有瓶蓋，要用 p{a} 推，不然會撞到'); ok = False
            x, y = nx, ny
            print(f'  {i+1:2d}. {op:4s} {a} → ({x},{y})')
        else:
            print(f'  {i+1:2d}. {op} {a}')
    if caps: print('結束時瓶蓋位置：', sorted(caps))
    return ok

def write_plan(steps, robot_id, heading):
    lines = ['// 這個檔案由 make_plan.py 自動產生；不要手改', '#pragma once', '#include <avr/pgmspace.h>',
             '#include "programs/sokoban.h"', '', f'#define PLAN_ROBOT_ID {robot_id}',
             f'#define PLAN_START_HEADING DIR_{heading}', f'#define PLAN_LEN {len(steps)}', '',
             'static const uint8_t PLAN[PLAN_LEN][2] PROGMEM = {']
    for op, a in steps:
        lines.append(f'\t{{OP_{op}, DIR_{a}}},' if op in ('MOVE', 'PUSH') else f'\t{{OP_{op}, {a}}},')
    lines.append('};')
    p = os.path.join(HERE, 'src', 'programs', 'plan.h')
    open(p, 'w', encoding='utf-8').write('\n'.join(lines) + '\n')
    print('已寫入', p)

def from_vision(a):
    """拍一張照片（或讀照片），回傳 (起點, 朝向, 瓶蓋, 場地大小)"""
    sys.path.insert(0, os.path.join(HERE, '..', 'field'))
    os.chdir(os.path.join(HERE, '..', 'field'))
    import cv2, numpy as np
    from step1_field_setup import load_undistort, open_camera, FIELD_FILE
    from step3_robot_track import load_K
    import run_vision
    f = dict(np.load(FIELD_FILE)); und = load_undistort(); K = load_K()
    if a.image: im = cv2.imread(a.image)
    else:
        cap = open_camera(a.cam)
        for _ in range(10): ok, im = cap.read()       # 丟掉前幾張，等曝光穩定
    state, vis, _ = run_vision.step(im, f, und, K)
    cv2.imwrite('plan_snapshot.jpg', vis)
    r = [r for r in state['robots'] if r['id'] == a.tag]
    if not r: sys.exit(f'畫面裡找不到 tag {a.tag}（看 field/plan_snapshot.jpg）')
    r = r[0]
    start = (int(round(r['x'])), int(round(r['y'])))
    heading = ORDER[int(round((90 - r['heading']) / 90)) % 4]   # heading 0°=E、90°=N → N/E/S/W
    caps = [tuple(c['node']) for c in state['caps']]
    print(f'視覺：車子在 {start}（{r["x"]:.2f},{r["y"]:.2f}），朝 {heading}（{r["heading"]:.0f}°），瓶蓋 {caps}')
    os.chdir(HERE)
    return start, heading, caps, (int(f['cols']), int(f['rows']))

def resolve_plan_path(path):
    """依序從當前目錄、pocketbot/、專案根目錄尋找 plan JSON。"""
    candidates = [path, os.path.join(HERE, path), os.path.join(HERE, '..', path)]
    for c in candidates:
        if os.path.isfile(c):
            return c
    return None

if __name__ == '__main__':
    import json
    ap = argparse.ArgumentParser()
    ap.add_argument('--id', type=int, help='這台車的編號（兩台要不一樣；搭配 --plan 預設為 1）')
    ap.add_argument('--moves', help='移動指令字串（若使用 --plan 則可省略）')
    ap.add_argument('--plan', type=str, help='從 solve_plan.py --out 產出的 JSON（預設會自動找 out.json / plan.json）')
    ap.add_argument('--heading', choices=list(ORDER), help='起始車頭方向；有 --cam/--image/--plan 就自動判斷')
    ap.add_argument('--start', help='起點交叉點 x,y（只用來模擬檢查）')
    ap.add_argument('--cols', type=int, default=4, help='交叉點行數（3x4 格預設 4）')
    ap.add_argument('--rows', type=int, default=5, help='交叉點列數（3x4 格預設 5）')
    ap.add_argument('--cam', type=int); ap.add_argument('--image'); ap.add_argument('--tag', type=int, default=42)
    ap.add_argument('--flash', action='store_true', help='產生後直接編譯並燒錄')
    a = ap.parse_args()

    if not a.plan and not a.moves and a.cam is None and not a.image:
        for name in ('out.json', 'plan.json'):
            found = resolve_plan_path(name)
            if found:
                a.plan = found
                break

    if a.plan:
        plan_file = resolve_plan_path(a.plan)
        if not plan_file:
            sys.exit(f'找不到路徑檔：{a.plan}')
        pdata = json.load(open(plan_file, encoding='utf-8'))
        rid = a.id if a.id is not None else 1
        matches = [p for p in pdata.get('plans', []) if p['id'] == rid]
        if not matches:
            sys.exit(f'{a.plan} 裡找不到 id={rid} 的路徑')
        entry = matches[0]
        a.id = rid
        a.moves = entry['moves']
        heading = entry['heading']
        start = tuple(entry['start'])
        cols, rows = int(pdata.get('cols', a.cols)), int(pdata.get('rows', a.rows))
        caps = []
        steps = parse(a.moves)
    elif a.cam is not None or a.image:
        if a.id is None or not a.moves:
            sys.exit('請提供 --id 與 --moves')
        steps = parse(a.moves)
        start, heading, caps, (cols, rows) = from_vision(a)
    else:
        if a.id is None or not a.moves:
            sys.exit('請提供 --id 與 --moves（或改用 --plan plan.json）')
        if not a.heading: sys.exit('沒有用相機的話要給 --heading')
        steps = parse(a.moves)
        heading = a.heading; caps = []; cols, rows = a.cols, a.rows
        start = tuple(map(int, a.start.split(','))) if a.start else None
    if start is not None and not simulate(steps, start, caps, cols, rows, heading):
        if input('模擬有問題，還是要繼續嗎？(y/N) ').lower() != 'y': sys.exit()
    write_plan(steps, a.id, heading)
    if a.flash:
        subprocess.call([sys.executable, os.path.join(HERE, 'build.py'), 'flash'])
