"""
Pocketbot Sokoban 路徑動畫驗證器（瀏覽器互動動畫，免額外套件）

功能：
  1. 直接讀取 solve_plan.py 產生的 out.json / plan.json（預設自動尋找 out.json）
  2. 若 JSON 未含 caps 欄位，自動依路徑中的 pN/pE/pS/pW 與 goals 反推瓶蓋初始位置
  3. 同步驗證出界、撞車、撞瓶蓋、邊界 180° 禁轉（右手無黑線）、IR 死鎖與目標達成狀況
  4. 啟動本機網頁動畫播放器（支援播放/暫停、單步前進/後退、時間軸拖曳、速度調整、軌跡顯示、重新載入 JSON）

使用方式：
  python pocketbot/animate_plan.py
  python pocketbot/animate_plan.py out.json
  python pocketbot/animate_plan.py out.json --caps "1,2 2,2 2,1 3,1"
  python pocketbot/animate_plan.py out.json --state field/output/state.json
  python pocketbot/animate_plan.py out.json --check           # 純文字驗證，不開網頁
  python pocketbot/animate_plan.py out.json --export anim.html  # 匯出獨立 HTML 檔
"""
import argparse
import http.server
import json
import os
import socketserver
import sys
import threading
import webbrowser

HERE = os.path.dirname(os.path.abspath(__file__))
DIRS = {'N': (0, -1), 'E': (1, 0), 'S': (0, 1), 'W': (-1, 0)}
ORDER = 'NESW'
# 畫面座標（y 往下為正）的角度：E=0°, S=90°, W=180°, N=-90°
HEADING_DEG = {'E': 0.0, 'S': 90.0, 'W': 180.0, 'N': -90.0}


def resolve_plan_path(path):
    """依序從當前目錄、pocketbot/、專案根目錄尋找 plan JSON。"""
    candidates = [path, os.path.join(HERE, path), os.path.join(HERE, '..', path)]
    for c in candidates:
        if os.path.isfile(c):
            return os.path.abspath(c)
    return None


def parse_moves(moves):
    """將 moves 字串或列表解析成 (op, arg) 序列。"""
    tokens = moves.split() if isinstance(moves, str) else list(moves)
    steps = []
    for tok in tokens:
        t = str(tok).strip()
        if not t:
            continue
        if t.upper() in DIRS:
            steps.append(('MOVE', t.upper()))
        elif len(t) == 2 and t[0].lower() == 'p' and t[1].upper() in DIRS:
            steps.append(('PUSH', t[1].upper()))
        elif t.lower().startswith('sig'):
            steps.append(('SIGNAL', int(t[3:])))
        elif t.lower().startswith('wait'):
            steps.append(('WAIT', int(t[4:])))
        elif t.lower() in ('spinlog', 'drivelog'):
            steps.append((t.upper(), 0))
        else:
            raise ValueError(f'看不懂的指令：{tok}')
    return steps


def parse_points(text):
    pts = []
    for tok in text.replace(';', ' ').split():
        x_s, y_s = tok.split(',')
        pts.append((int(x_s), int(y_s)))
    return pts


def can_turn_180(x, y, heading, cols, rows):
    """檢查 180° 右轉時右手邊是否有黑線可數。"""
    right_dir = ORDER[(ORDER.index(heading) + 1) % 4]
    mx, my = DIRS[right_dir]
    return 0 <= x + mx < cols and 0 <= y + my < rows


def load_caps_from_state(path):
    with open(path, encoding='utf-8') as f:
        state = json.load(f)
    return [tuple(map(int, c['node'])) for c in state.get('caps', [])]


def infer_initial_caps(plans, cols, rows, goals):
    """
    當 JSON 沒有提供初始 caps 時，透過模擬路徑中的 PUSH 與 goals 自動反推初始瓶蓋座標。
    """
    sim_robots = []
    for p in plans:
        sim_robots.append({
            'id': p['id'],
            'x': int(p['start'][0]),
            'y': int(p['start'][1]),
            'heading': p['heading'].upper(),
            'steps': parse_moves(p['moves']),
            'pc': 0,
            'cp': 0,
        })

    inferred_init = []
    cap_at = {}       # pos -> cap_idx
    touched = set()   # 曾經有車經過或有瓶蓋待過的位置

    for r in sim_robots:
        touched.add((r['x'], r['y']))

    max_rounds = sum(len(r['steps']) for r in sim_robots) * 2 + 10
    for _ in range(max_rounds):
        progressed = False
        for r in sim_robots:
            while r['pc'] < len(r['steps']):
                op, arg = r['steps'][r['pc']]
                if op == 'SIGNAL':
                    r['cp'] = max(r['cp'], arg)
                    r['pc'] += 1
                    progressed = True
                elif op == 'WAIT':
                    other_cp = max((o['cp'] for o in sim_robots if o['id'] != r['id']), default=0)
                    if other_cp >= arg:
                        r['pc'] += 1
                        progressed = True
                    else:
                        break
                else:
                    break

        moved_any = False
        for r in sim_robots:
            if r['pc'] >= len(r['steps']):
                continue
            op, arg = r['steps'][r['pc']]
            if op == 'WAIT':
                continue
            if op in ('SPINLOG', 'DRIVELOG'):
                r['pc'] += 1
                moved_any = True
                continue

            dx, dy = DIRS[arg]
            nx, ny = r['x'] + dx, r['y'] + dy
            if op == 'MOVE':
                touched.add((nx, ny))
            elif op == 'PUSH':
                bx, by = nx + dx, ny + dy
                if (nx, ny) not in cap_at and (nx, ny) not in touched:
                    cap_idx = len(inferred_init)
                    inferred_init.append((nx, ny))
                    cap_at[(nx, ny)] = cap_idx
                if (nx, ny) in cap_at:
                    cid = cap_at.pop((nx, ny))
                    if 0 <= bx < cols and 0 <= by < rows:
                        cap_at[(bx, by)] = cid
                touched.add((nx, ny))
                touched.add((bx, by))
            r['x'], r['y'], r['heading'] = nx, ny, arg
            r['pc'] += 1
            moved_any = True

        if not moved_any and not progressed:
            break

    goal_set = {tuple(g) for g in goals}
    for gx, gy in goals:
        g = (gx, gy)
        if g not in cap_at and g not in touched and g in goal_set:
            cap_idx = len(inferred_init)
            inferred_init.append(g)
            cap_at[g] = cap_idx

    return inferred_init


def build_timeline(plan_data, explicit_caps=None, source_name='out.json'):
    """
    將 JSON 路徑模擬成可單步回放、可播放動畫的時間軸關鍵影格（frames）。
    """
    cols = int(plan_data.get('cols', 4))
    rows = int(plan_data.get('rows', 5))
    goals = [list(map(int, g)) for g in plan_data.get('goals', [])]
    plans = plan_data.get('plans', [])
    if not plans:
        raise ValueError('JSON 中沒有任何 plans')

    caps_inferred = explicit_caps is None
    if explicit_caps is None:
        if 'caps' in plan_data and plan_data['caps'] is not None:
            init_caps = [tuple(map(int, c)) for c in plan_data['caps']]
            caps_inferred = False
        else:
            init_caps = infer_initial_caps(plans, cols, rows, goals)
    else:
        init_caps = [tuple(map(int, c)) for c in explicit_caps]

    robots = []
    for idx, p in enumerate(plans):
        head = p['heading'].upper()
        robots.append({
            'idx': idx,
            'id': p['id'],
            'x': int(p['start'][0]),
            'y': int(p['start'][1]),
            'heading': head,
            'deg': HEADING_DEG[head],
            'steps': parse_moves(p['moves']),
            'pc': 0,
            'cp': 0,
            'status': 'IDLE',
            'wait_target': None,
            'trail': [[int(p['start'][0]), int(p['start'][1])]],
        })

    caps_pos = [list(c) for c in init_caps]
    errors = []

    def snapshot(desc, events=None):
        return {
            'desc': desc,
            'events': events or [],
            'robots': [
                {
                    'id': r['id'],
                    'idx': r['idx'],
                    'x': r['x'],
                    'y': r['y'],
                    'heading': r['heading'],
                    'deg': r['deg'],
                    'pc': r['pc'],
                    'total': len(r['steps']),
                    'cp': r['cp'],
                    'status': r['status'],
                    'wait_target': r['wait_target'],
                    'trail': [list(pt) for pt in r['trail']],
                }
                for r in robots
            ],
            'caps': [list(c) for c in caps_pos],
            'errors': list(errors),
        }

    frames = [snapshot('初始狀態' + ('（瓶蓋位置由路徑自動反推）' if caps_inferred else ''))]

    max_rounds = sum(len(r['steps']) for r in robots) * 3 + 20
    for _ in range(max_rounds):
        if all(r['pc'] >= len(r['steps']) for r in robots):
            break

        round_events = []
        progressed = False

        for r in robots:
            while r['pc'] < len(r['steps']):
                op, arg = r['steps'][r['pc']]
                if op == 'SIGNAL':
                    r['cp'] = max(r['cp'], arg)
                    r['status'] = 'SIGNAL'
                    r['wait_target'] = None
                    r['pc'] += 1
                    progressed = True
                    round_events.append({
                        'rid': r['id'],
                        'op': 'SIGNAL',
                        'arg': arg,
                        'from': [r['x'], r['y']],
                        'to': [r['x'], r['y']],
                        'from_deg': r['deg'],
                        'to_deg': r['deg'],
                        'cap_idx': None,
                    })
                elif op == 'WAIT':
                    other_cp = max((o['cp'] for o in robots if o['id'] != r['id']), default=0)
                    if other_cp >= arg:
                        r['status'] = 'IDLE'
                        r['wait_target'] = None
                        r['pc'] += 1
                        progressed = True
                    else:
                        r['status'] = 'WAIT'
                        r['wait_target'] = arg
                        break
                else:
                    break

        step_descs = [f"#{ev['rid']} sig{ev['arg']}" for ev in round_events]
        occupied_robots = {(r['x'], r['y']): r['id'] for r in robots}

        for r in robots:
            if r['pc'] >= len(r['steps']):
                if r['status'] != 'SIGNAL':
                    r['status'] = 'DONE'
                continue
            op, arg = r['steps'][r['pc']]
            if op == 'WAIT':
                r['status'] = 'WAIT'
                r['wait_target'] = arg
                step_descs.append(f"#{r['id']} wait{arg}（等待中）")
                continue

            if op in ('SPINLOG', 'DRIVELOG'):
                r['pc'] += 1
                r['status'] = op
                progressed = True
                step_descs.append(f"#{r['id']} {op.lower()}")
                continue

            old_x, old_y, old_head = r['x'], r['y'], r['heading']
            old_deg = r['deg']
            turn_diff = (ORDER.index(arg) - ORDER.index(old_head)) % 4

            if turn_diff == 2 and not can_turn_180(old_x, old_y, old_head, cols, rows):
                errors.append(f"#{r['id']} 第 {r['pc'] + 1} 步：在 ({old_x},{old_y}) 朝 {old_head} 迴轉 180°，但右手邊沒有黑線可數！")

            if turn_diff == 0:
                to_deg = old_deg
            elif turn_diff == 1:
                to_deg = old_deg + 90.0
            elif turn_diff == 2:
                to_deg = old_deg + 180.0
            else:
                to_deg = old_deg - 90.0

            dx, dy = DIRS[arg]
            nx, ny = old_x + dx, old_y + dy

            if not (0 <= nx < cols and 0 <= ny < rows):
                errors.append(f"#{r['id']} 第 {r['pc'] + 1} 步 {op} {arg}：從 ({old_x},{old_y}) 移動到 ({nx},{ny}) 超出場地！")
                r['pc'] += 1
                r['status'] = 'ERROR'
                progressed = True
                step_descs.append(f"#{r['id']} {op} {arg}（出界錯誤）")
                continue

            if (nx, ny) in occupied_robots and occupied_robots[(nx, ny)] != r['id']:
                errors.append(f"#{r['id']} 第 {r['pc'] + 1} 步：目標 ({nx},{ny}) 撞到 #{occupied_robots[(nx, ny)]}！")

            cap_idx = None
            cap_from = None
            cap_to = None
            caps_tuples = [tuple(c) for c in caps_pos]

            if op == 'PUSH':
                if (nx, ny) not in caps_tuples:
                    errors.append(f"#{r['id']} 第 {r['pc'] + 1} 步 p{arg}：({nx},{ny}) 沒有瓶蓋可推！")
                else:
                    cap_idx = caps_tuples.index((nx, ny))
                    bx, by = nx + dx, ny + dy
                    if not (0 <= bx < cols and 0 <= by < rows):
                        errors.append(f"#{r['id']} 第 {r['pc'] + 1} 步 p{arg}：瓶蓋被推出場地 ({bx},{by})！")
                    elif (bx, by) in caps_tuples:
                        errors.append(f"#{r['id']} 第 {r['pc'] + 1} 步 p{arg}：({bx},{by}) 已經有另一個瓶蓋！")
                    else:
                        cap_from = [nx, ny]
                        cap_to = [bx, by]
                        caps_pos[cap_idx] = [bx, by]
                step_descs.append(f"#{r['id']} p{arg} ({old_x},{old_y})→({nx},{ny}) 推瓶蓋→({nx + dx},{ny + dy})")
            else:
                if (nx, ny) in caps_tuples:
                    errors.append(f"#{r['id']} 第 {r['pc'] + 1} 步 {arg}：({nx},{ny}) 有瓶蓋，未使用 p{arg} 會撞到！")
                step_descs.append(f"#{r['id']} {arg} ({old_x},{old_y})→({nx},{ny})")

            occupied_robots.pop((old_x, old_y), None)
            occupied_robots[(nx, ny)] = r['id']
            r['x'], r['y'], r['heading'], r['deg'] = nx, ny, arg, to_deg
            r['status'] = op
            r['wait_target'] = None
            r['pc'] += 1
            r['trail'].append([nx, ny])
            progressed = True

            round_events.append({
                'rid': r['id'],
                'op': op,
                'arg': arg,
                'from': [old_x, old_y],
                'to': [nx, ny],
                'from_deg': old_deg,
                'to_deg': to_deg,
                'cap_idx': cap_idx,
                'cap_from': cap_from,
                'cap_to': cap_to,
            })

        if not progressed:
            errors.append('IR 同步死鎖：所有未完成機器人都在等待訊號！')
            frames.append(snapshot('IR 死鎖停止', round_events))
            break

        frames.append(snapshot(' ｜ '.join(step_descs), round_events))

    for r in robots:
        if r['pc'] >= len(r['steps']) and r['status'] != 'ERROR':
            r['status'] = 'DONE'

    final_caps_set = {tuple(c) for c in caps_pos}
    goal_tuples = [tuple(g) for g in goals]
    covered = sum(1 for g in goal_tuples if g in final_caps_set)
    goal_ok = (covered == len(goal_tuples))
    if not goal_ok:
        missing = [list(g) for g in goal_tuples if g not in final_caps_set]
        errors.append(f'結束時目標未全數覆蓋（{covered}/{len(goal_tuples)}），缺少：{missing}')

    frames.append(snapshot(
        f'執行完畢（達成目標 {covered}/{len(goal_tuples)}）' if not errors else f'執行結束（發現 {len(errors)} 個問題）'
    ))

    return {
        'source': source_name,
        'cols': cols,
        'rows': rows,
        'goals': goals,
        'init_caps': [list(c) for c in init_caps],
        'caps_inferred': caps_inferred,
        'frames': frames,
        'errors': errors,
        'goal_ok': goal_ok,
        'covered': covered,
    }


HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>Pocketbot Sokoban 路徑動畫驗證器</title>
<style>
  :root {
    --bg: #f1f5f9;
    --panel: #ffffff;
    --border: #cbd5e1;
    --text: #0f172a;
    --muted: #64748b;
    --accent: #2563eb;
    --ok-bg: #dcfce7;
    --ok-fg: #166534;
    --err-bg: #fee2e2;
    --err-fg: #991b1b;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "Noto Sans TC", sans-serif;
    background: var(--bg);
    color: var(--text);
    height: 100vh;
    display: flex;
    flex-direction: column;
  }
  header {
    background: var(--panel);
    border-bottom: 1px solid var(--border);
    padding: 10px 16px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    flex-wrap: wrap;
  }
  .title { font-weight: 700; font-size: 16px; }
  .meta { font-size: 13px; color: var(--muted); }
  .actions { display: flex; gap: 8px; align-items: center; }
  button, label.btn {
    border: 1px solid var(--border);
    background: #fff;
    color: var(--text);
    padding: 6px 12px;
    border-radius: 6px;
    cursor: pointer;
    font-size: 13px;
    font-weight: 500;
  }
  button:hover, label.btn:hover { background: #f8fafc; border-color: #94a3b8; }
  button.primary { background: var(--accent); color: #fff; border-color: var(--accent); }
  button.primary:hover { background: #1d4ed8; }
  .banner {
    margin: 10px 16px 0;
    padding: 8px 14px;
    border-radius: 8px;
    font-size: 13px;
    font-weight: 600;
  }
  .banner.ok { background: var(--ok-bg); color: var(--ok-fg); }
  .banner.err { background: var(--err-bg); color: var(--err-fg); }
  main {
    flex: 1;
    min-height: 0;
    display: grid;
    grid-template-columns: 1fr 330px;
    gap: 12px;
    padding: 10px 16px;
  }
  .canvas-wrap {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    position: relative;
    overflow: hidden;
    display: flex;
    align-items: stretch;
  }
  canvas { width: 100%; height: 100%; display: block; }
  .sidebar {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    display: flex;
    flex-direction: column;
    min-height: 0;
    overflow: hidden;
  }
  .sidebar h3 {
    margin: 0;
    padding: 10px 12px;
    font-size: 14px;
    border-bottom: 1px solid var(--border);
    display: flex;
    justify-content: space-between;
    align-items: center;
  }
  .step-list {
    flex: 1;
    overflow-y: auto;
    list-style: none;
    margin: 0;
    padding: 6px;
  }
  .step-list li {
    padding: 6px 8px;
    border-radius: 6px;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 12px;
    cursor: pointer;
    line-height: 1.4;
  }
  .step-list li:hover { background: #f1f5f9; }
  .step-list li.active { background: var(--accent); color: #fff; }
  .info-box {
    border-top: 1px solid var(--border);
    padding: 10px 12px;
    font-size: 12px;
    line-height: 1.55;
    background: #f8fafc;
    white-space: pre-line;
  }
  footer {
    background: var(--panel);
    border-top: 1px solid var(--border);
    padding: 10px 16px;
    display: flex;
    align-items: center;
    gap: 10px;
    flex-wrap: wrap;
  }
  .scrub { flex: 1; min-width: 140px; }
  .counter { font-variant-numeric: tabular-nums; font-size: 13px; min-width: 58px; text-align: center; }
  .speed-box { display: flex; align-items: center; gap: 6px; font-size: 13px; }
  @media (max-width: 820px) {
    main { grid-template-columns: 1fr; grid-template-rows: 1fr 240px; }
  }
</style>
</head>
<body>
<header>
  <div>
    <div class="title">Pocketbot Sokoban 路徑動畫驗證器</div>
    <div class="meta" id="metaText">載入中...</div>
  </div>
  <div class="actions">
    <label style="font-size:13px; display:flex; align-items:center; gap:4px; cursor:pointer;">
      <input type="checkbox" id="trailToggle" checked /> 顯示軌跡
    </label>
    <button id="reloadBtn" style="display:none;">重新載入</button>
    <label class="btn" id="uploadLabel" style="display:none;">
      選擇 JSON<input type="file" id="fileInput" accept=".json" hidden />
    </label>
  </div>
</header>

<div class="banner ok" id="banner"></div>

<main>
  <div class="canvas-wrap"><canvas id="fieldCanvas"></canvas></div>
  <aside class="sidebar">
    <h3><span>步驟時間軸</span><span class="meta" id="capsModeTag"></span></h3>
    <ul class="step-list" id="stepList"></ul>
    <div class="info-box" id="infoBox"></div>
  </aside>
</main>

<footer>
  <button id="resetBtn">⏮ 重置 (R)</button>
  <button id="prevBtn">◀ 上一步</button>
  <button id="playBtn" class="primary">▶ 播放 (Space)</button>
  <button id="nextBtn">下一步 ▶</button>
  <span class="counter" id="stepCounter">0 / 0</span>
  <input type="range" class="scrub" id="scrubber" min="0" max="0" value="0" />
  <div class="speed-box">
    <span>速度</span>
    <input type="range" id="speedSlider" min="0.25" max="4" step="0.25" value="1" />
    <span id="speedLabel">1.0x</span>
  </div>
</footer>

<script>
const INITIAL_SIM = __INITIAL_SIM__;
const SERVER_MODE = __SERVER_MODE__;
const ROBOT_COLORS = ['#2563eb', '#d97706', '#7c3aed', '#0891b2'];

let sim = INITIAL_SIM;
let frameIdx = 0;
let subT = 1.0;
let playing = false;
let rafId = null;
let lastTs = null;
let pauseHold = 0;

const canvas = document.getElementById('fieldCanvas');
const ctx = canvas.getContext('2d');
const stepList = document.getElementById('stepList');
const scrubber = document.getElementById('scrubber');
const speedSlider = document.getElementById('speedSlider');
const trailToggle = document.getElementById('trailToggle');

if (SERVER_MODE) {
  document.getElementById('reloadBtn').style.display = 'inline-block';
  document.getElementById('uploadLabel').style.display = 'inline-block';
}

function ease(t) {
  return t * t * (3 - 2 * t);
}

function setSim(newSim) {
  pause();
  sim = newSim;
  frameIdx = 0;
  subT = 1.0;
  document.getElementById('metaText').textContent =
    `檔案：${sim.source} ｜ 場地：${sim.cols}×${sim.rows} 交叉點（${sim.cols - 1}×${sim.rows - 1} 格） ｜ 目標：${sim.goals.length} 個`;
  document.getElementById('capsModeTag').textContent = sim.caps_inferred ? '自動反推瓶蓋' : '指定瓶蓋';

  const banner = document.getElementById('banner');
  if (sim.errors && sim.errors.length > 0) {
    banner.className = 'banner err';
    banner.textContent = '❌ 驗證發現問題：' + sim.errors[0];
  } else {
    banner.className = 'banner ok';
    banner.textContent = `✅ 驗證通過：達成 ${sim.covered}/${sim.goals.length} 目標，無出界／撞車／禁轉`;
  }

  stepList.innerHTML = '';
  sim.frames.forEach((fr, idx) => {
    const li = document.createElement('li');
    li.textContent = `${String(idx).padStart(2, '0')}. ${fr.desc}`;
    li.onclick = () => { pause(); frameIdx = idx; subT = 1.0; syncUI(); draw(); };
    stepList.appendChild(li);
  });

  scrubber.max = Math.max(0, sim.frames.length - 1);
  syncUI();
  draw();
}

function syncUI() {
  const maxIdx = sim.frames.length - 1;
  scrubber.value = frameIdx;
  document.getElementById('stepCounter').textContent = `${frameIdx} / ${maxIdx}`;

  [...stepList.children].forEach((li, i) => {
    li.classList.toggle('active', i === frameIdx);
  });
  const active = stepList.children[frameIdx];
  if (active) active.scrollIntoView({ block: 'nearest' });

  const fr = sim.frames[frameIdx];
  const lines = [
    `初始瓶蓋：${JSON.stringify(sim.init_caps)}`,
    `目前瓶蓋：${JSON.stringify(fr.caps)}`,
    `目標位置：${JSON.stringify(sim.goals)}`,
  ];
  for (const rb of fr.robots) {
    lines.push(`車 #${rb.id}: (${rb.x},${rb.y}) 朝 ${rb.heading}  進度 ${rb.pc}/${rb.total} [${rb.status}]`);
  }
  if (fr.errors && fr.errors.length > 0) {
    lines.push('錯誤：' + fr.errors.join('；'));
  }
  document.getElementById('infoBox').textContent = lines.join('\n');
}

function interpState() {
  const fr = sim.frames[frameIdx];
  if (frameIdx === 0 || subT >= 1.0 || !fr.events || fr.events.length === 0) {
    return { robots: fr.robots, caps: fr.caps, pulses: [] };
  }
  const prev = sim.frames[frameIdx - 1];
  const evMap = new Map(fr.events.map(e => [e.rid, e]));
  const t = subT;
  const turnT = t < 0.35 ? ease(t / 0.35) : 1.0;
  const moveT = t > 0.35 ? ease((t - 0.35) / 0.65) : 0.0;

  const robots = [];
  const caps = prev.caps.map(c => [...c]);
  const pulses = [];

  for (const rb of fr.robots) {
    const ev = evMap.get(rb.id);
    if (!ev) {
      robots.push({ ...rb });
      continue;
    }
    if (ev.op === 'SIGNAL') {
      robots.push({ ...rb });
      pulses.push({ x: ev.from[0], y: ev.from[1], t, color: '#06b6d4' });
      continue;
    }
    const needTurn = Math.abs(ev.to_deg - ev.from_deg) > 1e-3;
    const mt = needTurn ? moveT : ease(t);
    const tt = needTurn ? turnT : 1.0;
    robots.push({
      ...rb,
      x: ev.from[0] + (ev.to[0] - ev.from[0]) * mt,
      y: ev.from[1] + (ev.to[1] - ev.from[1]) * mt,
      deg: ev.from_deg + (ev.to_deg - ev.from_deg) * tt,
    });
    if (ev.cap_idx !== null && ev.cap_from && ev.cap_to) {
      caps[ev.cap_idx] = [
        ev.cap_from[0] + (ev.cap_to[0] - ev.cap_from[0]) * mt,
        ev.cap_from[1] + (ev.cap_to[1] - ev.cap_from[1]) * mt,
      ];
    }
  }
  return { robots, caps, pulses };
}

function draw() {
  const rect = canvas.parentElement.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const w = Math.max(300, rect.width);
  const h = Math.max(300, rect.height);
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);

  const cols = sim.cols;
  const rows = sim.rows;
  const margin = 64;
  const cell = Math.min((w - 2 * margin) / Math.max(1, cols - 1), (h - 2 * margin) / Math.max(1, rows - 1));
  const ox = (w - cell * (cols - 1)) / 2;
  const oy = (h - cell * (rows - 1)) / 2;
  const toPx = (gx, gy) => [ox + gx * cell, oy + gy * cell];

  // 1. 場地紙張底色
  const pad = cell * 0.42;
  ctx.fillStyle = '#ffffff';
  ctx.strokeStyle = '#94a3b8';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.roundRect(ox - pad, oy - pad, (cols - 1) * cell + 2 * pad, (rows - 1) * cell + 2 * pad, 10);
  ctx.fill();
  ctx.stroke();

  // 2. 物理格線（十字 + 白色空隙 + 黑直條）
  const arm = cell * 0.20;
  const gap = cell * 0.08;
  ctx.strokeStyle = '#1e293b';
  ctx.lineWidth = Math.max(3, cell * 0.075);
  ctx.lineCap = 'butt';
  for (let y = 0; y < rows; y++) {
    for (let x = 0; x < cols; x++) {
      const [px, py] = toPx(x, y);
      if (x + 1 < cols) {
        const [nx] = toPx(x + 1, y);
        ctx.beginPath();
        ctx.moveTo(px, py); ctx.lineTo(px + arm, py);
        ctx.moveTo(px + arm + gap, py); ctx.lineTo(nx - arm - gap, py);
        ctx.moveTo(nx - arm, py); ctx.lineTo(nx, py);
        ctx.stroke();
      }
      if (y + 1 < rows) {
        const [, ny] = toPx(x, y + 1);
        ctx.beginPath();
        ctx.moveTo(px, py); ctx.lineTo(px, py + arm);
        ctx.moveTo(px, py + arm + gap); ctx.lineTo(px, ny - arm - gap);
        ctx.moveTo(px, ny - arm); ctx.lineTo(px, ny);
        ctx.stroke();
      }
    }
  }

  // 座標標籤
  ctx.fillStyle = '#475569';
  ctx.font = 'bold 12px -apple-system, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  for (let x = 0; x < cols; x++) {
    const [px] = toPx(x, 0);
    ctx.fillText(`x=${x}`, px, oy - pad - 16);
  }
  for (let y = 0; y < rows; y++) {
    const [, py] = toPx(0, y);
    ctx.fillText(`y=${y}`, ox - pad - 22, py);
  }

  const { robots, caps, pulses } = interpState();

  // 3. 軌跡線
  if (trailToggle.checked) {
    for (const rb of robots) {
      if (!rb.trail || rb.trail.length < 2) continue;
      ctx.save();
      ctx.strokeStyle = ROBOT_COLORS[rb.idx % ROBOT_COLORS.length] + '55';
      ctx.lineWidth = 4;
      ctx.setLineDash([6, 6]);
      ctx.beginPath();
      rb.trail.forEach(([tx, ty], i) => {
        const [px, py] = toPx(tx, ty);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      const [cx, cy] = toPx(rb.x, rb.y);
      ctx.lineTo(cx, cy);
      ctx.stroke();
      ctx.restore();
    }
  }

  // 4. 目標點（goals）
  const gr = cell * 0.27;
  for (const [gx, gy] of sim.goals) {
    const [px, py] = toPx(gx, gy);
    const covered = caps.some(([cx, cy]) => Math.abs(cx - gx) < 0.05 && Math.abs(cy - gy) < 0.05);
    ctx.save();
    ctx.fillStyle = covered ? '#dcfce7' : '#fee2e2';
    ctx.strokeStyle = covered ? '#16a34a' : '#ef4444';
    ctx.lineWidth = 3;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    ctx.arc(px, py, gr, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    ctx.restore();
    ctx.fillStyle = covered ? '#16a34a' : '#ef4444';
    ctx.font = 'bold 10px -apple-system, sans-serif';
    ctx.fillText('GOAL', px, py + gr + 12);
  }

  // 5. 瓶蓋（caps）
  const cr = cell * 0.19;
  caps.forEach(([cx, cy], idx) => {
    const [px, py] = toPx(cx, cy);
    const onGoal = sim.goals.some(([gx, gy]) => Math.abs(cx - gx) < 0.05 && Math.abs(cy - gy) < 0.05);
    ctx.fillStyle = onGoal ? '#22c55e' : '#f97316';
    ctx.strokeStyle = onGoal ? '#14532d' : '#9a3412';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.arc(px, py, cr, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    ctx.strokeStyle = 'rgba(255,255,255,0.85)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(px, py, cr * 0.58, 0, Math.PI * 2);
    ctx.stroke();

    ctx.fillStyle = '#ffffff';
    ctx.font = 'bold 11px -apple-system, sans-serif';
    ctx.fillText(`C${idx + 1}`, px, py);
  });

  // 6. IR 訊號脈衝
  for (const p of pulses) {
    const [px, py] = toPx(p.x, p.y);
    ctx.strokeStyle = p.color;
    ctx.lineWidth = 3 * (1 - p.t * 0.6);
    ctx.beginPath();
    ctx.arc(px, py, cell * (0.24 + 0.45 * p.t), 0, Math.PI * 2);
    ctx.stroke();
  }

  // 7. 機器人（Pocketbot）
  const rr = cell * 0.23;
  for (const rb of robots) {
    const [px, py] = toPx(rb.x, rb.y);
    let col = ROBOT_COLORS[rb.idx % ROBOT_COLORS.length];
    if (rb.status === 'ERROR') col = '#dc2626';
    else if (rb.status === 'WAIT') col = '#eab308';

    ctx.save();
    ctx.translate(px, py);
    ctx.rotate((rb.deg * Math.PI) / 180);

    ctx.fillStyle = col;
    ctx.strokeStyle = '#0f172a';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.roundRect(-rr, -rr * 0.82, rr * 2, rr * 1.64, 6);
    ctx.fill();
    ctx.stroke();

    // 車頭方向箭頭
    ctx.strokeStyle = '#ffffff';
    ctx.fillStyle = '#ffffff';
    ctx.lineWidth = 3.5;
    ctx.beginPath();
    ctx.moveTo(-rr * 0.1, 0);
    ctx.lineTo(rr * 1.1, 0);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(rr * 1.25, 0);
    ctx.lineTo(rr * 0.82, -rr * 0.34);
    ctx.lineTo(rr * 0.82, rr * 0.34);
    ctx.closePath();
    ctx.fill();

    ctx.restore();

    ctx.fillStyle = '#ffffff';
    ctx.font = 'bold 12px -apple-system, sans-serif';
    ctx.fillText(`#${rb.id}`, px, py - 1);

    if (rb.status === 'WAIT') {
      ctx.fillStyle = '#b45309';
      ctx.font = 'bold 11px -apple-system, sans-serif';
      ctx.fillText(`WAIT ${rb.wait_target}`, px, py - rr - 14);
    }
  }

  // 圖例
  ctx.fillStyle = '#64748b';
  ctx.font = '11px -apple-system, sans-serif';
  ctx.textAlign = 'right';
  ctx.fillText('圖例：橘圓=瓶蓋  綠圓=已入目標  紅虛圈=GOAL  方塊箭頭=Pocketbot車頭', w - 14, h - 14);
}

function loop(ts) {
  if (!playing) return;
  if (lastTs === null) lastTs = ts;
  const dtSec = Math.min(0.1, (ts - lastTs) / 1000);
  lastTs = ts;
  const spd = parseFloat(speedSlider.value);

  if (pauseHold > 0) {
    pauseHold -= dtSec * spd;
    rafId = requestAnimationFrame(loop);
    return;
  }

  if (subT < 1.0) {
    subT = Math.min(1.0, subT + dtSec * 1.8 * spd);
    draw();
    if (subT >= 1.0) pauseHold = 0.16;
    rafId = requestAnimationFrame(loop);
  } else if (frameIdx < sim.frames.length - 1) {
    frameIdx += 1;
    subT = 0.0;
    syncUI();
    rafId = requestAnimationFrame(loop);
  } else {
    pause();
  }
}

function play() {
  if (frameIdx >= sim.frames.length - 1) {
    frameIdx = 0;
    subT = 1.0;
  }
  playing = true;
  lastTs = null;
  pauseHold = 0;
  document.getElementById('playBtn').textContent = '⏸ 暫停 (Space)';
  if (frameIdx < sim.frames.length - 1 && subT >= 1.0) {
    frameIdx += 1;
    subT = 0.0;
    syncUI();
  }
  rafId = requestAnimationFrame(loop);
}

function pause() {
  playing = false;
  document.getElementById('playBtn').textContent = '▶ 播放 (Space)';
  if (rafId !== null) cancelAnimationFrame(rafId);
  rafId = null;
}

function stepSingle() {
  pause();
  if (frameIdx >= sim.frames.length - 1) return;
  frameIdx += 1;
  subT = 0.0;
  syncUI();
  let prev = null;
  function anim(ts) {
    if (playing) return;
    if (prev === null) prev = ts;
    const dt = Math.min(0.1, (ts - prev) / 1000);
    prev = ts;
    subT = Math.min(1.0, subT + dt * 2.2 * parseFloat(speedSlider.value));
    draw();
    if (subT < 1.0) requestAnimationFrame(anim);
  }
  requestAnimationFrame(anim);
}

document.getElementById('playBtn').onclick = () => playing ? pause() : play();
document.getElementById('resetBtn').onclick = () => { pause(); frameIdx = 0; subT = 1.0; syncUI(); draw(); };
document.getElementById('prevBtn').onclick = () => { pause(); if (frameIdx > 0) { frameIdx--; subT = 1.0; syncUI(); draw(); } };
document.getElementById('nextBtn').onclick = stepSingle;

scrubber.oninput = () => {
  pause();
  frameIdx = parseInt(scrubber.value, 10) || 0;
  subT = 1.0;
  syncUI();
  draw();
};

speedSlider.oninput = () => {
  document.getElementById('speedLabel').textContent = `${parseFloat(speedSlider.value).toFixed(2).replace(/\.00$/, '.0')}x`;
};
trailToggle.onchange = draw;
window.addEventListener('resize', draw);

window.addEventListener('keydown', (e) => {
  if (e.code === 'Space') { e.preventDefault(); playing ? pause() : play(); }
  else if (e.code === 'ArrowRight') { e.preventDefault(); stepSingle(); }
  else if (e.code === 'ArrowLeft') { e.preventDefault(); pause(); if (frameIdx > 0) { frameIdx--; subT = 1.0; syncUI(); draw(); } }
  else if (e.key === 'r' || e.key === 'R') { document.getElementById('resetBtn').click(); }
});

if (SERVER_MODE) {
  document.getElementById('reloadBtn').onclick = async () => {
    const res = await fetch('/api/timeline');
    const data = await res.json();
    if (data.error) alert(data.error);
    else setSim(data);
  };
  document.getElementById('fileInput').onchange = async (e) => {
    const file = e.target.files[0];
    if (!file) return;
    const text = await file.text();
    const res = await fetch('/api/parse', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ name: file.name, content: JSON.parse(text) }),
    });
    const data = await res.json();
    if (data.error) alert(data.error);
    else setSim(data);
  };
}

setSim(INITIAL_SIM);
</script>
</body>
</html>
"""


def render_html(sim, server_mode=False):
    html = HTML_TEMPLATE.replace('__INITIAL_SIM__', json.dumps(sim, ensure_ascii=False))
    html = html.replace('__SERVER_MODE__', 'true' if server_mode else 'false')
    return html


def print_summary(sim):
    print(f'場地：{sim["cols"]}x{sim["rows"]} 交叉點，目標：{sim["goals"]}')
    print(f'初始瓶蓋（{"反推" if sim["caps_inferred"] else "指定"}）：{sim["init_caps"]}')
    for i, fr in enumerate(sim['frames']):
        print(f'  {i:02d}. {fr["desc"]}')
    if sim['errors']:
        print('錯誤：')
        for e in sim['errors']:
            print('  -', e)
    else:
        print(f'驗證通過：達成 {sim["covered"]}/{len(sim["goals"])} 目標！')


def serve_visualizer(plan_path, explicit_caps=None, port=0, open_browser=True):
    """啟動本機動畫伺服器並自動開啟瀏覽器。"""
    def load_sim():
        with open(plan_path, encoding='utf-8') as f:
            raw = json.load(f)
        return build_timeline(raw, explicit_caps=explicit_caps, source_name=os.path.relpath(plan_path, os.getcwd()))

    initial_sim = load_sim()
    print_summary(initial_sim)

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def _send(self, code, ctype, body):
            data = body.encode('utf-8') if isinstance(body, str) else body
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == '/' or self.path.startswith('/?'):
                try:
                    html = render_html(load_sim(), server_mode=True)
                    self._send(200, 'text/html; charset=utf-8', html)
                except Exception as exc:
                    self._send(500, 'text/plain; charset=utf-8', str(exc))
            elif self.path == '/api/timeline':
                try:
                    self._send(200, 'application/json; charset=utf-8', json.dumps(load_sim(), ensure_ascii=False))
                except Exception as exc:
                    self._send(400, 'application/json; charset=utf-8', json.dumps({'error': str(exc)}, ensure_ascii=False))
            else:
                self._send(404, 'text/plain', 'Not found')

        def do_POST(self):
            if self.path == '/api/parse':
                try:
                    length = int(self.headers.get('Content-Length', '0'))
                    payload = json.loads(self.rfile.read(length).decode('utf-8'))
                    sim = build_timeline(payload['content'], source_name=payload.get('name', 'uploaded.json'))
                    self._send(200, 'application/json; charset=utf-8', json.dumps(sim, ensure_ascii=False))
                except Exception as exc:
                    self._send(400, 'application/json; charset=utf-8', json.dumps({'error': str(exc)}, ensure_ascii=False))
            else:
                self._send(404, 'text/plain', 'Not found')

    class ReusableTCPServer(socketserver.TCPServer):
        allow_reuse_address = True

    with ReusableTCPServer(('127.0.0.1', port), Handler) as httpd:
        actual_port = httpd.server_address[1]
        url = f'http://127.0.0.1:{actual_port}/'
        print(f'\n動畫驗證器已啟動：{url}')
        print('按 Ctrl+C 結束伺服器')
        if open_browser:
            threading.Timer(0.3, lambda: webbrowser.open(url)).start()
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print('\n已停止動畫伺服器。')


def main():
    ap = argparse.ArgumentParser(description='Pocketbot out.json / plan.json 動畫驗證器')
    ap.add_argument('plan', nargs='?', default='out.json', help='路徑 JSON 檔（預設自動找 out.json）')
    ap.add_argument('--caps', type=str, help='手動指定瓶蓋初始座標，例："1,2 2,2 2,1 3,1"')
    ap.add_argument('--state', type=str, help='從 vision 的 state.json 讀取初始瓶蓋座標')
    ap.add_argument('--check', action='store_true', help='只做純文字模擬與驗證，不啟動網頁')
    ap.add_argument('--export', type=str, help='匯出獨立的單一 HTML 動畫檔（免伺服器直接用瀏覽器開）')
    ap.add_argument('--port', type=int, default=0, help='指定本機伺服器連接埠（預設自動分配）')
    ap.add_argument('--no-open', action='store_true', help='只印出網址，不自動開啟瀏覽器')
    args = ap.parse_args()

    plan_path = resolve_plan_path(args.plan)
    if not plan_path:
        sys.exit(f'找不到路徑檔：{args.plan}')

    explicit_caps = None
    if args.state:
        explicit_caps = load_caps_from_state(args.state)
    elif args.caps:
        explicit_caps = parse_points(args.caps)

    if args.check or args.export:
        with open(plan_path, encoding='utf-8') as f:
            raw = json.load(f)
        sim = build_timeline(raw, explicit_caps=explicit_caps, source_name=os.path.relpath(plan_path, os.getcwd()))
        print_summary(sim)
        if args.export:
            html = render_html(sim, server_mode=False)
            with open(args.export, 'w', encoding='utf-8') as fp:
                fp.write(html)
            print(f'\n已匯出獨立動畫 HTML：{args.export}')
        if args.check and sim['errors']:
            sys.exit(1)
        return

    serve_visualizer(plan_path, explicit_caps=explicit_caps, port=args.port, open_browser=not args.no_open)


if __name__ == '__main__':
    main()
