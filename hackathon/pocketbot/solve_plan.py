"""
Sokoban 路徑規劃器（Solver）：根據「起點、瓶蓋位置、目標位置」自動算出最短步數指令，
輸出格式直接相容 make_plan.py（支援 N/E/S/W、pN/pE/pS/pW 與多車 IR 同步 sigK/waitK）。

常用啟動選項：
  單車範例：
    python solve_plan.py --robots "0,4:N" --caps "1,2 2,2" --goals "1,0 2,0"
  雙車範例（自動插入 sigK / waitK 做 IR 同步）：
    python solve_plan.py --robots "0,4:N 3,4:N" --caps "1,2 2,2" --goals "1,0 2,0"
  從 vision.py 輸出的 JSON 讀取機器人與瓶蓋位置：
    python solve_plan.py --state state.json --goals "1,0 2,0"
  指定場地交叉點大小（預設 3x4 格 → cols=4, rows=5）：
    python solve_plan.py --cols 4 --rows 5 --robots "0,4:N" --caps "0,2 3,2" --goals "0,0 3,0"
"""
import argparse
import heapq
import json
import os
import sys

DIRS = {'N': (0, -1), 'E': (1, 0), 'S': (0, 1), 'W': (-1, 0)}
ORDER = 'NESW'


def _nearest_heading(deg):
    """將 vision.py 的角度（0=右, 90=上, 逆時針為正）轉成 N/E/S/W。"""
    ang = deg % 360
    if 45 <= ang < 135:
        return 'N'
    if 135 <= ang < 225:
        return 'W'
    if 225 <= ang < 315:
        return 'S'
    return 'E'


def _parse_points(text):
    pts = []
    for tok in text.replace(';', ' ').split():
        x_s, y_s = tok.split(',')
        pts.append((int(x_s), int(y_s)))
    return pts


def _parse_robots(text):
    """解析 'x,y:H x2,y2:H2'（若省略 :H 預設朝 N）。"""
    robots = []
    for tok in text.replace(';', ' ').split():
        if ':' in tok:
            pos_s, heading = tok.split(':', 1)
            heading = heading.upper()
        else:
            pos_s, heading = tok, 'N'
        if heading not in DIRS:
            raise ValueError(f'無效朝向 {heading}，必須是 N/E/S/W')
        x_s, y_s = pos_s.split(',')
        robots.append((int(x_s), int(y_s), heading))
    return robots


def _can_turn_180(x, y, heading, cols, rows):
    """檢查 make_plan.py 規則：180 度迴轉是往右轉數 2 條線，右手邊必須有路。"""
    right_dir = ORDER[(ORDER.index(heading) + 1) % 4]
    mx, my = DIRS[right_dir]
    return 0 <= x + mx < cols and 0 <= y + my < rows


def _is_corner_deadlock(x, y, cols, rows, goals):
    """非目標點的角落一旦被推入就無法再被 Pocketbot 推出來。"""
    if (x, y) in goals:
        return False
    return x in (0, cols - 1) and y in (0, rows - 1)


def _heuristic(caps, goals):
    """估計剩餘步數下界：每個不在目標上的瓶蓋到最近未佔用目標的曼哈頓距離和。"""
    goals_list = list(goals)
    total = 0
    for cx, cy in caps:
        if (cx, cy) not in goals:
            total += min(abs(cx - gx) + abs(cy - gy) for gx, gy in goals_list)
    return total


def solve(robots, caps, goals, cols=4, rows=5, max_expansions=200000):
    """
    A* 搜尋最短可行動作序列。
    robots: list of (x, y, heading)
    caps:   iterable of (x, y)
    goals:  iterable of (x, y)
    回傳：actions list [(robot_idx, op, direction), ...]；無解回傳 None。
    """
    init_robots = tuple(robots)
    init_caps = frozenset(caps)
    goals_set = frozenset(goals)

    if len(init_caps) < len(goals_set):
        raise ValueError('瓶蓋數量少於目標數量，無法全部覆蓋')

    start_state = (init_robots, init_caps)
    # 優先佇列：(f_score, g_score, tie_breaker, state)
    pq = []
    tie = 0
    heapq.heappush(pq, (_heuristic(init_caps, goals_set), 0, tie, start_state))

    best_g = {start_state: 0}
    parent = {start_state: None}  # state -> (prev_state, (robot_idx, op, d))

    expansions = 0
    while pq and expansions < max_expansions:
        _, g, _, state = heapq.heappop(pq)
        if g > best_g.get(state, float('inf')):
            continue

        cur_robots, cur_caps = state
        if goals_set.issubset(cur_caps):
            # 回溯路徑
            path = []
            s = state
            while parent[s] is not None:
                prev_s, act = parent[s]
                path.append(act)
                s = prev_s
            path.reverse()
            return path

        expansions += 1
        robot_positions = {(rx, ry) for rx, ry, _ in cur_robots}

        for r_idx, (rx, ry, r_head) in enumerate(cur_robots):
            for d in ORDER:
                dx, dy = DIRS[d]
                nx, ny = rx + dx, ry + dy

                # 不可走出場地或撞到另一台車
                if not (0 <= nx < cols and 0 <= ny < rows):
                    continue
                if (nx, ny) in robot_positions:
                    continue

                # 檢查是否為 180 度迴轉且右手邊沒路
                is_180 = (ORDER.index(d) - ORDER.index(r_head)) % 4 == 2
                if is_180 and not _can_turn_180(rx, ry, r_head, cols, rows):
                    continue

                # 轉彎略微加權，優先挑少轉彎的路線
                step_cost = 1.0 + (0.05 if d != r_head else 0.0)

                if (nx, ny) in cur_caps:
                    # 嘗試往前推瓶蓋
                    bx, by = nx + dx, ny + dy
                    if not (0 <= bx < cols and 0 <= by < rows):
                        continue
                    if (bx, by) in cur_caps or (bx, by) in robot_positions:
                        continue
                    if _is_corner_deadlock(bx, by, cols, rows, goals_set):
                        continue
                    op = 'PUSH'
                    next_caps = (cur_caps - {(nx, ny)}) | {(bx, by)}
                else:
                    op = 'MOVE'
                    next_caps = cur_caps

                next_robots = cur_robots[:r_idx] + ((nx, ny, d),) + cur_robots[r_idx + 1:]
                next_state = (next_robots, next_caps)
                ng = g + step_cost
                if ng < best_g.get(next_state, float('inf')):
                    best_g[next_state] = ng
                    parent[next_state] = (state, (r_idx, op, d))
                    tie += 1
                    f = ng + _heuristic(next_caps, goals_set)
                    heapq.heappush(pq, (f, ng, tie, next_state))

    return None


def split_per_robot_with_ir(actions, num_robots):
    """
    將多車聯合動作序列轉成各台車的指令字串。
    每當控制權從 A 車切換到 B 車時，自動插入 sigK 與 waitK 確保不會撞車或順序錯亂。
    """
    plans = [[] for _ in range(num_robots)]
    if not actions:
        return ['' for _ in range(num_robots)]

    sig_id = 1
    prev_robot = actions[0][0]
    for r_idx, op, d in actions:
        if r_idx != prev_robot:
            plans[prev_robot].append(f'sig{sig_id}')
            plans[r_idx].append(f'wait{sig_id}')
            sig_id += 1
            prev_robot = r_idx
        tok = f'p{d}' if op == 'PUSH' else d
        plans[r_idx].append(tok)

    return [' '.join(p) for p in plans]


def load_from_vision_json(path):
    with open(path, encoding='utf-8') as f:
        state = json.load(f)
    robots = []
    for r in state.get('robots', []):
        rx = int(round(r['x']))
        ry = int(round(r['y']))
        heading = _nearest_heading(r.get('heading', 90.0))
        robots.append((rx, ry, heading))
    caps = [tuple(c['node']) for c in state.get('caps', [])]
    return robots, caps, state.get('cols'), state.get('rows')


def main():
    ap = argparse.ArgumentParser(description='Sokoban 路徑規劃器（輸出 make_plan.py 可用指令與 JSON）')
    ap.add_argument('--cols', type=int, default=4, help='交叉點行數（3x4 格預設 4）')
    ap.add_argument('--rows', type=int, default=5, help='交叉點列數（3x4 格預設 5）')
    ap.add_argument('--robots', type=str, help='機器人起點與朝向，例："0,4:N 3,4:N"')
    ap.add_argument('--caps', type=str, help='瓶蓋初始交叉點，例："1,2 2,2"')
    ap.add_argument('--goals', type=str, required=True, help='目標交叉點，例："1,0 2,0"')
    ap.add_argument('--state', type=str, help='從 run_vision.py 存出的 state.json 讀取機器人與瓶蓋位置')
    ap.add_argument('--out', type=str, help='將各車路徑存成 JSON 檔（給 make_plan.py --plan 讀取）')
    ap.add_argument('--max-expansions', type=int, default=200000, help='最大搜尋節點數')
    args = ap.parse_args()

    if args.state:
        robots, caps, s_cols, s_rows = load_from_vision_json(args.state)
        if s_cols is not None:
            args.cols = int(s_cols)
        if s_rows is not None:
            args.rows = int(s_rows)
        if args.robots:
            robots = _parse_robots(args.robots)
        if args.caps:
            caps = _parse_points(args.caps)
    else:
        if not args.robots or not args.caps:
            sys.exit('請提供 --state 或同時提供 --robots 與 --caps')
        robots = _parse_robots(args.robots)
        caps = _parse_points(args.caps)

    goals = _parse_points(args.goals)
    print(f'場地：{args.cols}x{args.rows} 交叉點（{args.cols - 1}x{args.rows - 1} 格）')
    print(f'機器人起點：{robots}')
    print(f'瓶蓋初始點：{caps}')
    print(f'目標位置：  {goals}')

    actions = solve(robots, caps, goals, cols=args.cols, rows=args.rows, max_expansions=args.max_expansions)
    if actions is None:
        sys.exit('找不到可行解（可能死局、目標被擋住，或需提高 --max-expansions）')

    per_robot = split_per_robot_with_ir(actions, len(robots))
    print(f'\n找到解法！總共 {len(actions)} 步（含移動與推箱）：')
    plan_items = []
    for idx, (rx, ry, head) in enumerate(robots):
        rid = idx + 1
        moves = per_robot[idx]
        plan_items.append(dict(id=rid, start=[rx, ry], heading=head, moves=moves))
        print(f'\n[Pocketbot #{rid}] 起點 ({rx},{ry}) 朝 {head}')
        print(f'  moves: "{moves}"')
        print(f'  燒錄指令: python make_plan.py --id {rid} --cols {args.cols} --rows {args.rows} --start {rx},{ry} --heading {head} --moves "{moves}" --flash')

    if args.out:
        out_obj = dict(cols=args.cols, rows=args.rows, goals=[list(g) for g in goals], plans=plan_items)
        with open(args.out, 'w', encoding='utf-8') as fp:
            json.dump(out_obj, fp, ensure_ascii=False, indent=2)
        print(f'\n已輸出路徑 JSON：{args.out}')
        print(f'可直接燒錄：python make_plan.py --plan {args.out} --id 1 --flash')


if __name__ == '__main__':
    main()
