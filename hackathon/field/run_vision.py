"""
整合：一次跑完鏡頭去變形 → 機器人追蹤 → 瓶蓋偵測（避開機器人）
  python run_vision.py --cam 0       即時；每秒更新 output/state.json（s = 存圖與狀態，q = 離開）
  python run_vision.py 照片.jpg      單張，輸出 output/vision_result.jpg 與 output/state.json
每一幀的結果整理成 state（dict），可透過 JSON 直接交給 solve_plan.py 使用
"""
import cv2, numpy as np, sys, os, json, time, argparse
from step1_field_setup import load_undistort, open_camera, FIELD_FILE, OUT_DIR, out_path
from step3_robot_track import detect_robots, draw_robots, load_K
from step2_cap_detect import detect_caps, draw

def step(im, f, und, K):
    im = und(im)
    rs = detect_robots(im, f, K)
    excl = [(r['gx'], r['gy']) for r in rs] + [r['raw'] for r in rs]   # 修正後與俯視圖上看到的位置都避開
    caps, top, mask = detect_caps(im, f, exclude=excl)
    state = dict(t=round(time.time(), 3),
                 cols=int(f['cols']),
                 rows=int(f['rows']),
                 robots=[dict(id=r['id'], name=r['name'], x=r['gx'], y=r['gy'], heading=r['heading']) for r in rs],
                 caps=[dict(x=c['gx'], y=c['gy'], node=c['node']) for c in caps])
    vis = draw_robots(draw(top, caps, f), rs, f)
    return state, vis, mask

def save_state(state, path=None):
    target = path or out_path('state.json')
    with open(target, 'w', encoding='utf-8') as fp:
        json.dump(state, fp, ensure_ascii=False, indent=2)
    return target

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('image', nargs='?')
    ap.add_argument('--cam', type=int)
    ap.add_argument('--out', type=str, help='指定輸出 state JSON 路徑（預設 output/state.json）')
    a = ap.parse_args()
    f = dict(np.load(FIELD_FILE)); und = load_undistort(); K = load_K()
    if a.image:
        state, vis, _ = step(cv2.imread(a.image), f, und, K)
        print(json.dumps(state, ensure_ascii=False, indent=1))
        cv2.imwrite(out_path('vision_result.jpg'), vis)
        state_file = save_state(state, a.out)
        print('結果存在', out_path('vision_result.jpg'), '與', state_file)
    else:
        cap = open_camera(a.cam if a.cam is not None else 0)
        last = 0
        while True:
            ok, im = cap.read()
            if not ok: sys.exit('讀不到攝影機')
            state, vis, mask = step(im, f, und, K)
            if time.time() - last > 1:                        # 每秒印一次並更新 state.json
                save_state(state, a.out)
                print(json.dumps(state, ensure_ascii=False)); last = time.time()
            cv2.imshow('vision (s = save frame, q = quit)', vis)
            cv2.imshow('mask', mask)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'): break
            if k == ord('s'):
                n = len([x for x in os.listdir(OUT_DIR) if x.startswith('frame_')]) if os.path.exists(OUT_DIR) else 0
                p = out_path(f'frame_{n:02d}.png')
                cv2.imwrite(p, im)
                state_file = save_state(state, a.out)
                print('存了', p, '與', state_file)
