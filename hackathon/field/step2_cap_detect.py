"""
步驟 2：瓶蓋偵測（先跑過 step1_field_setup.py 產生 field.npz）

啟動選項：
  python step2_cap_detect.py --cam 0               開啟攝影機即時偵測（按 s 存圖、q 離開）
  python step2_cap_detect.py 照片.jpg              同機位單張照片偵測，輸出 output/step2_caps.jpg / output/step2_mask.jpg
  python step2_cap_detect.py 照片.jpg --pick       不同機位照片：手動點 4 個角對齊空場地並裁切邊界
  python step2_cap_detect.py 照片.jpg --realign    不同機位照片：自動重算 H 對齊空場地並裁切邊界

做法：
  1. 去鏡頭變形 → 用 H 轉成俯視圖
  2. 跟「空場地」俯視圖相減，差很多的地方就是多出來的東西
     （變暗打五折、變亮加重、顏色差全算：影子只會變暗，白瓶蓋是變亮）
  3. 去雜點後找輪廓，留下大小像瓶蓋、形狀夠圓的
  4. 換成格子座標：(0,0) 是左上角交叉點，x 往右、y 往下，1 = 一格
注意：機器人也會被減出來；它們有 ArUco，之後用 marker 位置把那一區排除即可
"""
import cv2, numpy as np, sys, os, argparse
from step1_field_setup import load_undistort, open_camera, FIELD_FILE, OUT_DIR, out_path

# 可調參數
MIN_DL_TH = 20          # 亮度差異動態門檻下限（避免無物件時誤抓雜訊）
MIN_DC_TH = 12          # 色彩差異動態門檻下限
TH_SIGMA = 5.0          # 動態門檻倍數：med + TH_SIGMA * sigma（抓相對背景突出的區域）
BRIGHT_W = 1.5          # 比空場地「更亮」的加權；白瓶蓋抓不完整就調大
MIN_AREA = 0.01         # 瓶蓋面積下限（單位：一格面積）
MAX_AREA = 0.35         # 上限；比這大的多半是機器人
MIN_CIRC = 0.8          # 凸包的圓度 4πA/P²：正圓 1、正方形 0.79、2:1 長方形 0.70
MAX_ASPECT = 1.8        # 長寬比上限（兼顧斜拍圓柱與瓶蓋）；黑線條是長方形會被擋掉
MIN_FILL = 0.6          # 輪廓面積 / 凸包面積；紙張移位造成的細長邊條會被擋掉

def load_field():
    d = np.load(FIELD_FILE)
    return {k: d[k] for k in d.files}

def _robust_threshold(arr, stat_mask, floor):
    """以背景中位數與 MAD（穩健標準差）計算動態門檻，只抓相對背景顯著突出的大值。"""
    vals = arr[stat_mask][::4] if stat_mask is not None else arr[::4, ::4].ravel()
    if vals.size == 0:
        return floor
    med = float(np.median(vals))
    sigma = 1.4826 * float(np.median(np.abs(vals - med)))
    return max(floor, med + TH_SIGMA * sigma)

def diff_mask(top, ref, roi=None):
    a = cv2.cvtColor(cv2.GaussianBlur(top, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    b = cv2.cvtColor(cv2.GaussianBlur(ref, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)

    # 先扣掉整體曝光／亮度偏移（僅在白紙區域取中位數，避免受物件與黑線影響）
    on_paper = b[..., 0] > 128
    stat_paper = (roi & on_paper) if roi is not None else on_paper
    d_raw = a[..., 0] - b[..., 0]
    offset_L = float(np.median(d_raw[stat_paper][::4])) if np.any(stat_paper) else float(np.median(d_raw[::4, ::4]))
    d = d_raw - offset_L

    # 影子只會讓畫面變暗，變暗打五折；白瓶蓋在白紙上變亮則加重
    dL = np.where((d > 0) & on_paper, d * BRIGHT_W, np.abs(d) * 0.5)
    dC = np.sqrt(((a[..., 1:] - b[..., 1:]) ** 2).sum(-1))

    th_L = _robust_threshold(dL, roi, MIN_DL_TH)
    th_C = _robust_threshold(dC, roi, MIN_DC_TH)
    m = ((dL > th_L) | (dC > th_C)).astype(np.uint8) * 255
    if roi is not None:
        m[~roi] = 0
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    return m

EXCLUDE_R = 0.45        # 機器人周圍多大範圍不找瓶蓋（格）；Pocketbot 約 5 cm 寬，量好格子大小再調

def detect_caps(im, f, und=lambda x: x, exclude=(), crop_margin=None):
    """exclude：機器人的 (gx, gy) 列表，那附近不找瓶蓋
    crop_margin：若給定像素（例如 25），只保留格子外圍該寬度內的區域，避免紙邊膠帶/背景干擾
    回傳 (瓶蓋列表, 俯視圖, 遮罩)。每個瓶蓋：gx, gy（格子座標）、node（最近交叉點）、cell（哪一格）、px（俯視圖像素）"""
    S, M = int(f['S']), int(f['M'])
    top = cv2.warpPerspective(und(im), f['H'], tuple(int(v) for v in f['size']))
    roi = None
    if crop_margin is not None:
        rows, cols = int(f['rows']), int(f['cols'])
        roi = np.zeros(top.shape[:2], dtype=bool)
        x0, y0 = max(0, M - crop_margin), max(0, M - crop_margin)
        x1 = min(top.shape[1], M + (cols - 1) * S + crop_margin)
        y1 = min(top.shape[0], M + (rows - 1) * S + crop_margin)
        roi[y0:y1, x0:x1] = True
    mask = diff_mask(top, f['ref'], roi=roi)
    for gx, gy in exclude:
        cv2.circle(mask, (int(M + gx * S), int(M + gy * S)), int(EXCLUDE_R * S), 0, -1)
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    caps = []
    for c in cs:
        h = cv2.convexHull(c)                 # 白邊沒抓全時輪廓會缺角，用凸包判斷形狀
        A = cv2.contourArea(h)
        if not (MIN_AREA * S * S < A < MAX_AREA * S * S):
            continue
        P = cv2.arcLength(h, True)
        if 4 * np.pi * A / (P * P + 1e-6) < MIN_CIRC:
            continue
        (_, _), (w, hh), _ = cv2.minAreaRect(h)
        if max(w, hh) / max(1, min(w, hh)) > MAX_ASPECT:
            continue
        if cv2.contourArea(c) / A < MIN_FILL:
            continue
        (x, y), r = cv2.minEnclosingCircle(h)
        gx, gy = (x - M) / S, (y - M) / S
        node = (int(np.floor(gx + 0.5)), int(np.floor(gy + 0.5)))   # 最近的交叉點
        cell = (int(np.floor(gx)), int(np.floor(gy)))               # 落在哪一格
        caps.append(dict(gx=round(gx, 2), gy=round(gy, 2), node=node, cell=cell, px=(int(x), int(y)), r=int(r)))
    caps.sort(key=lambda k: (k['gy'], k['gx']))
    return caps, top, mask

def draw(top, caps, f):
    vis = top.copy()
    for k in caps:
        cv2.circle(vis, k['px'], k['r'] + 4, (0, 0, 255), 3)
        cv2.putText(vis, '(%.2f,%.2f)' % (k['gx'], k['gy']), (k['px'][0] - 50, k['px'][1] - k['r'] - 10),
                    0, 0.6, (0, 0, 255), 2)
    return vis

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('image', nargs='?')
    ap.add_argument('--cam', type=int)
    ap.add_argument('--realign', action='store_true', help='照片機位不同時，自動重算 H 對齊到空場地俯視圖並裁切邊界')
    ap.add_argument('--pick', action='store_true', help='照片機位不同時，手動點 4 角對齊到空場地俯視圖並裁切邊界')
    a = ap.parse_args()
    f = load_field(); und = load_undistort()
    if a.image:
        im = cv2.imread(a.image)
        if im is None: sys.exit(f'讀不到圖片：{a.image}')
        im_u = und(im)
        crop_margin = None
        if a.realign or a.pick:
            from step1_field_setup import setup, setup_manual
            rows, cols = int(f['rows']), int(f['cols'])
            f2 = setup_manual(im_u, rows, cols) if a.pick else setup(im_u, rows, cols)
            if f2 is None: sys.exit('對齊失敗或已取消')
            f = dict(f); f['H'] = f2['H']
            crop_margin = 25
        caps, top, mask = detect_caps(im_u, f, exclude=(), crop_margin=crop_margin)
        for k in caps: print(k)
        cv2.imwrite(out_path('step2_caps.jpg'), draw(top, caps, f))
        cv2.imwrite(out_path('step2_mask.jpg'), mask)
        print('共', len(caps), '個瓶蓋，結果存在', out_path('step2_caps.jpg'))
    else:
        cap = open_camera(a.cam if a.cam is not None else 0)
        while True:
            ok, im = cap.read()
            if not ok: sys.exit('讀不到攝影機')
            caps, top, mask = detect_caps(im, f, und)
            cv2.imshow('caps (s = save frame, q = quit)', draw(top, caps, f))
            cv2.imshow('mask', mask)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'): break
            if k == ord('s'):                 # 存原始畫面，偵測有問題時拿來調參數
                n = len([x for x in os.listdir(OUT_DIR) if x.startswith('frame_')]) if os.path.exists(OUT_DIR) else 0
                p = out_path(f'frame_{n:02d}.png')
                cv2.imwrite(p, im); print('存了', p)
