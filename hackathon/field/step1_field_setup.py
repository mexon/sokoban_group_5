"""
步驟 1：架好相機、場地上「什麼都不要放」，執行這支程式一次完成場地校正。

常用指令：
  python step1_field_setup.py --cam 0                  開攝影機，按空白鍵拍照後手動點 4 個角
  python step1_field_setup.py 空場地.jpg               用照片手動點 4 個角
  python step1_field_setup.py 空場地.jpg --rows 5 --cols 4   指定交叉點行列數（預設 5x4 = 3x4 格）
  python step1_field_setup.py 空場地.jpg --corners x1,y1,x2,y2,x3,y3,x4,y4  直接帶入四角座標
  python step1_field_setup.py 空場地.jpg --auto        改用自動偵測交叉點

主要流程：
  1. 若有 calib/camera.npz，先去除鏡頭變形
  2. 由你手動點場地四個角落（左上 → 右上 → 右下 → 左下），直接計算單應性矩陣 H
  3. 輸出 field.npz（含 H、俯視圖尺寸、空場地俯視圖），供 step2_cap_detect.py / step3_robot_track.py / run_vision.py 使用

注意：相機位置固定後就不能再移動；若移動相機，必須重新執行本程式。
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np

from grid_auto_detect import detect_field

# ---------------------------------------------------------------------------
# 場地與路徑設定
# ---------------------------------------------------------------------------
S = 200  # 俯視圖中「1 格」對應的像素長度（px）
M = 60   # 俯視圖四周保留的邊界（px），讓邊緣外一點的瓶蓋也能被看到

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(HERE, 'output')
CAM_FILE = os.path.join(HERE, 'calib', 'camera.npz')
FIELD_FILE = os.path.join(HERE, 'field.npz')


def out_path(filename):
    """確保 output/ 資料夾存在，並回傳輸出檔案的完整路徑。"""
    os.makedirs(OUT_DIR, exist_ok=True)
    return os.path.join(OUT_DIR, filename)

KEY_ENTER = 13
KEY_SPACE = 32
KEY_ESC = 27


# ---------------------------------------------------------------------------
# 攝影機與鏡頭去變形
# ---------------------------------------------------------------------------
def open_camera(idx=0, w=1280, h=720, warmup_frames=5, timeout_s=2.0):
    """開啟攝影機並設定解析度；校正與正式偵測必須使用相同解析度。"""
    cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW) if os.name == 'nt' else cv2.VideoCapture(idx)
    if not cap.isOpened():
        cap.release()
        raise SystemExit(f'打不開攝影機 {idx}（筆電內建鏡頭通常是 0，外接鏡頭可試 1）')

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)

    # 等待相機初始化並丟棄前幾幀，讓自動曝光與解析度切換穩定
    deadline = time.monotonic() + timeout_s
    ok, frame = False, None
    while time.monotonic() < deadline:
        ok, frame = cap.read()
        if ok and frame is not None:
            break
        time.sleep(0.05)

    if not ok or frame is None:
        cap.release()
        raise SystemExit(f'打不開攝影機 {idx}（筆電內建鏡頭通常是 0，外接鏡頭可試 1）')

    for _ in range(warmup_frames):
        cap.read()

    print(f'攝影機解析度：{frame.shape[1]} x {frame.shape[0]}')
    return cap


def load_undistort():
    """回傳鏡頭去變形函式；若尚未建立 calib/camera.npz，則直接回傳原圖。"""
    if not os.path.exists(CAM_FILE):
        print('沒有 calib/camera.npz，跳過鏡頭去變形')
        return lambda image: image

    calib = np.load(CAM_FILE)
    K, dist = calib['K'], calib['dist']
    print('載入鏡頭校正檔：', CAM_FILE)

    remap_cache = {}

    def undistort(image):
        h, w = image.shape[:2]
        if (w, h) not in remap_cache:
            remap_cache[(w, h)] = cv2.initUndistortRectifyMap(
                K, dist, None, K, (w, h), cv2.CV_16SC2
            )
        map_x, map_y = remap_cache[(w, h)]
        return cv2.remap(image, map_x, map_y, cv2.INTER_LINEAR)

    return undistort


# ---------------------------------------------------------------------------
# 單應性矩陣（Homography）與格線幾何工具
# ---------------------------------------------------------------------------
def _topdown_grid_points(rows, cols):
    """回傳俯視圖上所有交叉點的座標，shape 為 (rows * cols, 2)。"""
    return np.float32([
        [M + col * S, M + row * S]
        for row in range(rows)
        for col in range(cols)
    ])


def _homography_from_corners(corners, rows, cols):
    """由「左上、右上、右下、左下」四個影像角點，計算影像 → 俯視圖的單應性矩陣 H。"""
    src_pts = np.float32(corners).reshape(4, 2)
    dst_pts = np.float32([
        [M, M],
        [M + (cols - 1) * S, M],
        [M + (cols - 1) * S, M + (rows - 1) * S],
        [M, M + (rows - 1) * S],
    ])
    return cv2.getPerspectiveTransform(src_pts, dst_pts)


def _project_grid_to_image(homography, rows, cols):
    """將俯視圖的標準格點反投影回原圖像素座標，shape 為 (rows, cols, 2)。"""
    grid = _topdown_grid_points(rows, cols).reshape(-1, 1, 2)
    H_inv = np.linalg.inv(homography)
    return cv2.perspectiveTransform(grid, H_inv).reshape(rows, cols, 2)


def _draw_grid(canvas, grid_pts, dot_radius=6):
    """在影像上繪製格線與交叉點，方便肉眼確認對齊結果。"""
    rows, cols = grid_pts.shape[:2]
    for r in range(rows):
        for c in range(cols):
            pt = tuple(np.int32(np.round(grid_pts[r, c])))
            if c + 1 < cols:
                right_pt = tuple(np.int32(np.round(grid_pts[r, c + 1])))
                cv2.line(canvas, pt, right_pt, (0, 220, 0), 2)
            if r + 1 < rows:
                down_pt = tuple(np.int32(np.round(grid_pts[r + 1, c])))
                cv2.line(canvas, pt, down_pt, (0, 220, 0), 2)
            cv2.circle(canvas, pt, dot_radius, (0, 255, 0), -1)


def _build_field(image, homography, rows, cols, grid_pts=None):
    """建立要存入 field.npz 的完整場地資料字典。"""
    topdown_size = ((cols - 1) * S + 2 * M, (rows - 1) * S + 2 * M)
    topdown_ref = cv2.warpPerspective(image, homography, topdown_size)
    if grid_pts is None:
        grid_pts = _project_grid_to_image(homography, rows, cols)

    return dict(
        H=homography,
        size=np.array(topdown_size),
        S=S,
        M=M,
        rows=rows,
        cols=cols,
        ref=topdown_ref,
        pts=grid_pts,
    )


# ---------------------------------------------------------------------------
# 互動式手動選點介面
# ---------------------------------------------------------------------------
def pick_corners(image, rows=5, cols=4):
    """
    開啟互動視窗，讓使用者依序點擊場地四個角落（左上 → 右上 → 右下 → 左下）。
    點滿 4 點後會即時將格線反投影回原圖，方便確認對齊精度。
    """
    img_h, img_w = image.shape[:2]
    display_scale = min(1.0, 1280.0 / img_w, 820.0 / img_h)

    clicked_pts = []
    corner_labels = [
        '1. Top-Left (0, 0)',
        f'2. Top-Right ({cols - 1}, 0)',
        f'3. Bottom-Right ({cols - 1}, {rows - 1})',
        f'4. Bottom-Left (0, {rows - 1})',
    ]
    window_name = 'Pick 4 corners (L-click: add, R-click/z: undo, r: reset, SPACE/Enter: save, q: quit)'

    def on_mouse(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN and len(clicked_pts) < 4:
            clicked_pts.append([x / display_scale, y / display_scale])
        elif event == cv2.EVENT_RBUTTONDOWN and clicked_pts:
            clicked_pts.pop()

    cv2.namedWindow(window_name, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(window_name, on_mouse)

    while True:
        preview = image.copy()

        # 四點齊全時，即時預覽反投影格線
        if len(clicked_pts) == 4:
            homography = _homography_from_corners(clicked_pts, rows, cols)
            grid_pts = _project_grid_to_image(homography, rows, cols)
            _draw_grid(preview, grid_pts, dot_radius=5)

        # 畫出已點擊的角點與編號
        for idx, (px, py) in enumerate(clicked_pts):
            center = (int(round(px)), int(round(py)))
            cv2.circle(preview, center, 8, (0, 0, 255), -1)
            cv2.putText(
                preview, str(idx + 1), (center[0] + 10, center[1] - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2,
            )

        # 縮放至適合螢幕大小後加上提示列
        if display_scale < 1.0:
            disp_size = (int(img_w * display_scale), int(img_h * display_scale))
            display_img = cv2.resize(preview, disp_size)
        else:
            display_img = preview

        if len(clicked_pts) < 4:
            status_text = f'Click: {corner_labels[len(clicked_pts)]}'
        else:
            status_text = f'Grid {cols - 1}x{rows - 1} ({rows}x{cols} pts) ready! SPACE/Enter=Save, r=Reset'

        cv2.rectangle(display_img, (0, 0), (display_img.shape[1], 36), (30, 30, 30), -1)
        cv2.putText(display_img, status_text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow(window_name, display_img)

        key = cv2.waitKey(20) & 0xFF
        if key in (ord('q'), KEY_ESC):
            cv2.destroyWindow(window_name)
            return None
        if key == ord('z') and clicked_pts:
            clicked_pts.pop()
        elif key == ord('r'):
            clicked_pts.clear()
        elif key in (KEY_ENTER, KEY_SPACE) and len(clicked_pts) == 4:
            cv2.destroyWindow(window_name)
            return clicked_pts


# ---------------------------------------------------------------------------
# 場地建立與存檔
# ---------------------------------------------------------------------------
def setup_manual(image, rows=5, cols=4, corners=None):
    """使用手動點擊（或預先給定的 4 個角點座標）建立場地映射。"""
    if corners is None:
        corners = pick_corners(image, rows, cols)
        if corners is None:
            return None

    homography = _homography_from_corners(corners, rows, cols)
    print(f'手動標記 {rows} x {cols} 交叉點（{cols - 1} x {rows - 1} 格）完成，已計算單應性矩陣 H')
    return _build_field(image, homography, rows, cols)


def _fit_auto(image, rows, cols):
    """自動偵測所有交叉點並計算單應性矩陣與平均重投影誤差（單位：格）。"""
    pts, _ = detect_field(image, rows, cols)
    if pts is None:
        return None

    src_pts = np.float32(pts.reshape(-1, 2))
    dst_pts = _topdown_grid_points(rows, cols)
    homography, _ = cv2.findHomography(src_pts, dst_pts)

    projected = cv2.perspectiveTransform(src_pts.reshape(-1, 1, 2), homography).reshape(-1, 2)
    mean_err_cells = np.linalg.norm(projected - dst_pts, axis=1).mean() / S
    return pts, homography, mean_err_cells


def setup(image, rows=5, cols=4):
    """自動偵測模式：同時嘗試直放與橫放，挑選重投影誤差最小的方向。"""
    candidates = [(r, c, _fit_auto(image, r, c)) for r, c in ((rows, cols), (cols, rows))]
    candidates = [item for item in candidates if item[2] is not None]
    if not candidates:
        return None

    best_rows, best_cols, (pts, homography, err_cells) = min(candidates, key=lambda item: item[2][2])
    if err_cells > 0.05:
        print(f'格子對不太上（誤差 {err_cells:.3f} 格），請改用手動選點或檢查光線')
        return None

    print(f'自動偵測到 {best_rows} x {best_cols} 個交叉點，平均誤差 {err_cells * 100:.1f}% 格')
    return _build_field(image, homography, best_rows, best_cols, grid_pts=pts)


def save(field, image):
    """將場地資料存成 field.npz，並輸出可視化檢查圖 setup_detected.jpg / setup_topdown.jpg。"""
    np.savez(FIELD_FILE, **{k: v for k, v in field.items() if k != 'pts'})

    rows, cols = int(field['rows']), int(field['cols'])
    grid_pts = field['pts'].reshape(rows, cols, 2)
    vis = image.copy()
    _draw_grid(vis, grid_pts, dot_radius=8)

    detected_path = out_path('step1_detected.jpg')
    topdown_path = out_path('step1_topdown.jpg')
    cv2.imwrite(detected_path, vis)
    cv2.imwrite(topdown_path, field['ref'])
    print('已存檔：', FIELD_FILE)
    print('檢查圖：', detected_path, '與', topdown_path)


# ---------------------------------------------------------------------------
# 主程式進入點
# ---------------------------------------------------------------------------
def _parse_corners_arg(corners_str):
    if not corners_str:
        return None
    vals = [float(v) for v in corners_str.split(',')]
    if len(vals) != 8:
        sys.exit('--corners 需要剛好 8 個數字：x1,y1,x2,y2,x3,y3,x4,y4')
    return np.array(vals).reshape(4, 2).tolist()


def main():
    ap = argparse.ArgumentParser(description='場地校正工具：計算影像到俯視圖的單應性矩陣')
    ap.add_argument('image', nargs='?', help='輸入照片路徑（不填則開啟攝影機）')
    ap.add_argument('--cam', type=int, default=0, help='攝影機編號（預設 0）')
    ap.add_argument('--rows', type=int, default=5, help='交叉點列數（3x4 格預設為 5）')
    ap.add_argument('--cols', type=int, default=4, help='交叉點行數（3x4 格預設為 4）')
    ap.add_argument('--auto', action='store_true', help='改用自動偵測交叉點')
    ap.add_argument('--corners', type=str, help='直接輸入四角像素座標 x1,y1,x2,y2,x3,y3,x4,y4')
    args = ap.parse_args()

    corners = _parse_corners_arg(args.corners)
    undistort = load_undistort()

    def run_setup(img):
        if args.auto:
            return setup(img, args.rows, args.cols)
        return setup_manual(img, args.rows, args.cols, corners=corners)

    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            sys.exit(f'讀不到圖片：{args.image}')
        img_u = undistort(img)
        field = run_setup(img_u)
        if field is None:
            sys.exit('已取消或找不到格子')
        save(field, img_u)
        return

    cap = open_camera(args.cam)
    while True:
        ok, frame = cap.read()
        if not ok:
            sys.exit('讀不到攝影機畫面')
        frame = undistort(frame)
        cv2.imshow('setup (SPACE = capture, q = quit)', frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == KEY_SPACE:
            field = run_setup(frame)
            if field is None:
                print('已取消或找不到格子，請再試一次')
                continue
            save(field, frame)
            cv2.imshow('topdown', field['ref'])
            cv2.waitKey(0)
            break


if __name__ == '__main__':
    main()
