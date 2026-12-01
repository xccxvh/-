"""通过新直轨白纸条的两个物理端部配准，保留原图中的弯曲上沿。"""
from pathlib import Path

import cv2
import numpy as np

from rail_detector import RailLine
from ruler_reference import similarity_from_points
from straight_ruler_ball import rim_candidates


class StripDetector:
    def __init__(self, cfg, width, height):
        settings = cfg['strip_geometry']
        self.y0, self.y1 = settings['rows']
        self.level = settings['white_level']
        self.white_fraction = settings['white_fraction']
        self.width = width
        self.kernel = np.ones((3, 9), np.uint8)
        self.ball_span = np.ones((1, 17), np.uint8)
        self.sequence = 0
        ref = cfg['upper_reference']
        image = cv2.imread(str(Path(__file__).parent / ref['image']), cv2.IMREAD_GRAYSCALE)
        self.profile = np.asarray(ref['upper_edge_points'])
        self.reference, _, _ = self.measure(image)

    def measure(self, gray):
        # 闭运算跨过细刻线。横跨视野的白纸条及其两端必须完整落在搜索带内。
        band = gray[self.y0:self.y1]
        # 实拍摆杆时操作者的影子会把纸面从约 200 压到 90 灰度。
        # 用稀疏采样的亮分位估计本帧白纸亮度，沿用同一套端座、轮廓身份判据。
        white = np.percentile(band[::6, ::8], 95)
        mask = cv2.inRange(band, min(self.level, int(self.white_fraction*white)), 255)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        for contour in sorted(contours, key=cv2.contourArea, reverse=True):
            x, y, w, h = cv2.boundingRect(contour)
            if not .75*self.width < w < .94*self.width or not 15 < cv2.contourArea(contour)/w < 45:
                continue
            if x == 0 or x+w == self.width or y == 0 or y+h == mask.shape[0]:
                continue
            # 每隔四列读取同一连通轮廓上下沿。中值抑制被刻线和反光局部扰动的上沿。
            filled = np.zeros((h, w), np.uint8)
            cv2.drawContours(filled, [contour], 0, 1, -1, offset=(-x, -y))
            columns = np.arange(4, w-4, 4)
            samples = filled[:, columns]
            top = self.y0+y+samples.argmax(axis=0)
            bottom = self.y0+y+h-1-samples[::-1].argmax(axis=0)
            # 高光与纸面相连会把约一个球宽的上沿抬高，直接使用会切掉球的下排高光。
            # 在 4 px 间距的一维边缘上跨过该凸起，恢复球两侧实测纸边之间的基线。
            top = cv2.medianBlur(top.astype(np.float32)[None, :], 5)
            top = cv2.morphologyEx(top, cv2.MORPH_CLOSE, self.ball_span)[0]
            # 圆角端面单个极值像素容易抖动，分别在两端内侧取上下沿中值。
            points = []
            for band in (slice(2, 7), slice(-7, -2)):
                u = x + np.median(columns[band])
                points.extend([[u, np.median(top[band])], [u, np.median(bottom[band])]])
            return np.array(points), columns+x, top
        return None

    def detect(self, gray, frame):
        self.sequence += 1
        line = RailLine(0, 0, validity_policy='strip_ends')
        line.reference_sequence = self.sequence
        line.reason = 'strip_missing'
        found = self.measure(gray)
        if found is None:
            return line
        points, columns, upper = found
        # 纸条在两个绿色端座处终止。遮挡切断纸条时，必须拒绝新出现的假端点。
        for x, pair in ((columns[0]-12, points[:2]), (columns[-1]+12, points[2:])):
            y = int(pair[:, 1].mean())
            if x < 2 or x >= gray.shape[1]-2:
                return line
            b, g, r = frame[y-2:y+3, x-2:x+3].mean(axis=(0, 1))
            if g < max(b, r)+10:
                line.reason = 'end_cap_missing'
                return line
        transform, info = similarity_from_points(self.reference, points)
        if transform is None:
            line.reason = info['reason']
            return line
        line.reference_inverse, line.reference_translation = transform
        line.reference_profile = self.profile
        line.registration = dict(info, reference_points=self.reference, current_points=points)
        xs = np.arange(self.width)
        line.edge_profile = np.interp(xs, columns, upper)
        line.edge_support = (xs >= columns[0]) & (xs <= columns[-1])
        a, b = points[:2].mean(axis=0), points[2:].mean(axis=0)
        line.slope = (b[1]-a[1])/(b[0]-a[0])
        line.intercept = a[1]-line.slope*a[0]
        line.identity_valid = line.geometry_valid = True
        line.reason = 'strip_ends'
        return line


def detect_ball(frame, gray, rail, detector, tracker, timestamp):
    """先复用可见圆弧，跟踪窗口无球则当帧恢复整个物理搜索区，再尝试原检测。"""
    bounds = detector.search.bounds(rail)
    if bounds is not None:
        candidates = []
        if tracker.state == 'DETECTED' and tracker.x is not None:
            left, right = max(bounds[0], tracker.x-100), min(bounds[1], tracker.x+100)
            if left < right:
                candidates = rim_candidates(frame, gray, rail, (left, right))
        if not candidates:
            candidates = rim_candidates(frame, gray, rail, bounds)
        if candidates:
            detector.last_roi = bounds
            detector.last_diagnostics = []
            detector.last_reason = 'straight_upper_rim'
            if detector.motion_recovery is not None:
                detector.motion_recovery.reset()
            return candidates
    return detector.detect(frame, gray, rail, timestamp=timestamp)
