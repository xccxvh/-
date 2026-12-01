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
        self.local_white = settings.get('local_white', False)
        self.width = width
        self.kernel = np.ones((3, 9), np.uint8)
        self.ball_span = np.ones((1, 17), np.uint8)
        self.sequence = 0
        ref = cfg['upper_reference']
        image = cv2.imread(str(Path(__file__).parent / ref['image']),
                           cv2.IMREAD_COLOR if self.local_white else cv2.IMREAD_GRAYSCALE)
        self.search_rows = self.y0, self.y1
        self.profile = np.asarray(ref['upper_edge_points'])
        self.reference, _, _ = self.measure(image)

    @staticmethod
    def paper_channel(frame):
        # 木槽的蓝通道弱，绿色端座的红通道弱，白纸同时反射两者。
        return cv2.addWeighted(cv2.min(cv2.extractChannel(frame, 0), cv2.extractChannel(frame, 2)), .5,
                               cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), .5, 0)

    def measure(self, gray, rows=None):
        # 闭运算跨过细刻线。横跨视野的白纸条及其两端必须完整落在搜索带内。
        y0, y1 = rows or (self.y0, self.y1)
        band = gray[y0:y1]
        # 实拍摆杆时操作者的影子会把纸面从约 200 压到 90 灰度。
        # 用稀疏采样的亮分位估计本帧白纸亮度，沿用同一套端座、轮廓身份判据。
        local = band.ndim == 3
        if local:
            band = self.paper_channel(band)
            # 单侧阴影会把端部纸面分割得过薄。分段估计纸面亮度，两端用邻近纸面延伸。
            sample = band[::5]
            blocks = cv2.resize(sample, (160, len(sample)), interpolation=cv2.INTER_NEAREST).reshape(len(sample), 16, 10)
            quantile = 100 - 1100./len(band)
            levels = np.percentile(blocks[:, 1:-1], quantile, axis=(0, 2))
            xs = (np.arange(1, 15)+.5)*gray.shape[1]/16
            threshold = np.interp(np.arange(gray.shape[1]), xs, levels)*self.white_fraction
            mask = (band > np.clip(threshold, 45, self.level).astype(np.uint8)).astype(np.uint8)
        else:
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
            top = y0+y+samples.argmax(axis=0)
            bottom = y0+y+h-1-samples[::-1].argmax(axis=0)
            if local:
                # 绿座上的细亮线有时与纸角相连，仅保留达到纸面厚度的端部。
                thick = np.flatnonzero(bottom-top >= 14)
                if len(thick) < 16:
                    continue
                span = slice(thick[0], thick[-1]+1)
                columns, top, bottom = columns[span], top[span], bottom[span]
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
        paper = frame if self.local_white else gray
        found = self.measure(paper, self.search_rows)
        if found is None and self.local_white:
            # 实拍大倾角时左端会越出初始搜索带，同帧从更宽的行范围重新提取轮廓。
            found = self.measure(paper, (max(0, self.y0-155), min(gray.shape[0], self.y1+65)))
        if found is not None:
            self.register(line, found, gray, frame)
        if self.local_white and not line.valid:
            # 高增益时端座亮边可粘住纸端。用原灰度分割在同一帧复核四点。
            fallback = self.measure(gray, self.search_rows)
            if fallback is not None:
                self.register(line, fallback, gray, frame)
        return line

    def register(self, line, found, gray, frame):
        points, columns, upper = found
        # 纸条在两个绿色端座处终止。遮挡切断纸条时，必须拒绝新出现的假端点。
        for x, pair in ((columns[0]-12, points[:2]), (columns[-1]+12, points[2:])):
            y = int(pair[:, 1].mean())
            if x < 2 or x >= gray.shape[1]-2:
                return line
            if self.local_white:
                # 端面的绿色像素可随倾角上下错开，仍须在实测纸端紧邻处形成一片。
                patch = frame[max(0,y-6):y+7, max(0,x-4):x+5]
                b, g, r = cv2.split(patch.astype(np.int16))
                green = (g >= 22) & (g > np.maximum(b, r)*1.16)
                cap_present = np.count_nonzero(green) >= 20
            else:
                b, g, r = frame[y-2:y+3, x-2:x+3].mean(axis=(0, 1))
                cap_present = g >= max(b, r)+10
            if not cap_present:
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
        if self.local_white:
            self.search_rows = (max(0, int(min(upper))-45),
                                min(gray.shape[0], int(max(upper))+80))
        return line


def detect_ball(frame, gray, rail, detector, tracker, timestamp):
    """先复用可见圆弧，跟踪窗口无球则当帧恢复整个物理搜索区，再尝试原检测。"""
    bounds = detector.search.bounds(rail)
    if bounds is not None:
        dynamic = detector.cfg.get('contour_recovery', False)
        def search(window):
            if dynamic:
                from straight_track_contour import contour_candidate
                return contour_candidate(frame, gray, rail, window)
            return rim_candidates(frame, gray, rail, window)

        candidates = []
        if tracker.state == 'DETECTED' and tracker.x is not None:
            left, right = max(bounds[0], tracker.x-100), min(bounds[1], tracker.x+100)
            if left < right:
                candidates = search((left, right))
        if not candidates:
            candidates = search(bounds)
        if candidates:
            detector.last_roi = bounds
            detector.last_diagnostics = []
            detector.last_reason = candidates[0].extra['proposal_source']
            if detector.motion_recovery is not None:
                detector.motion_recovery.reset()
            return candidates
    return detector.detect(frame, gray, rail, timestamp=timestamp)
