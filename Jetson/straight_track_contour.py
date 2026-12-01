"""新直轨的当前帧上半圆检测。颜色梯度提供外轮廓证据，纸条决定圆心搜索区。"""
import cv2
import numpy as np

from ball_detector import BallCandidate
from measurement_contract import TOPVIEW_CIRCLE_VERSION


def arc_filters(radius):
    # 模板只描述向外的梯度方向。两侧各自得分可排除横向轨沿，上弧可排除直立挡具。
    y, x = np.mgrid[-radius-3:4, -radius-3:radius+4]
    angle = np.arctan2(y, x)
    weight = np.exp(-.5*((np.hypot(x, y)-radius)/.85)**2)
    filters = []
    for low, high in ((-3.04, -1.94), (-1.20, -.10), (-1.94, -1.20)):
        w = weight*((angle >= low) & (angle < high))
        filters.append((np.dstack((w*np.cos(angle), w*np.sin(angle)))/w.sum()).astype(np.float32))
    return filters


# 实拍 7～19 cm 的可见外圆半径大致 18～26 px；半分辨率 11 px 作首轮定位。
_RADIUS = 11
_FILTERS = arc_filters(_RADIUS)


def contour_candidate(frame, gray, rail, bounds):
    left, right = bounds
    a = max(0, int(left)-34)
    b = min(frame.shape[1], int(right)+35)
    edge = rail.edge_profile[a:b]
    if len(edge) < 60:
        return []
    top = max(0, int(edge.min())-60)
    bottom = min(frame.shape[0], int(edge.max())+20)
    # 明暗变化时，钢珠与黄褐轨道的相对色度比固定灰度稳定。
    patch = cv2.resize(frame[top:bottom, a:b], None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
    blue, _, red = cv2.split(patch.astype(np.float32))
    chroma = cv2.GaussianBlur(128*(red-blue)/(red+blue+12), (3, 3), .7)
    grad = cv2.merge((cv2.Sobel(chroma, cv2.CV_32F, 1, 0, scale=.125),
                      cv2.Sobel(chroma, cv2.CV_32F, 0, 1, scale=.125)))
    responses = [cv2.matchTemplate(grad, kernel, cv2.TM_CCORR) for kernel in _FILTERS]
    score = np.minimum(np.minimum(responses[0], responses[1]), responses[2])
    # 扩窗部分只取证。圆心始终受当前纸尺两端投影的物理搜索边界约束。
    xs = a + 2*(np.arange(score.shape[1])+_RADIUS+3)+.5
    ys = top + 2*(np.arange(score.shape[0])+_RADIUS+3)+.5
    offset = ys[:, None] - rail.edge_profile[xs.astype(int)]
    score[(offset < -17) | (offset > 6) | (xs < left) | (xs > right)] = -100
    _, best, _, (ix, iy) = cv2.minMaxLoc(score)
    if best < 5:
        return []
    # 只接受三个弧段共同支持的独立峰；另一处相近强度的凸起交给原检测流程。
    score[:, max(0, ix-16):ix+17] = -100
    if score.max() > best-1.1:
        return []
    if best < 7.5:
        # 较弱的颜色圆弧只用来限定原高光圆拟合的取证窗，二者需在当前帧吻合。
        from straight_ruler_ball import rim_candidates
        x, y = xs[ix], ys[iy]
        rim = rim_candidates(frame, gray, rail, (max(left, x-36), min(right, x+36)))
        return [ball for ball in rim if np.hypot(ball.x-x, ball.extra['measurement_y_px']-y) <= 12]
    extra = dict(measurement_y_px=float(ys[iy]), coordinate_version=TOPVIEW_CIRCLE_VERSION,
                 identity_valid=True, in_search_roi=True, proposal_source='strip_outer_arc')
    return [BallCandidate(xs[ix], 4*_RADIUS, 4*_RADIUS, .84, 'topview_circle', extra)]


def core_highlight(gray, ball):
    """比较球面上半部最亮一小组像素，取样避开下方纸尺。"""
    radius = ball.width / 2
    x, y = int(round(ball.x)), int(round(ball.extra['measurement_y_px']))
    half = int(.73*radius)
    core = gray[y-half:y+4, x-half:x+half+1].ravel()
    return float(np.partition(core, -5)[-5])
