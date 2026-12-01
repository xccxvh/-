"""Circle-centre proposals for the partly hidden steel ball on the straight rail."""
import hashlib
from pathlib import Path

import cv2
import numpy as np

from ball_detector import BallCandidate
from measurement_contract import LOCAL_MEASUREMENT_VERSIONS
from rail_calibration import RailCalibration, binding_id
from static_fast_geometry import StaticFastCoordinates


class StraightRailCoordinates(StaticFastCoordinates):
    def __init__(self, cfg, geo, base_dir=None):
        coordinates = cfg['rail_coordinates']
        super().__init__(dict(cfg, rail_coordinates=dict(coordinates, calibration_file=None)), geo, base_dir)
        self.cfg = coordinates
        self.binding['upper_rim_proposal'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
        self.binding_id = binding_id(self.binding)
        if coordinates.get('calibration_file'):
            self.calibration = RailCalibration(str(self.root / coordinates['calibration_file']), self.binding)


# The centre is fitted to current-frame rim samples. Reflections only seed a local search.
angles = np.deg2rad(np.arange(-165, -14, 5))
offsets = np.stack(np.meshgrid(np.arange(-7, 8, 2), np.arange(-1, 14, 2),
                               np.arange(17, 32, 2)), axis=-1).reshape(-1, 3)
radial_x = np.cos(angles)
radial_y = np.sin(angles)


def rim_candidates(frame, gray, rail, bounds):
    if not rail.valid or bounds is None:
        return []
    left, right = max(0, int(np.ceil(bounds[0]))), min(gray.shape[1]-1, int(bounds[1]))
    edge = rail.edge_profile[left:right+1]
    if not len(edge):
        return []
    top = max(0, int(edge.min())-65)
    bottom = min(gray.shape[0], int(edge.max())+2)
    patch = gray[top:bottom, left:right+1]
    height = edge - np.arange(top, bottom)[:, None]
    mask = np.uint8((height > 2) & (height < 55) & (patch > 165))
    _, _, stats, centres = cv2.connectedComponentsWithStats(mask)
    dots = centres[1:][(stats[1:, 4] >= 3) & (stats[1:, 4] <= 85) &
                        (stats[1:, 2] < 15) & (stats[1:, 3] < 15)] + (left, top)
    proposals = []
    while len(dots):
        near = np.linalg.norm(dots - dots[0], axis=1) <= 34
        cluster, dots = dots[near], dots[~near]
        if len(cluster) < 3 or np.ptp(cluster[:, 0]) < 10 or np.ptp(cluster[:, 1]) < 4:
            continue
        x, y = cluster.mean(axis=0)
        cx, cy, rad = offsets.T + np.array([[x], [y], [0.]])
        # Compare color across the upper rim only; the paper hides the lower arc.
        def ring(delta):
            ix = np.rint(cx[:, None] + (rad[:, None]+delta)*radial_x).astype(int)
            iy = np.rint(cy[:, None] + (rad[:, None]+delta)*radial_y).astype(int)
            return frame[iy.clip(0, frame.shape[0]-1), ix.clip(0, frame.shape[1]-1)].astype(np.int16)
        contrast = np.max(np.abs(ring(2)-ring(-2)), axis=2)
        support = contrast >= 10
        score = np.minimum(contrast, 45).mean(axis=1)
        inside = np.all((cx[:, None]-cluster[:, 0])**2 + (cy[:, None]-cluster[:, 1])**2 <
                        (rad[:, None]-2)**2, axis=1)
        ok = (inside & (cx >= left) & (cx <= right) & (support.sum(axis=1) >= 18)
              & (support[:, :10].sum(axis=1) >= 3) & (support[:, -10:].sum(axis=1) >= 3))
        if not np.any(ok):
            continue
        i = np.argmax(np.where(ok, score, -1))
        extra = dict(measurement_y_px=float(cy[i]), identity_valid=True, in_search_roi=True,
                     appearance=float(np.median(gray[np.rint(cluster[:, 1]).astype(int), np.rint(cluster[:, 0]).astype(int)])),
                     coordinate_version=LOCAL_MEASUREMENT_VERSIONS['topview_circle'], proposal_source='straight_upper_rim')
        proposals.append(BallCandidate(cx[i], 2*rad[i], 2*rad[i], .68+.26*support[i].mean(),
                                       'topview_circle', extra))
    return proposals
