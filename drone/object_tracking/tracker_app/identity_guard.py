"""Identity Guard — prevents the tracker from drifting to the wrong person.

How it works
------------
1. When the operator clicks a target, ``register()`` saves a colour-histogram
   fingerprint of that person.
2. Every ``check_every`` frames, ``verify()`` compares the current CSRT box
   against all YOLO detections using two criteria:

   * **IoU** – is the CSRT box actually sitting on a detected person?
   * **Appearance** – does that person look like the original target?

3. The assignment step uses the **Hungarian algorithm** (via
   ``scipy.optimize.linear_sum_assignment``) to build an optimal 1-to-N
   matching between the single tracked target and all current detections.
   For one track the result equals a greedy argmax, but the cost-matrix
   formulation is the correct foundation for multi-track extension and is
   what the thesis chapter on tracking algorithms describes.

4. Four outcomes:

   ``CONFIRMED``  – CSRT box matches a detection AND looks like the target.
   ``CORRECTED``  – CSRT drifted; we found the real target among the detections
                    and re-initialise the tracker on the correct box.
   ``UNCERTAIN``  – No good match found (occlusion, detection miss); keep the
                    last known box and wait up to ``patience`` checks.
   ``LOST``       – Uncertain for too long; caller should go to browse mode.

Nothing in this module changes the existing tracker or detection code.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import List, Optional, Tuple  # noqa: F401 (Tuple used in annotation)

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment

from .objecttracker import BBox


# ──────────────────────────────────────────────────────────── helpers ────────

def _iou(a: BBox, b: BBox) -> float:
    """Intersection-over-Union for two (x, y, w, h) boxes."""
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(ax, bx)
    iy = max(ay, by)
    iw = min(ax + aw, bx + bw) - ix
    ih = min(ay + ah, by + bh) - iy
    if iw <= 0 or ih <= 0:
        return 0.0
    inter = iw * ih
    union = aw * ah + bw * bh - inter
    return inter / union if union > 0 else 0.0


def _color_hist(frame, bbox: BBox) -> np.ndarray:
    """HSV colour histogram (H+S channels) of the bbox crop, L2-normalised."""
    x, y, w, h = bbox
    fh, fw = frame.shape[:2]
    x1, y1 = max(0, x), max(0, y)
    x2, y2 = min(fw, x + w), min(fh, y + h)
    crop = frame[y1:y2, x1:x2]
    if crop.size == 0:
        return np.zeros(64, dtype=np.float32)
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    h_hist = cv2.calcHist([hsv], [0], None, [32], [0, 180]).flatten()
    s_hist = cv2.calcHist([hsv], [1], None, [32], [0, 256]).flatten()
    hist = np.concatenate([h_hist, s_hist]).astype(np.float32)
    norm = np.linalg.norm(hist)
    return hist / norm if norm > 0 else hist


def _hist_sim(h1: np.ndarray, h2: np.ndarray) -> float:
    """Bhattacharyya-based similarity: 1 = identical, 0 = totally different."""
    dist = cv2.compareHist(h1, h2, cv2.HISTCMP_BHATTACHARYYA)
    return float(1.0 - dist)


def _build_cost_matrix(
    tracks: List[BBox],
    detections: List[BBox],
    ref_hists: List[np.ndarray],
    frame,
    alpha: float = 0.5,
) -> np.ndarray:
    """
    Build cost matrix for Hungarian assignment.

    cost[i, j] = 1 - combined_score(track_i, detection_j)
    combined_score = alpha * IoU + (1-alpha) * appearance_similarity

    Lower cost  → better match (linear_sum_assignment minimises cost).

    Parameters
    ----------
    tracks     : list of current track bboxes  (rows)
    detections : list of YOLO detection bboxes (cols)
    ref_hists  : reference appearance histogram for each track
    frame      : current BGR frame (for computing detection histograms)
    alpha      : weight of IoU vs appearance (0 = appearance only, 1 = IoU only)
    """
    n_tracks = len(tracks)
    n_dets   = len(detections)
    cost = np.ones((n_tracks, n_dets), dtype=float)

    det_hists = [_color_hist(frame, d) for d in detections]

    for i, (trk, ref_h) in enumerate(zip(tracks, ref_hists)):
        for j, (det, det_h) in enumerate(zip(detections, det_hists)):
            iou_score    = _iou(trk, det)
            appear_score = _hist_sim(ref_h, det_h)
            combined     = alpha * iou_score + (1 - alpha) * appear_score
            cost[i, j]   = 1.0 - combined   # minimise → maximise combined

    return cost


# ──────────────────────────────────────────────────────── public types ───────

class GuardStatus(str, Enum):
    CONFIRMED  = "CONFIRMED"   # CSRT is on the right person
    CORRECTED  = "CORRECTED"   # CSRT was wrong; we fixed it
    UNCERTAIN  = "UNCERTAIN"   # can't verify — target may be occluded
    LOST       = "LOST"        # uncertain for too long; go to browse


@dataclass
class GuardResult:
    status:     GuardStatus
    box:        Optional[BBox]   # corrected box when CORRECTED, else None
    confidence: float            # 0–1 appearance similarity to reference
    note:       str = ""


# ──────────────────────────────────────────────────────── main class ─────────

class IdentityGuard:
    """
    Parameters
    ----------
    check_every      : run verification every N frames (default 2).
    iou_thresh       : minimum IoU to consider CSRT box "on" a detection (0.3).
    appear_thresh    : minimum appearance similarity to call it our target (0.45).
    correction_thresh: higher bar required to actually correct to a different box (0.62).
    appear_margin    : min gap between best and 2nd-best similarity to allow correction (0.08).
    patience         : UNCERTAIN checks before declaring LOST (default 6).
    alpha            : weight of IoU in cost matrix (0.5 = equal IoU + appearance).
    hist_lr          : learning rate for slowly updating the reference histogram (0.05).
    """

    def __init__(
        self,
        check_every:       int   = 2,
        iou_thresh:        float = 0.30,
        appear_thresh:     float = 0.45,
        correction_thresh: float = 0.62,
        appear_margin:     float = 0.08,
        patience:          int   = 6,
        alpha:             float = 0.5,
        hist_lr:           float = 0.05,
    ) -> None:
        self.check_every       = check_every
        self.iou_thresh        = iou_thresh
        self.appear_thresh     = appear_thresh
        self.correction_thresh = correction_thresh
        self.appear_margin     = appear_margin
        self.patience          = patience
        self.alpha             = alpha
        self.hist_lr           = hist_lr

        self._ref_hist:        Optional[np.ndarray] = None
        self._ref_wh:          Tuple[int, int]      = (80, 180)
        self._last_good_box:   Optional[BBox]       = None
        self._uncertain_count: int                  = 0
        self._frame_counter:   int                  = 0

    # ---------------------------------------------------------------- public
    def register(self, frame, bbox: BBox) -> None:
        """Call once when the operator selects a new target."""
        self._ref_hist        = _color_hist(frame, bbox)
        self._ref_wh          = (max(1, bbox[2]), max(1, bbox[3]))
        self._last_good_box   = bbox
        self._uncertain_count = 0
        self._frame_counter   = 0

    def reset(self) -> None:
        """Call when the tracker is reset (operator presses r / browse mode)."""
        self._ref_hist        = None
        self._ref_wh          = (80, 180)
        self._last_good_box   = None
        self._uncertain_count = 0
        self._frame_counter   = 0

    def verify(
        self,
        frame,
        csrt_box:   BBox,
        detections: List[BBox],
    ) -> GuardResult:
        """
        Call every frame with the current CSRT box and latest YOLO detections.

        Uses the Hungarian algorithm to find the optimal assignment between the
        tracked target and all current detections, then checks whether the
        assigned detection satisfies IoU and appearance thresholds.

        Returns a GuardResult.  When status is CORRECTED, re-initialise the
        CSRT tracker with ``result.box``.  When status is LOST, go to browse.
        """
        if self._ref_hist is None:
            return GuardResult(GuardStatus.CONFIRMED, None, 1.0, "not registered")

        self._frame_counter += 1
        if self._frame_counter % self.check_every != 0:
            return GuardResult(GuardStatus.CONFIRMED, None, 1.0, "skip")

        if not detections:
            return self._uncertain("no detections")

        # ── Hungarian assignment ───────────────────────────────────────────
        # Single track (csrt_box) vs N detections.
        # Build 1×N cost matrix and solve optimal assignment.
        cost = _build_cost_matrix(
            tracks     = [csrt_box],
            detections = detections,
            ref_hists  = [self._ref_hist],
            frame      = frame,
            alpha      = self.alpha,
        )
        row_ind, col_ind = linear_sum_assignment(cost)
        # row_ind == [0], col_ind == [best_j] for 1-track case
        best_j       = int(col_ind[0])
        best_cost    = float(cost[0, best_j])
        best_score   = 1.0 - best_cost          # combined IoU+appearance

        assigned_det = detections[best_j]
        iou_val      = _iou(csrt_box, assigned_det)
        appear_val   = _hist_sim(self._ref_hist, _color_hist(frame, assigned_det))

        # ── Case A: CSRT is on correct detection ──────────────────────────
        if iou_val >= self.iou_thresh and appear_val >= self.appear_thresh:
            self._last_good_box   = assigned_det
            self._uncertain_count = 0
            # Slowly update reference as lighting/pose changes
            new_hist = _color_hist(frame, assigned_det)
            blended  = (1 - self.hist_lr) * self._ref_hist + self.hist_lr * new_hist
            norm     = np.linalg.norm(blended)
            self._ref_hist = blended / norm if norm > 0 else blended
            return GuardResult(
                GuardStatus.CONFIRMED, None, appear_val,
                f"hungarian→det[{best_j}] iou={iou_val:.2f} sim={appear_val:.2f}",
            )

        # ── Case B: CSRT drifted — find real target among all detections ──
        appear_scores = [
            _hist_sim(self._ref_hist, _color_hist(frame, d))
            for d in detections
        ]
        best_appear_j   = int(np.argmax(appear_scores))
        best_appear_val = appear_scores[best_appear_j]

        # Require a higher bar to actually correct to a different box, to avoid
        # jumping to a nearby person with similar appearance.
        if best_appear_val < self.correction_thresh:
            return self._uncertain(
                f"sim={best_appear_val:.2f} < correction_thresh={self.correction_thresh:.2f}"
            )

        # If multiple people detected, the best must be clearly dominant.
        if len(appear_scores) > 1:
            sorted_scores = sorted(appear_scores, reverse=True)
            margin = sorted_scores[0] - sorted_scores[1]
            if margin < self.appear_margin:
                return self._uncertain(
                    f"ambiguous: best={sorted_scores[0]:.2f} 2nd={sorted_scores[1]:.2f}"
                )

        # Size consistency: corrected box should not be wildly different in size.
        correct_box = detections[best_appear_j]
        ref_area    = self._ref_wh[0] * self._ref_wh[1]
        det_area    = correct_box[2] * correct_box[3]
        if not (0.2 <= det_area / ref_area <= 5.0):
            return self._uncertain(
                f"size mismatch: det_area={det_area} ref_area={ref_area}"
            )

        self._last_good_box   = correct_box
        self._uncertain_count = 0
        note = (
            f"drift corrected via hungarian: assigned_iou={iou_val:.2f} "
            f"assigned_sim={appear_val:.2f} → "
            f"correct det[{best_appear_j}] sim={best_appear_val:.2f}"
        )
        return GuardResult(GuardStatus.CORRECTED, correct_box,
                           best_appear_val, note)

        # ── Case C: nothing matches ────────────────────────────────────────
        # (unreachable: all paths above already return)

    @property
    def last_good_box(self) -> Optional[BBox]:
        return self._last_good_box

    # --------------------------------------------------------------- private
    def _uncertain(self, note: str) -> GuardResult:
        self._uncertain_count += 1
        if self._uncertain_count >= self.patience:
            self.reset()
            return GuardResult(GuardStatus.LOST, None, 0.0,
                               f"patience exceeded — {note}")
        return GuardResult(GuardStatus.UNCERTAIN, None, 0.0,
                           f"uncertain {self._uncertain_count}/{self.patience} — {note}")
