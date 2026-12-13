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


def _detections_overlapping(detections: list[BBox], overlap_thresh: float = 0.15) -> bool:
    """Return True if any two detected boxes overlap — signals crossing/occlusion."""
    for i in range(len(detections)):
        for j in range(i + 1, len(detections)):
            if _iou(detections[i], detections[j]) > overlap_thresh:
                return True
    return False


def _proximity_score(box_a: BBox, box_b: BBox, frame_w: int, frame_h: int) -> float:
    """1.0 when centres coincide, 0.0 when at opposite corners."""
    diag = (frame_w**2 + frame_h**2) ** 0.5
    if diag <= 0.0:
        return 0.0
    ax = box_a[0] + box_a[2] / 2
    ay = box_a[1] + box_a[3] / 2
    bx = box_b[0] + box_b[2] / 2
    by = box_b[1] + box_b[3] / 2
    dist = ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5
    return max(0.0, 1.0 - dist / diag)


def _build_cost_matrix(
    tracks: list[BBox],
    detections: list[BBox],
    ref_hists: list[np.ndarray],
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
    n_dets = len(detections)
    cost = np.ones((n_tracks, n_dets), dtype=float)

    det_hists = [_color_hist(frame, d) for d in detections]

    for i, (trk, ref_h) in enumerate(zip(tracks, ref_hists)):
        for j, (det, det_h) in enumerate(zip(detections, det_hists)):
            iou_score = _iou(trk, det)
            appear_score = _hist_sim(ref_h, det_h)
            combined = alpha * iou_score + (1 - alpha) * appear_score
            cost[i, j] = 1.0 - combined  # minimise → maximise combined

    return cost


# ──────────────────────────────────────────────────────── public types ───────


class GuardStatus(str, Enum):
    CONFIRMED = "CONFIRMED"  # CSRT is on the right person
    CORRECTED = "CORRECTED"  # CSRT was wrong; we fixed it
    UNCERTAIN = "UNCERTAIN"  # can't verify — target may be occluded
    LOST = "LOST"  # uncertain for too long; go to browse


@dataclass
class GuardResult:
    status: GuardStatus
    box: BBox | None  # corrected box when CORRECTED, else None
    confidence: float  # 0–1 appearance similarity to reference
    note: str = ""


# ──────────────────────────────────────────────────────── main class ─────────


class IdentityGuard:
    """
    Parameters
    ----------
    check_every           : run verification every N frames (default 2).
    iou_thresh            : minimum IoU to consider CSRT box "on" a detection (0.3).
    appear_thresh         : minimum appearance similarity to call it our target (0.45).
    correction_thresh     : higher bar required to actually correct to a different box (0.62).
    appear_margin         : min gap between best and 2nd-best similarity to allow correction (0.08).
    patience              : UNCERTAIN checks before declaring LOST (default 6).
    alpha                 : weight of IoU in cost matrix (0.5 = equal IoU + appearance).
    hist_lr               : learning rate for slowly updating the reference histogram (0.05).
    occlusion_overlap     : IoU between two detections that flags crossing/occlusion (0.15).
    occlusion_patience    : separate patience counter used only during active crossing (20).
    post_occlusion_frames : extra-strict margin check for N frames after occlusion clears (6).
    proximity_weight      : weight of spatial proximity in re-ID after occlusion (0.3).
    """

    def __init__(
        self,
        check_every: int = 2,
        iou_thresh: float = 0.20,
        appear_thresh: float = 0.45,
        correction_thresh: float = 0.55,
        appear_margin: float = 0.08,
        patience: int = 10,
        alpha: float = 0.5,
        hist_lr: float = 0.05,
        occlusion_overlap: float = 0.15,
        occlusion_patience: int = 20,
        post_occlusion_frames: int = 6,
        proximity_weight: float = 0.30,
    ) -> None:
        self.check_every = check_every
        self.iou_thresh = iou_thresh
        self.appear_thresh = appear_thresh
        self.correction_thresh = correction_thresh
        self.appear_margin = appear_margin
        self.patience = patience
        self.alpha = alpha
        self.hist_lr = hist_lr
        self.occlusion_overlap = occlusion_overlap
        self.occlusion_patience = occlusion_patience
        self.post_occlusion_frames = post_occlusion_frames
        self.proximity_weight = proximity_weight

        self._ref_hist: np.ndarray | None = None
        self._ref_wh: tuple[int, int] = (80, 180)
        self._last_good_box: BBox | None = None
        self._uncertain_count: int = 0
        self._weight: int = 1  # frames the current check stands for
        self._occlusion_count: int = 0
        self._frame_counter: int = 0
        self._occlusion_active: bool = False
        self._post_occ_counter: int = 0

    # ---------------------------------------------------------------- public
    def register(self, frame, bbox: BBox) -> None:
        """Call once when the operator selects a new target."""
        self._ref_hist = _color_hist(frame, bbox)
        self._ref_wh = (max(1, bbox[2]), max(1, bbox[3]))
        self._last_good_box = bbox
        self._uncertain_count = 0
        self._frame_counter = 0

    def reset(self) -> None:
        """Call when the tracker is reset (operator presses r / browse mode)."""
        self._ref_hist = None
        self._ref_wh = (80, 180)
        self._last_good_box = None
        self._uncertain_count = 0
        self._occlusion_count = 0
        self._frame_counter = 0
        self._occlusion_active = False
        self._post_occ_counter = 0

    def verify(
        self,
        frame,
        csrt_box: BBox,
        detections: list[BBox],
        weight: int = 1,
    ) -> GuardResult:
        """
        Call every frame with the current CSRT box and latest YOLO detections.

        Uses the Hungarian algorithm to find the optimal assignment between the
        tracked target and all current detections, then checks whether the
        assigned detection satisfies IoU and appearance thresholds.

        Returns a GuardResult.  When status is CORRECTED, re-initialise the
        CSRT tracker with ``result.box``.  When status is LOST, go to browse.

        ``frame``, ``csrt_box`` and ``detections`` must all belong to the same
        camera frame.  ``weight`` is the number of frames this check stands
        for: a caller that checks each new YOLO result once (every few frames)
        passes the frames since its previous check, so the patience and
        occlusion counters stay counted in frames.
        """
        self._weight = max(1, int(weight))
        if self._ref_hist is None:
            return GuardResult(GuardStatus.CONFIRMED, None, 1.0, "not registered")

        self._frame_counter += 1
        if self._frame_counter % self.check_every != 0:
            return GuardResult(GuardStatus.CONFIRMED, None, 1.0, "skip")

        if not detections:
            self._occlusion_active = False
            return self._uncertain("no detections")

        # ── Occlusion detection: freeze corrections while people are crossing ─
        crossing = len(detections) > 1 and _detections_overlapping(
            detections, self.occlusion_overlap
        )
        if crossing:
            self._occlusion_active = True
            self._occlusion_count += self._weight
            if self._occlusion_count >= self.occlusion_patience:
                # Crossed for too long — give up only on the occlusion counter
                self._occlusion_count = 0
                self._occlusion_active = False
                return self._uncertain("occlusion too long, resetting occlusion counter")
            # Don't burn normal patience during crossing; return UNCERTAIN directly
            return GuardResult(
                GuardStatus.UNCERTAIN,
                None,
                0.0,
                f"occlusion ({self._occlusion_count}/{self.occlusion_patience}): "
                "detections overlap, freeze correction",
            )
        elif self._occlusion_active:
            # People just separated — start post-occlusion cooldown
            self._occlusion_active = False
            self._occlusion_count = 0
            self._post_occ_counter = self.post_occlusion_frames
        if self._post_occ_counter > 0:
            self._post_occ_counter = max(0, self._post_occ_counter - self._weight)

        # ── Hungarian assignment ───────────────────────────────────────────
        # Single track (csrt_box) vs N detections.
        # Build 1×N cost matrix and solve optimal assignment.
        cost = _build_cost_matrix(
            tracks=[csrt_box],
            detections=detections,
            ref_hists=[self._ref_hist],
            frame=frame,
            alpha=self.alpha,
        )
        _row_ind, col_ind = linear_sum_assignment(cost)
        # For a 1×N matrix the assignment is simply the best single column.
        best_j = int(col_ind[0])

        assigned_det = detections[best_j]
        iou_val = _iou(csrt_box, assigned_det)
        appear_val = _hist_sim(self._ref_hist, _color_hist(frame, assigned_det))

        # ── Case A: CSRT is on correct detection ──────────────────────────
        if iou_val >= self.iou_thresh and appear_val >= self.appear_thresh:
            self._last_good_box = assigned_det
            self._uncertain_count = 0
            # follow the size as the person comes closer or walks away
            self._ref_wh = (max(1, assigned_det[2]), max(1, assigned_det[3]))
            # Slowly update reference as lighting/pose changes
            new_hist = _color_hist(frame, assigned_det)
            blended = (1 - self.hist_lr) * self._ref_hist + self.hist_lr * new_hist
            norm = np.linalg.norm(blended)
            self._ref_hist = blended / norm if norm > 0 else blended
            return GuardResult(
                GuardStatus.CONFIRMED,
                None,
                appear_val,
                f"hungarian→det[{best_j}] iou={iou_val:.2f} sim={appear_val:.2f}",
            )

        # ── Case B: CSRT drifted — find real target among all detections ──
        fh, fw = frame.shape[:2]
        ref_box = self._last_good_box or csrt_box

        appear_scores = [_hist_sim(self._ref_hist, _color_hist(frame, d)) for d in detections]

        # During post-occlusion cooldown, blend appearance with proximity to
        # last-known position so we pick the person who exited where target was.
        if self._post_occ_counter > 0 and ref_box is not None:
            prox_scores = [_proximity_score(ref_box, d, fw, fh) for d in detections]
            w_ap = 1.0 - self.proximity_weight
            combined_scores = [
                w_ap * ap + self.proximity_weight * pr for ap, pr in zip(appear_scores, prox_scores)
            ]
            best_appear_j = int(np.argmax(combined_scores))
            best_appear_val = appear_scores[best_appear_j]
        else:
            best_appear_j = int(np.argmax(appear_scores))
            best_appear_val = appear_scores[best_appear_j]

        # Require a higher bar to actually correct to a different box.
        if best_appear_val < self.correction_thresh:
            return self._uncertain(
                f"sim={best_appear_val:.2f} < correction_thresh={self.correction_thresh:.2f}"
            )

        # During and right after occlusion, require a larger appearance margin.
        effective_margin = (
            self.appear_margin * 2.0 if self._post_occ_counter > 0 else self.appear_margin
        )
        # If multiple people detected, the best must be clearly dominant.
        if len(appear_scores) > 1:
            sorted_scores = sorted(appear_scores, reverse=True)
            margin = sorted_scores[0] - sorted_scores[1]
            if margin < effective_margin:
                return self._uncertain(
                    f"ambiguous (post-occ={self._post_occ_counter}): "
                    f"best={sorted_scores[0]:.2f} 2nd={sorted_scores[1]:.2f}"
                )

        # Size consistency: corrected box should not be wildly different in size.
        correct_box = detections[best_appear_j]
        ref_area = self._ref_wh[0] * self._ref_wh[1]
        det_area = correct_box[2] * correct_box[3]
        if ref_area <= 0 or det_area <= 0 or not (0.2 <= det_area / ref_area <= 5.0):
            return self._uncertain(f"size mismatch: det_area={det_area} ref_area={ref_area}")

        self._last_good_box = correct_box
        self._uncertain_count = 0
        note = (
            f"drift corrected via hungarian: assigned_iou={iou_val:.2f} "
            f"assigned_sim={appear_val:.2f} → "
            f"correct det[{best_appear_j}] sim={best_appear_val:.2f}"
        )
        return GuardResult(GuardStatus.CORRECTED, correct_box, best_appear_val, note)

    def best_match(self, frame, detections: list[BBox]) -> BBox | None:
        """Return the detection that clearly looks like the registered target.

        Used to re-acquire after a loss: the best colour similarity must reach
        ``correction_thresh``, beat the runner-up by ``appear_margin`` and have
        a plausible size.  Returns ``None`` when no detection qualifies, so the
        caller never switches to a different person by default.  Does not
        change the guard's state.
        """
        if self._ref_hist is None or not detections:
            return None
        scores = [_hist_sim(self._ref_hist, _color_hist(frame, d)) for d in detections]
        j = int(np.argmax(scores))
        if scores[j] < self.correction_thresh:
            return None
        if len(scores) > 1 and scores[j] - sorted(scores, reverse=True)[1] < self.appear_margin:
            return None
        ref_area = self._ref_wh[0] * self._ref_wh[1]
        det_area = detections[j][2] * detections[j][3]
        if ref_area <= 0 or det_area <= 0 or not (0.2 <= det_area / ref_area <= 5.0):
            return None
        return detections[j]

    @property
    def last_good_box(self) -> BBox | None:
        return self._last_good_box

    # --------------------------------------------------------------- private
    def _uncertain(self, note: str) -> GuardResult:
        self._uncertain_count += self._weight
        if self._uncertain_count >= self.patience:
            self.reset()
            return GuardResult(GuardStatus.LOST, None, 0.0, f"patience exceeded — {note}")
        return GuardResult(
            GuardStatus.UNCERTAIN,
            None,
            0.0,
            f"uncertain {self._uncertain_count}/{self.patience} — {note}",
        )
