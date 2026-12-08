"""
tracker.py -- small template tracker that bridges detector misses (a light first step toward V2).

The detector flickers on some objects (score around the threshold) and especially up close; a few missed frames
were enough to lose the target. After every real detection we keep the target's image patch; when the detector
misses, we look for that patch near its last position with normalised cross-correlation at three scales.
It is refreshed only by real detections, never by its own output, so it cannot slowly drift onto the background;
laptop_approach.py also limits how many frames in a row may come from the tracker alone.
(The proposal's CSRT tracker needs opencv-contrib, which this OpenCV build does not have.)

Two backends compute the same score (OpenCV's TM_CCOEFF_NORMED):
- "cpu": cv2.matchTemplate. Laptop: 2-12 ms per update; Jetson Orin CPU: 10-49 ms (medium/large boxes).
- "cuda": batched FFT cross-correlation in torch on the GPU (automatic when CUDA is available, i.e. the Jetson).
"""
import cv2
import numpy as np

try:
    import torch
except ImportError:          # the tracker alone works without torch (cpu backend)
    torch = None


def _pad32(n):
    # FFT sizes rounded up to a multiple of 32: faster transforms, and cuFFT plans get reused between frames
    return (n + 31) // 32 * 32


class TemplateTracker:
    def __init__(self, min_score=0.6, search=1.5, scales=(0.9, 1.0, 1.1), backend="auto", min_std=4.0):
        # min_std: a match must have at least this much texture (grey-level std). In flat areas (white wall, the
        # grey fill of the simulator) the normalised correlation is 0/0 and came out as a "perfect" 1.0.
        self.min_score, self.search, self.scales, self.min_std = min_score, search, scales, min_std
        if backend == "auto":
            backend = "cuda" if torch is not None and torch.cuda.is_available() else "cpu"
        self.backend = backend
        self.tmpl = None
        self.box = None

    def reset(self):
        self.tmpl = self.box = None

    def init(self, frame, box):
        x1, y1, x2, y2 = [int(round(v)) for v in box]
        h, w = frame.shape[:2]
        x1, y1, x2, y2 = max(0, x1), max(0, y1), min(w, x2), min(h, y2)
        if x2 - x1 < 8 or y2 - y1 < 8:
            self.reset()
            return
        self.tmpl = cv2.cvtColor(frame[y1:y2, x1:x2], cv2.COLOR_BGR2GRAY)
        self.box = [x1, y1, x2, y2]

    def update(self, frame, around=None):
        """-> (box [x1, y1, x2, y2], score) or (None, best score) if the patch is not found well enough.
        around: where to search (e.g. the last box moved by the gimbal motion since); default: the template's box."""
        if self.tmpl is None:
            return None, 0.0
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        H, W = gray.shape
        x1, y1, x2, y2 = [int(round(v)) for v in (around if around is not None else self.box)]
        bw, bh = x2 - x1, y2 - y1
        # search window: the last box grown by `search` box sizes (+ 40 px) on every side
        mx, my = int(self.search * bw) + 40, int(self.search * bh) + 40
        sx1, sy1, sx2, sy2 = max(0, x1 - mx), max(0, y1 - my), min(W, x2 + mx), min(H, y2 + my)
        win = gray[sy1:sy2, sx1:sx2]
        tmpls = []
        for s in self.scales:
            t = cv2.resize(self.tmpl, None, fx=s, fy=s) if s != 1.0 else self.tmpl
            th, tw = t.shape
            if th >= win.shape[0] or tw >= win.shape[1] or th < 8 or tw < 8:
                continue
            tmpls.append(t)
        if not tmpls:
            return None, 0.0
        best = (-1.0, None)
        if self.backend == "cuda":
            matches = self._match_cuda(win, tmpls, self.min_std)
        else:
            matches = self._match_cpu(win, tmpls)
            for k, (t, (score, px, py)) in enumerate(zip(tmpls, matches)):
                if win[py:py + t.shape[0], px:px + t.shape[1]].std() < self.min_std:
                    matches[k] = (-1.0, px, py)          # flat patch: not a real match
        for t, (score, px, py) in zip(tmpls, matches):
            if score > best[0]:
                th, tw = t.shape
                best = (score, [sx1 + px, sy1 + py, sx1 + px + tw, sy1 + py + th])
        if best[1] is None or best[0] < self.min_score:
            return None, max(best[0], 0.0)
        return best[1], best[0]

    @staticmethod
    def _match_cpu(win, tmpls):
        out = []
        for t in tmpls:
            r = cv2.matchTemplate(win, t, cv2.TM_CCOEFF_NORMED)
            _, score, _, (px, py) = cv2.minMaxLoc(r)
            out.append((score, px, py))
        return out

    @staticmethod
    @torch.no_grad() if torch is not None else (lambda f: f)
    def _match_cuda(win, tmpls, min_std=0.0):
        """TM_CCOEFF_NORMED for all templates at once. For template T (zero-mean T') and window I:
        r(p) = sum T'(k) I(p+k) / (|T'| * sqrt(sum_N I^2 - (sum_N I)^2 / N)).
        The numerators (the expensive part) are circular correlations, done for all scales in one batched FFT on the
        GPU (no wrap-around in the valid region); the local sums come from integral images, also on the GPU. Few, large
        GPU operations and one sync: on the Orin each small torch op costs tens of microseconds of CPU time to launch,
        and float64 NumPy on its CPU is slow too."""
        H, W = win.shape
        Hp, Wp = _pad32(H), _pad32(W)
        tz = np.zeros((len(tmpls), Hp, Wp), np.float32)
        tnorm = []
        for k, t in enumerate(tmpls):
            z = t.astype(np.float32) - float(t.mean())
            tz[k, :t.shape[0], :t.shape[1]] = z
            tnorm.append(np.sqrt(np.sum(z.astype(np.float64) ** 2)))
        I = torch.from_numpy(np.ascontiguousarray(win)).to("cuda", torch.float32)
        # subtracting the window mean does not change the numerator (T' sums to 0) but keeps float32 FFT precise
        FI = torch.fft.rfft2(I - I.mean(), s=(Hp, Wp))
        FT = torch.fft.rfft2(torch.from_numpy(tz).to("cuda"))
        hmax = H - min(t.shape[0] for t in tmpls) + 1
        wmax = W - min(t.shape[1] for t in tmpls) + 1
        num_all = torch.fft.irfft2(FI[None] * torch.conj(FT), s=(Hp, Wp))[:, :hmax, :wmax]
        # local sums on the GPU too (integral images of the mean-subtracted window, float64), one sync at the end
        Ic = (I - I.mean()).double()
        ii = torch.nn.functional.pad(Ic.cumsum(0).cumsum(1), (1, 0, 1, 0))
        ii2 = torch.nn.functional.pad((Ic * Ic).cumsum(0).cumsum(1), (1, 0, 1, 0))
        best = []
        for k, t in enumerate(tmpls):
            th, tw = t.shape
            num = num_all[k, :H - th + 1, :W - tw + 1].double()
            s1 = ii[th:, tw:] - ii[:-th, tw:] - ii[th:, :-tw] + ii[:-th, :-tw]
            s2 = ii2[th:, tw:] - ii2[:-th, tw:] - ii2[th:, :-tw] + ii2[:-th, :-tw]
            den = torch.sqrt(torch.clamp(s2 - s1 * s1 / (th * tw), min=0.0)) * tnorm[k]
            var = s2 - s1 * s1 / (th * tw)
            r = torch.where((den > 1e-6) & (var > min_std ** 2 * th * tw), num / den, -1.0)
            idx = torch.argmax(r)
            best.append(torch.stack([r.flatten()[idx], idx.double()]))
        best = torch.stack(best).cpu().numpy()        # the only GPU -> CPU sync
        out = []
        for t, (score, idx) in zip(tmpls, best):
            ow = W - t.shape[1] + 1
            out.append((float(min(max(score, -1.0), 1.0)), int(idx) % ow, int(idx) // ow))
        return out
