"""Kontroler: PID (tuning ZN / TL via relay auto-tune) dan Fuzzy Sugeno orde-0."""
import math
import numpy as np

from plant import Plant


class PID:
    def __init__(self, kp, ki, kd):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i = 0.0
        self.e_prev = None

    def step(self, e, dt):
        d = 0.0 if self.e_prev is None else (e - self.e_prev) / dt
        self.e_prev = e
        i_new = self.i + e * dt
        raw = self.kp * e + self.ki * i_new + self.kd * d
        if not ((raw > 100 and e > 0) or (raw < 0 and e < 0)):  # anti-windup
            self.i = i_new
        return min(max(self.kp * e + self.ki * self.i + self.kd * d, 0.0), 100.0)


def tune_zn(ku, pu):
    kp = 0.6 * ku
    return kp, kp / (pu / 2), kp * pu / 8


def tune_tl(ku, pu):
    kp = ku / 2.2
    return kp, kp / (2.2 * pu), kp * pu / 6.3


# --- Fuzzy -----------------------------------------------------------------
# Tuning (keputusan desain): E dan dE dinormalisasi memakai span step awal dan
# periode ultimate Pu dari relay, sehingga rule base sama untuk semua variabel.
# Satu-satunya parameter bebas, skala keluaran g, dipilih lewat grid-search IAE.
_EC = np.array([-1, -0.5, 0, 0.5, 1.0])   # NB NS ZE PS PB
_DC = np.array([-1, 0, 1.0])              # N Z P
_RULES = np.clip(_EC[:, None] + 0.5 * _DC[None, :], -1, 1)  # 15 aturan, gaya PI-inkremental


def _tri(x, centers, h):
    return np.maximum(0.0, 1 - np.abs(x - centers) / h)


class Fuzzy:
    def __init__(self, span, pu, g):
        self.span, self.pu, self.g = max(span, 1e-9), pu, g
        self.u = 0.0
        self.e_prev = None

    def step(self, e, dt):
        de = 0.0 if self.e_prev is None else (e - self.e_prev) / dt
        self.e_prev = e
        en = float(np.clip(e / self.span, -1, 1))
        dn = float(np.clip(de * self.pu / self.span, -1, 1))
        w = _tri(en, _EC, 0.5)[:, None] * _tri(dn, _DC, 1.0)[None, :]  # t-norm product
        du = (w * _RULES).sum() / w.sum() * self.g * 100.0 / self.pu    # %/s
        self.u = min(max(self.u + du * dt, 0.0), 100.0)
        return self.u


# --- Relay auto-tune (Astrom-Hagglund) --------------------------------------
def relay_autotune(cfg, var):
    p = Plant(var, cfg)
    d, hyst = cfg["relay"]["d"], cfg["relay"]["hyst_frac"] * abs(p.sp - p.pv0)
    s = 1 if p.error() > 0 else -1
    t, switches, pv_log = 0.0, [], []
    while t < p.duration:
        e = p.error()
        if e > hyst and s < 0 or e < -hyst and s > 0:
            s = -s
            switches.append(len(pv_log))
        p.step(50 + s * d)
        pv_log.append(p.pv)
        t += p.dt
    if len(switches) < 6:
        raise RuntimeError(f"relay {var}: limit cycle tidak terbentuk ({len(switches)} switch)")
    sw = switches[1:]  # buang transien awal
    pu = float(np.mean([sw[i + 2] - sw[i] for i in range(len(sw) - 2)])) * p.dt
    seg = np.array(pv_log[sw[0]:])
    a = (seg.max() - seg.min()) / 2
    return 4 * d / (math.pi * a), pu
