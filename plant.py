"""Plant drum komposter: solusi closed-form per step (AGENT.md 1.1).

Tiga plant independen (suhu, O2, CO2). Semua parameter dari config.
Catatan: SP O2 harus < Cin - V*Ro2/Fb_max agar tercapai (C* < Cin selalu).
"""
import math


class Plant:
    def __init__(self, var, cfg):
        self.var = var
        self.cfg = cfg
        v = cfg["variables"][var]
        self.sp, self.pv0 = v["sp"], v["init"]
        self.dt, self.duration = v["dt"], v["duration"]
        self.pv = self.pv0
        # direct: aktuator naikkan PV (e = SP-PV); reverse: turunkan PV (e = PV-SP)
        self.direction = "reverse" if var == "co2" else "direct"
        self.threshold = {"temp": cfg["heater"], "o2": cfg["blower"], "co2": cfg["fan"]}[var]["threshold"]

    def error(self):
        return self.sp - self.pv if self.direction == "direct" else self.pv - self.sp

    def step(self, u):
        """u dalam persen 0..100. Return (actuator_on, actuator_value)."""
        c, dt = self.cfg, self.dt
        on = u >= self.threshold
        r = u / 100.0 if on else 0.0
        V = c["drum"]["V"]
        if self.var == "temp":
            h, th = c["heater"], c["thermal"]
            tau = c["drum"]["m"] * c["drum"]["cp"] / (th["U"] * c["drum"]["A"])
            qh = r * h["P_max"] * h["eff"]
            t_ss = th["Tamb"] + (qh + th["Qb"]) / (th["U"] * c["drum"]["A"])
            self.pv = t_ss + (self.pv - t_ss) * math.exp(-dt / tau)
            return int(on), qh
        if self.var == "o2":
            fb = r * c["blower"]["Fb_max"]
            ro2 = c["gas"]["Ro2"]
            if fb <= 0:
                self.pv = max(self.pv - ro2 * dt, 0.0)
            else:
                tau_b = V / fb
                c_ss = c["blower"]["Cin"] - tau_b * ro2
                self.pv = max(self.pv + (c_ss - self.pv) * -math.expm1(-dt / tau_b), 0.0)
            return int(on), fb
        # co2
        rc = c["gas"]["Rco2"]
        if r <= 0:
            self.pv = self.pv + rc * dt
        else:
            fe = r * c["fan"]["Fe_max"]
            c_ss = c["fan"]["Cin"] + V * rc / fe
            self.pv = max(self.pv + (c_ss - self.pv) * -math.expm1(-fe * dt / V), 0.0)
        return int(on), r
