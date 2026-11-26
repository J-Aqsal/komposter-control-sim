import json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))
from controllers import PID, tune_zn, tune_tl, relay_autotune
from plant import Plant

CFG = json.load(open(os.path.join(os.path.dirname(__file__), "..", "config.json")))


def test_tuning_formulas():
    assert tune_zn(10, 8) == (6.0, 6.0 / 4, 6.0)
    kp, ki, kd = tune_tl(11, 6.3)
    assert math.isclose(kp, 5) and math.isclose(ki, 5 / (2.2 * 6.3)) and math.isclose(kd, 5)


def test_pid_antiwindup():
    pid = PID(1, 1, 0)
    for _ in range(100):
        assert pid.step(1000, 1) == 100
    assert pid.i < 1000  # integral berhenti saat saturasi


def test_plant_directions():
    for var, sign in (("temp", 1), ("o2", 1), ("co2", -1)):
        p = Plant(var, CFG)
        p0 = p.pv
        for _ in range(50):
            p.step(100)
        assert (p.pv - p0) * sign > 0


def test_relay_limit_cycle():
    ku, pu = relay_autotune(CFG, "o2")
    assert ku > 0 and pu > 0
