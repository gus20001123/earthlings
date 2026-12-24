"""Проверка расчёта и команд по журналу без соединения с KSP."""
from math import hypot, isclose
import csv
import sys
import autopilot as ap
import logger
import guidance
import model

def verify(path):
    guidance.self_test()
    pitch, throttle = 90, 1
    count = 0
    with open(path, encoding="utf-8-sig") as file:
        for i, row in enumerate(csv.DictReader(file), 2):
            phase = row.pop("phase")
            if phase not in ("I", "II", "cutoff", "satellite"):
                continue
            s = {k:float(v) for k,v in row.items()}
            a,b,e = s["apoapsis_m"],s["periapsis_m"],s["eccentricity"]
            if phase == "satellite":
                assert ap.stable_orbit(a,b,e) and s["mass_kg"] <= 500
                continue
            if phase == "I":
                pitch,throttle = ap.first_stage(s["height_m"],s["surface_speed_m_s"],pitch,throttle)
            else:
                pitch = ap.SECOND_STAGE_PITCH
                stop = ap.stable_orbit(a,b,e,ap.CUTOFF_MARGIN)
                assert stop == (phase == "cutoff"), i
                throttle = 0 if stop else ap.second_stage_throttle(a,b)
            assert isclose(pitch,s["target_pitch_deg"]) and isclose(throttle,s["throttle_cmd"]),i
            r = tuple(s["r"+k+"_m"] for k in "xyz")
            v = tuple(s["v"+k+"_m_s"] for k in "xyz")
            state = logger.read_state({"r":lambda:r, "v":lambda:v, "drag":lambda:(0,0,0)})
            for k,field in [("v_r","radial"),("v_t","tangential"),("v_orbit","orbital")]:
                assert isclose(state[k],s[field+"_speed_m_s"],abs_tol=1e-5),i
            count += phase != "cutoff"
    assert count
    print("Проверены команды и скорости. Активных записей",count)
    rows,events = model.simulate()
    print("Выключение, с и высоты апсид, км",events["cutoff"],rows[-1][6]/1000, rows[-1][7]/1000)
    assert events["closure_m"] < 0.1

if __name__ == "__main__":
    verify(sys.argv[1] if len(sys.argv)>1 else "telemetry_fixed_20261223_023312.csv")
