"""python model.py [telemetry_....csv ...] — расчёт RK4, графики и сравнение."""
import csv
import math
import sys
from pathlib import Path
import guidance as pilot

R = 600000
MU = 3.5316e12
OMEGA = 2 * math.pi / 21549.425
H0 = 77.846
M0 = 52328
DROP = 9051
PAYLOAD = 165.75
FIELDS = "t_s height_m surface_speed_m_s orbital_speed_m_s mass_kg thrust_N apoapsis_m periapsis_m target_pitch_deg throttle_cmd".split()


def orbit(z):
    x, y, vx, vy, m = z
    r = math.hypot(x, y)
    energy = (vx*vx + vy*vy)/2 - MU/r
    p = (y*vx - x*vy)**2 / MU
    e = math.sqrt(max(0, 1 + 2*energy*p/MU))
    return (p/(1-e)-R if e < 1 else math.inf), p/(1+e)-R, e


def engine(h, phase, u):
    flow = (487.4 if phase == 1 else 111) * u
    isp = 300 - 50*math.exp(-h/5000) if h < 70000 else 300
    return flow, 9.80665 * isp * flow


def rhs(z, phase, pitch, u):
    x, y, vx, vy, m = z
    r = math.hypot(x, y)
    h = r-R
    wx, wy = vx-OMEGA*y, vy+OMEGA*x
    rho = 1.223*math.exp(-h/5000) if h < 70000 else 0
    drag = 0.5 * rho * 1.57 * math.hypot(wx, wy)
    flow, thrust = engine(h, phase, u)
    beta = math.radians(pitch)
    # sin(phi) = x/r, cos(phi) = y/r. Раскрываем разность beta - phi.
    # В сопротивлении w*cos(gamma)=wx и w*sin(gamma)=wy.
    radial = thrust*math.sin(beta)
    tangent = thrust*math.cos(beta)
    ax = ((radial*x+tangent*y)/r - drag*wx)/m - MU*x/r**3
    ay = ((radial*y-tangent*x)/r - drag*wy)/m - MU*y/r**3
    return vx, vy, ax, ay, -flow


def rk4(z, dt, phase, pitch, u):
    def slope(state):
        return rhs(state, phase, pitch, u)

    def advance(k, step):
        return tuple(a + step*b for a, b in zip(z, k))

    k1 = slope(z)
    k2 = slope(advance(k1, dt/2))
    k3 = slope(advance(k2, dt/2))
    k4 = slope(advance(k3, dt))
    return tuple(a + dt*(b+2*c+2*d+e)/6
                 for a, b, c, d, e in zip(z, k1, k2, k3, k4))


def simulate(dt=0.01):
    z = (0, R+H0, OMEGA*(R+H0), 0, M0)
    pitch, u, phase = 90, 1, 1
    rows, events = [], {}
    for i in range(round(600/dt)):
        t = i*dt
        x, y, vx, vy, m = z
        h = math.hypot(x, y)-R
        v = math.hypot(vx-OMEGA*y, vy+OMEGA*x)
        ap, pe, e = orbit(z)
        if h < 0 or m <= PAYLOAD:
            raise ValueError("Проверьте высоту и массу")
        if phase == 1:
            pitch, u = pilot.first_stage(h, v, pitch, u)
            if u < 1:
                events.setdefault("throttle", t)
            if pitch < 90:
                events.setdefault("turn", t)
            if h >= pilot.SEPARATION_HEIGHT:
                events["stage"] = t
                phase = 2
                m -= DROP
                z = x, y, vx, vy, m
        if phase == 2:
            if e >= 1:
                raise ValueError("Незамкнутая орбита")
            pitch = pilot.SECOND_STAGE_PITCH
            u = pilot.second_stage_throttle(ap, pe)
            if u == 0.2:
                events.setdefault("fine", t)
            if pilot.stable_orbit(ap, pe, e, pilot.CUTOFF_MARGIN):
                events["cutoff"] = t
                u = 0
        thrust = engine(h, phase, u)[1]
        rows.append((t, h, v, math.hypot(vx, vy), m, thrust, ap, pe, pitch, u))
        if u == 0:
            # Отделение без импульса. Проверяем один оборот свободного полёта.
            a = R+(ap+pe)/2
            period = 2*math.pi*math.sqrt(a**3/MU)
            z = x, y, vx, vy, PAYLOAD
            start = z
            for _ in range(2000):
                z = rk4(z, period/2000, 3, 0, 0)
            events["period"] = period
            events["closure_m"] = math.dist(z[:2], start[:2])
            return rows, events
        z = rk4(z, dt, phase, pitch, u)
    raise RuntimeError("Цель не достигнута за 600 с")


def compare(rows, files):
    import matplotlib.pyplot as plt
    import numpy as np
    model = np.array(rows)
    fig, axes = plt.subplots(3, 2, figsize=(10, 8), layout="constrained")
    labels = ["Высота, км", "Скорость относительно поверхности, м/с",
              "Масса, т", "Тяга, кН", "Апоцентр, км", "Перицентр, км"]
    metrics = []
    for path in [None, *files]:
        if path is None:
            data, name = model, "РК4"
        else:
            name = Path(path).stem
            with open(path, encoding="utf-8-sig") as file:
                data = np.array([[float(r[k]) for k in FIELDS] for r in csv.DictReader(file)
                                 if r["phase"] in ("I", "II")])
            if not len(data):
                raise ValueError("Нет данных участка выведения")
            data = data[(data[:, 0]>=0) & (data[:, 0]<=model[-1, 0])]
            if not len(data):
                raise ValueError("Нет общего интервала времени")
            # В отчёте сравниваются 1407 записей активных участков I и II.
            # На графике скорость относительно поверхности. В таблице нужны обе.
            for j, label in [(1, labels[0]), (2, labels[1]),
                             (3, "Инерциальная скорость, м/с"), (4, labels[2]),
                             (5, labels[3]), (6, labels[4]), (7, labels[5])]:
                scale = 1 if j in (2, 3) else 1000
                err = (data[:, j]-np.interp(data[:, 0], model[:, 0], model[:, j]))/scale
                err = err[np.isfinite(err)]
                if len(err):
                    metrics.append([name, label, len(err), np.mean(abs(err)), np.sqrt(np.mean(err**2))])
        for ax, j, label in zip(axes.flat, (1, 2, 4, 5, 6, 7), labels):
            scale = 1 if j == 2 else 1000
            ax.plot(data[:, 0], data[:, j]/scale, label=name, lw=1.6)
            ax.set_title(label, fontsize=11)
            ax.grid(alpha=0.25)
            ax.set_xlabel("Время, с")
    axes.flat[0].legend(fontsize=8)
    fig.savefig("flight.png", dpi=210)
    if metrics:
        with open("errors.csv", "w", newline="", encoding="utf-8-sig") as file:
            csv.writer(file).writerows([["Файл", "Величина", "N", "MAE", "RMSE"], *metrics])


if __name__ == "__main__":
    for step in (0.1, 0.05, 0.01):
        rows, events = simulate(step)
        print(step, events, rows[-1])
    with open("model.csv", "w", newline="", encoding="utf-8") as file:
        csv.writer(file).writerows([FIELDS, *rows])
    compare(rows, sys.argv[1:])
