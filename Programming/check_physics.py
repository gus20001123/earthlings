"""Запуск без игры: python check_physics.py. Контроль уравнений разделов 2.8–2.9."""
import math
import model

def main():
    rhs, orbit = model.rhs, model.orbit
    errors, heights = [], []

    def angular(state, phase, pitch, throttle):
        x, y, vx, vy, mass = state
        r = math.hypot(x, y)
        h = r - model.R
        phi = math.atan2(x, y)
        alpha = math.radians(pitch) - phi
        wx, wy = vx - model.OMEGA*y, vy + model.OMEGA*x
        gamma = math.atan2(wy, wx)
        rho = 1.223*math.exp(-h/5000) if h < 70000 else 0
        drag = 0.5*rho*1.57*(wx**2 + wy**2)
        gravity = mass*model.MU/r**2
        flow, thrust = model.engine(h, phase, throttle)
        ax = (thrust*math.cos(alpha)-gravity*math.sin(phi)-drag*math.cos(gamma))/mass
        ay = (thrust*math.sin(alpha)-gravity*math.cos(phi)-drag*math.sin(gamma))/mass
        result = rhs(state, phase, pitch, throttle)
        errors.append(math.hypot(ax-result[2], ay-result[3]))
        return result

    def quadratic(state):
        x, y, vx, vy, _ = state
        r = math.hypot(x, y)
        vr = (x*vx+y*vy)/r
        vt = (y*vx-x*vy)/r
        energy = (vr**2+vt**2)/2-model.MU/r
        momentum = r*abs(vt)
        if energy >= 0:
            raise ValueError("Для этой проверки нужна связанная орбита")
        root = math.sqrt(model.MU**2+2*energy*momentum**2)
        ap = (-model.MU-root)/(2*energy)-model.R
        pe = (-model.MU+root)/(2*energy)-model.R
        result = orbit(state)
        heights.append(max(abs(result[0]-ap), abs(result[1]-pe)))
        return result

    try:
        model.rhs, model.orbit = angular, quadratic
        model.simulate()
    finally:
        model.rhs, model.orbit = rhs, orbit
    print(f"Проверок ускорения: {len(errors)}, максимальная разность {max(errors):.3g} м/с²")
    print(f"Проверок высот апсид: {len(heights)}, максимальная разность {max(heights):.3g} м")
    if max(errors) > 1e-10 or max(heights) > 1e-6:
        raise ArithmeticError("Расхождение превышает допуск проверки")

if __name__ == "__main__":
    main()
