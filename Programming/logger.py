"""Получение телеметрии kRPC и запись полёта в CSV."""
import csv
import math
import time
from contextlib import contextmanager

from guidance import norm, radial_speed


@contextmanager
def open_log():
    """Создаём журнал на один полёт и закрываем даже при ошибке."""
    log_name = time.strftime("telemetry_fixed_%Y%m%d_%H%M%S.csv")
    with open(log_name, "w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow([
            "t_s", "phase", "height_m", "mass_kg", "surface_speed_m_s",
            "orbital_speed_m_s", "radial_speed_m_s", "tangential_speed_m_s",
            "rx_m", "ry_m", "rz_m", "vx_m_s", "vy_m_s", "vz_m_s",
            "pitch_deg", "heading_deg", "target_pitch_deg", "throttle_cmd",
            "thrust_N", "isp_s", "density_kg_m3", "q_Pa", "drag_N",
            "apoapsis_m", "periapsis_m", "eccentricity",
        ])
        yield writer, file


def make_streams(conn, vessel, body):
    # Скорость относительно атмосферы и инерциальная скорость — разные.
    inertial = body.non_rotating_reference_frame
    surface = vessel.flight(body.reference_frame)
    local = vessel.flight()
    orbit = vessel.orbit
    return {
        "ut": conn.add_stream(getattr, conn.space_center, "ut"),
        "h": conn.add_stream(getattr, local, "mean_altitude"),
        "mass": conn.add_stream(getattr, vessel, "mass"),
        "surface_speed": conn.add_stream(getattr, surface, "speed"),
        "r": conn.add_stream(vessel.position, inertial),
        "v": conn.add_stream(vessel.velocity, inertial),
        "pitch": conn.add_stream(getattr, local, "pitch"),
        "heading": conn.add_stream(getattr, local, "heading"),
        "thrust": conn.add_stream(getattr, vessel, "thrust"),
        "isp": conn.add_stream(getattr, vessel, "specific_impulse"),
        "rho": conn.add_stream(getattr, surface, "atmosphere_density"),
        "q": conn.add_stream(getattr, surface, "dynamic_pressure"),
        "drag": conn.add_stream(getattr, surface, "drag"),
        "ap": conn.add_stream(getattr, orbit, "apoapsis_altitude"),
        "pe": conn.add_stream(getattr, orbit, "periapsis_altitude"),
        "e": conn.add_stream(getattr, orbit, "eccentricity"),
    }


def read_state(streams):
    state = {key: stream() for key, stream in streams.items()}
    state["v_r"] = radial_speed(state["r"], state["v"])
    state["v_orbit"] = norm(state["v"])
    state["v_t"] = math.sqrt(
        max(0, state["v_orbit"] ** 2 - state["v_r"] ** 2)
    )
    state["drag"] = norm(state["drag"])
    return state


def remove_streams(streams):
    for stream in streams.values():
        stream.remove()


def write_log(writer, state, start, phase, pitch, throttle):
    writer.writerow([
        state["ut"] - start, phase, state["h"], state["mass"],
        state["surface_speed"], state["v_orbit"], state["v_r"], state["v_t"],
        *state["r"], *state["v"], state["pitch"], state["heading"],
        pitch, throttle, state["thrust"], state["isp"], state["rho"],
        state["q"], state["drag"], state["ap"], state["pe"], state["e"],
    ])
