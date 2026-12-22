"""Общие формулы управления для KSP и численной модели."""
import math

# Все расстояния в метрах, скорости в м/с, углы в градусах.
HEADING = 90.0
TURN_HEIGHT = 30_000.0
SEPARATION_HEIGHT = 60_500.0
THROTTLE_SPEED = 500.0
TARGET_AP = 120_000.0
TARGET_PE = 75_000.0
CUTOFF_MARGIN = 1_000.0


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def norm(vector):
    return math.sqrt(sum(x * x for x in vector))


def radial_speed(position, velocity):
    # Скорость по местной вертикали: проекция v на r/|r|.
    return sum(x * v for x, v in zip(position, velocity)) / norm(position)


def first_stage(height, speed, pitch, throttle):
    if speed >= THROTTLE_SPEED:
        throttle = 0.55
    if height >= TURN_HEIGHT:
        pitch = 45.0
    return pitch, throttle


def second_stage_pitch(height, vertical_speed):
    # Хотим постепенно приблизиться к высоте 120 км,
    # одновременно уменьшая скорость подъёма.
    desired_speed = clamp(0.012 * (TARGET_AP - height), -300, 500)
    return clamp(0.10 * (desired_speed - vertical_speed), -35, 30)


def second_stage_throttle(apoapsis, periapsis):
    # Уменьшаем тягу перед выключением, чтобы не перелететь цель.
    if apoapsis >= 110_000 and periapsis >= 65_000:
        return 0.20
    return 0.55


def stable_orbit(apoapsis, periapsis, eccentricity, margin=0):
    return (
        math.isfinite(apoapsis)
        and math.isfinite(periapsis)
        and 0 <= eccentricity < 1
        and apoapsis >= TARGET_AP + margin
        and periapsis >= TARGET_PE + margin
    )


def self_test():
    assert radial_speed((0, 10, 0), (3, 4, 0)) == 4
    assert second_stage_pitch(60_500, 1000) == -35
    assert second_stage_pitch(120_000, 0) == 0
    assert second_stage_pitch(100_000, -1000) == 30
    assert second_stage_throttle(115_000, 68_000) == 0.20
    assert second_stage_throttle(115_000, 60_000) == 0.55
    assert stable_orbit(120_000, 75_000, 0.032)
    assert not stable_orbit(120_000, 75_000, 0.032, CUTOFF_MARGIN)
    assert not stable_orbit(140_000, 60_000, 0.06)
    assert not stable_orbit(float("inf"), 80_000, 1.1)
    print("Проверки формул и условий управления пройдены.")
