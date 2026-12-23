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
# Выбран по серии численных расчётов (см. study.py).
SECOND_STAGE_PITCH = -28.0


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
    assert first_stage(100, 50, 90, 1) == (90, 1)
    assert first_stage(20000, 500, 90, 1) == (90, 0.55)
    assert first_stage(30000, 700, 90, 0.55) == (45, 0.55)
    assert SECOND_STAGE_PITCH == -28.0
    assert second_stage_throttle(115_000, 68_000) == 0.20
    assert second_stage_throttle(115_000, 60_000) == 0.55
    assert stable_orbit(120_000, 75_000, 0.032)
    assert not stable_orbit(120_000, 75_000, 0.032, CUTOFF_MARGIN)
    assert not stable_orbit(140_000, 60_000, 0.06)
    assert not stable_orbit(float("inf"), 80_000, 1.1)
    print("Проверки формул и условий управления пройдены.")
