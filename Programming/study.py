"""Численный выбор тангажа и проверка шага РК4. Запуск без KSP."""
import csv
import guidance
from model import simulate


def calculation(step):
    rows, events = simulate(step)
    t, height, _, _, _, _, ap, pe, _, _ = rows[-1]
    return t, height / 1000, ap / 1000, pe / 1000


def main():
    original = guidance.SECOND_STAGE_PITCH
    results = []
    try:
        for angle in (0, -15, -25, -28, -30, -35):
            guidance.SECOND_STAGE_PITCH = angle
            results.append((angle, *calculation(0.01)))
    finally:
        guidance.SECOND_STAGE_PITCH = original

    with open("angles.csv", "w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["pitch_deg", "cutoff_s", "height_km", "ap_km", "pe_km"])
        writer.writerows(results)

    with open("steps.csv", "w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["dt_s", "cutoff_s", "height_km", "ap_km", "pe_km"])
        for step in (1, 0.1, 0.01, 0.001):
            writer.writerow([step, *calculation(step)])

    print("Таблицы angles.csv и steps.csv сохранены.")


if __name__ == "__main__":
    main()
