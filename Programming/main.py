"""Спутник-1: выведение на орбиту Кербина (KSP 1.12.5 + kRPC).

Рассчитано на порядок ступеней файла sputnik1_rocket.craft:
4 — запуск двигателей, 3 — четыре боковых блока,
2 — носовой обтекатель-конус, 1 — отделение спутника.
Ступень 0 не активируем. Перед полётом проверьте порядок в VAB.

Проверка подключения без старта: python main.py --check
На орбите: python main.py --inspect (только чтение)
Запуск: python main.py
Проверка формул управления без игры: python main.py --self-test
"""

import argparse

from autopilot import run_mission
from guidance import self_test


def main():
    parser = argparse.ArgumentParser(description="Спутник-1. Без параметров выполняется запуск.")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--self-test", action="store_true", help="проверить формулы без игры")
    group.add_argument("--check", action="store_true", help="прочитать телеметрию без запуска")
    group.add_argument("--inspect", action="store_true", help="показать состав и орбиту без управления")
    group.add_argument("--antennas", action="store_true", help="раскрыть антенны проверенного спутника без разделения")
    args = parser.parse_args()
    if args.self_test:
        self_test()
    else:
        run_mission(check_only=args.check, inspect=args.inspect, deploy=args.antennas)


if __name__ == "__main__":
    main()
