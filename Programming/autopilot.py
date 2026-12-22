"""Управление ракетой, разделение ступеней и проверка спутника."""
from collections import Counter
import math
import time

try:
    import krpc
except ModuleNotFoundError as exc:
    if exc.name != "krpc":
        raise
    krpc = None  # Расчёт RK4 и тесты работают без игры.

from guidance import (
    HEADING, TARGET_PE, SEPARATION_HEIGHT, CUTOFF_MARGIN,
    first_stage, second_stage_pitch, second_stage_throttle, stable_orbit,
)
from logger import make_streams, read_state, remove_streams, open_log, write_log

DT = 0.1
MAX_FLIGHT_TIME = 600.0
MAX_WALL_TIME = 900.0


def prepare_autopilot(vessel, pitch):
    vessel.control.sas = False
    ap = vessel.auto_pilot
    ap.reference_frame = vessel.surface_reference_frame
    ap.target_pitch_and_heading(pitch, HEADING)
    ap.engaged = True
    return ap


def check_flight_time(state, start, wall_start):
    elapsed = state["ut"] - start
    if elapsed > MAX_FLIGHT_TIME or time.monotonic() - wall_start > MAX_WALL_TIME:
        raise RuntimeError("Превышено время выведения.")
    if elapsed > 25 and state["h"] < 100:
        raise RuntimeError("Ракета не набирает высоту или упала.")
    # Не продолжаем цикл при выключении всех двигателей.
    if elapsed > 4 and state["thrust"] <= 1:
        raise RuntimeError("Нет тяги: проверьте топливо и двигатели.")


# Состав ветви probeStackSmall после удаления обоих Separator.0
# в sputnik1_rocket.craft. Сравниваем внутренние имена, не перевод деталей.
PAYLOAD = Counter({"probeStackSmall": 1, "batteryPack": 6, "strutCube": 2,
                   "externalTankRound": 1, "longAntenna": 4})


def inventory(vessel):
    return Counter(part.name for part in vessel.parts.all)


def describe(parts):
    return ", ".join(f"{key} × {count}" for key, count in sorted(parts.items())) or "нет"


def report_payload(vessel, deploy=False):
    parts = inventory(vessel)
    orbit = vessel.orbit
    print(f"Аппарат: {vessel.name}, масса {vessel.mass:.2f} кг, "
          f"current_stage={vessel.control.current_stage}")
    print("Состав:", describe(parts))
    print("Сверх состава исходного спутника:", describe(parts - PAYLOAD))
    print("Отсутствуют:", describe(PAYLOAD - parts))
    ap, pe, e = orbit.apoapsis_altitude, orbit.periapsis_altitude, orbit.eccentricity
    print(f"Апоцентр {ap/1000:.2f} км, перицентр {pe/1000:.2f} км, e={e:.5f}")
    matched = parts == PAYLOAD and 0 < vessel.mass <= 500
    goal = orbit.body.name == "Kerbin" and stable_orbit(ap, pe, e)
    print("Состав и масса соответствуют спутнику:", matched)
    print("Целевая орбита:", goal)
    if deploy:
        if not (matched and goal):
            print("Антенны не трогаем. Сначала проверьте состав и орбиту.")
            return
        vessel.control.antennas = True
        print("Отправлена команда раскрытия антенн. Ступени не активировались.")


def wait_for_payload(sc):
    # После последнего разделения у зонда может не остаться ступеней.
    deadline = time.monotonic() + 6
    while time.monotonic() < deadline:
        time.sleep(0.25)
        active = sc.active_vessel
        if inventory(active) == PAYLOAD and 0 < active.mass <= 500:
            return active
    report_payload(sc.active_vessel)
    raise RuntimeError("Отделение не подтверждено. Повторной команды не было. "
                       "Проверьте выбранный аппарат через --inspect.")


def activate_stage(sc, vessel, stage_number, message):
    # В KSP current_stage - 1 — номер следующей активируемой ступени.
    if vessel.control.current_stage - 1 != stage_number:
        raise RuntimeError(
            f"Порядок ступеней изменён: ожидалась ступень {stage_number}."
        )
    root_name = vessel.parts.root.name
    vessel.control.activate_next_stage()
    if stage_number == 1:
        active = wait_for_payload(sc)
        print(message, "Состав проверен.")
        return active
    time.sleep(0.35)
    active = sc.active_vessel
    if active.control.current_stage != stage_number:
        raise RuntimeError("Номер ступени после команды не совпал с ожидаемым.")
    if active.parts.root.name != root_name:
        raise RuntimeError("После отделения активным стал другой аппарат.")
    print(message)
    return active


def run_mission(check_only=False, inspect=False, deploy=False):
    if krpc is None:
        raise SystemExit("Установите клиент: python -m pip install krpc")
    conn = krpc.connect(
        name="VARKT Sputnik-1",
        address="127.0.0.1",
        rpc_port=50000,
        stream_port=50001,
    )
    sc = conn.space_center
    vessel = sc.active_vessel
    streams = {}
    launched = False
    releasing = False

    try:
        if inspect or deploy:
            report_payload(vessel, deploy)
            return
        body = vessel.orbit.body
        if body.name != "Kerbin":
            raise RuntimeError("Запустите ракету со стартовой площадки Кербина.")
        if vessel.flight().mean_altitude > 1000:
            raise RuntimeError("Начните с ракеты на стартовой площадке.")
        if vessel.control.current_stage - 1 != 4:
            raise RuntimeError("Проверьте ступени в редакторе: первой должна быть 4.")
        if body.atmosphere_depth >= TARGET_PE:
            raise RuntimeError("Целевой перицентр должен быть выше атмосферы.")

        print(f"Кербин: R={body.equatorial_radius:.0f} м, "
              f"mu={body.gravitational_parameter:.6g} м³/с², "
              f"период вращения={body.rotational_period:.1f} с")
        print(f"Масса перед стартом: {vessel.mass:.1f} кг")

        if check_only:
            ap = vessel.auto_pilot
            print("Состояние автопилота (engaged):", ap.engaged)
            if not callable(ap.target_pitch_and_heading):
                raise RuntimeError("Нет команды установки тангажа и курса.")
            streams = make_streams(conn, vessel, body)
            state = read_state(streams)
            print(f"Высота: {state['h']:.1f} м, следующая ступень: {vessel.control.current_stage - 1}")
            print("Телеметрия доступна. Команды управления не отправлялись.")
            return

        with open_log() as (writer, file):
            throttle = 1.0
            pitch = 90.0
            ap = prepare_autopilot(vessel, pitch)
            vessel.control.throttle = throttle
            start = sc.ut
            wall_start = time.monotonic()
            launched = True
            vessel = activate_stage(sc, vessel, 4, "Старт: работают все блоки.")
            streams = make_streams(conn, vessel, body)
            ap = prepare_autopilot(vessel, pitch)

            # I. Вертикальный участок, затем наклон к горизонту.
            while True:
                s = read_state(streams)
                check_flight_time(s, start, wall_start)
                pitch, throttle = first_stage(s["h"], s["surface_speed"], pitch, throttle)
                ap.target_pitch_and_heading(pitch, HEADING)
                vessel.control.throttle = throttle
                write_log(writer, s, start, "I", pitch, throttle)
                if s["h"] >= SEPARATION_HEIGHT:
                    break
                time.sleep(DT)

            # 3 — отделение боковых блоков. Центральный двигатель уже активен.
            remove_streams(streams)
            streams = {}
            vessel = activate_stage(sc, vessel, 3, "Боковые блоки отделены.")
            throttle = 0.55
            vessel.control.throttle = throttle
            streams = make_streams(conn, vessel, body)
            s = read_state(streams)
            pitch = second_stage_pitch(s["h"], s["v_r"])
            ap = prepare_autopilot(vessel, pitch)
            file.flush()

            # II. Разгон центральным блоком и коррекция высоты.
            while True:
                s = read_state(streams)
                check_flight_time(s, start, wall_start)
                if s["e"] >= 1:
                    raise RuntimeError("Получена незамкнутая орбита вместо спутниковой.")
                if stable_orbit(s["ap"], s["pe"], s["e"], CUTOFF_MARGIN):
                    vessel.control.throttle = 0
                    write_log(writer, s, start, "cutoff", pitch, 0)
                    print("Целевые высоты с запасом достигнуты. Двигатели выключены.")
                    break
                pitch = second_stage_pitch(s["h"], s["v_r"])
                throttle = second_stage_throttle(s["ap"], s["pe"])
                ap.target_pitch_and_heading(pitch, HEADING)
                vessel.control.throttle = throttle
                write_log(writer, s, start, "II", pitch, throttle)
                time.sleep(DT)

            # III. Проверяем орбиту без тяги, затем отделяем спутник.
            time.sleep(0.5)
            s = read_state(streams)
            if not stable_orbit(s["ap"], s["pe"], s["e"]):
                raise RuntimeError("После выключения тяги орбита вне цели.")
            write_log(writer, s, start, "before_release", pitch, 0)
            ap.engaged = False

            remove_streams(streams)
            streams = {}
            vessel = activate_stage(sc, vessel, 2, "Носовой конус отделён.")
            streams = make_streams(conn, vessel, body)
            s = read_state(streams)
            write_log(writer, s, start, "cone_separated", pitch, 0)
            if not stable_orbit(s["ap"], s["pe"], s["e"]):
                raise RuntimeError("После сброса конуса орбита вне цели.")

            remove_streams(streams)
            streams = {}
            releasing = True  # тяга уже снята, автопилот отключён
            vessel = activate_stage(sc, vessel, 1, "Спутник отделён.")
            streams = make_streams(conn, vessel, body)
            vessel.control.throttle = 0
            vessel.control.antennas = True
            time.sleep(0.5)
            s = read_state(streams)
            write_log(writer, s, start, "satellite", math.nan, 0)
            file.flush()
            if s["mass"] > 500:
                raise RuntimeError("Масса слишком велика для отделённого спутника.")
            if not stable_orbit(s["ap"], s["pe"], s["e"]):
                raise RuntimeError("После отделения орбита спутника вне цели.")

            print(f"Миссия выполнена: апоцентр {s['ap']/1000:.2f} км, "
                  f"перицентр {s['pe']/1000:.2f} км.")
            print(f"Масса спутника: {s['mass']:.2f} кг. Лог: {file.name}")
    finally:
        if launched and not releasing:
            # При исключении тоже прекращаем разгон.
            try:
                sc.active_vessel.control.throttle = 0
                sc.active_vessel.auto_pilot.engaged = False
            except Exception:
                pass
        try:
            remove_streams(streams)
        finally:
            conn.close()
