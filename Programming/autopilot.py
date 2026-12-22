import krpc
import time

conn = krpc.connect(name="VARKT")

'''Получение доступа к важным объектам и функциям(корабль, автопилот, управление)'''
vessel = conn.space_center.active_vessel
ap = vessel.auto_pilot
control = vessel.control

'''поток высоты, перегея, апогея, скорость отн земли в 3 осях'''
height = conn.add_stream(getattr, vessel.flight(), "mean_altitude")
apogee = conn.add_stream(getattr, vessel.orbit, "apoapsis_altitude")
overheating = conn.add_stream(getattr, vessel.orbit, "periapsis_altitude")
speed = conn.add_stream(
    getattr, vessel.flight(vessel.orbit.body.reference_frame), "velocity"
)

'''поиск топливного бака по названию и получения топлива в нем'''
engine_part = None
for part in vessel.parts.all:
    if "Топливный бак FL-C1000" in part.title:
        engine_part = part
        break

fuel_resource = engine_part.resources.with_resource("LiquidFuel")[0]
current_fuel = fuel_resource.amount

'''активация двигателей'''
control.throttle = 1
control.sas = True
print("Запуск двигателей прошел успешно")
control.activate_next_stage()

angle_changed = False
f = False

''''''
while True:
    current_altitude = height()
    surface_velocity = speed()
    surface_speed = (
            surface_velocity[0] ** 2 + surface_velocity[1] ** 2 + surface_velocity[2] ** 2
    )
    surface_speed = surface_speed ** 0.5

    '''смена угла для выхода на орбиту'''
    if not angle_changed and current_altitude >= 30000:
        vessel.control.pitch = -1
        time.sleep(4.2)
        vessel.control.pitch = 0
        angle_changed = True

    '''уменьшение тяги(чтобы ракета не сгорела в атмосфере)'''
    if 500 <= surface_speed <= 550 and not f:
        control.throttle = 0.55
        f = 1

    elif current_altitude >= 60500:
        break

    time.sleep(0.1)

'''меняем угол чтобы увеличить траекторию'''
control.activate_next_stage()
control.sas = True
vessel.control.pitch = -1
time.sleep(4.4)
vessel.control.pitch = 0

'''увеличиваем тракеторию до нужного апогея и перигея'''
while True:
    apoapsis_value = apogee()
    periapsis_value = overheating()
    time.sleep(0.1)
    if (apoapsis_value >= 900000) and (periapsis_value >= 100000):
        vessel.control.pitch = 0
        control.throttle = 0
        break

control.activate_next_stage()
control.activate_next_stage()
control.antennas = True
print("Спутник успешно вышел на орбиту!")