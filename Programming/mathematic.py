import numpy as np
import matplotlib.pyplot as plt

'''загрузка логов'''
def load_log(filename):
    data = np.loadtxt(filename)
    if data.ndim == 1:
        time = np.arange(len(data)) * 0.02
        return time, data
    else:
        return data[:, 0], data[:, 1]

'''преобразование логов в переменные'''
t_log, mass_log = load_log('mass_data.txt')
t_log, alt_log = load_log('altitude_data.txt')
t_log, v_ox_log = load_log('speed_ox_data.txt')
t_log, v_oy_log = load_log('speed_oy_data.txt')

v_log = np.sqrt(v_ox_log**2 + v_oy_log**2)

'''константы'''
R = 600_000                     # м
mu = 3.5316e12                  # м³/с²
g0 = 9.81                       # м/с²
rho0 = 1.223                    # кг/м³
H = 5000                        # м

A = 3.14                        # м²
Cd = 0.5

m0 = 51800        # начальная масса
m_after_sep1 = 12100  # масса сразу после t=92.58 с
m_payload = 166     # масса спутника

mdot1_full = 450         # кг/с (при 100% тяги)

t_throttle_change = 36.2    # с — момент снижения тяги
t_sep1 = 92.60              # с — отделение первой ступени
t_sep2 = 202.42             # с — отделение спутника

Isp_sea = 250
Isp_vac = 300

'''вычисление удлеьного импульса'''
def isp(h):
    return Isp_sea + (Isp_vac - Isp_sea) * (1 - np.exp(-h / H))

'''вычисление давления'''
def rho(h):
    if h >= 70_000:
        return 0.0
    else:
        return rho0 * np.exp(-h / H)

'''вычисление силы сопротивления'''
def drag(rho, v, Cd, A):
    return 0.5 * rho * v**2 * Cd * A

'''изминение угла альфа'''
def pitch_angle(h):
    if h < 30_000:
        return np.radians(90.0)
    elif h < 70_000:
        return np.radians(45.0)
    else:
        return np.radians(-20.0)

'''берем дельту по эйлеру 0.01'''
dt = 0.01
t_max = 222

x, y = 0.0, R
vx, vy = 0.0, 0.0
t = 0.0

time_sim = []
alt_sim = []
v_sim = []
mass_sim = []

while t <= t_max:
    '''вычисление гипотинузы высоты и скорости'''
    r = np.sqrt(x**2 + y**2)
    h = r - R
    v = np.sqrt(vx**2 + vy**2)

    '''вычисление расхода топлива и массы корабля'''
    if t < t_throttle_change:
        mdot = mdot1_full
        mass = m0 - mdot1_full * t
    elif t < t_sep1:
        mdot = mdot1_full * 0.55
        mass_at_change = m0 - mdot1_full * t_throttle_change
        mass = mass_at_change - mdot * (t - t_throttle_change)
    elif t < t_sep2:
        mdot = 60.0
        mass = m_after_sep1 - mdot * (t - t_sep1)
    else:
        mdot = 0.0
        mass = m_payload

    '''угол между силой тяги и осью икс'''
    alpha = pitch_angle(h)

    '''вычисление силы сопротивления и силы тяги'''
    F_thrust = isp(h) * g0 * mdot
    F_drag_val = drag(rho(h), v, Cd, A)

    '''прокиции сил сопротивления и силы тяги по осяс икс и игрик'''
    F_net_x = (F_thrust - F_drag_val) * np.cos(alpha)
    F_net_y = (F_thrust - F_drag_val) * np.sin(alpha)

    '''сила гравитации'''
    F_grav_x = -mu * x / r**3
    F_grav_y = -mu * y / r**3

    '''ускорение по осям иск и игрик'''
    ax = F_net_x / mass + F_grav_x
    ay = F_net_y / mass + F_grav_y

    '''вычичлсяем скорость, координаты и время по эйлеру'''
    vx += ax * dt
    vy += ay * dt
    x += vx * dt
    y += vy * dt
    t += dt

    '''сохрание данных для графиков'''
    time_sim.append(t)
    alt_sim.append(y - R)
    v_sim.append(np.sqrt(vx**2 + vy**2))
    mass_sim.append(mass)

time_sim = np.array(time_sim)
alt_sim = np.array(alt_sim)
v_sim = np.array(v_sim)
mass_sim = np.array(mass_sim)

'''построение графиков'''
plt.figure(figsize=(15, 5))

'''высота'''
plt.subplot(1, 3, 1)
plt.plot(t_log, alt_log / 1000, 'b-', label='Логи', linewidth=1)
plt.plot(time_sim, alt_sim / 1000, 'r--', label='Модель', linewidth=1)
plt.xlabel('Время, с')
plt.ylabel('Высота, км')
plt.title('Высота')
plt.grid(True, linestyle='--', alpha=0.7)
plt.legend()

'''скорость'''
plt.subplot(1, 3, 2)
plt.plot(t_log, v_log / 1000, 'b-', label='Логи', linewidth=1)
plt.plot(time_sim, v_sim / 1000, 'r--', label='Модель', linewidth=1)
plt.xlabel('Время, с')
plt.ylabel('Скорость, км/с')
plt.title('Полная скорость')
plt.grid(True, linestyle='--', alpha=0.7)
plt.legend()

'''масса'''
plt.subplot(1, 3, 3)
plt.plot(t_log, mass_log, 'b-', label='Логи', linewidth=1)
plt.plot(time_sim, mass_sim, 'r--', label='Модель', linewidth=1)
plt.xlabel('Время, с')
plt.ylabel('Масса, кг')
plt.title('Масса')
plt.grid(True, linestyle='--', alpha=0.7)
plt.legend()

plt.tight_layout()
plt.savefig('comparison_final.png', dpi=150, bbox_inches='tight')
plt.show()
