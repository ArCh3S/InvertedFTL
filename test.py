# === ИМПОРТЫ ===
import os
import pygame
import numpy as np
import matplotlib.pyplot as plt

pygame.init()     # ЗАПУСК PYGAME

# === ДАНО: ФИЗИКА КОНСТРУКЦИИ (ФИКСИРОВАННАЯ ПАЛКА + ПОДВИЖНЫЙ ГРУЗ) ===
g = 9.81                    # ускорение свободного падения, м/с^2
rho_lin = 0.104976          # линейная плотность штанги, кг/м (настраивается слайдером под реальную печать)
L_rod = 0.60                # ФИКСИРОВАННАЯ полная длина палки, м
m = 0.05                    # масса подвижного груза (4 подшипника), кг
L = 0.40                    # текущее положение груза на палке (от оси), м
b = 0.003                   # коэффициент вязкого трения в оси, Н*м*с/рад

# === ПАСПОРТ И ФИЗИКА МОТОРА JGB37-520 (12V, редуктор 1:17) ===
U_nom = 12.0                # паспортное номинальное напряжение мотора, В
U_lim = 9.5                 # реально доступное напряжение на драйвере (< 12 В), В
U_ard_min = 4.5             # минимальное напряжение страгивания при раскачке, В
R_a = 5.0                   # активное сопротивление обмотки якоря, Ом
L_a = 0.004                 # индуктивность обмотки якоря, Гн (RL-динамика тока)
I_0 = 0.12                  # ток холостого хода (внутреннее трение мотора и редуктора), А
I_max = 3.0                 # ограничение тока драйвера/источника питания, А
N_gear = 17.0               # передаточное число редуктора (1:17)
eta_gear = 0.80             # КПД редуктора
K_e = 0.021                 # постоянная противо-ЭДС ротора, В/(рад/с)
K_t = 0.021                 # постоянная момента ротора, Н*м/А
J_rot = 2.0e-6              # собственный момент инерции ротора, кг*м^2


def calc_inertia_and_grav():
    """Пересчёт массы палки, суммарного момента инерции (с учётом ротора) и грав. момента."""
    m_rod_val = rho_lin * L_rod
    J_rod_val = (1.0 / 3.0) * m_rod_val * (L_rod ** 2)
    J_rot_ref = J_rot * (N_gear ** 2)           # инерция ротора, приведённая к выходному валу
    J_tot = m * (L ** 2) + J_rod_val + J_rot_ref
    M_grav = (m * L + m_rod_val * (L_rod / 2.0)) * g
    return m_rod_val, J_rod_val, J_tot, M_grav


m_rod, J_rod, J, _ = calc_inertia_and_grav()

# === ПАРАМЕТРЫ КОНТРОЛЛЕРА ARDUINO (ЕДИНЫЙ ПОРОГ ПЕРЕХОДА) ===
theta0_deg = 180.0          # начальное положение маятника, град
k1 = 85.0                   # П-коэффициент ПИД, В/рад
k2 = 14.0                   # Д-коэффициент ПИД, В/(рад/с)
k3 = 5.0                    # И-коэффициент ПИД, В/(рад*с)
switch_ang_deg = 15.0       # единый порог перехода (угол <-> эквивалентная энергия)
hyst_deg = 5.0              # гистерезис выхода из PID, чтобы не было дребезга на границе
pwm_mode = True             # True = ШИМ Arduino (8 бит, 0..255), False = Прямое напряжение

# === ПЕРЕМЕННЫЕ СОСТОЯНИЯ СИМУЛЯЦИИ ===
theta = np.radians(theta0_deg)
omega = 0.0
acc = 0.0
tau = 0.0
U_cmd = 0.0                 # напряжение, рассчитанное алгоритмом
U_applied = 0.0             # фактическое напряжение на клеммах (после ШИМ/лимита)
pwm_duty = 0                # заполнение ШИМ Arduino (-255..255)
I_curr = 0.0                # динамический ток якоря (с учётом индуктивности L_a), А
E_emf_val = 0.0             # текущая противо-ЭДС, В
E_curr_val = 0.0            # текущая механическая энергия, Дж
E_star_val = 0.0            # целевая энергия верхнего положения E*, Дж
int_err = 0.0               # интеграл ошибки ПИД
in_pid = False              # флаг гистерезиса режима контроллера
mode = "ENERGY (SWING-UP)"

# === РАЗДЕЛЕНИЕ ШАГОВ ARDUINO И ФИЗИКИ (x10) ===
dt_ard = 1.0 / 60.0         # большой шаг цикла контроллера Arduino (60 Гц, ~16.7 мс)
substeps = 10               # физика проживает x10 шагов на каждый шаг Arduino
dt_phys = dt_ard / substeps # малый шаг интегрирования физики (600 Гц, ~1.67 мс)

# === НАСТРОЙКИ ОКНА PYGAME ===
width, height = 1280, 720
screen = pygame.display.set_mode((width, height))
pygame.display.set_caption("InvertedPendFTL — JGB37-520 | Arduino vs Physics (x10) | Timeline")
font_title = pygame.font.SysFont("Consolas", 17, bold=True)
font = pygame.font.SysFont("Consolas", 14, bold=True)
font_sm = pygame.font.SysFont("Consolas", 12)
font_xs = pygame.font.SysFont("Consolas", 10)
clock = pygame.time.Clock()
running = True
paused = False

cx, cy = 540, 360           # центр оси вращения маятника (отцентрирован по вертикали)
scale = 360                 # масштаб: 0.60 м = 216 пикселей

folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), "plots")
os.makedirs(folder, exist_ok=True)

# === ЛОГИ (ВКЛЮЧАЯ ТОК, ПРОТИВО-ЭДС, ЭНЕРГИЮ И РЕЖИМ КОНТРОЛЛЕРА ДЛЯ ТАЙМЛАЙНА) ===
t_hist = []
theta_hist = []
omega_hist = []
acc_hist = []
u_hist = []
i_hist = []
tau_hist = []
emf_hist = []
e_curr_hist = []
e_star_hist = []
mode_hist = []              # 0 = ENERGY (SWING-UP), 1 = PID / P-REG
t_curr = 0.0

# === СОСТОЯНИЕ СЛАЙДЕРА ВРЕМЕНИ (ТАЙМЛАЙНА) ===
view_idx = -1               # индекс просматриваемого кадра (-1 = последний/живой)
drag_time = False
time_trk = pygame.Rect(825, 684, 420, 10)
time_hnd = pygame.Rect(825, 676, 14, 26)


# === СЛАЙДЕРЫ УПРАВЛЕНИЯ (10 ШТУК НА ЛЕВОЙ ПАНЕЛИ) ===
sliders = [
    {"key": "L",      "name": "Позиция груза L, м",     "min": 0.10, "max": 0.60,  "val": L,              "fmt": "{:.2f}"},
    {"key": "m",      "name": "Масса груза m, кг",      "min": 0.02, "max": 0.20,  "val": m,              "fmt": "{:.3f}"},
    {"key": "rho",    "name": "Плотность палки, кг/м",  "min": 0.05, "max": 0.30,  "val": rho_lin,        "fmt": "{:.4f}"},
    {"key": "b",      "name": "Трение оси b",           "min": 0.00, "max": 0.03,  "val": b,              "fmt": "{:.4f}"},
    {"key": "theta0", "name": "Нач. угол theta0, град", "min": -180, "max": 180.0, "val": theta0_deg,     "fmt": "{:.1f}"},
    {"key": "k1",     "name": "ПИД: П-коэфф k1",        "min": 10.0, "max": 160.0, "val": k1,             "fmt": "{:.1f}"},
    {"key": "k2",     "name": "ПИД: Д-коэфф k2",        "min": 0.0,  "max": 35.0,  "val": k2,             "fmt": "{:.1f}"},
    {"key": "k3",     "name": "ПИД: И-коэфф k3",        "min": 0.0,  "max": 30.0,  "val": k3,             "fmt": "{:.1f}"},
    {"key": "sw_ang", "name": "Порог перехода PID, гр", "min": 5.0,  "max": 40.0,  "val": switch_ang_deg, "fmt": "{:.1f}"},
    {"key": "U_lim",  "name": "Лимит питания U_max, В", "min": 4.5,  "max": 12.0,  "val": U_lim,          "fmt": "{:.2f}"},
]

for idx, s in enumerate(sliders):
    y_pos = 165 + idx * 45
    s["trk"] = pygame.Rect(20, y_pos, 225, 8)
    s["hnd"] = pygame.Rect(20, y_pos - 7, 12, 22)


def sync_slider_pos(s):
    ratio = (s["val"] - s["min"]) / (s["max"] - s["min"])
    ratio = float(np.clip(ratio, 0.0, 1.0))
    s["hnd"].x = s["trk"].x + int(ratio * (s["trk"].w - s["hnd"].w))


def update_slider_val(s, mouse_x):
    nx = max(s["trk"].x, min(mouse_x - s["hnd"].w // 2, s["trk"].x + s["trk"].w - s["hnd"].w))
    s["hnd"].x = nx
    ratio = (s["hnd"].x - s["trk"].x) / (s["trk"].w - s["hnd"].w)
    s["val"] = s["min"] + ratio * (s["max"] - s["min"])


for s in sliders:
    sync_slider_pos(s)

btn_restart = pygame.Rect(20, 622, 105, 36)
btn_pwm = pygame.Rect(135, 622, 130, 36)
drag_slider = None


def fmt_tick(val):
    """Форматирование чисел на оси Y графиков."""
    if val >= 10:
        return f"{val:.0f}"
    if val >= 1:
        return f"{val:.1f}"
    return f"{val:.2f}"


# === ПОЛНАЯ ЭЛЕКТРОМЕХАНИЧЕСКАЯ МОДЕЛЬ МОТОРА JGB37-520 (RL-ЦЕПЬ + ТРЕНИЕ ХХ) ===
def motor_dynamics(U_in, omega_out, I_prev, dt):
    omega_m = omega_out * N_gear
    E_emf = K_e * omega_m

    I_ss = (U_in - E_emf) / R_a
    decay = np.exp(-(R_a / L_a) * dt)
    I_arm = I_ss + (I_prev - I_ss) * decay
    I_arm = float(np.clip(I_arm, -I_max, I_max))

    M_em = K_t * I_arm
    M_c_motor = K_t * I_0 * np.tanh(omega_m / 5.0)
    M_rotor = M_em - M_c_motor
    M_out = M_rotor * N_gear * eta_gear
    return M_out, I_arm, E_emf


# === ОТДЕЛЬНАЯ СИМУЛЯЦИЯ РОБОТА (ARDUINO: БОЛЬШОЙ ШАГ dt_ard) ===
def arduino_step(theta_sens, omega_sens):
    global int_err, mode, in_pid, E_curr_val, E_star_val, U_cmd, U_applied, pwm_duty

    _, _, J_curr, M_grav_max = calc_inertia_and_grav()

    theta_norm = (theta_sens + np.pi) % (2.0 * np.pi) - np.pi
    E_kin = 0.5 * J_curr * (omega_sens ** 2)
    E_pot_inv = M_grav_max * (1.0 - np.cos(theta_norm))
    E_star_val = 2.0 * M_grav_max
    E_curr_val = E_kin + (E_star_val - E_pot_inv)

    sw_rad = np.radians(switch_ang_deg)
    hyst_rad = np.radians(hyst_deg)

    if not in_pid:
        if abs(theta_norm) <= sw_rad:
            in_pid = True
    else:
        if abs(theta_norm) > sw_rad + hyst_rad:
            in_pid = False

    if in_pid:
        mode = "PID (ANGLE)" if (k2 > 0.01 or k3 > 0.01) else "P-REG (ANGLE)"
        deadzone = 0.010
        if abs(theta_norm) < deadzone and abs(omega_sens) < 0.15:
            e = 0.0
            U_raw = 0.0
        else:
            e = theta_norm - np.sign(theta_norm) * deadzone if abs(theta_norm) >= deadzone else theta_norm
            int_err = float(np.clip(int_err + e * dt_ard, -0.4, 0.4))
            U_raw = -k1 * e - k2 * omega_sens - k3 * int_err
    else:
        mode = "ENERGY (SWING-UP)"
        int_err = 0.0
        if abs(omega_sens) < 1e-3 and abs(abs(theta_norm) - np.pi) < 0.08:
            U_raw = U_ard_min
        else:
            E_err_norm = (E_curr_val - E_star_val) / max(E_star_val, 1e-5)
            direction = np.sign(omega_sens) if abs(omega_sens) > 1e-4 else -np.sign(theta_norm)
            E_emf_comp = K_e * (omega_sens * N_gear)
            U_fric_comp = (b * omega_sens) / (K_t * N_gear * eta_gear) * R_a

            if E_err_norm < 0.0:
                U_drive = max(-E_err_norm * U_lim, U_ard_min) * direction
                U_raw = U_drive + E_emf_comp + U_fric_comp
            else:
                U_raw = -E_err_norm * U_lim * direction

    U_cmd = float(np.clip(U_raw, -U_lim, U_lim))

    if pwm_mode:
        pwm_val = int(round(abs(U_cmd) / max(U_lim, 0.1) * 255))
        pwm_val = min(255, max(0, pwm_val))
        if 0 < pwm_val < 30 and not in_pid:
            pwm_val = 30
        pwm_duty = int(np.sign(U_cmd)) * pwm_val
        U_applied = (pwm_duty / 255.0) * U_lim
    else:
        pwm_duty = int(round((U_cmd / max(U_lim, 0.1)) * 255))
        U_applied = U_cmd


# === ОТДЕЛЬНАЯ СИМУЛЯЦИЯ ФИЗИКИ (МАЛЫЙ ШАГ dt_phys = dt_ard / 10) ===
def physics_step(U_const):
    global theta, omega, acc, tau, I_curr, E_emf_val, m_rod, J_rod, J

    m_rod, J_rod, J, M_grav_max = calc_inertia_and_grav()

    theta_half = theta + 0.5 * omega * dt_phys
    theta_norm = (theta_half + np.pi) % (2.0 * np.pi) - np.pi

    tau, I_curr, E_emf_val = motor_dynamics(U_const, omega, I_curr, dt_phys)
    acc = (M_grav_max * np.sin(theta_norm) - b * omega + tau) / J

    omega = omega + acc * dt_phys
    theta = theta_half + 0.5 * omega * dt_phys
    theta = (theta + np.pi) % (2.0 * np.pi) - np.pi


# === СОХРАНЕНИЕ ГРАФИКОВ С ПОДСВЕТКОЙ РЕЖИМА КОНТРОЛЛЕРА И ТОКОМ ===
def save_plots():
    if len(t_hist) < 2:
        return
    t_arr = np.array(t_hist)
    mode_arr = np.array(mode_hist)

    plt.figure(figsize=(11, 15))
    plots_cfg = [
        (theta_hist, "theta, deg", "blue"),
        (omega_hist, "omega, rad/s", "red"),
        (acc_hist,   "acc, rad/s^2", "green"),
        (u_hist,     "U_applied, V", "darkorange"),
        (i_hist,     "I_armature, A", "teal"),
        (tau_hist,   "tau (Moment), N*m", "purple"),
    ]
    for idx, (data, label, col) in enumerate(plots_cfg, 1):
        ax = plt.subplot(6, 1, idx)
        ax.plot(t_arr, data, label=label, color=col, linewidth=1.4)
        ax.axhline(0, color="black", linestyle="--", alpha=0.45)

        ymin, ymax = ax.get_ylim()
        ax.fill_between(t_arr, ymin, ymax, where=(mode_arr == 0), color="orange", alpha=0.10, label="ENERGY" if idx == 1 else None)
        ax.fill_between(t_arr, ymin, ymax, where=(mode_arr == 1), color="green", alpha=0.12, label="PID / P-REG" if idx == 1 else None)
        ax.set_ylim(ymin, ymax)

        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", fontsize=8)
    plt.xlabel("time, s")
    plt.tight_layout()
    plt.savefig(os.path.join(folder, "latest_plot.png"))
    plt.close()


def reset_sim():
    global theta, omega, acc, tau, U_cmd, U_applied, I_curr, E_emf_val
    global int_err, in_pid, mode, t_curr, view_idx
    theta = np.radians(theta0_deg)
    omega = 0.0
    acc = 0.0
    tau = 0.0
    U_cmd = 0.0
    U_applied = 0.0
    I_curr = 0.0
    E_emf_val = 0.0
    int_err = 0.0
    in_pid = False
    mode = "ENERGY (SWING-UP)"
    t_curr = 0.0
    view_idx = -1
    for lst in (t_hist, theta_hist, omega_hist, acc_hist, u_hist, i_hist,
                tau_hist, emf_hist, e_curr_hist, e_star_hist, mode_hist):
        lst.clear()


def update_time_slider(mouse_x):
    global view_idx, paused
    if len(t_hist) < 2:
        return
    paused = True
    nx = max(time_trk.x, min(mouse_x - time_hnd.w // 2, time_trk.x + time_trk.w - time_hnd.w))
    time_hnd.x = nx
    ratio = (time_hnd.x - time_trk.x) / max(time_trk.w - time_hnd.w, 1)
    view_idx = int(round(ratio * (len(t_hist) - 1)))
    view_idx = max(0, min(view_idx, len(t_hist) - 1))


# === ОСНОВНОЙ ЦИКЛ ===
while running:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False
        elif event.type == pygame.KEYDOWN:
            if event.key == pygame.K_ESCAPE:
                running = False
            elif event.key == pygame.K_SPACE:
                paused = not paused
                if not paused:
                    view_idx = -1
        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            mx, my = event.pos
            if time_hnd.inflate(10, 10).collidepoint(mx, my) or time_trk.inflate(4, 16).collidepoint(mx, my):
                drag_time = True
                update_time_slider(mx)
            else:
                for s in sliders:
                    if s["hnd"].inflate(10, 10).collidepoint(mx, my) or s["trk"].inflate(4, 14).collidepoint(mx, my):
                        drag_slider = s
                        update_slider_val(s, mx)
                        break
            if btn_restart.collidepoint(mx, my):
                reset_sim()
            elif btn_pwm.collidepoint(mx, my):
                pwm_mode = not pwm_mode
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            drag_slider = None
            drag_time = False
        elif event.type == pygame.MOUSEMOTION:
            if drag_slider is not None:
                update_slider_val(drag_slider, event.pos[0])
            elif drag_time:
                update_time_slider(event.pos[0])

    # Применяем значения со слайдеров
    L = sliders[0]["val"]
    m = sliders[1]["val"]
    rho_lin = sliders[2]["val"]
    b = sliders[3]["val"]
    new_theta0 = sliders[4]["val"]
    if drag_slider and drag_slider["key"] == "theta0":
        theta0_deg = new_theta0
        theta = np.radians(theta0_deg)
        omega = 0.0
    else:
        theta0_deg = new_theta0
    k1 = sliders[5]["val"]
    k2 = sliders[6]["val"]
    k3 = sliders[7]["val"]
    switch_ang_deg = sliders[8]["val"]
    U_lim = sliders[9]["val"]

    m_rod, J_rod, J, _ = calc_inertia_and_grav()

    if not paused:
        # 1. Один шаг контроллера Arduino (60 Гц)
        arduino_step(theta, omega)

        # 2. Десять шагов непрерывной физики (600 Гц) при зафиксированном выходе Arduino
        for _ in range(substeps):
            physics_step(U_applied)

        # Логирование
        t_hist.append(t_curr)
        theta_hist.append(np.degrees(theta))
        omega_hist.append(omega)
        acc_hist.append(acc)
        u_hist.append(U_applied)
        i_hist.append(I_curr)
        tau_hist.append(tau)
        emf_hist.append(E_emf_val)
        e_curr_hist.append(E_curr_val)
        e_star_hist.append(E_star_val)
        mode_hist.append(1 if in_pid else 0)
        t_curr += dt_ard
        view_idx = len(t_hist) - 1

    # Данные для отображения (живой кадр или выбранный на слайдере времени)
    if len(t_hist) > 0:
        idx_disp = len(t_hist) - 1 if (view_idx < 0 or view_idx >= len(t_hist)) else view_idx
        disp_t = t_hist[idx_disp]
        disp_theta = np.radians(theta_hist[idx_disp])
        disp_omega = omega_hist[idx_disp]
        disp_acc = acc_hist[idx_disp]
        disp_u = u_hist[idx_disp]
        disp_i = i_hist[idx_disp]
        disp_tau = tau_hist[idx_disp]
        disp_emf = emf_hist[idx_disp]
        disp_e = e_curr_hist[idx_disp]
        disp_estar = e_star_hist[idx_disp]
        disp_is_pid = (mode_hist[idx_disp] == 1)
        disp_mode = ("PID (ANGLE)" if (k2 > 0.01 or k3 > 0.01) else "P-REG (ANGLE)") if disp_is_pid else "ENERGY (SWING-UP)"
    else:
        idx_disp = 0
        disp_t = 0.0
        disp_theta = theta
        disp_omega = omega
        disp_acc = acc
        disp_u = U_applied
        disp_i = I_curr
        disp_tau = tau
        disp_emf = E_emf_val
        disp_e = E_curr_val
        disp_estar = E_star_val
        disp_is_pid = in_pid
        disp_mode = mode

    # Синхронизация позиции ручки таймлайна
    if not drag_time:
        if len(t_hist) > 1:
            ratio_t = idx_disp / (len(t_hist) - 1)
            time_hnd.x = time_trk.x + int(ratio_t * (time_trk.w - time_hnd.w))
        else:
            time_hnd.x = time_trk.x

    e_equiv_ratio = 0.5 * (1.0 + np.cos(np.radians(switch_ang_deg)))

    # ================= ОТРИСОВКА ИНТЕРФЕЙСА =================
    screen.fill((248, 250, 252))

    # --- 1. ЛЕВАЯ ПАНЕЛЬ: ТЕЛЕМЕТРИЯ И СЛАЙДЕРЫ ---
    pygame.draw.rect(screen, (236, 240, 246), (10, 10, 265, 700), border_radius=8)
    pygame.draw.rect(screen, (190, 200, 215), (10, 10, 265, 700), 2, border_radius=8)

    screen.blit(font_title.render("ТЕЛЕМЕТРИЯ И ПУЛЬТ", True, (25, 45, 75)), (20, 16))
    screen.blit(font.render(f"Theta: {np.degrees(disp_theta):+6.1f} deg", True, (20, 20, 20)), (20, 40))
    screen.blit(font.render(f"U_out: {disp_u:+6.2f} V (lim {U_lim:.1f}V)", True, (190, 80, 10)), (20, 60))
    screen.blit(font.render(f"Tau:   {disp_tau:+6.3f} N*m | I:{disp_i:+.2f}A", True, (130, 40, 150)), (20, 80))
    screen.blit(font.render(f"E/E*:  {disp_e:.3f} / {disp_estar:.3f} J", True, (20, 90, 170)), (20, 100))
    screen.blit(font_sm.render(f"Экв. порог E_sw/E* = {e_equiv_ratio:.3f} ({switch_ang_deg:.1f}°)", True, (65, 80, 100)), (20, 122))

    for s in sliders:
        lbl_str = f"{s['name']}: {s['fmt'].format(s['val'])}"
        screen.blit(font_sm.render(lbl_str, True, (30, 40, 55)), (20, s["trk"].y - 18))
        pygame.draw.rect(screen, (195, 205, 218), s["trk"], border_radius=4)
        pygame.draw.rect(screen, (45, 95, 175), s["hnd"], border_radius=3)

    pygame.draw.rect(screen, (55, 70, 90), btn_restart, border_radius=6)
    screen.blit(font.render("RESTART", True, (255, 255, 255)), (btn_restart.x + 20, btn_restart.y + 10))

    pwm_col = (35, 130, 85) if pwm_mode else (140, 75, 40)
    pygame.draw.rect(screen, pwm_col, btn_pwm, border_radius=6)
    pwm_txt = "MODE: PWM 8b" if pwm_mode else "MODE: DIRECT"
    screen.blit(font.render(pwm_txt, True, (255, 255, 255)), (btn_pwm.x + 12, btn_pwm.y + 10))

    if paused:
        screen.blit(font_title.render("ПАУЗА (ПРОБЕЛ)", True, (210, 40, 40)), (55, 675))
    else:
        screen.blit(font_sm.render("Arduino: 60Hz | Физика: 600Hz (x10)", True, (70, 85, 105)), (22, 678))

    # --- 2. ЦЕНТР: СТАТУС КОНТРОЛЛЕРА И АНИМАЦИЯ МАЯТНИКА ---
    info_rod = f"Штанга: L={L_rod:.2f}м ({m_rod*1000:.1f}г, rho={rho_lin:.3f}) | Груз: {L:.2f}м ({m*1000:.0f}г) | J={J:.5f}"
    screen.blit(font_sm.render(info_rod, True, (45, 55, 70)), (292, 12))

    badge_rect = pygame.Rect(340, 32, 400, 28)
    badge_bg = (215, 245, 222) if disp_is_pid else (255, 236, 212)
    badge_fg = (15, 115, 40) if disp_is_pid else (195, 90, 10)
    pygame.draw.rect(screen, badge_bg, badge_rect, border_radius=6)
    pygame.draw.rect(screen, badge_fg, badge_rect, 2, border_radius=6)
    badge_txt = f"КОНТРОЛЛЕР: {disp_mode}"
    screen.blit(font.render(badge_txt, True, badge_fg), (badge_rect.x + 18, badge_rect.y + 6))

    # Сектор захвата ПИД (+/- switch_ang_deg)
    sw_rad = np.radians(switch_ang_deg)
    rod_px = int(scale * L_rod)
    for sign in (-1, 1):
        gx = cx - int((rod_px + 18) * np.sin(sign * sw_rad))
        gy = cy - int((rod_px + 18) * np.cos(sign * sw_rad))
        pygame.draw.line(screen, (150, 215, 165), (cx, cy), (gx, gy), 2)

    # Окружности траекторий
    pygame.draw.circle(screen, (225, 230, 238), (cx, cy), rod_px, 1)
    mass_px = int(scale * L)
    pygame.draw.circle(screen, (210, 225, 245), (cx, cy), mass_px, 1)

    # Координаты конца фиксированной палки и подвижного груза
    x_rod_end = cx - round(rod_px * np.sin(disp_theta))
    y_rod_end = cy - round(rod_px * np.cos(disp_theta))
    x_mass = cx - round(mass_px * np.sin(disp_theta))
    y_mass = cy - round(mass_px * np.cos(disp_theta))

    # Отрисовка фиксированной штанги
    pygame.draw.line(screen, (110, 120, 135), (cx, cy), (x_rod_end, y_rod_end), 6)
    pygame.draw.circle(screen, (90, 100, 115), (x_rod_end, y_rod_end), 5)

    # Отрисовка подвижного груза
    mass_radius = int(11 + (m - 0.02) / 0.18 * 10)
    pygame.draw.circle(screen, (35, 95, 185), (x_mass, y_mass), mass_radius)
    pygame.draw.circle(screen, (220, 235, 255), (x_mass, y_mass), mass_radius - 5)
    pygame.draw.circle(screen, (25, 55, 110), (x_mass, y_mass), mass_radius, 2)

    # Ось мотор-редуктора
    pygame.draw.circle(screen, (40, 50, 60), (cx, cy), 11)
    pygame.draw.circle(screen, (190, 200, 210), (cx, cy), 4)

    # --- 3. ПРАВАЯ ПАНЕЛЬ: 5 ГРАФИКОВ С ЦИФРАМИ НА ОСЯХ + ПОДСВЕТКА РЕЖИМА ---
    graph_rect = pygame.Rect(810, 15, 450, 620)
    pygame.draw.rect(screen, (240, 242, 246), graph_rect)

    plot_x = 856       # левая граница области кривых (слева место под цифры оси Y)
    plot_w = 398       # ширина области кривых
    plot_y_end = 612   # нижняя граница области кривых (снизу место под цифры времени X)
    amp = 40           # полувысота каждого графика в пикселях
    centers_y = [80, 200, 320, 440, 560]

    if len(t_hist) > 1:
        window = max(t_hist[-1] - t_hist[0], 1.0)
        step_idx = max(1, len(t_hist) // plot_w)

        # Область отрисовки самих кривых и фона режимов
        plot_clip = pygame.Rect(plot_x, 15, plot_w, plot_y_end - 15)
        screen.set_clip(plot_clip)

        prev_x = plot_x
        for i in range(0, len(t_hist), step_idx):
            xg = plot_x + int((t_hist[i] - t_hist[0]) / window * plot_w)
            w_seg = max(1, xg - prev_x + 1)
            bg_seg = (224, 245, 228) if mode_hist[i] == 1 else (252, 238, 222)
            pygame.draw.rect(screen, bg_seg, (prev_x, 15, w_seg, plot_y_end - 15))
            prev_x = xg

        # Вертикальная сетка по времени (5 делений)
        for k in range(5):
            xt = plot_x + int(k / 4.0 * plot_w)
            pygame.draw.line(screen, (205, 210, 218), (xt, 15), (xt, plot_y_end), 1)

        max_t = max(max(abs(x) for x in theta_hist), 1.0)
        max_o = max(max(abs(x) for x in omega_hist), 1.0)
        max_a = max(max(abs(x) for x in acc_hist), 1.0)
        max_u = max(max(abs(x) for x in u_hist), 1.0)
        max_i = max(max(abs(x) for x in i_hist), 0.5)
        max_tau = max(max(abs(x) for x in tau_hist), 0.05)

        scale_t = next((s for s in [5, 15, 45, 90, 180, 360] if s >= max_t), 360)
        scale_o = next((s for s in [2, 5, 10, 20, 50] if s >= max_o), 50)
        scale_a = next((s for s in [10, 25, 50, 100, 250, 500] if s >= max_a), 500)
        scale_u = next((s for s in [5, 8, 10, 12] if s >= max_u), 12)
        scale_i = next((s for s in [0.5, 1.0, 2.0, 3.0] if s >= max_i), 3.0)
        scale_tau = next((s for s in [0.1, 0.25, 0.5, 1.0, 2.0] if s >= max_tau), 2.0)

        # Горизонтальные линии сетки (+max, 0, -max) для каждого графика
        for cy_line in centers_y:
            pygame.draw.line(screen, (205, 210, 218), (plot_x, cy_line - amp), (plot_x + plot_w, cy_line - amp), 1)
            pygame.draw.line(screen, (150, 158, 170), (plot_x, cy_line), (plot_x + plot_w, cy_line), 1)
            pygame.draw.line(screen, (205, 210, 218), (plot_x, cy_line + amp), (plot_x + plot_w, cy_line + amp), 1)

        pts_t, pts_o, pts_a, pts_u, pts_i, pts_tau = [], [], [], [], [], []
        for i in range(0, len(t_hist), step_idx):
            xg = plot_x + int((t_hist[i] - t_hist[0]) / window * plot_w)
            pts_t.append((xg, centers_y[0] - int(theta_hist[i] / scale_t * amp)))
            pts_o.append((xg, centers_y[1] - int(omega_hist[i] / scale_o * amp)))
            pts_a.append((xg, centers_y[2] - int(acc_hist[i] / scale_a * amp)))
            pts_u.append((xg, centers_y[3] - int(u_hist[i] / scale_u * amp)))
            pts_i.append((xg, centers_y[3] - int(i_hist[i] / scale_i * amp)))
            pts_tau.append((xg, centers_y[4] - int(tau_hist[i] / scale_tau * amp)))

        if len(pts_t) > 1:
            pygame.draw.lines(screen, (30, 90, 200), False, pts_t, 2)
            pygame.draw.lines(screen, (200, 50, 50), False, pts_o, 2)
            pygame.draw.lines(screen, (40, 155, 60), False, pts_a, 2)
            pygame.draw.lines(screen, (215, 115, 20), False, pts_u, 2)
            pygame.draw.lines(screen, (0, 145, 155), False, pts_i, 1)
            pygame.draw.lines(screen, (150, 45, 165), False, pts_tau, 2)

        # Вертикальный курсор выбранного времени и точки на кривых
        x_cursor = plot_x + int((disp_t - t_hist[0]) / window * plot_w)
        pygame.draw.line(screen, (220, 35, 35), (x_cursor, 15), (x_cursor, plot_y_end), 2)

        cur_dots = [
            (centers_y[0] - int(np.degrees(disp_theta) / scale_t * amp), (30, 90, 200)),
            (centers_y[1] - int(disp_omega / scale_o * amp), (200, 50, 50)),
            (centers_y[2] - int(disp_acc / scale_a * amp), (40, 155, 60)),
            (centers_y[3] - int(disp_u / scale_u * amp), (215, 115, 20)),
            (centers_y[4] - int(disp_tau / scale_tau * amp), (150, 45, 165)),
        ]
        for y_dot, col_dot in cur_dots:
            pygame.draw.circle(screen, col_dot, (x_cursor, y_dot), 4)
            pygame.draw.circle(screen, (255, 255, 255), (x_cursor, y_dot), 2)

        screen.set_clip(None)

        # Ось Y: вертикальная линия и цифры (+scale, 0, -scale) для каждого из 5 графиков
        pygame.draw.line(screen, (120, 130, 145), (plot_x, 15), (plot_x, plot_y_end), 1)
        pygame.draw.line(screen, (120, 130, 145), (plot_x, plot_y_end), (plot_x + plot_w, plot_y_end), 1)

        scales_y = [scale_t, scale_o, scale_a, scale_u, scale_tau]
        for cy_line, sc in zip(centers_y, scales_y):
            txt_p = font_xs.render("+" + fmt_tick(sc), True, (60, 70, 85))
            txt_0 = font_xs.render("0", True, (60, 70, 85))
            txt_m = font_xs.render("-" + fmt_tick(sc), True, (60, 70, 85))
            screen.blit(txt_p, (plot_x - txt_p.get_width() - 4, cy_line - amp - 5))
            screen.blit(txt_0, (plot_x - txt_0.get_width() - 4, cy_line - 5))
            screen.blit(txt_m, (plot_x - txt_m.get_width() - 4, cy_line + amp - 5))

        # Ось X: числовые метки времени в секундах
        for k in range(5):
            t_mark = t_hist[0] + (k / 4.0) * window
            xt = plot_x + int(k / 4.0 * plot_w)
            pygame.draw.line(screen, (100, 110, 125), (xt, plot_y_end), (xt, plot_y_end + 4), 1)
            t_surf = font_xs.render(f"{t_mark:.1f}s", True, (40, 50, 65))
            tx = xt - t_surf.get_width() // 2
            tx = max(plot_x, min(tx, plot_x + plot_w - t_surf.get_width()))
            screen.blit(t_surf, (tx, plot_y_end + 6))

        # Заголовки графиков с текущими числовыми значениями
        labels = [
            (f"1. theta = {np.degrees(disp_theta):+6.1f} deg", (30, 90, 200), 21),
            (f"2. omega = {disp_omega:+6.2f} rad/s", (200, 50, 50), 141),
            (f"3. acc   = {disp_acc:+6.1f} rad/s^2", (40, 155, 60), 261),
            (f"4. U = {disp_u:+5.2f}V | I = {disp_i:+5.2f}A (±{scale_i}A)", (180, 95, 20), 381),
            (f"5. tau   = {disp_tau:+6.3f} N*m", (150, 45, 165), 501),
        ]
        for txt, col, y_lbl in labels:
            screen.blit(font_sm.render(txt, True, col), (plot_x + 4, y_lbl))
        screen.blit(font_xs.render("Оранж=ENERGY | Зел=PID", True, (60, 70, 85)), (1120, 21))

    pygame.draw.rect(screen, (40, 50, 60), graph_rect, 2)

    # --- 4. ПАНЕЛЬ СЛАЙДЕРА ВРЕМЕНИ (ТАЙМЛАЙН) ---
    time_box = pygame.Rect(810, 645, 450, 65)
    pygame.draw.rect(screen, (236, 240, 246), time_box, border_radius=8)
    pygame.draw.rect(screen, (170, 180, 195), time_box, 2, border_radius=8)

    t_total = t_hist[-1] if len(t_hist) > 0 else 0.0
    time_lbl = f"Слайдер времени: t = {disp_t:5.2f} / {t_total:5.2f} с  |  {disp_mode}"
    screen.blit(font_sm.render(time_lbl, True, (25, 40, 65)), (822, 653))
    pygame.draw.rect(screen, (190, 200, 215), time_trk, border_radius=4)
    pygame.draw.rect(screen, (215, 50, 50), time_hnd, border_radius=4)

    pygame.display.flip()
    clock.tick(60)

save_plots()
pygame.quit()
