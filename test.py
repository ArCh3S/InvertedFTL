# === ИМПОРТЫ ===
import os
import pygame
import numpy as np
import matplotlib.pyplot as plt

pygame.init()     # ЗАПУСК PYGAME

# === ДАНО: ФИЗИКА КОНСТРУКЦИИ (ФИКСИРОВАННАЯ ПАЛКА + ПОДВИЖНЫЙ ГРУЗ) ===
g = 9.81                    # ускорение свободного падения, м/с^2
rho_lin = 0.104976          # линейная плотность штанги, кг/м
L_rod = 0.60                # ФИКСИРОВАННАЯ полная длина палки, м
m_rod = rho_lin * L_rod     # постоянная масса самой палки (~0.063 кг)
J_rod = (1.0 / 3.0) * m_rod * (L_rod ** 2)  # постоянный момент инерции палки

m = 0.05                    # масса подвижного груза (4 подшипника), кг
L = 0.40                    # текущее положение груза на палке (от оси), м
b = 0.003                   # коэффициент вязкого трения в оси, Н*м*с/рад
J = m * (L ** 2) + J_rod    # суммарный момент инерции: груз на радиусе L + вся палка L_rod

# === ПАСПОРТ МОТОРА JGB37-520 (12V, редуктор 1:17) ===
U_nom = 12.0                # паспортное номинальное напряжение мотора, В
U_lim = 9.5                 # реально доступное напряжение на драйвере (< 12 В), В
U_ard_min = 4.5             # минимальное напряжение страгивания при раскачке, В
R_a = 5.0                   # активное сопротивление обмотки якоря, Ом
N_gear = 17.0               # передаточное число редуктора (1:17)
eta_gear = 0.80             # КПД редуктора
K_e = 0.021                 # постоянная противо-ЭДС ротора, В/(рад/с)
K_t = 0.021                 # постоянная момента ротора, Н*м/А

# === ПАРАМЕТРЫ КОНТРОЛЛЕРА ARDUINO (БЕЗ k_swing) ===
theta0_deg = 180.0          # начальное положение маятника, град
k1 = 85.0                   # П-коэффициент ПИД, В/рад
k2 = 14.0                   # Д-коэффициент ПИД, В/(рад/с)
k3 = 5.0                    # И-коэффициент ПИД, В/(рад*с)
switch_ang_deg = 15.0       # угол перехода с Energy Swing-Up на PID, град
e_ratio_tr = 0.85           # доля энергии E/E* для разрешения захвата ПИД-регулятором
pwm_mode = True             # True = ШИМ Arduino (8 бит, 0..255), False = Прямое напряжение

# === ПЕРЕМЕННЫЕ СОСТОЯНИЯ СИМУЛЯЦИИ ===
theta = np.radians(theta0_deg)
omega = 0.0
acc = 0.0
tau = 0.0
U_cmd = 0.0                 # напряжение, рассчитанное алгоритмом
U_applied = 0.0             # фактическое напряжение на клеммах (после ШИМ/лимита)
pwm_duty = 0                # заполнение ШИМ Arduino (-255..255)
I_curr = 0.0                # ток якоря, А
E_emf_val = 0.0             # текущая противо-ЭДС, В
E_curr_val = 0.0            # текущая механическая энергия, Дж
E_star_val = 0.0            # целевая энергия верхнего положения E*, Дж
int_err = 0.0               # интеграл ошибки ПИД
mode = "SWING-UP"

# === РАЗДЕЛЕНИЕ ШАГОВ ARDUINO И ФИЗИКИ (x10) ===
dt_ard = 1.0 / 60.0         # большой шаг цикла контроллера Arduino (60 Гц, ~16.7 мс)
substeps = 10               # физика проживает x10 шагов на каждый шаг Arduino
dt_phys = dt_ard / substeps # малый шаг интегрирования физики (600 Гц, ~1.67 мс)

# === НАСТРОЙКИ ОКНА PYGAME ===
width, height = 1280, 720
screen = pygame.display.set_mode((width, height))
pygame.display.set_caption("InvertedPendFTL — JGB37-520 | Arduino vs Physics (x10) | Fixed Rod")
font_title = pygame.font.SysFont("Consolas", 18, bold=True)
font = pygame.font.SysFont("Consolas", 14, bold=True)
font_sm = pygame.font.SysFont("Consolas", 12)
clock = pygame.time.Clock()
running = True
paused = False

cx, cy = 540, 255           # центр оси вращения маятника
scale = 340                 # масштаб: 0.60 м = 204 пикселя

folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), "plots")
os.makedirs(folder, exist_ok=True)

# === ЛОГИ ===
t_hist, theta_hist, omega_hist, acc_hist, u_hist, tau_hist = [], [], [], [], [], []
t_curr = 0.0


# === ПРОГРАММНАЯ ГЕНЕРАЦИЯ ИЗОБРАЖЕНИЯ МОТОРА JGB37-520 ДЛЯ КАРТОЧКИ ===
def create_motor_photo():
    surf = pygame.Surface((190, 125), pygame.SRCALPHA)
    surf.fill((245, 248, 252))
    pygame.draw.rect(surf, (180, 190, 205), (0, 0, 190, 125), 2, border_radius=6)

    # Задняя крышка и клеммы питания (красная и чёрная)
    pygame.draw.rect(surf, (45, 50, 58), (15, 34, 14, 52), border_radius=3)
    pygame.draw.rect(surf, (210, 45, 45), (7, 42, 10, 7))
    pygame.draw.rect(surf, (30, 30, 30), (7, 68, 10, 7))

    # Корпус электродвигателя постоянного тока (серебристый цилиндр)
    pygame.draw.rect(surf, (150, 160, 172), (27, 30, 62, 60))
    pygame.draw.rect(surf, (210, 218, 228), (27, 38, 62, 14))
    pygame.draw.rect(surf, (115, 125, 138), (27, 74, 62, 16))
    pygame.draw.rect(surf, (70, 80, 90), (27, 30, 62, 60), 2)

    # Цилиндрический редуктор 37 мм (золотисто-латунный / стальной корпус)
    pygame.draw.rect(surf, (125, 132, 142), (89, 25, 54, 70))
    pygame.draw.rect(surf, (175, 182, 192), (89, 34, 54, 18))
    pygame.draw.rect(surf, (95, 102, 112), (89, 76, 54, 19))
    pygame.draw.rect(surf, (55, 62, 72), (89, 25, 54, 70), 2)
    for bx in [96, 136]:
        for by in [31, 88]:
            pygame.draw.circle(surf, (60, 65, 75), (bx, by), 3)

    # Передний подшипниковый фланец и D-образный выходной вал
    pygame.draw.rect(surf, (195, 165, 85), (143, 45, 10, 30))
    pygame.draw.rect(surf, (70, 70, 70), (143, 45, 10, 30), 1)
    pygame.draw.rect(surf, (210, 215, 222), (153, 53, 28, 14))
    pygame.draw.line(surf, (120, 125, 135), (160, 56), (181, 56), 2)
    pygame.draw.rect(surf, (80, 85, 95), (153, 53, 28, 14), 2)

    # Шильдик на корпусе мотора
    lbl1 = font_sm.render("JGB37-520", True, (25, 35, 50))
    lbl2 = font_sm.render("12V 1:17", True, (180, 40, 40))
    surf.blit(lbl1, (40, 46))
    surf.blit(lbl2, (92, 54))
    caption = font_sm.render("Фото/схема JGB37-520", True, (60, 70, 85))
    surf.blit(caption, (25, 104))
    return surf


motor_img = create_motor_photo()

# === СЛАЙДЕРЫ УПРАВЛЕНИЯ (10 ШТУК НА ЛЕВОЙ ПАНЕЛИ) ===
sliders = [
    {"key": "L",      "name": "Позиция груза L, м",     "min": 0.10, "max": 0.60,  "val": L,              "fmt": "{:.2f}"},
    {"key": "m",      "name": "Масса груза m, кг",      "min": 0.02, "max": 0.20,  "val": m,              "fmt": "{:.3f}"},
    {"key": "b",      "name": "Трение оси b",           "min": 0.00, "max": 0.03,  "val": b,              "fmt": "{:.4f}"},
    {"key": "theta0", "name": "Нач. угол theta0, град", "min": -180, "max": 180.0, "val": theta0_deg,     "fmt": "{:.1f}"},
    {"key": "k1",     "name": "ПИД: П-коэфф k1",        "min": 10.0, "max": 160.0, "val": k1,             "fmt": "{:.1f}"},
    {"key": "k2",     "name": "ПИД: Д-коэфф k2",        "min": 0.0,  "max": 35.0,  "val": k2,             "fmt": "{:.1f}"},
    {"key": "k3",     "name": "ПИД: И-коэфф k3",        "min": 0.0,  "max": 30.0,  "val": k3,             "fmt": "{:.1f}"},
    {"key": "sw_ang", "name": "Угол перехода ПИД, гр",  "min": 5.0,  "max": 35.0,  "val": switch_ang_deg, "fmt": "{:.1f}"},
    {"key": "E_tr",   "name": "Порог энергии E/E*",     "min": 0.50, "max": 1.00,  "val": e_ratio_tr,     "fmt": "{:.2f}"},
    {"key": "U_lim",  "name": "Лимит питания U_max, В", "min": 4.5,  "max": 12.0,  "val": U_lim,          "fmt": "{:.2f}"},
]

for idx, s in enumerate(sliders):
    y_pos = 165 + idx * 46
    s["trk"] = pygame.Rect(20, y_pos, 220, 8)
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

btn_restart = pygame.Rect(20, 635, 105, 36)
btn_pwm = pygame.Rect(135, 635, 130, 36)
drag_slider = None


# === МОДЕЛЬ МОТОРА JGB37-520 ===
def motor_dynamics(U_in, omega_out):
    omega_m = omega_out * N_gear
    E_emf = K_e * omega_m
    I_arm = (U_in - E_emf) / R_a
    M_rotor = K_t * I_arm
    M_out = M_rotor * N_gear * eta_gear
    return M_out, I_arm, E_emf


# === ОТДЕЛЬНАЯ СИМУЛЯЦИЯ РОБОТА (ARDUINO: БОЛЬШОЙ ШАГ dt_ard) ===
def arduino_step(theta_sens, omega_sens):
    """
    Контроллер Arduino вызывается с частотой 60 Гц (шаг dt_ard).
    Вычисляет управляющее напряжение U без k_swing и преобразует его в прямой сигнал или 8-битный ШИМ.
    """
    global int_err, mode, E_curr_val, E_star_val, U_cmd, U_applied, pwm_duty

    J_curr = m * (L ** 2) + J_rod
    M_grav_max = (m * L + m_rod * (L_rod / 2.0)) * g

    theta_norm = (theta_sens + np.pi) % (2.0 * np.pi) - np.pi
    E_kin = 0.5 * J_curr * (omega_sens ** 2)
    E_pot_inv = M_grav_max * (1.0 - np.cos(theta_norm))
    E_star_val = 2.0 * M_grav_max
    E_curr_val = E_kin + (E_star_val - E_pot_inv)

    sw_rad = np.radians(switch_ang_deg)
    energy_ready = (E_curr_val >= e_ratio_tr * E_star_val) or (abs(theta_norm) < sw_rad * 0.7)

    # Переход на ПИД при входе в угловой сектор И достаточной энергии раскачки
    if abs(theta_norm) <= sw_rad and energy_ready:
        mode = "PID HOLD"
        deadzone = 0.010
        if abs(theta_norm) < deadzone and abs(omega_sens) < 0.15:
            e = 0.0
            U_raw = 0.0
        else:
            e = theta_norm - np.sign(theta_norm) * deadzone if abs(theta_norm) >= deadzone else theta_norm
            int_err = float(np.clip(int_err + e * dt_ard, -0.4, 0.4))
            U_raw = -k1 * e - k2 * omega_sens - k3 * int_err
    else:
        mode = "SWING-UP"
        int_err = 0.0
        # Стартовый толчок из нижнего положения покоя
        if abs(omega_sens) < 1e-3 and abs(abs(theta_norm) - np.pi) < 0.08:
            U_raw = U_ard_min
        else:
            # Ошибка по энергии нормированная (без коэффициента k_swing)
            E_err_norm = (E_curr_val - E_star_val) / max(E_star_val, 1e-5)
            direction = np.sign(omega_sens) if abs(omega_sens) > 1e-4 else -np.sign(theta_norm)
            E_emf_comp = K_e * (omega_sens * N_gear)
            U_fric_comp = (b * omega_sens) / (K_t * N_gear * eta_gear) * R_a

            if E_err_norm < 0.0:
                # Накачка энергии: напряжение пропорционально дефициту энергии (-E_err_norm * U_lim)
                U_drive = max(-E_err_norm * U_lim, U_ard_min) * direction
                U_raw = U_drive + E_emf_comp + U_fric_comp
            else:
                # Торможение при избытке энергии
                U_raw = -E_err_norm * U_lim * direction

    U_cmd = float(np.clip(U_raw, -U_lim, U_lim))

    # Два варианта подачи напряжения: ШИМ Arduino (8-bit, 0..255) или прямое напряжение
    if pwm_mode:
        pwm_val = int(round(abs(U_cmd) / max(U_lim, 0.1) * 255))
        pwm_val = min(255, max(0, pwm_val))
        # Порог страгивания ШИМ на реальном драйвере (~35 из 255)
        if 0 < pwm_val < 30 and mode == "SWING-UP":
            pwm_val = 30
        pwm_duty = int(np.sign(U_cmd)) * pwm_val
        U_applied = (pwm_duty / 255.0) * U_lim
    else:
        pwm_duty = int(round((U_cmd / max(U_lim, 0.1)) * 255))
        U_applied = U_cmd


# === ОТДЕЛЬНАЯ СИМУЛЯЦИЯ ФИЗИКИ (МАЛЫЙ ШАГ dt_phys = dt_ard / 10) ===
def physics_step(U_const):
    """
    Непрерывная физика маятника и мотора (интегратор Leapfrog).
    Проживает 10 подшагов на каждый 1 шаг контроллера Arduino, удерживая постоянное напряжение U_const.
    """
    global theta, omega, acc, tau, I_curr, E_emf_val, J

    # Момент инерции: фиксированная палка L_rod + подвижный груз m на расстоянии L
    J = m * (L ** 2) + J_rod
    M_grav_max = (m * L + m_rod * (L_rod / 2.0)) * g

    # 1. Полушаг угла (Leapfrog drift)
    theta_half = theta + 0.5 * omega * dt_phys
    theta_norm = (theta_half + np.pi) % (2.0 * np.pi) - np.pi

    # 2. Расчёт момента мотора и тока при текущем напряжении с выхода Arduino
    tau, I_curr, E_emf_val = motor_dynamics(U_const, omega)
    acc = (M_grav_max * np.sin(theta_norm) - b * omega + tau) / J

    # 3. Полный шаг скорости и завершающий полушаг угла
    omega = omega + acc * dt_phys
    theta = theta_half + 0.5 * omega * dt_phys
    theta = (theta + np.pi) % (2.0 * np.pi) - np.pi


# === СОХРАНЕНИЕ 5 ГРАФИКОВ (ВКЛЮЧАЯ МОМЕНТ TAU) ===
def save_plots():
    if len(t_hist) < 2:
        return
    plt.figure(figsize=(10, 14))
    plots_cfg = [
        (theta_hist, "theta, deg", "blue"),
        (omega_hist, "omega, rad/s", "red"),
        (acc_hist,   "acc, rad/s^2", "green"),
        (u_hist,     "U_applied, V", "darkorange"),
        (tau_hist,   "tau (Moment), N*m", "purple"),
    ]
    for idx, (data, label, col) in enumerate(plots_cfg, 1):
        plt.subplot(5, 1, idx)
        plt.plot(t_hist, data, label=label, color=col, linewidth=1.4)
        plt.axhline(0, color="black", linestyle="--", alpha=0.5)
        plt.grid(alpha=0.3)
        plt.legend(loc="upper right")
    plt.xlabel("time, s")
    plt.tight_layout()
    plt.savefig(os.path.join(folder, "latest_plot.png"))
    plt.close()


def reset_sim():
    global theta, omega, acc, tau, U_cmd, U_applied, I_curr, int_err, t_curr
    theta = np.radians(theta0_deg)
    omega = 0.0
    acc = 0.0
    tau = 0.0
    U_cmd = 0.0
    U_applied = 0.0
    I_curr = 0.0
    int_err = 0.0
    t_curr = 0.0
    t_hist.clear()
    theta_hist.clear()
    omega_hist.clear()
    acc_hist.clear()
    u_hist.clear()
    tau_hist.clear()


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
        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            mx, my = event.pos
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
        elif event.type == pygame.MOUSEMOTION and drag_slider is not None:
            update_slider_val(drag_slider, event.pos[0])

    # Применяем значения со слайдеров
    L = sliders[0]["val"]
    m = sliders[1]["val"]
    b = sliders[2]["val"]
    new_theta0 = sliders[3]["val"]
    if drag_slider and drag_slider["key"] == "theta0":
        theta0_deg = new_theta0
        theta = np.radians(theta0_deg)
        omega = 0.0
    else:
        theta0_deg = new_theta0
    k1 = sliders[4]["val"]
    k2 = sliders[5]["val"]
    k3 = sliders[6]["val"]
    switch_ang_deg = sliders[7]["val"]
    e_ratio_tr = sliders[8]["val"]
    U_lim = sliders[9]["val"]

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
        tau_hist.append(tau)
        t_curr += dt_ard

    # ================= ОТРИСОВКА ИНТЕРФЕЙСА =================
    screen.fill((248, 250, 252))

    # --- 1. ЛЕВАЯ ПАНЕЛЬ: ТЕЛЕМЕТРИЯ И СЛАЙДЕРЫ ---
    pygame.draw.rect(screen, (236, 240, 246), (10, 10, 265, 700), border_radius=8)
    pygame.draw.rect(screen, (190, 200, 215), (10, 10, 265, 700), 2, border_radius=8)

    screen.blit(font_title.render("ТЕЛЕМЕТРИЯ И ПУЛЬТ", True, (25, 45, 75)), (20, 16))
    screen.blit(font.render(f"Theta: {np.degrees(theta):+6.1f} deg", True, (20, 20, 20)), (20, 42))
    screen.blit(font.render(f"U_out: {U_applied:+6.2f} V (lim {U_lim:.1f}V)", True, (190, 80, 10)), (20, 62))
    screen.blit(font.render(f"Tau:   {tau:+6.3f} N*m | I:{I_curr:+.2f}A", True, (130, 40, 150)), (20, 82))
    screen.blit(font.render(f"E/E*:  {E_curr_val:.3f} / {E_star_val:.3f} J", True, (20, 90, 170)), (20, 102))
    mode_col = (20, 140, 50) if mode == "PID HOLD" else (200, 100, 20)
    screen.blit(font.render(f"Mode:  {mode}", True, mode_col), (20, 122))

    for s in sliders:
        lbl_str = f"{s['name']}: {s['fmt'].format(s['val'])}"
        screen.blit(font_sm.render(lbl_str, True, (30, 40, 55)), (20, s["trk"].y - 18))
        pygame.draw.rect(screen, (195, 205, 218), s["trk"], border_radius=4)
        pygame.draw.rect(screen, (45, 95, 175), s["hnd"], border_radius=3)

    # Кнопки RESTART и переключения DIRECT / PWM
    pygame.draw.rect(screen, (55, 70, 90), btn_restart, border_radius=6)
    screen.blit(font.render("RESTART", True, (255, 255, 255)), (btn_restart.x + 20, btn_restart.y + 10))

    pwm_col = (35, 130, 85) if pwm_mode else (140, 75, 40)
    pygame.draw.rect(screen, pwm_col, btn_pwm, border_radius=6)
    pwm_txt = "MODE: PWM 8b" if pwm_mode else "MODE: DIRECT"
    screen.blit(font.render(pwm_txt, True, (255, 255, 255)), (btn_pwm.x + 12, btn_pwm.y + 10))

    if paused:
        screen.blit(font_title.render("ПАУЗА (ПРОБЕЛ)", True, (210, 40, 40)), (55, 680))
    else:
        screen.blit(font_sm.render("Arduino: 60Hz | Физика: 600Hz (x10)", True, (70, 85, 105)), (22, 682))

    # --- 2. ЦЕНТР: АНИМАЦИЯ ФИКСИРОВАННОЙ ШТАНГИ И ПОДВИЖНОГО ГРУЗА ---
    # Сектор захвата ПИД (+/- switch_ang_deg)
    sw_rad = np.radians(switch_ang_deg)
    rod_px = int(scale * L_rod)
    for sign in (-1, 1):
        gx = cx - int((rod_px + 20) * np.sin(sign * sw_rad))
        gy = cy - int((rod_px + 20) * np.cos(sign * sw_rad))
        pygame.draw.line(screen, (170, 225, 180), (cx, cy), (gx, gy), 2)

    # Окружность траектории конца палки и траектории груза
    pygame.draw.circle(screen, (225, 230, 238), (cx, cy), rod_px, 1)
    mass_px = int(scale * L)
    pygame.draw.circle(screen, (210, 225, 245), (cx, cy), mass_px, 1)

    # Координаты конца фиксированной палки (L_rod = 0.60 м) и подвижного груза (L)
    x_rod_end = cx - round(rod_px * np.sin(theta))
    y_rod_end = cy - round(rod_px * np.cos(theta))
    x_mass = cx - round(mass_px * np.sin(theta))
    y_mass = cy - round(mass_px * np.cos(theta))

    # Отрисовка всей фиксированной штанги L_rod
    pygame.draw.line(screen, (110, 120, 135), (cx, cy), (x_rod_end, y_rod_end), 6)
    pygame.draw.circle(screen, (90, 100, 115), (x_rod_end, y_rod_end), 5)

    # Отрисовка подвижного груза-муфты (4 подшипника) на расстоянии L вдоль штанги
    mass_radius = int(11 + (m - 0.02) / 0.18 * 10)
    pygame.draw.circle(screen, (35, 95, 185), (x_mass, y_mass), mass_radius)
    pygame.draw.circle(screen, (220, 235, 255), (x_mass, y_mass), mass_radius - 5)
    pygame.draw.circle(screen, (25, 55, 110), (x_mass, y_mass), mass_radius, 2)

    # Ось мотор-редуктора
    pygame.draw.circle(screen, (40, 50, 60), (cx, cy), 11)
    pygame.draw.circle(screen, (190, 200, 210), (cx, cy), 4)

    info_rod = f"Штанга фикс.: L_rod={L_rod:.2f}м ({m_rod*1000:.1f}г) | Груз: L={L:.2f}м ({m*1000:.0f}г) | J={J:.5f} кг*м^2"
    screen.blit(font_sm.render(info_rod, True, (50, 60, 75)), (295, 16))

    # --- 3. ЗАКРЕПЛЁННАЯ КАРТОЧКА МОТОРА JGB37-520 ---
    card_rect = pygame.Rect(290, 485, 505, 225)
    pygame.draw.rect(screen, (238, 243, 250), card_rect, border_radius=8)
    pygame.draw.rect(screen, (70, 105, 150), card_rect, 2, border_radius=8)


    # --- 4. ПРАВАЯ ПАНЕЛЬ: 5 ГРАФИКОВ (ВКЛЮЧАЯ МОМЕНТ TAU) ---
    graph_rect = pygame.Rect(810, 20, 450, 690)
    pygame.draw.rect(screen, (238, 240, 244), graph_rect)
    pygame.draw.rect(screen, (40, 50, 60), graph_rect, 2)

    if len(t_hist) > 1:
        window = max(t_hist[-1] - t_hist[0], 1.0)
        max_t = max(max(abs(x) for x in theta_hist), 1.0)
        max_o = max(max(abs(x) for x in omega_hist), 1.0)
        max_a = max(max(abs(x) for x in acc_hist), 1.0)
        max_u = max(max(abs(x) for x in u_hist), 1.0)
        max_tau = max(max(abs(x) for x in tau_hist), 0.05)

        scale_t = next((s for s in [5, 15, 45, 90, 180, 360] if s >= max_t), 360)
        scale_o = next((s for s in [2, 5, 10, 20, 50] if s >= max_o), 50)
        scale_a = next((s for s in [10, 25, 50, 100, 250, 500] if s >= max_a), 500)
        scale_u = next((s for s in [5, 8, 10, 12] if s >= max_u), 12)
        scale_tau = next((s for s in [0.1, 0.25, 0.5, 1.0, 2.0] if s >= max_tau), 2.0)

        centers_y = [85, 220, 355, 490, 625]
        for cy_line in centers_y:
            pygame.draw.line(screen, (175, 180, 190), (810, cy_line), (1260, cy_line), 1)

        pts_t, pts_o, pts_a, pts_u, pts_tau = [], [], [], [], []
        step_idx = max(1, len(t_hist) // 450)
        for i in range(0, len(t_hist), step_idx):
            xg = 810 + int((t_hist[i] - t_hist[0]) / window * 450)
            pts_t.append((xg, centers_y[0] - int(theta_hist[i] / scale_t * 52)))
            pts_o.append((xg, centers_y[1] - int(omega_hist[i] / scale_o * 52)))
            pts_a.append((xg, centers_y[2] - int(acc_hist[i] / scale_a * 52)))
            pts_u.append((xg, centers_y[3] - int(u_hist[i] / scale_u * 52)))
            pts_tau.append((xg, centers_y[4] - int(tau_hist[i] / scale_tau * 52)))

        screen.set_clip(graph_rect)
        if len(pts_t) > 1:
            pygame.draw.lines(screen, (30, 90, 200), False, pts_t, 2)
            pygame.draw.lines(screen, (200, 50, 50), False, pts_o, 2)
            pygame.draw.lines(screen, (40, 155, 60), False, pts_a, 2)
            pygame.draw.lines(screen, (215, 115, 20), False, pts_u, 2)
            pygame.draw.lines(screen, (150, 45, 165), False, pts_tau, 2)
        screen.set_clip(None)

        labels = [
            (f"1. theta, deg (+/-{scale_t})", (30, 90, 200), 26),
            (f"2. omega, rad/s (+/-{scale_o})", (200, 50, 50), 162),
            (f"3. acc, rad/s^2 (+/-{scale_a})", (40, 155, 60), 297),
            (f"4. U_applied, V (+/-{scale_u})", (215, 115, 20), 432),
            (f"5. tau (Момент), N*m (+/-{scale_tau})", (150, 45, 165), 567),
        ]
        for txt, col, y_lbl in labels:
            screen.blit(font_sm.render(txt, True, col), (818, y_lbl))
        screen.blit(font_sm.render(f"t: 0 ... {window:.1f} s", True, (20, 20, 20)), (1165, 690))

    pygame.display.flip()
    clock.tick(60)

save_plots()
pygame.quit()
