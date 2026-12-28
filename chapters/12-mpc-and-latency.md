# Глава 12. Model Predictive Control (MPC) и компенсация задержек

Регулятор LQR из Главы 10 — великолепный инструмент, но у него есть фундаментальное ограничение: он выводит аналитический закон управления в предположении, что **физических ограничений не существует**. Если LQR потребует подать $45\text{ В}$ на мотор, а батарея выдаёт только $12\text{ В}$, мы просто обрежем команду (`clamp(-12, 12)`). Для простого одномерного маховика это безобидно. Но для многомерного механизма (двухзвенной руки, избегающей столкновения с бампером, или Swerve-привода, идущего по узкому коридору на грани проскальзывания колёс) наивное обрезание команды разрушает оптимальность и может привести к аварии.

Вторая суровая реальность спортивной робототехники — **задержки (latency)**. Камера обрабатывает кадр за $40\text{--}100\text{ мс}$, CAN-шина и контроллер мотора вносят ещё $10\text{--}25\text{ мс}$. Без явного учёта времени запаздывания даже самый совершенный LQR или EKF начинает осциллировать и промахиваться мимо цели.

В этой главе мы изучим два самых передовых инструмента современной инженерии управления: **управление с прогнозирующей моделью (MPC)** и **системную компенсацию задержек (включая буферы состояний по меткам времени)**.

---

## 12.1. Принцип скользящего горизонта (Receding Horizon Control)

**Model Predictive Control (MPC)** переворачивает классический подход к управлению. Вместо того чтобы заранее один раз вычислить формулу обратной связи $\mathbf{u} = -\mathbf{K}\mathbf{x}$, контроллер MPC **на каждом такте** $\Delta t$ решает в реальном времени задачу численной оптимизации на конечный горизонт прогнозирования $N$ шагов вперёд:

1. Измеряем (или оцениваем через EKF) текущее состояние $\mathbf{x}_0 = \hat{\mathbf{x}}(t)$.
2. Решаем задачу оптимизации: находим **оптимальную последовательность** будущих управлений $\mathbf{u}_0^*, \mathbf{u}_1^*, \dots, \mathbf{u}_{N-1}^*$, которая минимизирует стоимость на горизонте $N$ **при строгом соблюдении всех физических ограничений** (напряжение, ток, скорость, границы поля, препятствия).
3. Подаём на моторы **только первый шаг** этой последовательности: $\mathbf{u}(t) = \mathbf{u}_0^*$.
4. На следующем такте ($t + \Delta t$) сдвигаем горизонт на один шаг вперёд, получаем новое измерение $\hat{\mathbf{x}}(t + \Delta t)$ и **повторяем оптимизацию заново**.

```mermaid
flowchart LR
    MEAS["Текущее состояние x_hat(t)<br/>из фильтра Калмана"] --> OPT["Оптимизатор QP / NLP<br/>Горизонт N шагов вперёд"]
    CONSTR["Ограничения:<br/>|u| <= 12 В, |I| <= 40 А,<br/>границы поля, препятствия"] --> OPT
    REF["Опорная траектория<br/>r(t ... t + N*dt)"] --> OPT
    OPT -->|"u_0*, u_1*, ..., u_{N-1}*"| FIRST["Применяем ТОЛЬКО u_0*"]
    FIRST --> PLANT["Реальный робот"]
    PLANT -->|"Сдвиг горизонта на +dt"| MEAS
```

Почему мы не применяем сразу всю последовательность $\mathbf{u}_0^* \dots \mathbf{u}_{N-1}^*$? Потому что в реальном мире есть возмущения (столкновение, просадка батареи, неточность модели). Постоянное перерешивание на каждом шаге превращает разомкнутую оптимизацию траектории в **мощную замкнутую обратную связь (closed-loop feedback)**!

---

## 12.2. Математическая постановка линейного MPC (как задача QP)

Для линейной дискретной системы $\mathbf{x}_{k+1} = \mathbf{A}_d \mathbf{x}_k + \mathbf{B}_d \mathbf{u}_k$ с квадратичным функционалом стоимости и линейными ограничениями задача MPC формулируется как **выпуклая задача квадратичного программирования (QP — Quadratic Programming)**:

$$
\min_{\mathbf{x}_{0:N}, \, \mathbf{u}_{0:N-1}} \;
\underbrace{(\mathbf{x}_N - \mathbf{r}_N)^T \mathbf{Q}_f (\mathbf{x}_N - \mathbf{r}_N)}_{\text{Терминальная стоимость}} +
\sum_{k=0}^{N-1} \left[ (\mathbf{x}_k - \mathbf{r}_k)^T \mathbf{Q} (\mathbf{x}_k - \mathbf{r}_k) + \mathbf{u}_k^T \mathbf{R} \mathbf{u}_k + \Delta\mathbf{u}_k^T \mathbf{R}_\Delta \Delta\mathbf{u}_k \right]
$$

при ограничениях (subject to):

1. **Начальное условие:** $\mathbf{x}_0 = \hat{\mathbf{x}}(t)$
2. **Динамика объекта:** $\mathbf{x}_{k+1} = \mathbf{A}_d \mathbf{x}_k + \mathbf{B}_d \mathbf{u}_k, \quad k = 0, \dots, N-1$
3. **Ограничения на управление:** $\mathbf{u}_{\min} \le \mathbf{u}_k \le \mathbf{u}_{\max}$ (например, $-12\text{ В} \le V \le 12\text{ В}$)
4. **Ограничения на состояние:** $\mathbf{x}_{\min} \le \mathbf{x}_k \le \mathbf{x}_{\max}$ (например, лифт $0 \le h \le 1.8\text{ м}$, скорость $|v| \le 2.5\text{ м/с}$)
5. **Смешанные ограничения (ток мотора!):**

Поскольку ток двигателя постоянного тока линейно зависит от напряжения и скорости:

$$
I_k = \frac{V_k - \omega_k / K_v}{R}
$$

ограничение тока $|I_k| \le I_{\max}$ (например, $40\text{ А}$ для защиты от выбивания автомата PDP/PDH и перегрева) записывается как **строго линейное** неравенство на $(\mathbf{x}_k, \mathbf{u}_k)$:

$$
-I_{\max} R \le u_k - \frac{1}{K_v} x_{\text{vel}, k} \le I_{\max} R
$$

Это потрясающее преимущество MPC: регулятор **заранее знает**, что при разгоне упрётся в лимит тока $40\text{ А}$ или в верхний концевик лифта, и заблаговременно начинает торможение ровно в оптимальный момент — **без перелёта и без удара в ограничитель**, даже без отдельного `TrapezoidProfile`!

### Роль терминальной матрицы $\mathbf{Q}_f$

Если просто выбрать короткий горизонт $N$ (например, $N = 10$ шагов = $0.2\text{ с}$), «близорукий» MPC может разогнать лифт так сильно, что за оставшиеся шаги он не успеет затормозить перед верхней границей. Чтобы гарантировать устойчивость при конечном $N$, в качестве терминальной матрицы $\mathbf{Q}_f$ выбирают **решение уравнения Риккати $\mathbf{P}$ от бесконечного LQR** (Глава 10)! Тогда на конце горизонта $N$ стоимость точно равна оптимальной «стоимости до бесконечности».

### Мягкие ограничения (Soft Constraints / Slack Variables)

Что произойдёт, если робот получил удар и его реальная высота $h$ на $1\text{ мм}$ вышла за «жёсткое» ограничение $h \le h_{\max}$? Математически задача QP станет **неразрешимой (infeasible)** — солвер вернёт ошибку, и управление пропадёт!

**Золотое правило практического MPC:** ограничения на **управление** ($\mathbf{u}_{\min} \le \mathbf{u} \le \mathbf{u}_{\max}$) всегда делают жёсткими (их гарантированно можно выполнить), а ограничения на **состояния** ($\mathbf{x}_{\min} \le \mathbf{x} \le \mathbf{x}_{\max}$) — **мягкими**, вводя переменную ослабления (slack variable) $\boldsymbol{\epsilon}_k \ge \mathbf{0}$ с огромным штрафом $\rho \gg 1$ в целевой функции:

$$
\mathbf{x}_{\min} - \boldsymbol{\epsilon}_k \le \mathbf{x}_k \le \mathbf{x}_{\max} + \boldsymbol{\epsilon}_k, \qquad J_{\text{slack}} = \sum_{k=0}^{N} \left( \rho_1 \|\boldsymbol{\epsilon}_k\|_1 + \rho_2 \|\boldsymbol{\epsilon}_k\|_2^2 \right)
$$

Тогда даже при внешнем ударе задача остаётся всегда разрешимой, и MPC немедленно вернёт механизм обратно в безопасную зону.

### Сравнение PID, LQR и MPC в спортивной робототехнике

| Критерий | PID + Feedforward | LQR + KF | MPC (Linear QP / Nonlinear) |
| :--- | :--- | :--- | :--- |
| **Многомерность (MIMO)** | Плохо (только SISO) | Отлично | Отлично |
| **Учёт ограничений (V, ток, границы)** | Нет (только обрезка `clamp`) | Нет (только обрезка) | **Встроен в оптимизацию** |
| **Время расчёта на такт** | $< 1\text{ мкс}$ | $\sim 5\text{--}20\text{ мкс}$ | $0.5\text{--}5\text{ мс}$ (QP: OSQP, qpOASES) |
| **Где запускать в FRC/FTC** | RoboRIO / Control Hub / Motor | RoboRIO / Control Hub | Coprocessor (Orange Pi / Jetson) или RoboRIO (для малых $n \le 4, N \le 20$) |
| **Лучшее применение** | Простые механизмы, колёса | Лифт, рука, маховик, турель | Swerve-траектории с препятствиями, 2-DOF рука, балансировка |

---

## 12.3. Физика задержек (Latency) в робототехнических системах

Задержка $\tau$ — главный скрытый враг точности. В любом контуре управления суммарная задержка складывается из нескольких звеньев:

```mermaid
flowchart LR
    S["Датчик / Камера<br/>Экспозиция + чтение<br/>(10–40 мс)"] --> N["Шина / Сеть<br/>CAN / NetworkTables<br/>(2–15 мс)"]
    N --> C["Контроллер<br/>Такт цикла + ZOH<br/>(10–20 мс)"]
    C --> A["Исполнитель<br/>ESC / ШИМ / Индуктивность<br/>(2–5 мс)"]
```

С точки зрения теории управления чистая транспортная задержка $e^{-s\tau}$ не меняет амплитуду сигнала ($|e^{-j\omega\tau}| = 1$), но вносит **линейно растущее запаздывание по фазе**:

$$
\Delta \phi(\omega) = -\omega \tau \quad \text{(рад)}
$$

Если у контура управления полоса пропускания (частота среза) $\omega_c = 20\text{ рад/с}$ ($\approx 3.2\text{ Гц}$), а задержка составляет всего $\tau = 60\text{ мс}$, то она «съедает» запас по фазе на:

$$
\Delta \phi = 20 \cdot 0.060 = 1.2\text{ рад} \approx 69^\circ!
$$

Даже идеальный LQR с запасом по фазе $60^\circ$ при такой задержке **гарантированно станет неустойчивым** и начнёт раскачиваться.

---

## 12.4. Компенсация задержек управления и датчиков

В робототехнике различают два принципиально разных типа задержек, и для каждого существует свой строгий метод компенсации.

### Случай А: Задержка в контуре управления (Input / Measurement Delay $\tau$)

Если известно, что команда управления $\mathbf{u}_k$ или показание датчика $\mathbf{y}_k$ запаздывает на $d$ тактов ($\tau = d \cdot \Delta t$), применяют **прогнозирование вперёд на время задержки (Smith Predictor / State Prediction)**:

1. Храним кольцевую очередь последних $d$ отправленных команд: $\mathbf{u}_{k-d}, \mathbf{u}_{k-d+1}, \dots, \mathbf{u}_{k-1}$.
2. Получив запаздывающую оценку $\hat{\mathbf{x}}(t - \tau)$, прогоняем её вперёд на $d$ шагов через модель объекта $\mathbf{x}_{j+1} = \mathbf{A}_d \mathbf{x}_j + \mathbf{B}_d \mathbf{u}_j$, подставляя уже отправленные (но ещё «летящие в трубе») команды!
3. Получаем предсказанное **текущее** состояние $\hat{\mathbf{x}}(t)$ и вычисляем новое управление $\mathbf{u}(t) = \mathbf{K}(\mathbf{r}(t) - \hat{\mathbf{x}}(t))$.

Альтернативный путь в пространстве состояний — **расширение вектора состояния (State Augmentation)** прошлыми входами:

$$
\mathbf{x}_{\text{aug}, k} = \begin{bmatrix} \mathbf{x}_k \\ \mathbf{u}_{k-1} \\ \vdots \\ \mathbf{u}_{k-d} \end{bmatrix}
$$

Именно на этом принципе основан метод `latencyCompensate()` в WPILib (Глава 10).

### Случай Б: Асинхронная задержка камеры и буфер состояний (Time-Interpolable Pose Buffer)

Это **стандарт индустрии в FRC и FTC** для слияния быстрой одометрии (50–250 Гц, задержка $\approx 0$) и медленной камеры с AprilTags (20–30 Гц, переменная задержка $40\text{--}120\text{ мс}$).

**Проблема:** сейчас момент времени $t_{\text{now}} = 10.100\text{ с}$. Пришёл пакет от камеры с измерением позы $\mathbf{z}_{\text{vis}}$, у которого метка времени захвата кадра $t_{\text{vis}} = 10.020\text{ с}$ (задержка $80\text{ мс}$). Мы **не можем** сравнивать $\mathbf{z}_{\text{vis}}$ с текущей позой $\hat{\mathbf{x}}(10.100)$!

**Алгоритм буферизации и перемотки (Rollback & Replay):**

```mermaid
sequenceDiagram
    participant Odom as Одометрия (50-250 Гц)
    participant Buf as Pose Buffer (1.5 с)
    participant Cam as Камера (AprilTag)

    Odom->>Buf: Сохранить (t=10.00, pose, wheelPos, gyro)
    Odom->>Buf: Сохранить (t=10.02, pose, wheelPos, gyro)
    Odom->>Buf: Сохранить (t=10.04, pose, wheelPos, gyro)
    Odom->>Buf: Сохранить (t=10.06, pose, wheelPos, gyro)
    Cam-->>Buf: Пришёл кадр с timestamp t_vis = 10.03!
    Note over Buf: 1. Интерполяция позы в t=10.03<br/>между записями 10.02 и 10.04
    Note over Buf: 2. EKF Update в точке t=10.03<br/>с измерением камеры z_vis
    Note over Buf: 3. Перемотка вперёд (Replay):<br/>применить дельты одометрии<br/>за 10.03 -> 10.04 -> 10.06
```

Пошаговая математика алгоритма (реализована в WPILib `TimeInterpolatableBuffer` и `PoseEstimator`):

1. **Запись истории:** в каждом цикле одометрии сохраняем в отсортированный кольцевой буфер (глубиной $1.0\text{--}1.5\text{ с}$) запись: `(timestamp, pose, wheelPositions, gyroAngle)`.
2. **Валидация метки времени:** когда приходит измерение камеры `(z_vis, t_vis)`, проверяем, что `t_vis` попадает в окно буфера (не слишком старое и не из будущего).
3. **Интерполяция в прошлое:** находим две соседние записи в буфере с $t_1 \le t_{\text{vis}} \le t_2$ и линейно (для $SE(2)$ — через экспоненциальное отображение `Twist2d`!) интерполируем позу робота в точный момент съёмки кадра:

$$
\alpha = \frac{t_{\text{vis}} - t_1}{t_2 - t_1}, \qquad \hat{\mathbf{x}}(t_{\text{vis}}) = \operatorname{interp}\left( \hat{\mathbf{x}}(t_1), \, \hat{\mathbf{x}}(t_2), \, \alpha \right)
$$

4. **Коррекция Калмана в прошлом:** вычисляем невязку $\tilde{\mathbf{y}} = \mathbf{z}_{\text{vis}} - \hat{\mathbf{x}}(t_{\text{vis}})$ (обе позы относятся к **одному и тому же** моменту времени $t_{\text{vis}}$!) и находим скорректированную позу $\hat{\mathbf{x}}^+(t_{\text{vis}})$.
5. **Перемотка вперёд (Replay):** применяем все сохранённые в буфере приращения одометрии $\Delta \mathbf{x}_{\text{odom}}$ от $t_{\text{vis}}$ до $t_{\text{now}}$ поверх скорректированной позы $\hat{\mathbf{x}}^+(t_{\text{vis}})$:

$$
\hat{\mathbf{x}}^+(t_{\text{now}}) = \hat{\mathbf{x}}^+(t_{\text{vis}}) \oplus \Delta\mathbf{x}_{\text{odom}}(t_{\text{vis}} \to t_{\text{now}})
$$

где $\oplus$ — композиция преобразований на группе $SE(2)$ (`Pose2d.transformBy`). В результате даже при задержке камеры в $100\text{ мс}$ на скорости $4.5\text{ м/с}$ робот получает **мгновенную и несмещённую** глобальную оценку своей текущей позы!

### Синхронизация часов (Clock Synchronization)

Весь механизм Pose Buffer бесполезен, если часы на сопроцессоре камеры (Orange Pi / Limelight) расходятся с часами RoboRIO на $50\text{ мс}$. В FRC для этого используют **NT4 Server Time** (`NetworkTables` автоматически оценивает смещение часов *clock offset* между клиентом и сервером с точностью $< 1\text{ мс}$). Никогда не вычисляйте `timestamp = Timer.getFPGATimestamp() - 0.05` «на глаз» — всегда берите точную метку времени из пакета (`PhotonPipelineResult.getTimestampSeconds()` или `LimelightHelpers.getBotPoseEstimate_wpiBlue().timestampSeconds`).

---

## 12.5. Примеры кода: Python (MPC на CVXPY/OSQP и Pose Buffer) и Java (WPILib)

### Python: Линейный MPC для лифта с жёстким ограничением напряжения, тока и высоты

Для решения QP-задач в Python стандартом является библиотека `cvxpy` с быстрым солвером `OSQP` (этот же C-солвер OSQP можно запускать на RoboRIO/Orange Pi за $< 1\text{ мс}$).

```python
import numpy as np
import cvxpy as cp
from scipy.linalg import expm, solve_discrete_are

# 1. Физическая модель лифта (2x NEO, редуктор 10:1, барабан r=0.0254 м, m=6 кг)
R_ohm = 0.048 / 2.0      # Эквивалентное сопротивление 2 параллельных моторов (Ом)
Kv_lin = 1.0 / 3.2       # (м/с) / В
kV, kA = 3.2, 0.25
dt = 0.02

A = np.array([[0.0, 1.0], [0.0, -kV / kA]])
B = np.array([[0.0], [1.0 / kA]])
M = np.zeros((3, 3))
M[:2, :2], M[:2, 2:] = A, B
Md = expm(M * dt)
Ad, Bd = Md[:2, :2], Md[:2, 2:]

# 2. Параметры MPC
N = 25                   # Горизонт: 25 * 0.02 = 0.5 секунды
Q = np.diag([1.0 / 0.02**2, 1.0 / 0.25**2])
R = np.diag([1.0 / 12.0**2])
Qf = solve_discrete_are(Ad, Bd, Q, R)  # Терминальная матрица от LQR!

# Физические ограничения
u_max = 12.0             # Напряжение батареи, В
I_max = 60.0             # Суммарный лимит тока (30 А на мотор), А
h_min, h_max = 0.0, 1.5  # Механические упоры лифта, м
v_max = 2.2              # Максимальная безопасная скорость, м/с

# 3. Построение параметризованной задачи QP (компилируется 1 раз!)
x = cp.Variable((2, N + 1))
u = cp.Variable((1, N))
eps = cp.Variable((2, N + 1), nonneg=True)  # Soft constraints (slack)
x0_param = cp.Parameter(2)
x_ref_param = cp.Parameter(2)

cost = cp.quad_form(x[:, N] - x_ref_param, Qf)
constraints = [x[:, 0] == x0_param]

for k in range(N):
    cost += cp.quad_form(x[:, k] - x_ref_param, Q) + cp.quad_form(u[:, k], R)
    cost += 1e5 * cp.sum(eps[:, k])  # Огромный штраф за нарушение мягких границ

    # Динамика
    constraints += [x[:, k + 1] == Ad @ x[:, k] + Bd @ u[:, k]]

    # Жёсткие ограничения: напряжение и ток I = (u - kV * v) / R_ohm
    constraints += [cp.abs(u[0, k]) <= u_max]
    constraints += [cp.abs(u[0, k] - kV * x[1, k]) <= I_max * R_ohm]

    # Мягкие ограничения на высоту и скорость
    constraints += [x[0, k + 1] >= h_min - eps[0, k + 1],
                    x[0, k + 1] <= h_max + eps[0, k + 1]]
    constraints += [cp.abs(x[1, k + 1]) <= v_max + eps[1, k + 1]]

prob = cp.Problem(cp.Minimize(cost), constraints)

# 4. Симуляция скользящего горизонта (движение с 0.0 м до 1.48 м — почти в упор!)
state = np.array([0.0, 0.0])
x_ref_param.value = np.array([1.48, 0.0])

for step in range(60):
    x0_param.value = state
    prob.solve(solver=cp.OSQP, warm_start=True)
    u_cmd = float(u.value[0, 0])
    current_amp = (u_cmd - kV * state[1]) / R_ohm

    state = Ad @ state + Bd.flatten() * u_cmd
    if step % 10 == 0:
        print(f"t={step*dt:.2f}s | h={state[0]:.3f} м | v={state[1]:.2f} м/с | "
              f"u={u_cmd:.2f} В | I={current_amp:.1f} А")
```

Обратите внимание: при движении к $h = 1.48\text{ м}$ (всего $2\text{ см}$ до механического упора $1.50\text{ м}$) MPC сам ограничивает пусковой ток на уровне ровно $60.0\text{ А}$, плавно разгоняется до $2.2\text{ м/с}$ и **идеально тормозит без малейшего перелёта** — без какого-либо внешнего `TrapezoidProfile`!

### Python: Буфер поз с интерполяцией по меткам времени (Time-Interpolable Pose Buffer)

```python
from bisect import bisect_left
from collections import deque
import math

class Pose2d:
    def __init__(self, x, y, theta):
        self.x, self.y, self.theta = x, y, theta

    def interpolate(self, other, alpha):
        # Корректная интерполяция угла по кратчайшей дуге
        dtheta = (other.theta - self.theta + math.pi) % (2 * math.pi) - math.pi
        return Pose2d(
            self.x + (other.x - self.x) * alpha,
            self.y + (other.y - self.y) * alpha,
            self.theta + dtheta * alpha
        )

class PoseBuffer:
    def __init__(self, history_seconds=1.5):
        self.history_seconds = history_seconds
        self.times = deque()
        self.poses = deque()

    def add_sample(self, timestamp, pose):
        self.times.append(timestamp)
        self.poses.append(pose)
        while self.times and (timestamp - self.times[0] > self.history_seconds):
            self.times.popleft()
            self.poses.popleft()

    def get_sample(self, timestamp):
        if not self.times:
            return None
        if timestamp <= self.times[0]:
            return self.poses[0]
        if timestamp >= self.times[-1]:
            return self.poses[-1]

        idx = bisect_left(self.times, timestamp)
        t0, t1 = self.times[idx - 1], self.times[idx]
        alpha = (timestamp - t0) / (t1 - t0)
        return self.poses[idx - 1].interpolate(self.poses[idx], alpha)
```

### Java (WPILib): `TimeInterpolatableBuffer` для компенсации задержки стрельбы на ходу (Shoot-on-the-Move) и камеры

```java
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.Timer;
import java.util.Optional;

public class LatencyCompensatedTracker {
    // Буфер хранит историю поз робота за последние 1.5 секунды
    private final TimeInterpolatableBuffer<Pose2d> m_poseBuffer =
        TimeInterpolatableBuffer.createBuffer(1.5);

    public void recordOdometry(Pose2d currentPose) {
        m_poseBuffer.addSample(Timer.getFPGATimestamp(), currentPose);
    }

    /**
     * Вычисляет текущую позицию цели в системе координат робота,
     * компенсируя задержку камеры (timestampSeconds).
     */
    public Optional<Pose2d> getCompensatedTargetPose(
        Pose2d currentRobotPose,
        Transform2d cameraToTarget,
        double imageTimestampSeconds
    ) {
        // 1. Где был робот в момент, когда камера сделала снимок?
        Optional<Pose2d> robotPoseAtCapture = m_poseBuffer.getSample(imageTimestampSeconds);
        if (robotPoseAtCapture.isEmpty()) {
            return Optional.empty();
        }

        // 2. Переводим цель в глобальные (неподвижные!) координаты поля
        Pose2d fieldToTarget = robotPoseAtCapture.get().transformBy(cameraToTarget);

        // 3. Теперь цель в поле известна точно, независимо от того, куда робот уехал за 80 мс!
        return Optional.of(fieldToTarget);
    }
}
```

### C++ (компенсация задержки управления — Smith / State Predictor)

```cpp
#include <Eigen/Dense>
#include <deque>

class LatencyCompensatedController {
public:
    LatencyCompensatedController(Eigen::Matrix2d Ad, Eigen::Vector2d Bd,
                                 Eigen::RowVector2d K, size_t delaySteps)
        : m_Ad(Ad), m_Bd(Bd), m_K(K), m_delaySteps(delaySteps) {
        m_uHistory.assign(delaySteps, 0.0);
    }

    double calculate(const Eigen::Vector2d& measuredDelayedState,
                     const Eigen::Vector2d& reference) {
        // Прогоняем запаздывающее состояние вперёд на delaySteps тактов,
        // используя уже отправленные в CAN-шину команды
        Eigen::Vector2d xPred = measuredDelayedState;
        for (double uPast : m_uHistory) {
            xPred = m_Ad * xPred + m_Bd * uPast;
        }

        // Вычисляем управление для предсказанного ТЕКУЩЕГО состояния
        double uNow = (m_K * (reference - xPred))(0);
        uNow = std::clamp(uNow, -12.0, 12.0);

        // Обновляем буфер истории команд
        if (m_delaySteps > 0) {
            m_uHistory.pop_front();
            m_uHistory.push_back(uNow);
        }
        return uNow;
    }

private:
    Eigen::Matrix2d m_Ad;
    Eigen::Vector2d m_Bd;
    Eigen::RowVector2d m_K;
    size_t m_delaySteps;
    std::deque<double> m_uHistory;
};
```

---

## 12.6. Типичные ошибки при работе с MPC и задержками

1. **Жёсткие ограничения состояния в MPC (Infeasibility Crash).**
   Если на реальном роботе энкодер шумнул на $0.5\text{ мм}$ за границу $h_{\max}$, солвер QP вернёт статус `INFEASIBLE`, и робот останется без управления. Всегда делайте ограничения на $\mathbf{x}$ мягкими (через slack-переменные $\epsilon_k$) и всегда предусматривайте безопасный fallback (например, откат на LQR) на случай сбоя солвера.
2. **Слишком большой горизонт $N$ на слабом процессоре.**
   Время решения плотного QP растёт как $O(N^3)$ (для разреженного OSQP — $O(N)$). Выбор $N = 100$ на RoboRIO с циклом $20\text{ мс}$ приведёт к пропускам тактов (*loop overrun*). Используйте **warm-starting** (передавайте сдвинутое решение прошлого шага как начальное приближение) и выбирайте $N = 15\text{--}30$ с терминальной матрицей $\mathbf{Q}_f = \mathbf{P}_{\text{LQR}}$.
3. **Задержка без синхронизации часов.**
   Использование `System.currentTimeMillis()` на ноутбуке/Orange Pi вместо синхронизированного времени `Timer.getFPGATimestamp()` (NT4) даёт ошибку смещения часов в сотни миллисекунд и полностью ломает `PoseBuffer`.
4. **Неправильная размерность буфера истории.**
   Если глубина `PoseBuffer` равна $0.2\text{ с}$, а камера при перегрузке сети прислала кадр с задержкой $0.25\text{ с}$, буфер вернёт самый старый сэмпл с ошибкой $50\text{ мс}$. Держите буфер минимум на $1.0\text{--}1.5\text{ с}$ (это всего 75 записей при 50 Гц — несколько килобайт памяти).
5. **Игнорирование времени задержки при стрельбе на ходу.**
   При расчёте упреждения для шутера нужно учитывать не только время полёта снаряда $t_{\text{flight}}$, но и задержку самого механизма подачи (индексатора) от нажатия кнопки до вылета мяча ($\sim 50\text{--}120\text{ мс}$).

---

## 12.7. Практические задачи

1. **Потеря запаса по фазе.** Контур управления турелью имеет частоту среза $\omega_c = 15\text{ рад/с}$ и исходный запас по фазе $65^\circ$. Какую максимальную суммарную задержку $\tau_{\max}$ (в миллисекундах) выдержит турель до потери устойчивости?

2. **Прогнозирование через буфер команд (State Predictor).** Для лифта из Главы 10 добавьте в Python-симуляцию искусственную задержку измерения в $d = 3$ такта ($60\text{ мс}$).
   - Покажите, что обычный LQR без компенсации начинает сильно перелетать или осциллировать.
   - Реализуйте `LatencyCompensatedController` с очередью команд $u_{k-3}, u_{k-2}, u_{k-1}$ и убедитесь, что переходный процесс полностью восстанавливается.

3. **MPC с ограничением скорости изменения напряжения ($\Delta u$).** Модифицируйте Python-код MPC из раздела 12.5, добавив ограничение на скорость нарастания напряжения (slew rate) $|u_k - u_{k-1}| \le 2.5\text{ В}$ за такт (защита редуктора от ударных нагрузок). Сравните графики тока и ускорения с исходным MPC.

4. **Цена ошибки синхронизации часов.** Робот движется со скоростью $v = 4.0\text{ м/с}$ и вращается с угловой скоростью $\omega = 3.0\text{ рад/с}$. Ошибка в метке времени кадра камеры составляет $\Delta t_{\text{err}} = 45\text{ мс}$. Какую систематическую ошибку по координате и по углу это внесёт в `SwerveDrivePoseEstimator`?

5. **Мягкие ограничения под ударом.** В коде MPC для лифта (раздел 12.5) на 20-м шаге симуляции искусственно «телепортируйте» лифт в $h = 1.53\text{ м}$ (на $3\text{ см}$ выше ограничения $h_{\max} = 1.50\text{ м}$). Проверьте, что с жёсткими ограничениями солвер возвращает `infeasible`, а с мягкими (slack-переменной $\epsilon_k$) — корректно решает задачу и плавно возвращает лифт в допустимую область.
