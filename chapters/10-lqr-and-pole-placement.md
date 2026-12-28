# Глава 10. Размещение полюсов и LQR (Linear-Quadratic Regulator)

Имея дискретную модель механизма в пространстве состояний $\mathbf{x}_{k+1} = \mathbf{A}_d \mathbf{x}_k + \mathbf{B}_d \mathbf{u}_k$, мы переходим к задаче синтеза закона управления. Вместо ручного подбора коэффициентов $K_p, K_i, K_d$ методом проб и ошибок, современная теория управления позволяет вычислить **матрицу обратной связи по состоянию** $\mathbf{K}$ математически строго — так, чтобы система гарантированно была устойчивой и вела себя оптимально с точки зрения выбранных инженерных критериев.

---

## 10.1. Обратная связь по состоянию и размещение полюсов (Pole Placement)

Рассмотрим линейный закон обратной связи по полному вектору состояния (**Full-State Feedback**):

$$
\mathbf{u}_k = \mathbf{K}(\mathbf{r}_k - \mathbf{x}_k)
$$

где $\mathbf{r}_k$ — желаемый вектор состояния (reference), $\mathbf{x}_k$ — текущее (или оценённое наблюдателем) состояние, а $\mathbf{K}$ — матрица коэффициентов усиления размерности $m \times n$.

Подставим этот закон управления (для случая регуляции к нулю $\mathbf{r}_k = \mathbf{0}$, то есть $\mathbf{u}_k = -\mathbf{K}\mathbf{x}_k$) в уравнение динамики системы:

$$
\mathbf{x}_{k+1} = \mathbf{A}_d \mathbf{x}_k - \mathbf{B}_d \mathbf{K} \mathbf{x}_k = (\mathbf{A}_d - \mathbf{B}_d \mathbf{K}) \mathbf{x}_k
$$

Новая матрица замкнутой системы $\mathbf{A}_{\text{cl}} = \mathbf{A}_d - \mathbf{B}_d \mathbf{K}$ полностью определяет её переходный процесс!

### Теорема о размещении полюсов

Если пара $(\mathbf{A}_d, \mathbf{B}_d)$ **полностью управляема** ($\operatorname{rank}(\mathcal{C}) = n$), то выбором матрицы $\mathbf{K}$ можно разместить собственные значения (полюсы) матрицы $\mathbf{A}_d - \mathbf{B}_d \mathbf{K}$ в **любых** желаемых точках комплексной плоскости (с сохранением комплексно-сопряжённых пар).

Для лифта с $\mathbf{x} = [h, \dot{h}]^T$ закон $\mathbf{u} = \mathbf{K}(\mathbf{r} - \mathbf{x}) = K_1 (h_{\text{ref}} - h) + K_2 (\dot{h}_{\text{ref}} - \dot{h})$ структурно идентичен PD-регулятору ($K_1 = K_p$, $K_2 = K_d$). Однако для MIMO-систем (например, дифференциального привода с двумя входами и связью бортов) матрица $\mathbf{K}$ содержит перекрёстные коэффициенты, которые физически невозможно подобрать классическим SISO-PID.

### Почему Pole Placement редко используют напрямую?

Хотя размещение полюсов (например, по формуле Аккермана или методу Кауцкого–Николса `scipy.signal.place_poles`) теоретически мощно, на практике у него есть три серьёзных недостатка:
1. Для систем 4-го или 6-го порядка инженер не знает, **куда именно** ставить 6 полюсов, чтобы не перегрузить моторы.
2. Метод никак не учитывает цену управления: если поставить полюсы слишком быстро, матрица $\mathbf{K}$ потребует 500 В на входе, мотор уйдёт в насыщение ($12\text{ В}$), и вся линейная теория рассыплется.
3. Для MIMO-систем ($m > 1$) выбор $\mathbf{K}$ для заданного набора полюсов **не единственен** — остаётся произвол в выборе собственных векторов.

Решением всех трёх проблем является **LQR — линейно-квадратичный регулятор**.

---

## 10.2. Линейно-квадратичный регулятор (LQR)

Идея LQR (Р. Калман, 1960) проста и гениальна: вместо того чтобы гадать, где разместить полюсы, инженер задаёт **квадратичный функционал стоимости (cost function)** $J$, который численно штрафует систему за две вещи:
- **Ошибку состояния** (отклонение $\mathbf{x}_k$ от цели).
- **Затраты управления** (величину управляющего напряжения $\mathbf{u}_k$).

Для бесконечного горизонта в дискретном времени минимизируется сумма:

$$
J = \sum_{k=0}^{\infty} \left( \mathbf{x}_k^T \mathbf{Q} \mathbf{x}_k + \mathbf{u}_k^T \mathbf{R} \mathbf{u}_k \right)
$$

Где:
- $\mathbf{Q} \in \mathbb{R}^{n \times n}$ — симметричная положительно полуопределённая матрица весов состояния ($\mathbf{Q} = \mathbf{Q}^T \succeq 0$).
- $\mathbf{R} \in \mathbb{R}^{m \times m}$ — симметричная положительно определённая матрица весов управления ($\mathbf{R} = \mathbf{R}^T \succ 0$).

```mermaid
flowchart TD
    COST["Функционал стоимости J = sum(x^T Q x + u^T R u)"] --> Q["Матрица Q (n x n)<br/>Штраф за ошибки состояния"]
    COST --> R["Матрица R (m x m)<br/>Штраф за напряжение u"]
    Q --> DARE["Решение DARE<br/>Поиск матрицы P"]
    R --> DARE
    MODEL["Дискретная модель (A_d, B_d)"] --> DARE
    DARE --> K["Оптимальная матрица K"]
    K --> LAW["u_k = K (r_k - x_k) + u_ff"]
```

### Дискретное алгебраическое уравнение Риккати (DARE)

Минимум функционала $J$ достигается при линейной обратной связи $\mathbf{u}_k = -\mathbf{K}\mathbf{x}_k$, где оптимальная матрица усиления $\mathbf{K}$ вычисляется через решение **дискретного алгебраического уравнения Риккати (DARE — Discrete-time Algebraic Riccati Equation)**:

$$
\mathbf{P} = \mathbf{A}_d^T \mathbf{P} \mathbf{A}_d - \mathbf{A}_d^T \mathbf{P} \mathbf{B}_d \left( \mathbf{R} + \mathbf{B}_d^T \mathbf{P} \mathbf{B}_d \right)^{-1} \mathbf{B}_d^T \mathbf{P} \mathbf{A}_d + \mathbf{Q}
$$

Найдя единственную положительно определённую матрицу $\mathbf{P}$ (стоимость-до-цели, *cost-to-go*: $J^*(\mathbf{x}_0) = \mathbf{x}_0^T \mathbf{P} \mathbf{x}_0$), мы получаем оптимальную матрицу коэффициентов $\mathbf{K}$:

$$
\mathbf{K} = \left( \mathbf{R} + \mathbf{B}_d^T \mathbf{P} \mathbf{B}_d \right)^{-1} \mathbf{B}_d^T \mathbf{P} \mathbf{A}_d
$$

### Фундаментальные свойства LQR

1. **Гарантированная устойчивость:** если $(\mathbf{A}_d, \mathbf{B}_d)$ стабилизируема и $(\mathbf{A}_d, \mathbf{Q}^{1/2})$ детектируема, замкнутая система $\mathbf{A}_d - \mathbf{B}_d\mathbf{K}$ **гарантированно асимптотически устойчива**.
2. **Внутренние запасы устойчивости:** в непрерывном времени LQR гарантирует бесконечный верхний запас по амплитуде (gain margin $\infty$), нижний запас по амплитуде не хуже $0.5$ ($-6\text{ дБ}$) и запас по фазе не менее $60^\circ$. В дискретном времени эти запасы несколько снижаются при увеличении $\Delta t$, но остаются превосходными.
3. **Масштабируемость:** умножение обеих матриц $\mathbf{Q}$ и $\mathbf{R}$ на одно и то же положительное число $c > 0$ **не меняет** матрицу $\mathbf{K}$ — важен только баланс между ними.
4. **Конечный горизонт (Finite-Horizon LQR) и сходимость к DARE:** если минимизировать стоимость на конечном горизонте $k = 0 \dots N-1$, то оптимальная матрица $\mathbf{K}_k$ зависит от времени и вычисляется **обратным проходом (backward Riccati recursion)** от $k = N$ к $k = 0$:

$$
\mathbf{P}_k = \mathbf{Q} + \mathbf{A}_d^T \mathbf{P}_{k+1} \mathbf{A}_d - \mathbf{A}_d^T \mathbf{P}_{k+1} \mathbf{B}_d \left( \mathbf{R} + \mathbf{B}_d^T \mathbf{P}_{k+1} \mathbf{B}_d \right)^{-1} \mathbf{B}_d^T \mathbf{P}_{k+1} \mathbf{A}_d
$$

При $N \to \infty$ последовательность $\mathbf{P}_k$ быстро (обычно за 20–50 итераций) сходится к стационарному решению DARE $\mathbf{P}_\infty$. Это, кстати, даёт простейший численный алгоритм решения DARE даже на микроконтроллере без сложных разложений Шура!

### Сравнение PID, Pole Placement и LQR

| Критерий | Классический PID | Pole Placement | LQR |
| :--- | :--- | :--- | :--- |
| **Тип систем** | SISO (1 вход, 1 выход) | SISO и MIMO | SISO и MIMO |
| **Настройка параметров** | $K_p, K_i, K_d$ (эмпирически) | Координаты $n$ полюсов | Физические допуски $q_i, r_j$ (Брайсон) |
| **Учёт цены напряжения** | Нет | Нет (риск насыщения) | **Явный штраф** через матрицу $\mathbf{R}$ |
| **Гарантия запасов устойчивости** | Нет | Нет | **Да** (минимум $60^\circ$ в непрерывном времени) |
| **Требование к модели** | Не обязательна | Точные $\mathbf{A}_d, \mathbf{B}_d$ | Точные $\mathbf{A}_d, \mathbf{B}_d$ (SysId) |

---

## 10.3. Выбор весов Q и R: правило Брайсона (Bryson's Rule)

Как инженеру выбрать числа в матрицах $\mathbf{Q}$ и $\mathbf{R}$ без слепого перебора? В 1960-х Артур Брайсон предложил интуитивный метод нормализации по **максимально допустимым отклонениям** (*maximum acceptable errors*).

Мы задаём диагональные матрицы:

$$
\mathbf{Q} = \operatorname{diag}\left( \frac{1}{q_1^2}, \frac{1}{q_2^2}, \dots, \frac{1}{q_n^2} \right), \qquad
\mathbf{R} = \operatorname{diag}\left( \frac{1}{r_1^2}, \frac{1}{r_2^2}, \dots, \frac{1}{r_m^2} \right)
$$

где:
- $q_i$ — максимальная допустимая ошибка $i$-й переменной состояния (в тех же единицах, что и $x_i$);
- $r_j$ — максимальное допустимое управляющее воздействие $j$-го канала (например, $12\text{ В}$ для мотора FRC/FTC).

**Физический смысл:** квадрат отношения $(x_i / q_i)^2$ делает все слагаемые в функционале $J$ безразмерными! Когда ошибка положения равна $q_1$, её вклад в стоимость равен $1.0$ — ровно столько же, сколько вклад от полного напряжения батареи $u = r_1 = 12\text{ В}$.

### Практическая таблица настроек по правилу Брайсона (FRC / FTC)

| Механизм | Вектор $\mathbf{x}$ | Типичный вектор $q$ (допуск ошибки) | Вектор $r$ (макс. вход) | Инженерная интуиция |
| :--- | :--- | :--- | :--- | :--- |
| **Маховик** | $[\omega]$ (рад/с) | $[8.0]$ рад/с ($\approx 76\text{ RPM}$) | $[12.0]$ В | Меньше $q$ $\to$ агрессивнее восстановление после выстрела |
| **Лифт** | $[h, \dot{h}]$ (м, м/с) | $[0.02\text{ м}, \; 0.25\text{ м/с}]$ | $[12.0]$ В | Увеличение $q_{\dot{h}}$ уменьшает демпфирование (быстрее, но возможен перелёт) |
| **Рука** | $[\theta, \dot{\theta}]$ (рад, рад/с) | $[0.03\text{ рад}, \; 0.3\text{ рад/с}]$ | $[12.0]$ В | $0.03\text{ рад} \approx 1.7^\circ$ точности позиционирования |
| **Дифф. привод** | $[v_L, v_R]$ (м/с) | $[0.15\text{ м/с}, \; 0.15\text{ м/с}]$ | $[12.0, 12.0]$ В | Одинаковые $q$ обеспечивают симметрию бортов |

> **Как тюнить LQR на реальном роботе:**
> - Если механизм **слишком вялый** — **уменьшайте** соответствующий $q_i$ (увеличиваете штраф $1/q_i^2$).
> - Если механизм **дрожит или перелетает** — **увеличивайте** $q_i$ (или уменьшайте $q$ скорости, чтобы добавить демпфирования), либо **уменьшайте** $r_j$ (штрафуйте резкие броски напряжения).

---

## 10.4. Feedforward в пространстве состояний (Plant Inversion)

Обратная связь $\mathbf{u}_{\text{fb}} = \mathbf{K}(\mathbf{r}_k - \mathbf{x}_k)$ реагирует только на **уже возникшую** ошибку. Если мы хотим, чтобы лифт или маховик точно следовал за изменяющейся траекторией $\mathbf{r}_k \to \mathbf{r}_{k+1}$ без запаздывания и статической ошибки, необходимо добавить **упреждающее управление (Feedforward)** $\mathbf{u}_{\text{ff}}$.

### Обращение модели объекта (Plant Inversion Feedforward)

Из дискретного уравнения объекта для идеального следования $\mathbf{x}_k = \mathbf{r}_k$ и $\mathbf{x}_{k+1} = \mathbf{r}_{k+1}$ должно выполняться:

$$
\mathbf{r}_{k+1} = \mathbf{A}_d \mathbf{r}_k + \mathbf{B}_d \mathbf{u}_{\text{ff}, k}
$$

Отсюда выражаем $\mathbf{u}_{\text{ff}, k}$ через **псевдообратную матрицу Мура–Пенроуза** $\mathbf{B}_d^+$ (так как $\mathbf{B}_d$ обычно прямоугольная $n \times m$, где $n > m$):

$$
\mathbf{u}_{\text{ff}, k} = \mathbf{K}_{\text{ff}} \left( \mathbf{r}_{k+1} - \mathbf{A}_d \mathbf{r}_k \right), \qquad \mathbf{K}_{\text{ff}} = \mathbf{B}_d^+ = \left( \mathbf{B}_d^T \mathbf{B}_d \right)^{-1} \mathbf{B}_d^T
$$

В WPILib этот расчёт инкапсулирован в классе `LinearPlantInversionFeedforward`.

**Полный закон управления в пространстве состояний:**

$$
\mathbf{u}_k = \underbrace{\mathbf{K}(\mathbf{r}_k - \hat{\mathbf{x}}_k)}_{\text{LQR Feedback}} + \underbrace{\mathbf{K}_{\text{ff}}(\mathbf{r}_{k+1} - \mathbf{A}_d \mathbf{r}_k)}_{\text{Plant Inversion Feedforward}} + \underbrace{\mathbf{u}_{\text{nonlin}}(\hat{\mathbf{x}}_k)}_{\text{Гравитация / } k_S}
$$

Здесь $\mathbf{u}_{\text{nonlin}}$ компенсирует нелинейности, не вошедшие в линейную модель:
- для лифта: $k_G + k_S \operatorname{sign}(\dot{h}_{\text{ref}})$;
- для руки: $k_G \cos(\theta) + k_S \operatorname{sign}(\dot{\theta}_{\text{ref}})$.

### Важный нюанс: согласованность профиля $\mathbf{r}_k$

Если подать на вход `LinearPlantInversionFeedforward` скачок $\mathbf{r}_{k+1}$ (ступеньку), не сглаженный профилем движения (TrapezoidProfile / S-curve), то разность $\mathbf{r}_{k+1} - \mathbf{A}_d \mathbf{r}_k$ окажется огромной, и feedforward выдаст гигантский импульс напряжения! Всегда подавайте в $\mathbf{r}_k$ и $\mathbf{r}_{k+1}$ физически достижимую траекторию из генератора профилей движения (Глава 7).

---

## 10.5. Компенсация задержки в LQR (Latency Compensation)

В реальной системе между измерением энкодера и применением напряжения проходит задержка $\tau_d$ (обычно $1\text{--}2$ такта шины CAN + обработка). Если $\tau_d > 0$, матрица $\mathbf{K}$, рассчитанная для идеальной системы без задержки, может потерять запас по фазе и вызвать автоколебания.

WPILib предоставляет метод `latencyCompensate(plant, dt, inputDelaySeconds)`, который корректирует матрицу $\mathbf{K}$ напрямую:

$$
\mathbf{K}_{\text{comp}} = \mathbf{K} \left( \mathbf{I} + \mathbf{A}_d^{-1} \mathbf{B}_d \mathbf{K} \right)^{-1} \quad \text{(для } \tau_d = \Delta t \text{)}
$$

В общем случае для задержки $\tau_d$ (не обязательно кратной $\Delta t$) используется дискретизация матрицы $\mathbf{A}_{\text{cl}}$ и сдвиг усиления, позволяющий сохранить полюсы на месте при учёте фазового запаздывания. Подробнее работу с задержками мы разберём в Главе 12.

---

## 10.6. Интегральное действие в LQR (LQI — Linear-Quadratic Integrator)

Что делать, если в реальном лифте изменилась масса груза (робот поднял тяжёлый элемент игры), и модель $k_G$ перестала точно компенсировать гравитацию? У чистого LQR появится небольшая установившаяся ошибка (steady-state error).

Есть два классических решения:
1. **LQI (расширение состояния интегралом ошибки):** добавляем состояние $\mathbf{z}_{k+1} = \mathbf{z}_k + (\mathbf{r}_k - \mathbf{C}\mathbf{x}_k)\Delta t$ и решаем LQR для расширенной системы.
2. **Оценщик возмущения в наблюдателе (Disturbance Observer — предпочтительно в FRC/WPILib!):** добавляем в фильтр Калмана (Глава 11) состояние «неизвестная ошибка напряжения» $u_{\text{err}}$, и вычитаем её из команды: $u_{\text{final}} = u_{\text{LQR}} + u_{\text{ff}} - \hat{u}_{\text{err}}$. Этот подход работает быстрее LQI и не страдает от классического интегрального насыщения (windup).

---

## 10.7. Примеры кода: Python (NumPy/SciPy) и Java (WPILib)

### Python: расчёт LQR через DARE + Plant Inversion Feedforward + симуляция лифта

```python
import numpy as np
from scipy.linalg import expm, solve_discrete_are

# 1. Модель лифта
kV, kA, kG = 3.2, 0.25, 0.45
dt = 0.02

A = np.array([[0.0, 1.0],
              [0.0, -kV / kA]])
B = np.array([[0.0],
              [1.0 / kA]])

# Дискретизация (Ван Лоан)
M = np.zeros((3, 3))
M[:2, :2] = A
M[:2, 2:] = B
Md = expm(M * dt)
Ad, Bd = Md[:2, :2], Md[:2, 2:]

# 2. Веса Q и R по правилу Брайсона
q_pos = 0.02   # макс. ошибка положения: 2 см
q_vel = 0.25   # макс. ошибка скорости: 0.25 м/с
r_volts = 12.0 # макс. напряжение: 12 В

Q = np.diag([1.0 / q_pos**2, 1.0 / q_vel**2])
R = np.diag([1.0 / r_volts**2])

# 3. Решение DARE и вычисление K
P = solve_discrete_are(Ad, Bd, Q, R)
K = np.linalg.inv(R + Bd.T @ P @ Bd) @ (Bd.T @ P @ Ad)

# 4. Матрица Plant Inversion Feedforward
K_ff = np.linalg.pinv(Bd)

print("Оптимальная матрица K (аналог [Kp, Kd]):", K)
print("Полюсы замкнутой системы:", np.linalg.eigvals(Ad - Bd @ K))

# 5. Симуляция следования к высоте 1.0 м с ограничением напряжения [-12, 12] В
x = np.array([[0.0], [0.0]])
r = np.array([[1.0], [0.0]])  # Целевая точка (для примера ступенька)

for step in range(100):
    u_fb = K @ (r - x)
    # Для постоянной уставки r_{k+1} = r_k
    u_ff = K_ff @ (r - Ad @ r)
    u = np.clip(u_fb + u_ff, -12.0, 12.0)

    # Шаг физической модели (с неучтённым трением/нагрузкой = 0 для теста)
    x = Ad @ x + Bd @ u
    if step % 20 == 0:
        print(f"t={step*dt:.2f}s | h={x[0,0]:.3f} м | v={x[1,0]:.3f} м/с | u={u[0,0]:.2f} В")
```

### Java (WPILib): `LinearQuadraticRegulator` + `LinearPlantInversionFeedforward` + `TrapezoidProfile`

```java
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.LinearPlantInversionFeedforward;
import edu.wpi.first.math.controller.LinearQuadraticRegulator;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

public class LqrElevatorController {
    private static final double kDt = 0.020;
    private static final double kG = 0.45; // Компенсация гравитации, В

    private final LinearSystem<N2, N1, N2> m_plant;
    private final LinearQuadraticRegulator<N2, N1, N2> m_lqr;
    private final LinearPlantInversionFeedforward<N2, N1> m_feedforward;
    private final TrapezoidProfile m_profile;

    private TrapezoidProfile.State m_lastSetpoint = new TrapezoidProfile.State(0.0, 0.0);

    public LqrElevatorController() {
        m_plant = LinearSystemId.createElevatorSystem(
            DCMotor.getNEO(2), 6.0, 0.0254, 10.0
        );

        // В WPILib передаются напрямую qelms и relms (правило Брайсона применяется внутри!)
        m_lqr = new LinearQuadraticRegulator<>(
            m_plant,
            VecBuilder.fill(0.02, 0.25), // qelms: [допуск позиции (м), допуск скорости (м/с)]
            VecBuilder.fill(12.0),       // relms: [макс. напряжение (В)]
            kDt
        );

        // Компенсация задержки энкодера/CAN (~25 мс)
        m_lqr.latencyCompensate(m_plant, kDt, 0.025);

        m_feedforward = new LinearPlantInversionFeedforward<>(m_plant, kDt);
        m_profile = new TrapezoidProfile(new TrapezoidProfile.Constraints(2.0, 4.0));
    }

    public double calculateVoltage(double currentPosMeters, double currentVelMps, double goalMeters) {
        TrapezoidProfile.State goal = new TrapezoidProfile.State(goalMeters, 0.0);
        TrapezoidProfile.State nextSetpoint = m_profile.calculate(kDt, m_lastSetpoint, goal);

        var x = VecBuilder.fill(currentPosMeters, currentVelMps);
        var r = VecBuilder.fill(m_lastSetpoint.position, m_lastSetpoint.velocity);
        var nextR = VecBuilder.fill(nextSetpoint.position, nextSetpoint.velocity);

        double uFb = m_lqr.calculate(x, r).get(0, 0);
        double uFf = m_feedforward.calculate(r, nextR).get(0, 0);

        m_lastSetpoint = nextSetpoint;

        // Суммарное напряжение + гравитация + ограничение по батарее
        double voltage = uFb + uFf + kG;
        return Math.max(-12.0, Math.min(12.0, voltage));
    }
}
```

### C++ (WPILib `frc::LinearQuadraticRegulator`)

```cpp
#include <frc/controller/LinearQuadraticRegulator.h>
#include <frc/controller/LinearPlantInversionFeedforward.h>
#include <frc/system/plant/LinearSystemId.h>
#include <units/length.h>
#include <units/mass.h>
#include <units/time.h>

auto plant = frc::LinearSystemId::ElevatorSystem(
    frc::DCMotor::NEO(2), 6.0_kg, 0.0254_m, 10.0);

frc::LinearQuadraticRegulator<2, 1> lqr{
    plant,
    {0.02, 0.25},  // qelms (м, м/с)
    {12.0},        // relms (В)
    20_ms
};

frc::LinearPlantInversionFeedforward<2, 1> ff{plant, 20_ms};
```

---

## 10.8. Типичные ошибки при использовании LQR

1. **Передача $1/q^2$ вместо $q$ в WPILib.**
   В `scipy.linalg.solve_discrete_are` передаются сами матрицы $\mathbf{Q}$ и $\mathbf{R}$ (где на диагонали стоят $1/q_i^2$). А в конструкторе WPILib `LinearQuadraticRegulator` передаются **допустимые ошибки** `qelms` ($q_i$), и библиотека возводит их в степень $-2$ сама! Перепутав это, вы получите обратный эффект (уменьшение точности сделает регулятор бесконечно агрессивным).
2. **Слишком жёсткие веса `qelms` на шумном энкодере.**
   Если задать $q_{\text{pos}} = 0.001\text{ м}$ (1 мм), матрица $\mathbf{K}$ будет огромной. Шум дифференцирования скорости энкодера умножится на $K_2$ и вызовет высокочастотный «звон» мотора и его перегрев. Решение: либо ослабить `qelms`, либо оценивать скорость через фильтр Калмана (Глава 11).
3. **Забытый `TrapezoidProfile` при использовании `LinearPlantInversionFeedforward`.**
   Подача разрывной уставки в `ff.calculate(r, nextR)` создаёт пики напряжения до сотен вольт на одном такте.
4. **Игнорирование просадки напряжения батареи.**
   LQR рассчитывает управление в вольтах, но если контроллер мотора работает в режиме Duty Cycle (`[-1, 1]`), необходимо делить выходное напряжение на **текущее** измеренное напряжение батареи (`voltage / RobotController.getBatteryVoltage()`), либо использовать встроенную компенсацию напряжения (`enableVoltageCompensation(12.0)`).

---

## 10.9. Практические задачи

1. **Маховик на LQR.** Для маховика с $\mathbf{A} = [-1.5]$, $\mathbf{B} = [25.0]$, $\Delta t = 0.02\text{ с}$ рассчитайте в Python дискретную матрицу $\mathbf{K}$ для трёх вариантов допуска скорости: $q_\omega = 2, 10, 50\text{ рад/с}$ при $r = 12\text{ В}$. Сравните время установления и максимальное напряжение при старте с $0$ до $400\text{ рад/с}$.

2. **Свойство масштабирования.** Проверьте численно, что умножение $\mathbf{Q}$ и $\mathbf{R}$ на $100$ оставляет оптимальную матрицу $\mathbf{K}$ неизменной, но матрица $\mathbf{P}$ увеличивается ровно в $100$ раз. Объясните это аналитически из уравнения DARE.

3. **LQR как PD-регулятор.** Для лифта с $k_V = 3.2$, $k_A = 0.25$ вычислите матрицу $\mathbf{K} = [K_p, K_d]$ при $q = [0.02, 0.25]$, $r = [12.0]$. Затем уменьшите $q_{\text{vel}}$ до $0.05$ (увеличив штраф за ошибку скорости). Как изменились $K_p$ и $K_d$ и как сдвинулись полюсы замкнутой системы?

4. **Роль Feedforward.** В симуляции лифта из раздела 10.7 запустите движение по трапецеидальному профилю ($v_{\max} = 1.5\text{ м/с}$, $a_{\max} = 3.0\text{ м/с}^2$) сначала только с LQR, а затем с LQR + `PlantInversionFeedforward`. Измерьте максимальную ошибку слежения (tracking error) в обоих случаях.

5. **MIMO LQR для дифференциального привода.** Задайте параметры привода: $k_{V,\text{lin}} = 2.5$, $k_{A,\text{lin}} = 0.4$, $k_{V,\text{ang}} = 2.8$, $k_{A,\text{ang}} = 0.6$. Вычислите $2 \times 2$ матрицу $\mathbf{K}$ при $q = [0.1, 0.1]$ м/с и $r = [12, 12]$ В. Проанализируйте недиагональные элементы $\mathbf{K}$: почему при ошибке скорости только на левом борту регулятор подаёт небольшой корректирующий сигнал и на правый?
