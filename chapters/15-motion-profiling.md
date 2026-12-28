# Глава 15. Профилирование движения (Motion Profiling)

Подача ступенчатой уставки (step input) напрямую в PID-регулятор положения — например, мгновенное изменение цели с $0\text{ м}$ до $3\text{ м}$ — вызывает максимальное насыщение приводов в первый момент времени, пробуксовку колёс, резкий скачок тока (просадку напряжения батареи), механические удары в редукторах и сильное перерегулирование у цели.

**Профилирование движения (Motion Profiling)** решает эту задачу радикально: вместо одной конечной цели оно генерирует непрерывную, физически реализуемую функцию времени — **опорное состояние** $(x^*(t), v^*(t), a^*(t))$, которое учитывает ограничения скорости, ускорения и рывка (jerk) конкретного робота. Затем на каждом цикле управления регулятор (Feedforward + PID) отслеживает текущую точку профиля.

В этой главе мы разберём:
- 1D трапецеидальные профили (включая треугольный вырожденный случай и ненулевые граничные скорости);
- S-curve профили с ограничением рывка ($j_{\max}$);
- 2D параметризацию криволинейных траекторий по длине дуги ($s$) и временную параметризацию (Time Parameterization) с учётом центростремительного ускорения на поворотах;
- промышленные реализации генераторов профилей на Python (PyBricks), Java (WPILib / FTC) и C++.

---

## 15.1. Трапецеидальный профиль скорости (Trapezoidal Motion Profile)

Классический трапецеидальный профиль ограничивает два кинематических параметра:
- максимальную скорость $v_{\max} > 0$,
- максимальное ускорение $a_{\max} > 0$ (иногда разделяют ускорение $a_{\text{acc}}$ и торможение $a_{\text{dec}}$).

Профиль для перемещения на расстояние $D > 0$ с нулевыми начальной и конечной скоростями ($v_0 = v_f = 0$) состоит из трёх фаз:

1. **Фаза разгона** ($0 \le t < t_a$): постоянное ускорение $+a_{\max}$, скорость линейно растёт до $v_{\max}$:
   $$t_a = \frac{v_{\max}}{a_{\max}}, \qquad d_a = \frac{1}{2} a_{\max} t_a^2 = \frac{v_{\max}^2}{2 a_{\max}}$$
2. **Фаза крейсерской скорости** ($t_a \le t < t_a + t_c$): ускорение $a = 0$, скорость постоянна и равна $v_{\max}$:
   $$d_c = D - 2 d_a, \qquad t_c = \frac{d_c}{v_{\max}}$$
3. **Фаза торможения** ($t_a + t_c \le t \le T$): постоянное замедление $-a_{\max}$ до полной остановки:
   $$t_d = t_a, \qquad T = 2 t_a + t_c$$

### Вырожденный (треугольный) случай

Если дистанция $D$ слишком коротка, чтобы робот успел разогнаться до $v_{\max}$ и затормозить, выполняется условие:

$$D < \frac{v_{\max}^2}{a_{\max}}$$

В этом случае крейсерская фаза исчезает ($t_c = 0$), а профиль скорости становится **треугольным**. Пиковая достижимая скорость $v_{\text{peak}}$ и время разгона $t_a$ находятся из равенства $D = 2 \cdot \frac{1}{2} a_{\max} t_a^2 = a_{\max} t_a^2$:

$$t_a = t_d = \sqrt{\frac{D}{a_{\max}}}, \qquad v_{\text{peak}} = \sqrt{D \cdot a_{\max}}, \qquad T = 2\sqrt{\frac{D}{a_{\max}}}$$

### Общий случай с ненулевыми граничными скоростями ($v_0 \ne 0, v_f \ne 0$)

В реальном автономном периоде профиль часто перестраивается «на лету» (например, при смене цели во время движения или прохождении промежуточной точки). Пусть заданы $v_0, v_f$ (при $|v_0|, |v_f| \le v_{\max}$).

Минимальный путь, необходимый для разгона от $v_0$ до $v_{\max}$ и торможения до $v_f$:

$$d_{\text{ramp}} = \frac{v_{\max}^2 - v_0^2}{2 a_{\max}} + \frac{v_{\max}^2 - v_f^2}{2 a_{\max}}$$

Если $D \ge d_{\text{ramp}}$, профиль трапецеидальный с крейсерской скоростью $v_{\max}$. Если $D < d_{\text{ramp}}$, профиль треугольный с пиковой скоростью:

$$v_{\text{peak}} = \sqrt{a_{\max} D + \frac{v_0^2 + v_f^2}{2}}$$

> **Проверка физичности (Stopping Distance Check):** Если $v_0 > v_f$ и тормозной путь $\frac{v_0^2 - v_f^2}{2 a_{\max}} > D$, робот физически не сможет остановиться в точке $D$ с ограничением $a_{\max}$ — он неизбежно проскочит цель (overshoot), после чего профиль развернётся обратно. Алгоритм WPILib `TrapezoidProfile` обрабатывает и этот случай (так называемый «cutoff / overshoot branch»).

```mermaid
flowchart TD
    Start["Вход: D, v0, vf, v_max, a_max"] --> CheckSign{"D < 0?"}
    CheckSign -- "Да" --> Flip["Инвертировать знаки<br/>D, v0, vf"]
    CheckSign -- "Нет" --> CalcRamp["Вычислить d_ramp для v_max"]
    Flip --> CalcRamp
    CalcRamp --> Branch{"D >= d_ramp?"}
    Branch -- "Да (Трапеция)" --> Trap["t_a = (v_max - v0)/a_max<br/>t_c = (D - d_ramp)/v_max<br/>t_d = (v_max - vf)/a_max"]
    Branch -- "Нет (Треугольник)" --> Tri["v_peak = sqrt(a_max*D + (v0^2 + vf^2)/2)<br/>t_a = (v_peak - v0)/a_max<br/>t_c = 0, t_d = (v_peak - vf)/a_max"]
    Trap --> Sample["Выборка состояния x(t), v(t), a(t)"]
    Tri --> Sample
```

---

## 15.2. S-Curve профиль (ограничение рывка / Jerk-Limited Profile)

Главный недостаток трапецеидального профиля — **бесконечный рывок (jerk)** $j = \frac{da}{dt} = \pm\infty$ в точках переключения ускорения ($t = 0, t_a, t_a + t_c, T$). На практике мгновенный скачок ускорения вызывает:
- проскальзывание шин Mecanum и лёгких роботов WRO на старте;
- раскачку высоких мачт/лифтов в FRC и FTC (возбуждение собственной частоты конструкции);
- резкие пики тока и износ шестерён редуктора.

**S-Curve профиль** (7-сегментный полиномиальный профиль 3-й степени по положению) ограничивает производную ускорения величиной $j_{\max}$ ($\text{м/с}^3$).

### Семь фаз S-Curve профиля

| Фаза | Интервал | Рывок $j(t)$ | Ускорение $a(t)$ | Скорость $v(t)$ |
| :---: | :--- | :---: | :--- | :--- |
| **1** | Разгон: нарастание ускорения | $+j_{\max}$ | Линейно растёт $0 \to a_{\max}$ | Квадратично растёт |
| **2** | Разгон: постоянное ускорение | $0$ | Постоянно $+a_{\max}$ | Линейно растёт |
| **3** | Разгон: спад ускорения | $-j_{\max}$ | Линейно падает $a_{\max} \to 0$ | Плавно выходит на $v_{\max}$ |
| **4** | Крейсерское движение | $0$ | $0$ | Постоянна $v_{\max}$ |
| **5** | Торможение: нарастание замедления | $-j_{\max}$ | Линейно падает $0 \to -a_{\max}$ | Плавно начинает снижаться |
| **6** | Торможение: постоянное замедление | $0$ | Постоянно $-a_{\max}$ | Линейно падает |
| **7** | Торможение: спад замедления | $+j_{\max}$ | Линейно растёт $-a_{\max} \to 0$ | Плавно приходит в $0$ |

Длительность фаз изменения рывка (1, 3, 5, 7) при достижении полного ускорения $a_{\max}$:

$$t_j = \frac{a_{\max}}{j_{\max}}$$

Прирост скорости за две фазы рывка (1 и 3) составляет $\Delta v_j = a_{\max} t_j = \frac{a_{\max}^2}{j_{\max}}$.
- Если $v_{\max} \ge \frac{a_{\max}^2}{j_{\max}}$, фаза 2 существует и длится $t_a = \frac{v_{\max}}{a_{\max}} - t_j$.
- Если $v_{\max} < \frac{a_{\max}^2}{j_{\max}}$, ускорение не успевает достичь $a_{\max}$ (фазы 2 и 6 исчезают), а пиковое ускорение равно $a_{\text{peak}} = \sqrt{v_{\max} j_{\max}}$.

### Сравнение Trapezoidal и S-Curve профилей

| Критерий | Трапецеидальный профиль | S-Curve профиль |
| :--- | :--- | :--- |
| **Время прохождения $T$** | Минимальное (time-optimal) | Больше на $t_j \approx 0.1\text{–}0.25\text{ с}$ |
| **Пиковый рывок** | $\infty$ (скачок $a$) | Ограничен $j_{\max}$ |
| **Раскачка лифта / пробуксовка** | Высокая на резких $a_{\max}$ | Минимальная |
| **Где применять в спорте** | Быстрые короткие перебежки, шасси с низким ЦМ | Высокие лифты FRC/FTC, тяжёлые манипуляторы, скользкие поля |
| **Поддержка в библиотеках** | WPILib `TrapezoidProfile`, PyBricks | CTRE Phoenix 6 **Motion Magic** (`CruiseVelocity`, `Acceleration`, `Jerk`), Road Runner |

> **Инженерный лайфхак (CTRE Motion Magic):** В моторах Kraken X60 / Falcon 500 контроллер TalonFX умеет генерировать аппаратный 7-сегментный S-Curve профиль прямо внутри контроллера двигателя на частоте $1000\text{ Гц}$ (`MotionMagicConfigs.withMotionMagicJerk(...)`), разгружая главный процессор roboRIO.

---

## 15.3. 2D-параметризация траекторий по длине дуги и ограничения кривизны

В 2D-движении по полю геометрический путь задаётся параметрической кривой $\mathbf{p}(u) = [x(u), y(u)]^T$, где $u \in [0, 1]$ (например, кубический сплайн Эрмита или кривая Безье — подробнее в Главе 16).

Однако параметр $u$ **не пропорционален** пройденному расстоянию! Чтобы применить законы физики ($v, a$), путь сначала **перепараметризуют по длине дуги (Arc-Length Parameterization)** $s \in [0, S]$:

$$s(u) = \int_0^u \sqrt{\left(\frac{dx}{d\tau}\right)^2 + \left(\frac{dy}{d\tau}\right)^2} \, d\tau$$

В каждой дискретной точке пути $s_i$ (например, с шагом $\Delta s = 2\text{ см}$) вычисляется **знаковая кривизна (signed curvature)** $\kappa(s_i) = \frac{1}{R(s_i)}$:

$$\kappa(u) = \frac{x'(u) y''(u) - y'(u) x''(u)}{\left(x'(u)^2 + y'(u)^2\right)^{3/2}}$$

### Ограничение скорости по центростремительному ускорению

При движении по кривой радиуса $R = \frac{1}{|\kappa|}$ на робот действует центростремительное (боковое) ускорение:

$$a_c = \frac{v^2}{R} = v^2 |\kappa|$$

Чтобы шины не сорвались в боковой занос (а высокий робот не опрокинулся), центростремительное ускорение не должно превышать предел $a_{c,\max} = \mu g$ (обычно $2.0\text{–}4.0\text{ м/с}^2$ на ковре FRC и $1.5\text{–}2.5\text{ м/с}^2$ на резиновых плитках FTC). Отсюда получаем **верхнюю границу скорости в каждой точке траектории**:

$$v_{\text{limit}}(s) = \min\!\left(v_{\max}, \; \sqrt{\frac{a_{c,\max}}{|\kappa(s)| + \varepsilon}}\right)$$

Для дифференциального привода добавляется кинематическое ограничение на максимальную скорость внешнего колеса $v_{\text{wheel,max}}$:

$$v_{\text{outer}} = v \left(1 + \frac{L |\kappa|}{2}\right) \le v_{\text{wheel,max}} \implies v_{\text{kin}}(s) = \frac{v_{\text{wheel,max}}}{1 + \frac{L |\kappa(s)|}{2}}$$

### Алгоритм Forward–Backward Pass (Временная параметризация WPILib / Road Runner)

Зная предельно допустимую скорость $v_{\text{limit}}(s_i)$ в каждой точке $i = 0, \dots, N$, как найти максимально быстрый профиль $v(s_i)$, который гарантированно не нарушает ограничение продольного ускорения $a_{\max}$ ни на разгоне, ни на торможении?

Используется элегантный двухпроходный алгоритм **Forward–Backward Pass**:

1. **Прямой проход (Forward Pass, $i = 0 \to N-1$):**
   Ограничиваем максимальную скорость на разгоне из уравнения $v_{i+1}^2 = v_i^2 + 2 a_{\max} \Delta s_i$:
   $$v_0 = v_{\text{start}}, \qquad v_{i+1} = \min\!\left(v_{\text{limit}}(s_{i+1}), \; \sqrt{v_i^2 + 2 a_{\max} \Delta s_i}\right)$$

2. **Обратный проход (Backward Pass, $i = N-1 \to 0$):**
   Идём с конца траектории к началу и гарантируем, что робот успеет затормозить перед каждым крутым поворотом и перед финишем:
   $$v_N = \min(v_N, v_{\text{end}}), \qquad v_i = \min\!\left(v_i, \; \sqrt{v_{i+1}^2 + 2 a_{\max} \Delta s_i}\right)$$

3. **Интегрирование времени ($i = 0 \to N-1$):**
   По вычисленным скоростям $v_i$ восстанавливаем время $t_i$ и ускорение $a_i$ каждого узла:
   $$\Delta t_i = \frac{2 \Delta s_i}{v_i + v_{i+1}}, \qquad t_{i+1} = t_i + \Delta t_i, \qquad a_i = \frac{v_{i+1}^2 - v_i^2}{2 \Delta s_i}$$

Этот алгоритм (именно он лежит в основе `TrajectoryParameterizer` в WPILib и `TimeProfileGenerator` в Road Runner) работает за линейное время $O(N)$ и даёт **глобально оптимальный по времени** профиль для произвольной 2D-кривой!

---

## 15.4. Реализация генераторов профилей (Код)

### 1. Трапецеидальный генератор с Feedforward-приводом (Python, PyBricks для WRO)

```python
import umath


class TrapezoidalProfile1D:
    """1D трапецеидальный генератор профиля скорости (включая треугольный случай)."""

    def __init__(self, distance: float, v_max: float, a_max: float):
        self.sign = 1.0 if distance >= 0 else -1.0
        self.D = abs(distance)
        self.v_max = abs(v_max)
        self.a_max = abs(a_max)

        # Проверка на треугольный (вырожденный) случай
        d_ramp = (self.v_max ** 2) / self.a_max
        if self.D >= d_ramp:
            self.t_acc = self.v_max / self.a_max
            self.v_peak = self.v_max
            self.t_cruise = (self.D - d_ramp) / self.v_max
        else:
            self.t_acc = umath.sqrt(self.D / self.a_max)
            self.v_peak = self.a_max * self.t_acc
            self.t_cruise = 0.0

        self.t_dec = self.t_acc
        self.total_time = self.t_acc + self.t_cruise + self.t_dec

    def sample(self, t: float) -> tuple[float, float, float]:
        """Возвращает (position, velocity, acceleration) в момент времени t."""
        if t <= 0.0:
            return 0.0, 0.0, 0.0
        if t >= self.total_time:
            return self.sign * self.D, 0.0, 0.0

        if t < self.t_acc:
            # Фаза разгона
            a = self.a_max
            v = a * t
            x = 0.5 * a * t * t
        elif t < self.t_acc + self.t_cruise:
            # Фаза крейсерской скорости
            dt = t - self.t_acc
            a = 0.0
            v = self.v_peak
            x = 0.5 * self.a_max * (self.t_acc ** 2) + self.v_peak * dt
        else:
            # Фаза торможения
            t_rem = self.total_time - t
            a = -self.a_max
            v = self.a_max * t_rem
            x = self.D - 0.5 * self.a_max * (t_rem ** 2)

        return self.sign * x, self.sign * v, self.sign * a
```

### 2. Двухпроходный параметризатор 2D-траектории по кривизне (C++)

```cpp
#include <vector>
#include <cmath>
#include <algorithm>

struct TrajectoryNode {
    double s;         // длина дуги (м)
    double x, y;      // координаты (м)
    double heading;   // касательный угол (рад)
    double curvature; // кривизна kappa (1/м)
    double v;         // вычисленная скорость (м/с)
    double a;         // продольное ускорение (м/с^2)
    double t;         // время (с)
};

void parameterizeTrajectory(
        std::vector<TrajectoryNode>& path,
        double v_max,
        double a_max,
        double a_centripetal_max,
        double v_start = 0.0,
        double v_end = 0.0) {

    const size_t n = path.size();
    if (n < 2) return;

    // 1. Ограничение по максимальной и центростремительной скорости
    for (auto& pt : path) {
        double v_curve = (std::abs(pt.curvature) > 1e-6)
            ? std::sqrt(a_centripetal_max / std::abs(pt.curvature))
            : v_max;
        pt.v = std::min(v_max, v_curve);
    }

    // 2. Forward Pass (ограничение разгона)
    path[0].v = std::min(path[0].v, v_start);
    for (size_t i = 0; i + 1 < n; ++i) {
        double ds = path[i + 1].s - path[i].s;
        double v_reach = std::sqrt(path[i].v * path[i].v + 2.0 * a_max * ds);
        path[i + 1].v = std::min(path[i + 1].v, v_reach);
    }

    // 3. Backward Pass (ограничение торможения)
    path[n - 1].v = std::min(path[n - 1].v, v_end);
    for (size_t i = n - 1; i > 0; --i) {
        double ds = path[i].s - path[i - 1].s;
        double v_brake = std::sqrt(path[i].v * path[i].v + 2.0 * a_max * ds);
        path[i - 1].v = std::min(path[i - 1].v, v_brake);
    }

    // 4. Восстановление времени t и ускорения a
    path[0].t = 0.0;
    for (size_t i = 0; i + 1 < n; ++i) {
        double ds = path[i + 1].s - path[i].s;
        double v_avg = 0.5 * (path[i].v + path[i + 1].v);
        double dt = (v_avg > 1e-6) ? (ds / v_avg) : 0.0;
        path[i + 1].t = path[i].t + dt;
        path[i].a = (ds > 1e-9)
            ? (path[i + 1].v * path[i + 1].v - path[i].v * path[i].v) / (2.0 * ds)
            : 0.0;
    }
    path[n - 1].a = 0.0;
}
```

### 3. Использование `TrapezoidProfile` + Feedforward для лифта/шасси (Java, WPILib)

```java
package frc.robot.subsystems;

import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

public class ProfiledElevatorController {
    private static final double DT = 0.02;

    private final TrapezoidProfile profile;
    private final ElevatorFeedforward ff;
    private final PIDController pid;

    private TrapezoidProfile.State setpoint = new TrapezoidProfile.State(0.0, 0.0);
    private TrapezoidProfile.State goal = new TrapezoidProfile.State(0.0, 0.0);

    public ProfiledElevatorController(double maxVelMps, double maxAccelMps2) {
        this.profile = new TrapezoidProfile(
                new TrapezoidProfile.Constraints(maxVelMps, maxAccelMps2));
        // Константы из SysId: kS, kG, kV, kA
        this.ff = new ElevatorFeedforward(0.18, 0.45, 3.20, 0.12);
        this.pid = new PIDController(12.0, 0.0, 0.25);
    }

    public void setGoalHeight(double targetMeters) {
        this.goal = new TrapezoidProfile.State(targetMeters, 0.0);
    }

    /**
     * Вызывается каждые 20 мс. Возвращает напряжение на мотор (В).
     */
    public double calculateVoltage(double measuredHeightM) {
        TrapezoidProfile.State nextSetpoint = profile.calculate(DT, setpoint, goal);

        // Численное ускорение между текущим и следующим шагом профиля
        double accel = (nextSetpoint.velocity - setpoint.velocity) / DT;

        double ffVolts = ff.calculate(nextSetpoint.velocity, accel);
        double pidVolts = pid.calculate(measuredHeightM, nextSetpoint.position);

        setpoint = nextSetpoint;
        return ffVolts + pidVolts;
    }
}
```

---

## 15.5. Разбор типичных инженерных ошибок

1. **Завышенные $v_{\max}$ и $a_{\max}$ (недостижимый профиль).**
   *Симптом:* робот отстаёт от профиля на разгоне, а в конце траектории пролетает мимо цели (overshoot), потому что PID пытается «догнать» убежавшую уставку.
   *Причина:* $v_{\max}$ задан равным теоретической скорости холостого хода мотора (free speed), без учёта трения, массы и просадки батареи до $11.5\text{ В}$.
   *Решение:* задавать $v_{\max} \le 0.80\text{–}0.85 \cdot v_{\text{free}}$ и измерять реальное $a_{\max}$ на поле без пробуксовки (для FRC Swerve обычно $a_{\max} \approx 3.0\text{–}4.5\text{ м/с}^2$).

2. **Сброс `setpoint` на измеренную позицию на каждом цикле.**
   *Симптом:* профиль «залипает» или экспоненциально ползёт к цели, так и не достигая $v_{\max}$.
   *Причина:* передача `new State(measuredPos, measuredVel)` в `profile.calculate()` на каждом шаге вместо хранения предыдущего `setpoint`. При наличии трения робот слегка отстаёт, и профиль каждый раз пересчитывается с меньшей скорости.
   *Решение:* инициализировать `setpoint` измеренным состоянием **только один раз** при старте команды (`initialize()`), а в цикле передавать предыдущий `setpoint`.

3. **Отсутствие Feedforward при отслеживании профиля.**
   *Симптом:* робот следует за профилем с постоянным запаздыванием (tracking lag) $\Delta x \approx \frac{v}{k_p}$.
   *Причина:* чистый P-регулятор способен выдать ненулевое напряжение, только если существует ненулевая ошибка положения.
   *Решение:* всегда использовать связку **Feedforward ($k_S \operatorname{sign}(v^*) + k_V v^* + k_A a^*$) + PID**. Feedforward даёт ~90–95% необходимого напряжения, а PID лишь парирует возмущения.

4. **Игнорирование продольного и поперечного трения на поворотах (круг трения / Friction Circle).**
   *Симптом:* на входе в крутой поворот робот одновременно тормозит и поворачивает, в результате чего срывается в занос, хотя по отдельности $|a_t| \le a_{\max}$ и $|a_c| \le a_{c,\max}$.
   *Причина:* полное ускорение ограничено кругом трения $\sqrt{a_t^2 + a_c^2} \le \mu g$.
   *Решение:* в Forward–Backward Pass ограничивать продольное ускорение величиной $a_t \le a_{\max}\sqrt{1 - (a_c / a_{c,\max})^2}$ (или задавать запас $20\text{–}30\%$ по $a_{c,\max}$).

5. **Деление на ноль при нулевой скорости на старте/финише в Forward–Backward Pass.**
   *Симптом:* `NaN` или `Infinity` в массиве времён $t_i$.
   *Причина:* если два соседних узла имеют $v_i = v_{i+1} = 0$, вычисление $\Delta t_i = \frac{2\Delta s_i}{v_i + v_{i+1}}$ даёт деление на ноль.
   *Решение:* проверять $v_{\text{avg}} < 10^{-6}$ или использовать точную кинематическую формулу $\Delta t_i = \frac{v_{i+1} - v_i}{a_i}$ при $a_i \ne 0$.

---

## 15.6. Практические задачи

1. **Трапеция или треугольник?** Робот WRO должен проехать $D = 0.80\text{ м}$ с ограничениями $v_{\max} = 1.2\text{ м/с}$ и $a_{\max} = 2.0\text{ м/с}^2$ ($v_0 = v_f = 0$). Определите тип профиля (трапецеидальный или треугольный), пиковую скорость $v_{\text{peak}}$ и полное время движения $T$.
2. **Расчёт 7-сегментного S-Curve профиля.** Для лифта FRC заданы $D = 1.5\text{ м}$, $v_{\max} = 2.0\text{ м/с}$, $a_{\max} = 4.0\text{ м/с}^2$, $j_{\max} = 20.0\text{ м/с}^3$. Вычислите длительность фазы нарастания ускорения $t_j$, фазы постоянного ускорения $t_a$, крейсерской фазы $t_c$ и полное время подъёма $T$. На сколько секунд S-Curve медленнее обычной трапеции при тех же $v_{\max}, a_{\max}$?
3. **Центростремительное ограничение скорости.** Swerve-робот движется по дуге окружности радиусом $R = 0.75\text{ м}$. Максимальная линейная скорость $v_{\max} = 4.5\text{ м/с}$, предел бокового ускорения на ковре $a_{c,\max} = 3.0\text{ м/с}^2$. До какой скорости параметризатор должен снизить скорость на этой дуге? Какое расстояние потребуется для торможения с $4.5\text{ м/с}$ до этой скорости при $a_{\max} = 3.5\text{ м/с}^2$?
4. **Кинематическое ограничение дифференциального привода на дуге.** Танковый робот FRC с шириной колеи $L = 0.60\text{ м}$ и максимальной скоростью колеса $v_{\text{wheel,max}} = 4.0\text{ м/с}$ входит в поворот с кривизной $\kappa = 1.0\text{ м}^{-1}$. Какова максимально допустимая линейная скорость центра робота $v$, чтобы внешнее колесо не ушло в насыщение?
5. **Оценка тормозного пути при перепланировании.** Робот движется со скоростью $v_0 = 3.0\text{ м/с}$ к цели, до которой осталось $D = 1.0\text{ м}$. При ограничении торможения $a_{\max} = 3.5\text{ м/с}^2$ успеет ли робот остановиться точно в цели? Если нет — на сколько метров он её проскочит?
