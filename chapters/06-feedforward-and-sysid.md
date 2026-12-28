# Глава 6. Feedforward-управление и системная идентификация (SysId)

Одной из главных вех перехода от любительской робототехники к инженерному уровню является осознание фундаментального ограничения PID-регулятора: **PID — это реактивный контроллер**. Он способен выдать управляющее воздействие только **после того, как ошибка уже возникла**.

Если маховик шутера должен крутиться со скоростью $5000\text{ об/мин}$ (для чего требуется $8.5\text{ В}$), чистому пропорциональному регулятору нужна постоянная ненулевая ошибка, чтобы удерживать эти $8.5\text{ В}$. Если лифт весит $8\text{ кг}$ и для его удержания против силы тяжести нужно $1.1\text{ В}$, PID-регулятор обязан «провиснуть» ниже цели, чтобы создать это напряжение.

Решение — **упреждающее управление** (*Feedforward*, FF), основанное на физической модели механизма, параметры которой находятся с помощью **системной идентификации** (*System Identification*, SysId).

---

## 6.1. Физический вывод модели Feedforward для DC-мотора

В основе большинства механизмов WRO, FTC и FRC лежит коллекторный или бесколлекторный двигатель постоянного тока (NEO, Kraken X60, goBILDA Yellow Jacket, LEGO Technic Large Motor).

Уравнение электрической цепи якоря (пренебрегая малой индуктивностью $L \frac{dI}{dt}$):

$$V = I R + \frac{\omega}{K_v}$$

где $V$ — подаваемое напряжение, $I$ — ток якоря, $R$ — внутреннее сопротивление, $\omega$ — угловая скорость вала, $K_v$ — скоростная константа двигателя.

Электромагнитный момент двигателя пропорционален току: $\tau = K_t I$. С другой стороны, по второму закону Ньютона для вращательного движения:

$$\tau = J \dot{\omega} + \tau_{\text{friction}} + \tau_{\text{gravity}}$$

где $J$ — приведённый момент инерции, $\tau_{\text{friction}}$ — момент сухого (кулоновского) трения, $\tau_{\text{gravity}}$ — момент от силы тяжести.

Подставив $I = \tau / K_t$ в уравнение напряжения, получаем точную линейную модель требуемого напряжения:

$$V = \underbrace{\frac{R}{K_t}\tau_{\text{friction}} \cdot \operatorname{sgn}(\omega)}_{k_S \operatorname{sgn}(v)} + \underbrace{\frac{1}{K_v} \cdot \omega}_{k_V v} + \underbrace{\frac{R J}{K_t} \cdot \dot{\omega}}_{k_A a} + \underbrace{\frac{R}{K_t}\tau_{\text{gravity}}}_{u_{\text{grav}}}$$

Переходя к произвольным единицам механизма (метры, радианы, обороты) через передаточное отношение редуктора, мы получаем универсальные уравнения Feedforward.

---

## 6.2. Канонические модели Feedforward для механизмов робота

### 1. Горизонтальный механизм / Трансмиссия / Маховик (`SimpleMotorFeedforward`)

$$u_{\text{ff}}(v, a) = k_S \cdot \operatorname{sgn}(v) + k_V \cdot v + k_A \cdot a$$

- $k_S$ (В) — **статическое трение** (*static gain*): минимальное напряжение, необходимое, чтобы преодолеть сухое трение покоя и стронуть механизм с места.
- $k_V$ ($\text{В}\cdot\text{с/м}$ или $\text{В}\cdot\text{с/рад}$) — **скоростная константа** (*velocity gain*): напряжение, необходимое для поддержания единичной постоянной скорости (преодоление противо-ЭДС и вязкого трения).
- $k_A$ ($\text{В}\cdot\text{с}^2/\text{м}$ или $\text{В}\cdot\text{с}^2/\text{рад}$) — **инерционная константа** (*acceleration gain*): напряжение, необходимое для создания единичного ускорения.

### 2. Вертикальный или наклонный лифт (`ElevatorFeedforward`)

Сила тяжести действует постоянно и не зависит от высоты каретки:

$$u_{\text{ff}}(v, a) = k_S \cdot \operatorname{sgn}(v) + k_G + k_V \cdot v + k_A \cdot a$$

где $k_G$ (В) — **гравитационная константа** (*gravity gain*). Для наклонного лифта с углом наклона $\alpha$ к горизонту $k_G$ уже включает множитель $\sin(\alpha)$, так как угол постоянен.

> **Нюанс:** если на лифте установлена газовая пружина или пружина постоянной силы (*constant-force spring*), она частично или полностью компенсирует вес, и измеренное значение $k_G$ окажется близким к нулю (или даже отрицательным при перекомпенсации!).

### 3. Поворотная рука (`ArmFeedforward`)

Для однозвенного манипулятора длиной $L$ плечо силы тяжести меняется по косинусу угла $\theta$, отсчитываемого от **горизонтали** ($\theta = 0$ — рука вытянута горизонтально, момент тяжести максимален; $\theta = \pm \frac{\pi}{2}$ — рука вертикально вверх/вниз, момент равен нулю):

$$u_{\text{ff}}(\theta, \dot{\theta}, \ddot{\theta}) = k_S \cdot \operatorname{sgn}(\dot{\theta}) + k_G \cos(\theta) + k_V \dot{\theta} + k_A \ddot{\theta}$$

| Механизм | Уравнение Feedforward | Физический смысл $k_G$ | Критическое требование к датчику |
| :--- | :--- | :--- | :--- |
| Маховик / Колесо | $k_S \operatorname{sgn}(v) + k_V v + k_A a$ | $0$ | Стабильная оценка скорости $v$ |
| Лифт | $k_S \operatorname{sgn}(v) + k_G + k_V v + k_A a$ | Константа (В) | Знак «+» вверх (против гравитации) |
| Поворотная рука | $k_S \operatorname{sgn}(\dot{\theta}) + k_G \cos(\theta) + k_V \dot{\theta} + k_A \ddot{\theta}$ | Макс. удержание на горизонте (В) | Абсолютный ноль $\theta = 0$ строго на горизонте! |

---

## 6.3. Архитектура 2-DOF: правильное объединение FF + PID

Объединение Feedforward и PID образует систему управления с **двумя степенями свободы** (*Two-Degree-of-Freedom Control*, 2-DOF):

$$u(t) = u_{\text{ff}}(r, \dot{r}, \ddot{r}) + u_{\text{pid}}(r - y)$$

```mermaid
flowchart LR
    PROF["Профиль движения r(t), v_ref(t), a_ref(t)"] --> FF["Модель Feedforward: kS*sgn(v) + kG + kV*v + kA*a"]
    PROF -->|"r(t)"| SUM((" + / - "))
    SUM -->|"e(t)"| PID["PID (обычно P + D, Ki = 0)"]
    FF -->|"u_ff (90-95% усилия)"| ADD((" + "))
    PID -->|"u_fb (5-10% коррекции)"| ADD
    ADD -->|"u_total (Вольты)"| SAT["Clamp [-12V, +12V]"]
    SAT --> PLANT["Механизм"]
    PLANT -->|"y(t)"| SUM
```

### Главные инженерные правила связки FF + PID

1. **FF всегда считается по УСТАВКЕ ($\dot{r}, \ddot{r}$), а не по измерению ($\dot{y}, \ddot{y}$)!**
   Исключение — угол $\theta$ в $\cos(\theta)$ для `ArmFeedforward`: допустимо использовать измеренный угол $\theta_{\text{meas}}$ (особенно если рука может отклоняться от уставки под нагрузкой), но скорость и ускорение для $k_S, k_V, k_A$ должны браться из целевого профиля.
2. **Одинаковые физические единицы.** Если $k_V$ измерен в $\text{В}\cdot\text{с/рад}$, то и скорость $v$, и выход PID должны быть в **Вольтах** (а не в безразмерном duty cycle `[-1, 1]`).
3. **Занулите $K_i$.** При точно идентифицированном Feedforward статическая ошибка гравитации и скорости уже скомпенсирована. Интегратор больше не нужен для удержания — его отключение избавляет систему от windup и фазового лага.
4. **Роль PID меняется:** при 2-DOF управлении FF берёт на себя 90–95% работы, а PID лишь подчищает неточности модели (изменение веса груза, просадку напряжения, порыв ветра, неравномерность трения). Коэффициенты $K_p$ и $K_d$ становятся значительно мягче и устойчивее.

---

## 6.4. Системная идентификация (SysId) в FRC

В экосистеме FRC WPILib предоставляет встроенный инструмент `SysIdRoutine`, который автоматически проводит 4 стандартизированных теста (вперёд и назад) и записывает лог (`.wpilog`), анализируемый затем в приложении **WPILib SysId**.

### Два типа тестов SysId

1. **Квазистатический тест (Quasistatic Ramp Test):**
   Напряжение линейно и очень медленно наращивается от $0$ с темпом $0.5–1.0\text{ В/с}$. Поскольку ускорение $a \approx 0$, слагаемое $k_A a$ исчезает:
   $$V \approx k_S \operatorname{sgn}(v) + k_G + k_V v$$
   Этот тест с высокой точностью отделяет $k_S$, $k_G$ и $k_V$.

2. **Динамический тест (Dynamic Step Test):**
   На мотор подаётся резкая ступенька постоянного напряжения (например, $V_{\text{step}} = 7\text{ В}$ для трансмиссии или $3–4\text{ В}$ для лифта). В первые доли секунды ускорение $a$ велико, что позволяет точно определить $k_A$.

Для каждого типа выполняется прогон в прямом (`kForward`) и обратном (`kReverse`) направлениях. Разница между прямым и обратным ходом для лифта позволяет мгновенно разделить $k_S$ и $k_G$:

$$V_{\text{up}} = k_G + k_S + k_V v, \qquad V_{\text{down}} = k_G - k_S - k_V |v|$$

### Проверка качества фиттинга (Goodness of Fit)

После загрузки лога в SysId обязательно проверьте метрики:
- **$R^2$ (коэффициент детерминации):** для хорошего механизма $R^2 > 0.98$. Если $R^2 < 0.90$, ищите механический люфт, проскальзывание, неверный знак энкодера или слишком сильное сглаживание скорости.
- **RMSE (среднеквадратичная ошибка по напряжению):** обычно $< 0.25\text{ В}$.
- **Отрицательные $k_S, k_V, k_A$:** физически невозможны! Если SysId выдал $k_A < 0$, значит, в логе есть задержка между напряжением и скоростью (например, фильтр на энкодере или пробуксовка колёс).

---

## 6.5. Ручной сбор данных и линейная регрессия (OLS) для FTC и WRO

В FTC и WRO нет готового приложения WPILib SysId, но математика идентификации элементарна — это обычная **множественная линейная регрессия** (метод наименьших квадратов, *Ordinary Least Squares*, OLS).

### Экспресс-метод «вручную за 3 минуты» (без регрессии)

Для лифта или руки достаточно телеметрии напряжения $V$ и скорости $v$:
1. **Нахождение $k_S$ и $k_G$ для лифта:**
   - Медленно поднимайте напряжение вверх, пока лифт едва не начнёт двигаться вверх: запишите $V_{\text{up}}$.
   - Начните с удержания и медленно снижайте напряжение, пока лифт едва не начнёт опускаться вниз: запишите $V_{\text{down}}$.
   - Тогда:
     $$k_G = \frac{V_{\text{up}} + V_{\text{down}}}{2}, \qquad k_S = \frac{V_{\text{up}} - V_{\text{down}}}{2}$$
2. **Нахождение $k_V$:**
   Подайте постоянное напряжение $V_{\text{const}}$ (например, $6\text{ В}$) и дождитесь установившейся скорости $v_{\text{ss}}$ ($a = 0$):
   $$k_V = \frac{V_{\text{const}} - k_S - k_G}{v_{\text{ss}}}$$
3. **Нахождение $k_A$:**
   На этапе разгона при ступеньке напряжения измерьте ускорение $a = \Delta v / \Delta t$:
   $$k_A = \frac{V_{\text{step}} - k_S - k_G - k_V v}{a}$$

### Точный метод: матричная регрессия OLS

Соберите в CSV-файл $N$ строк данных `(t, voltage, velocity, angle)` во время плавного разгона и ступенчатых тестов. Вычислите ускорение $a_i$ центральной разностью $a_i = \frac{v_{i+1} - v_{i-1}}{t_{i+1} - t_{i-1}}$ (отбросив точки с $|v_i| < v_{\text{threshold}}$, где $\operatorname{sgn}(v)$ не определён).

Составьте матрицу признаков $X \in \mathbb{R}^{N \times 4}$ и вектор напряжений $y \in \mathbb{R}^{N}$ (пример для поворотной руки):

$$X = \begin{bmatrix} \operatorname{sgn}(v_1) & \cos(\theta_1) & v_1 & a_1 \\ \vdots & \vdots & \vdots & \vdots \\ \operatorname{sgn}(v_N) & \cos(\theta_N) & v_N & a_N \end{bmatrix}, \qquad y = \begin{bmatrix} V_1 \\ \vdots \\ V_N \end{bmatrix}$$

Оптимальный вектор параметров $\hat{\beta} = [k_S, k_G, k_V, k_A]^T$, минимизирующий сумму квадратов ошибок $\|X\beta - y\|_2^2$, находится аналитически:

$$\hat{\beta} = (X^T X)^{-1} X^T y$$

---

## 6.6. Примеры кода (Java, Python, C++)

### 1. Java (FRC WPILib: `SysIdRoutine` + `ElevatorFeedforward` + PID)

```java
package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

public class ElevatorSubsystem extends SubsystemBase {
    // Коэффициенты получены из WPILib SysId
    private final ElevatorFeedforward ff = new ElevatorFeedforward(0.22, 0.85, 4.15, 0.18);
    private final PIDController pid = new PIDController(12.0, 0.0, 0.4);

    private final TrapezoidProfile profile =
            new TrapezoidProfile(new TrapezoidProfile.Constraints(1.8, 3.5)); // м/с, м/с^2
    private TrapezoidProfile.State currentState = new TrapezoidProfile.State(0.0, 0.0);

    private final SysIdRoutine sysIdRoutine;

    public ElevatorSubsystem() {
        sysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(0.5).per(Second), // Квазистатический темп: 0.5 В/с
                Volts.of(3.5),             // Динамическая ступенька: 3.5 В
                Seconds.of(4.0)            // Таймаут безопасности
            ),
            new SysIdRoutine.Mechanism(
                voltage -> setMotorVoltage(voltage.in(Volts)),
                log -> log.motor("elevator")
                    .voltage(Volts.of(getAppliedVoltage()))
                    .linearPosition(Meters.of(getHeightMeters()))
                    .linearVelocity(MetersPerSecond.of(getVelocityMps())),
                this
            )
        );
    }

    public void updateControl(double goalMeters, double dt) {
        TrapezoidProfile.State nextState = profile.calculate(
            dt, currentState, new TrapezoidProfile.State(goalMeters, 0.0)
        );
        double accel = (nextState.velocity - currentState.velocity) / dt;

        // 2-DOF: FF по целевому профилю + PID по ошибке позиции
        double ffVolts = ff.calculate(nextState.velocity, accel);
        double fbVolts = pid.calculate(getHeightMeters(), nextState.position);

        double totalVolts = Math.max(-12.0, Math.min(12.0, ffVolts + fbVolts));
        setMotorVoltage(totalVolts);
        currentState = nextState;
    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction dir) {
        return sysIdRoutine.quasistatic(dir);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction dir) {
        return sysIdRoutine.dynamic(dir);
    }

    // Заглушки аппаратного интерфейса
    private void setMotorVoltage(double volts) { /* motor.setVoltage(volts); */ }
    private double getAppliedVoltage() { return RobotController.getBatteryVoltage(); }
    private double getHeightMeters() { return 0.0; }
    private double getVelocityMps() { return 0.0; }
}
```

### 2. Python (Сбор данных на WRO PyBricks + Офлайн OLS-регрессия на ПК)

Скрипт на ПК для расчёта $k_S, k_G, k_V, k_A$ из CSV-лога FTC/WRO:

```python
import numpy as np
import csv


def fit_arm_feedforward(csv_path: str, v_deadband: float = 0.05):
    """
    CSV формат: time_s, voltage_v, angle_rad, velocity_rad_s
    Модель: V = kS*sgn(v) + kG*cos(theta) + kV*v + kA*a
    """
    t, u, theta, v = [], [], [], []
    with open(csv_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            t.append(float(row["time_s"]))
            u.append(float(row["voltage_v"]))
            theta.append(float(row["angle_rad"]))
            v.append(float(row["velocity_rad_s"]))

    t = np.array(t)
    u = np.array(u)
    theta = np.array(theta)
    v = np.array(v)

    # Центральная разность для оценки ускорения
    a = np.gradient(v, t)

    # Фильтруем стоячие точки, где sgn(v) ненадёжен
    mask = np.abs(v) > v_deadband
    X = np.column_stack([
        np.sign(v[mask]),
        np.cos(theta[mask]),
        v[mask],
        a[mask],
    ])
    y = u[mask]

    # Метод наименьших квадратов (численно устойчивее через lstsq, чем inv(X^T X))
    beta, _, _, _ = np.linalg.lstsq(X, y, rcond=None)
    kS, kG, kV, kA = beta

    # Оценка качества R^2 и RMSE
    y_pred = X @ beta
    residuals = y - y_pred
    rmse = float(np.sqrt(np.mean(residuals ** 2)))
    ss_res = float(np.sum(residuals ** 2))
    ss_tot = float(np.sum((y - np.mean(y)) ** 2))
    r2 = 1.0 - (ss_res / ss_tot)

    print(f"kS = {kS:.4f} V")
    print(f"kG = {kG:.4f} V")
    print(f"kV = {kV:.4f} V*s/rad")
    print(f"kA = {kA:.4f} V*s^2/rad")
    print(f"R^2 = {r2:.5f}, RMSE = {rmse:.4f} V")
    return kS, kG, kV, kA
```

### 3. C++ (2-DOF контроллер поворотной руки для WPILib C++ / встраиваемых систем)

```cpp
#pragma once
#include <algorithm>
#include <cmath>

class ArmController2DOF {
public:
    struct Gains {
        double kS, kG, kV, kA;
        double kP, kD;
    };

    explicit ArmController2DOF(const Gains& g) : g_(g) {}

    // targetPos, targetVel, targetAcc приходят из генератора траектории (рад, рад/с, рад/с^2)
    double CalculateVoltage(
        double measPosRad,
        double measVelRadPerSec,
        double targetPosRad,
        double targetVelRadPerSec,
        double targetAccRadPerSec2
    ) const {
        const double sgnV = (targetVelRadPerSec > 1e-4) ? 1.0
                          : (targetVelRadPerSec < -1e-4) ? -1.0 : 0.0;

        // Feedforward по модели руки (угол берём измеренный для точной компенсации гравитации)
        const double uFF = g_.kS * sgnV
                         + g_.kG * std::cos(measPosRad)
                         + g_.kV * targetVelRadPerSec
                         + g_.kA * targetAccRadPerSec2;

        // Feedback (PD по ошибке позиции и скорости)
        const double posErr = targetPosRad - measPosRad;
        const double velErr = targetVelRadPerSec - measVelRadPerSec;
        const double uFB = g_.kP * posErr + g_.kD * velErr;

        return std::clamp(uFF + uFB, -12.0, 12.0);
    }

private:
    Gains g_;
};
```

---

## 6.7. Таблица диагностики SysId и Feedforward

| Симптом | Причина | Как исправить |
| :--- | :--- | :--- |
| Рука уверенно держится на горизонте, но «убегает» в вертикальном положении | Ноль энкодера установлен не на горизонте (например, рука стартовала внизу, $\theta = 0$ внизу) | Прибавить механическое смещение $\theta_{\text{offset}}$, чтобы $\theta = 0$ строго соответствовало горизонтали |
| Механизм резко дёргается вокруг нуля скорости ($v_{\text{ref}} \approx 0$) | Разрывная функция $\operatorname{sgn}(v)$ переключается между $+k_S$ и $-k_S$ на шуме | Применять $\operatorname{sgn}$ только к целевой скорости $v_{\text{ref}}$ с зоной нечувствительности $|v_{\text{ref}}| < \varepsilon$, либо заменить на $\tanh(v / v_0)$ |
| SysId выдал $R^2 < 0.85$ и $k_A < 0$ | Сильная фильтрация скорости датчика создаёт фазовый сдвиг, или колёса буксуют | Снизить период усреднения скорости на контроллере мотора; уменьшить $V_{\text{step}}$ |
| Лифт с грузом проседает на 3 см ниже уставки | $k_G$ идентифицирован для пустого лифта | Использовать Gain Scheduling по датчику наличия груза (Глава 8) или добавить умеренный $K_p$ |
| На разряженной батарее ($11\text{ В}$) маховик не добирает 400 об/мин | Feedforward вычислен в Вольтах, но передан в мотор как `percentOutput` без деления на $V_{\text{bat}}$ | Использовать `setVoltage(u)` или делить на текущее напряжение батареи (Глава 8) |

---

## 6.8. Разбор типичных багов

### Баг №1: Подача Вольт в функцию `set(power)`
В FTC SDK `motor.setPower()` принимает значения в диапазоне `[-1.0, 1.0]`, а не Вольты. Если подать туда результат `kS + kV * v` в Вольтах, мотор мгновенно уйдёт в насыщение `1.0`. Всегда явно делите расчётное напряжение на текущее напряжение батареи: `power = volts / voltageSensor.getVoltage()`.

### Баг №2: Неверные единицы углов (`deg` вместо `rad`)
Функция `Math.cos(theta)` в Java, Python и C++ принимает **радианы**. Подача градусов в `ArmFeedforward` превращает гравитационную компенсацию в хаотичную синусоиду с периодом $360\text{ радиан}$.

### Баг №3: Идентификация при разной нагрузке и в узком диапазоне скоростей
Если провести квазистатический тест только до $2\text{ В}$, а в игре механизм работает на $10\text{ В}$, то нелинейности вязкого трения и аэродинамического сопротивления (особенно у маховиков!) дадут большую ошибку экстраполяции $k_V$. Снимайте данные во всём рабочем диапазоне скоростей.

---

## 6.9. Практические задачи

1. **Ручной расчёт $k_G$ и $k_S$.** На тестах лифт начинает медленно ползти вверх при $V_{\text{up}} = 1.45\text{ В}$, а начинает сползать вниз при $V_{\text{down}} = 0.75\text{ В}$. Найдите $k_G$ и $k_S$. При каком напряжении лифт будет двигаться вверх с установившейся скоростью $1.2\text{ м/с}$, если $k_V = 3.8\text{ В}\cdot\text{с/м}$?
2. **Оценка свободной скорости.** Из SysId для маховика получены $k_S = 0.18\text{ В}$, $k_V = 0.0195\text{ В}\cdot\text{с/рад}$, $k_A = 0.004\text{ В}\cdot\text{с}^2/\text{рад}$. Какую максимальную установившуюся скорость (в об/мин) сможет развить маховик при напряжении батареи $12.0\text{ В}$? Какое максимальное начальное ускорение он разовьёт при старте из покоя?
3. **Поворотная рука и смещение нуля.** Рука робота в сложенном состоянии (упор на старте) направлена под углом $-60^\circ$ ниже горизонтали, и в этой точке энкодер сбрасывается в `0`. Напишите правильную формулу расчёта `u_G` через сырые показания энкодера `rawDeg`.
4. **Влияние груза на $k_G$ и $k_A$.** Поворотная рука имеет массу $2.5\text{ кг}$ с центром масс на расстоянии $0.3\text{ м}$ от оси и момент инерции $J = 0.35\text{ кг}\cdot\text{м}^2$. После захвата игрового элемента массой $0.8\text{ кг}$ на конце руки ($L = 0.6\text{ м}$) во сколько раз вырастут $k_G$ и $k_A$? (Считайте, что $k_G \propto \tau_g$ и $k_A \propto J$.)
5. **Дискретизация ускорения.** Почему в `ElevatorSubsystem` выше ускорение профиля вычислялось как `(nextState.velocity - currentState.velocity) / dt`, а не через `a = 0`? Что произойдёт при старте и торможении трапецеидального профиля, если обнулить $k_A$?
