# Глава 20. Управление боевыми механизмами

Шасси доставляет робота в нужную точку поля, но **очки в матчах WRO, FTC и FRC набирают боевые механизмы** (superstructure): двухзвенные манипуляторы (2-DOF arms), каскадные лифты, высокоскоростные шутеры и умные интейки.

Управление боевыми механизмами принципиально сложнее управления шасси из-за трёх физических факторов:
1. **Нелинейная гравитация:** момент силы тяжести на поворотной руке меняется как $\cos\theta$, а в двухзвенной руке момент на плече зависит от положения *обоих* звеньев.
2. **Внутренние кинематические ограничения и коллизии:** лифт, рука и кисть не должны врезаться в бамперы робота, друг в друга или выходить за разрешённый правилами габарит (extension limit).
3. **Динамическая баллистика в движении:** современные FRC-роботы не останавливаются перед выстрелом — они стреляют на полном ходу (**Shoot-on-the-Move**), компенсируя собственный вектор скорости $\vec{v}_{\text{robot}}$ в реальном времени.

В этой главе мы выведем строгую аналитическую математику и напишем боевой код для четырёх главных механизмов спортивной робототехники.

---

## 20.1. Прямая и обратная кинематика 2-DOF руки

Двухзвенный плоский манипулятор (плечо + предплечье) популярен в FTC и FRC благодаря огромной рабочей зоне при компактном сложенном габарите.

Пусть:
- $L_1$ — длина первого звена (плечо, shoulder), поворачивающегося на угол $\theta_1$ от горизонтальной оси $+X$;
- $L_2$ — длина второго звена (предплечье, elbow), поворачивающегося на **относительный** угол $\theta_2$ от продолжения первого звена (то есть абсолютный угол второго звена равен $\theta_1 + \theta_2$).

### Прямая кинематика (Forward Kinematics, FK)

Координаты конца манипулятора (end-effector) $(x, y)$ в плоскости руки однозначно вычисляются через тригонометрию:

$$x = L_1 \cos\theta_1 + L_2 \cos(\theta_1 + \theta_2)$$

$$y = L_1 \sin\theta_1 + L_2 \sin(\theta_1 + \theta_2)$$

### Аналитическая обратная кинематика (Inverse Kinematics, IK)

Дана целевая точка $(x, y)$ в плоскости механизма. Найти углы $(\theta_1, \theta_2)$.

Сначала проверим **достижимость (workspace reachability)**. Расстояние от шарнира плеча до цели:

$$r = \sqrt{x^2 + y^2}$$

Точка достижима тогда и только тогда, когда $|L_1 - L_2| \le r \le L_1 + L_2$. На практике при выходе за пределы рабочей зоны $(x, y)$ масштабируют на границу $r_{\max} = 0.99 \cdot (L_1 + L_2)$, чтобы избежать сингулярности (полностью выпрямленной руки).

По **теореме косинусов** для треугольника со сторонами $L_1, L_2, r$:

$$r^2 = L_1^2 + L_2^2 + 2 L_1 L_2 \cos\theta_2 \implies \cos\theta_2 = \frac{x^2 + y^2 - L_1^2 - L_2^2}{2 L_1 L_2}$$

Отсюда сразу возникают **два решения** — знаменитые конфигурации **Elbow-Down** ($\theta_2 > 0$, локоть смотрит вниз) и **Elbow-Up** ($\theta_2 < 0$, локоть смотрит вверх):

$$\theta_2 = \pm \arccos\!\left(\text{clamp}\!\left(\frac{x^2 + y^2 - L_1^2 - L_2^2}{2 L_1 L_2},\; -1,\; 1\right)\right)$$

Для выбранного знака $\theta_2$ угол плеча $\theta_1$ находится без риска потери квадранта через `atan2`:

$$\theta_1 = \text{atan2}(y, x) - \text{atan2}\!\big(L_2 \sin\theta_2,\; L_1 + L_2 \cos\theta_2\big)$$

| Конфигурация | Знак $\theta_2$ | Типичное применение на роботе |
| :--- | :---: | :--- |
| **Elbow-Up** (локоть вверх) | $\theta_2 < 0$ | Перенос элемента «через верх» робота, скоринг на высокие стойки без задевания конструкции поля |
| **Elbow-Down** (локоть вниз) | $\theta_2 > 0$ | Подбор элемента с пола под низким препятствием, низкий центр масс при быстрой езде |

### Учёт гравитации для обоих звеньев (Coupled Gravity Feedforward)

Критическая ошибка — считать гравитационный feedforward для плеча как $k_{G1} \cos\theta_1$, игнорируя положение предплечья! Когда предплечье вытянуто вперёд ($\theta_1 + \theta_2 = 0^\circ$), оно создаёт огромный момент на плече; когда сложено назад ($\theta_1 + \theta_2 = 180^\circ$), оно **уравновешивает** плечо!

Пусть $m_1, m_2$ — массы звеньев, а $r_{c1}, r_{c2}$ — расстояния от их шарниров до центров масс (плюс полезная нагрузка $m_{\text{load}}$ на конце $L_2$). Из уравнений Лагранжа–Эйлера статические гравитационные моменты в шарнирах равны:

$$\tau_{g,2}(\theta_1, \theta_2) = (m_2 r_{c2} + m_{\text{load}} L_2) g \cos(\theta_1 + \theta_2)$$

$$\tau_{g,1}(\theta_1, \theta_2) = (m_1 r_{c1} + m_2 L_1 + m_{\text{load}} L_1) g \cos\theta_1 + \tau_{g,2}(\theta_1, \theta_2)$$

В терминах калибруемых констант напряжения (или тока в Phoenix 6 FOC):

$$u_{g,2} = k_{G2} \cos(\theta_1 + \theta_2)$$

$$u_{g,1} = k_{G1} \cos\theta_1 + k_{G12} \cos(\theta_1 + \theta_2)$$

где $k_{G12}$ пропорционален $k_{G2}$ через отношение передаточных чисел и моментов моторов плеча и локтя. Этот простой двухчленный feedforward полностью убирает провисание плеча в **любой** позе руки!

```java
// Аналитическая IK + сопряжённый гравитационный Feedforward для 2-DOF руки (Java)
public class DoubleJointedArmKinematics {
    public final double L1, L2;
    public final double kG1, kG12, kG2;

    public record ArmAngles(double theta1Rad, double theta2Rad) {}
    public record ArmFeedforward(double shoulderVolts, double elbowVolts) {}

    public DoubleJointedArmKinematics(double L1, double L2, double kG1, double kG12, double kG2) {
        this.L1 = L1;
        this.L2 = L2;
        this.kG1 = kG1;
        this.kG12 = kG12;
        this.kG2 = kG2;
    }

    /** Обратная кинематика с выбором конфигурации elbowUp и защитой рабочей зоны. */
    public ArmAngles solveIK(double x, double y, boolean elbowUp) {
        double r = Math.hypot(x, y);
        double maxR = 0.99 * (L1 + L2);
        double minR = Math.abs(L1 - L2) + 0.01;

        if (r > maxR) {
            x *= maxR / r;
            y *= maxR / r;
            r = maxR;
        } else if (r < minR && r > 1e-6) {
            x *= minR / r;
            y *= minR / r;
            r = minR;
        }

        double cosTheta2 = (x * x + y * y - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
        cosTheta2 = Math.max(-1.0, Math.min(1.0, cosTheta2));

        double theta2 = Math.acos(cosTheta2);
        if (elbowUp) {
            theta2 = -theta2;
        }

        double theta1 = Math.atan2(y, x) - Math.atan2(L2 * Math.sin(theta2), L1 + L2 * Math.cos(theta2));
        return new ArmAngles(theta1, theta2);
    }

    /** Точный сопряжённый гравитационный Feedforward для обоих звеньев. */
    public ArmFeedforward calculateGravityFF(double theta1Rad, double theta2Rad) {
        double absTheta2 = theta1Rad + theta2Rad;
        double ff2 = kG2 * Math.cos(absTheta2);
        double ff1 = kG1 * Math.cos(theta1Rad) + kG12 * Math.cos(absTheta2);
        return new ArmFeedforward(ff1, ff2);
    }
}
```

### Якобиан 2-DOF руки: управление скоростью в декартовом пространстве

Иногда водителю (или алгоритму визуального наведения) нужно плавно двигать конец руки по прямой линии с заданной декартовой скоростью $(\dot{x}, \dot{y})$. Дифференцируя уравнения прямой кинематики по времени, получаем **матрицу Якоби $\mathbf{J}(\theta_1, \theta_2)$**:

$$\begin{bmatrix} \dot{x} \\ \dot{y} \end{bmatrix} = \mathbf{J}(\theta_1, \theta_2) \begin{bmatrix} \dot{\theta}_1 \\ \dot{\theta}_2 \end{bmatrix}, \qquad \mathbf{J} = \begin{bmatrix} -L_1 \sin\theta_1 - L_2 \sin(\theta_1+\theta_2) & -L_2 \sin(\theta_1+\theta_2) \\ L_1 \cos\theta_1 + L_2 \cos(\theta_1+\theta_2) & L_2 \cos(\theta_1+\theta_2) \end{bmatrix}$$

Определитель Якобиана равен:

$$\det(\mathbf{J}) = L_1 L_2 \sin\theta_2$$

Отсюда видно главное геометрическое свойство 2-DOF руки: при $\theta_2 = 0$ (рука полностью выпрямлена) или $\theta_2 = \pm\pi$ (рука полностью сложена на себя) $\det(\mathbf{J}) = 0$ — возникает **кинематическая сингулярность**, при приближении к которой требуемые угловые скорости $\dot{\boldsymbol{\theta}} = \mathbf{J}^{-1}\dot{\mathbf{x}}$ стремятся к бесконечности. Чтобы избежать рывков, в контроллерах используют **демпфированный псевдообратный Якобиан (Damped Least Squares, DLS)**:

$$\dot{\boldsymbol{\theta}} = \mathbf{J}^T \left(\mathbf{J}\mathbf{J}^T + \lambda^2 \mathbf{I}\right)^{-1} \dot{\mathbf{x}}$$

где малый коэффициент демпфирования $\lambda \approx 0.02\text{–}0.05$ гарантирует плавное и безопасное поведение вблизи границ рабочей зоны.

---

## 20.2. Каскадные и непрерывные лифты: динамика и ступенчатый $k_G$

Многоступенчатые лифты в FTC и FRC бывают двух типов прокладки троса (rigging), и они **принципиально по-разному** ведут себя в теории управления:

| Тип лифта | Механизм движения ступеней | Эффективная гравитационная нагрузка | Особенность управления |
| :--- | :--- | :--- | :--- |
| **Каскадный (Cascade)** | Все $N$ ступеней движутся **одновременно** (2-я вдвое быстрее 1-й, 3-я втрое) | **Постоянная** на всей высоте! ($k_G = \text{const}$) | Максимальная скорость, простое управление, но выше требования к моменту моторов |
| **Непрерывный (Continuous)** | Сначала едет только лёгкая каретка (0-я ступень), затем она подхватывает 1-ю ступень, затем 2-ю | **Ступенчатая** ($k_G(h)$ скачкообразно растёт при подхвате каждой ступени!) | Меньше требуемый момент, но при переходе через порог ступени нужен **переключаемый $k_G$ (Gain Scheduling)** |

Для **непрерывного 3-ступенчатого лифта** в контроллере необходимо задавать кусочно-постоянный гравитационный feedforward (в Phoenix 6 — переключение слотов `Slot0 / Slot1 / Slot2` или ручной `withFeedForward(kG)`):

$$k_G(h) = \begin{cases} k_{G,\text{stage }0}, & h < h_1 \\ k_{G,\text{stage }1}, & h_1 \le h < h_2 \\ k_{G,\text{stage }2}, & h \ge h_2 \end{cases}$$

### Координация суперструктуры (Лифт + Рука + Кисть)

Когда на лифте установлена поворотная рука, нельзя просто отправить их одновременно в целевые позиции — рука может врезаться в раму. В промышленной и спортивной робототехнике используется **граф безопасных переходов (Superstructure State Graph)**:
- Внутри каждой итерации проверяется, не пересекает ли текущая траектория «запретную зону» (keep-out zone);
- Если прямой переход опасен, автомат вставляет промежуточную безопасную точку (waypoint) — например, сначала складывает кисть в `SAFE_TUCK`, затем поднимает лифт, и только выше порога `h > 0.45 м` раскладывает руку.

```mermaid
flowchart TD
    REQ["Запрос новой цели: (h_target, theta_arm_target)"] --> CHK{"Пересечение запретной зоны рамы?"}
    CHK -- "Нет (безопасно)" --> DIRECT["Прямое движение: Лифт + Рука параллельно"]
    CHK -- "Да (риск удара)" --> TUCK["Шаг 1: Сложить руку в SAFE_TUCK"]
    TUCK --> WAIT1{"Рука в SAFE_TUCK?"}
    WAIT1 -- "Да" --> MOVE_H["Шаг 2: Поднять/опустить лифт к h_target"]
    MOVE_H --> WAIT2{"Лифт прошёл порог h_safe?"}
    WAIT2 -- "Да" --> UNFOLD["Шаг 3: Разложить руку в theta_arm_target"]
```

### Код ступенчатого $k_G$ (Gain Scheduling) для непрерывного лифта

```java
package frc.robot.subsystems;

import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

/**
 * Непрерывный 3-ступенчатый лифт с переключением Gravity Feedforward (Gain Scheduling).
 */
public class ContinuousElevatorController {
    private final TalonFX motor;
    private final MotionMagicVoltage mmReq = new MotionMagicVoltage(0);

    // Высоты подхвата ступеней (в метрах)
    private static final double STAGE_1_THRESHOLD_M = 0.52;
    private static final double STAGE_2_THRESHOLD_M = 1.04;

    // Экспериментально измеренные напряжения удержания для каждой ступени
    private static final double KG_STAGE_0_VOLTS = 0.28; // Только каретка
    private static final double KG_STAGE_1_VOLTS = 0.54; // Каретка + 1-я ступень
    private static final double KG_STAGE_2_VOLTS = 0.82; // Каретка + 1-я + 2-я ступень

    public ContinuousElevatorController(TalonFX motor) {
        this.motor = motor;
    }

    public void update(double currentHeightMeters, double targetHeightMeters) {
        double dynamicKg;
        if (currentHeightMeters < STAGE_1_THRESHOLD_M) {
            dynamicKg = KG_STAGE_0_VOLTS;
        } else if (currentHeightMeters < STAGE_2_THRESHOLD_M) {
            dynamicKg = KG_STAGE_1_VOLTS;
        } else {
            dynamicKg = KG_STAGE_2_VOLTS;
        }

        // Подаём целевую высоту с динамическим Feedforward (kG в конфигурации Slot0 ставим 0)
        motor.setControl(
            mmReq.withPosition(targetHeightMeters)
                 .withFeedForward(dynamicKg)
        );
    }
}
```

---

## 20.3. Шутеры и баллистика: Shoot-on-the-Move

Стрельба по мишени (кольцо, спикер, ворота) с неподвижного робота решается таблицей интерполяции (Interpolating Tree Map) по расстоянию до цели $d$:
- `distance -> flywheelRPM(d)`
- `distance -> hoodAngle(d)`
- `distance -> timeOfFlight(d)` (время полёта снаряда $t_{\text{tof}}(d)$ — критический параметр!)

### Физика выстрела на ходу (Shoot-on-the-Move)

Когда робот движется с вектором скорости $\vec{v}_{\text{robot}} = (v_x, v_y)$ в глобальной системе координат поля, снаряд при вылете из шутера **наследует скорость робота** по закону сложения скоростей Галилея:

$$\vec{v}_{\text{proj, world}} = \vec{v}_{\text{shot}} + \vec{v}_{\text{robot}}$$

Чтобы снаряд, пролетев время $t_{\text{tof}}$, попал точно в реальную цель $\vec{p}_{\text{target}}$, нам нужно целиться в **виртуальную цель (Virtual Goal)** $\vec{p}_{\text{virtual}}$, смещённую *против* вектора движения робота:

$$\vec{p}_{\text{virtual}} = \vec{p}_{\text{target}} - \vec{v}_{\text{robot}} \cdot t_{\text{tof}}$$

Но есть проблема «курицы и яйца»: время полёта $t_{\text{tof}}$ зависит от расстояния до виртуальной цели $d_{\text{virtual}} = \|\vec{p}_{\text{virtual}} - \vec{p}_{\text{robot}}\|$, которое само зависит от $t_{\text{tof}}$!

### Итеративное решение (Fixed-Point Iteration)

Эта неявная задача решается за **3–4 итерации** метода простой итерации (сходимость до миллиметров за < 50 микросекунд на roboRIO):

1. Начальное приближение: $d^{(0)} = \|\vec{p}_{\text{target}} - \vec{p}_{\text{robot}}\|$.
2. Цикл $k = 0, 1, 2, 3$:
   - Находим время полёта $t^{(k)} = \text{TOF}(d^{(k)})$ из калибровочной таблицы (с учётом сопротивления воздуха, измеренного на реальных тестах!).
   - Сдвигаем виртуальную цель: $\vec{p}_{\text{virtual}}^{(k+1)} = \vec{p}_{\text{target}} - \vec{v}_{\text{robot}} \cdot t^{(k)}$.
   - Пересчитываем виртуальную дистанцию: $d^{(k+1)} = \|\vec{p}_{\text{virtual}}^{(k+1)} - \vec{p}_{\text{robot}}\|$.
3. По финальной виртуальной цели $\vec{p}_{\text{virtual}}$ вычисляем:
   - Целевой угол поворота корпуса/турели: $\theta_{\text{aim}} = \text{atan2}(y_{\text{virt}} - y_{\text{robot}},\; x_{\text{virt}} - x_{\text{robot}})$;
   - Угол наклона капюшона (hood) и обороты маховика (RPM) из таблиц по $d_{\text{virtual}}$!
4. **Компенсация задержки выстрела (Phase Lead):** если от подачи команды на фидер до вылета снаряда проходит $\tau_{\text{feed}} \approx 80\text{ мс}$, в формулу подставляют прогнозируемую позицию робота $\vec{p}_{\text{robot}}^{\text{pred}} = \vec{p}_{\text{robot}} + \vec{v}_{\text{robot}} \cdot \tau_{\text{feed}}$.

```mermaid
flowchart LR
    POSE["Поза робота (EKF) + Скорость (vx, vy)"] --> PRED["Прогноз позиции на задержку фидера (80 мс)"]
    PRED --> ITER["Итерация (k = 1..4): p_virt = p_target - v_robot * TOF(d)"]
    TOF["Таблица TOF(d)"] <--> ITER
    ITER --> AIM["Угол наведения: atan2(p_virt - p_robot)"]
    ITER --> LUT["Интерполяция RPM(d_virt) и Hood(d_virt)"]
    AIM --> READY{"Готовность: |err_yaw|<1.5°, |err_rpm|<80?"}
    LUT --> READY
    READY -- "Да" --> FIRE["Включить фидер (Выстрел!)"]
    READY -- "Нет" --> WAIT["Продолжать наведение"]
```

### Реализация Shoot-on-the-Move на Java (WPILib)

```java
package frc.robot.control;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

public class ShootOnTheMoveSolver {
    private final InterpolatingDoubleTreeMap rpmMap = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap hoodDegMap = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap tofSecMap = new InterpolatingDoubleTreeMap();

    private static final double FEED_LATENCY_SEC = 0.080; // Задержка фидера + ускорения снаряда

    public record ShotSolution(Rotation2d targetYaw, double hoodAngleDeg, double flywheelRpm, double virtualDistMeters) {}

    public ShootOnTheMoveSolver() {
        // Пример экспериментальных точек (расстояние в метрах -> параметры)
        rpmMap.put(1.5, 3200.0);    hoodDegMap.put(1.5, 58.0);   tofSecMap.put(1.5, 0.22);
        rpmMap.put(3.0, 4100.0);    hoodDegMap.put(3.0, 42.0);   tofSecMap.put(3.0, 0.39);
        rpmMap.put(5.0, 5200.0);    hoodDegMap.put(5.0, 29.0);   tofSecMap.put(5.0, 0.64);
    }

    public ShotSolution solve(Pose2d robotPose, ChassisSpeeds fieldSpeeds, Translation2d realTarget) {
        Translation2d vel = new Translation2d(fieldSpeeds.vxMetersPerSecond, fieldSpeeds.vyMetersPerSecond);

        // 1. Компенсация задержки подачи снаряда в маховик
        Translation2d futurePos = robotPose.getTranslation().plus(vel.times(FEED_LATENCY_SEC));

        // 2. Итеративный поиск виртуальной цели (4 итерации достаточно для сходимости < 1 мм)
        Translation2d virtualTarget = realTarget;
        double virtualDist = futurePos.getDistance(realTarget);

        for (int i = 0; i < 4; i++) {
            double tof = tofSecMap.get(virtualDist);
            virtualTarget = realTarget.minus(vel.times(tof));
            virtualDist = futurePos.getDistance(virtualTarget);
        }

        // 3. Вычисление финальных уставок
        Translation2d toVirtual = virtualTarget.minus(futurePos);
        Rotation2d targetYaw = toVirtual.getAngle();
        double targetRpm = rpmMap.get(virtualDist);
        double targetHood = hoodDegMap.get(virtualDist);

        return new ShotSolution(targetYaw, targetHood, targetRpm, virtualDist);
    }
}
```

> **Маховик шутера (Flywheel Control):** Для маховика с большим моментом инерции **не используйте высокий $K_d$** и **не тормозите его активным реверсом**. Лучшая схема: `VelocityTorqueCurrentFOC` с точным $k_V$ и $k_S$, умеренным $k_P$ и отключением отрицательного тока (или режим `Coast`), чтобы энергия не уходила на торможение, а сразу после просадки от вылета снаряда маховик мгновенно (за 120–180 мс) восстанавливал обороты.

### Сравнение законов управления маховиком шутера

| Закон управления | Скорость восстановления после выстрела | Стабильность RPM перед выстрелом | Нагрузка на мотор и батарею |
| :--- | :---: | :---: | :--- |
| **Bang-Bang** (0% или 100% тока) | Максимально возможная (~100 мс) | Колебания $\pm 50\text{–}150\text{ RPM}$ | Высокие пики тока, нагрев |
| **Velocity PIDF (Voltage)** | Средняя (~200–300 мс) | Высокая ($\pm 15\text{–}25\text{ RPM}$) | Низкая, зависит от заряда батареи |
| **VelocityTorqueCurrentFOC (только $+I$)** | **Отличная (~120–160 мс)** | **Отличная ($\pm 10\text{ RPM}$)** | Оптимальная, не зависит от батареи |

Для быстрых серийных выстрелов (например, 4 снаряда за 2 секунды) критично контролировать не только момент инерции маховика $J$, но и **энергию просадки** $\Delta E = \frac{1}{2} J (\omega_1^2 - \omega_2^2)$. Чем больше момент инерции $J$, тем меньше падение скорости $\Delta\omega$ при прохождении снаряда, но тем дольше первичный раскрут маховика. Оптимальный баланс в FRC — падение оборотов не более чем на 8–12% при выстреле.

---

## 20.4. Умные интейки: детекция захвата по току, скорости и Beam-Break

Надёжная детекция момента, когда игровой элемент оказался внутри робота, критична для автонома и автоперехода в телеуправлении. На практике комбинируют два метода: **оптический (Beam-Break / ToF)** и **электромеханический (Current / Velocity Stall Detection)**.

### 1. Оптические датчики (Beam-Break и CANrange / Time-of-Flight)

- **Beam-Break** (инфракрасный луч поперёк тракта) — мгновенный цифровой сигнал (`0.5 мс`), но боится обрыва проводов и загрязнения пылью.
- **LaserCAN / CTRE CANrange** (лазерный ToF-датчик по шине CAN) — возвращает точное расстояние в миллиметрах и позволяет настроить гистерезис (например, «элемент захвачен» при $d < 85\text{ мм}$, «элемент вышел» при $d > 110\text{ мм}$).

### 2. Детекция захвата по току и скорости (Sensorless Stall Detection)

Если игровой элемент плотно сжимается роликами интейка (или оптический датчик сломался во время матча!), факт захвата определяется по **одновременному скачку тока статора и падению угловой скорости** мотора интейка.

**Ловушка пускового тока (Inrush Current):**
В первые 100–200 мс после включения мотора ток статора всегда максимален (как при полном заклинивании), пока ротор не раскрутится! Если проверять только `current > 35 A`, детектор сработает ложно в момент старта.

**Надёжный алгоритм детекции (с подавлением пускового тока и дебаунсером):**
1. Запустить таймер `startupGrace` (игнорировать ток первые `180 мс` после включения мотора).
2. Пропускать сырой ток через фильтр скользящего среднего или **Debouncer** (подтверждение условия в течение `60–100 мс` подряд).
3. Проверять составное условие: $I_{\text{stator}} > I_{\text{thresh}}$ **И** $|\omega_{\text{motor}}| < \omega_{\text{thresh}}$.

```java
package frc.robot.subsystems;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.Timer;

/**
 * Гибридный детектор захвата игрового элемента:
 * Beam-Break (основной) + Current/Velocity Stall (резервный / для сжатия элемента).
 */
public class IntakeDetectionLogic {
    private final Debouncer beamDebouncer = new Debouncer(0.030, DebounceType.kRising);
    private final Debouncer stallDebouncer = new Debouncer(0.080, DebounceType.kRising);

    private double motorStartTime = 0.0;
    private boolean isRunning = false;

    private static final double STARTUP_IGNORE_SEC = 0.20;
    private static final double STALL_CURRENT_AMPS = 32.0;
    private static final double STALL_VEL_RPS = 12.0;

    public void onIntakeStart() {
        motorStartTime = Timer.getFPGATimestamp();
        isRunning = true;
    }

    public void onIntakeStop() {
        isRunning = false;
    }

    public boolean isPieceDetected(boolean rawBeamBroken, double statorCurrentAmps, double motorVelRps) {
        // 1. Оптический канал (быстрый дебаунс 30 мс)
        if (beamDebouncer.calculate(rawBeamBroken)) {
            return true;
        }

        // 2. Резервный канал по току и просадке скорости (после выхода на обороты)
        if (!isRunning || (Timer.getFPGATimestamp() - motorStartTime) < STARTUP_IGNORE_SEC) {
            stallDebouncer.calculate(false);
            return false;
        }

        boolean rawStall = (statorCurrentAmps > STALL_CURRENT_AMPS) && (Math.abs(motorVelRps) < STALL_VEL_RPS);
        return stallDebouncer.calculate(rawStall);
    }
}
```

### Конечный автомат умного интейка и индексирования

Чтобы игровой элемент всегда оказывался в строго одинаковой стартовой позиции перед выстрелом (от этого напрямую зависит повторяемость баллистики!), интейк и индексер объединяют в единый автомат с защитой от заклинивания (anti-jam):

```mermaid
stateDiagram-v2
    [*] --> EMPTY
    EMPTY --> INTAKING: Команда забора
    INTAKING --> INDEXING: Датчик входа (CANrange / Stall)
    INTAKING --> UNJAMMING: Ток > 40 А дольше 0.45 с
    UNJAMMING --> INTAKING: Реверс завершён (0.20 с)
    INDEXING --> LOADED: Сработал Beam-Break у шутера
    LOADED --> FEEDING: Шутер готов (RPM и Yaw в допуске)
    FEEDING --> EMPTY: Beam-Break освободился + 80 мс
```

Такая архитектура гарантирует, что:
- элемент никогда не застрянет намертво в роликах;
- при выходе из строя оптического датчика система мягко переключится на токовую детекцию;
- выстрел происходит только при одновременном выполнении всех условий готовности (`LOADED && flywheelAtSpeed && aimedAtVirtualTarget`).

---

## 20.5. Разбор реальных боевых ошибок с механизмами

| № | Симптом в матче | Истинная физическая причина | Инженерное решение |
| :-: | :--- | :--- | :--- |
| 1 | 2-DOF рука резко «перещёлкивается» через сингулярность и бьёт сама себя при переходе из одной зоны в другую | Неудачный выбор ветви IK (переключение между `elbowUp` и `elbowDown` на лету без промежуточной точки) | Не менять ветвь IK напрямую; переводить руку через безопасную точку в пространстве суставов (joint-space) |
| 2 | Непрерывный лифт плавно поднимается до половины, а на второй ступени резко «просаживается» и начинает колебаться | При подхвате 2-й ступени масса нагрузки удвоилась, а постоянный $k_G$ остался от 1-й ступени | Внедрить ступенчатый $k_G(h)$ (Gain Scheduling) по высоте энкодера |
| 3 | При выстреле на ходу (Shoot-on-the-Move) снаряды стабильно улетают правее мишени при движении вправо | Забыли вычесть вектор скорости (прибавили вместо вычитания) или не учли реальное сопротивление воздуха в `TOF(d)` | Проверить знак $\vec{p}_{\text{virt}} = \vec{p}_{\text{target}} - \vec{v}_{\text{robot}} \cdot t_{\text{tof}}$ и измерить реальное $t_{\text{tof}}$ по высокоскоростному видео (240 fps) |
| 4 | Интейк мгновенно отключается через 0.05 с после нажатия кнопки забора, хотя элемента нет | Детектор тока сработал на пусковой ток (inrush current) неподвижного мотора | Добавить `STARTUP_IGNORE_SEC = 0.20` и `Debouncer` на 80 мс |
| 5 | Плечо 2-DOF руки перегревается при удержании груза на вытянутой руке | Ошибка в знаке/калибровке $k_{G12}$ заставляет PID держать груз интегральной ошибкой при высоком токе статора | Откалибровать $k_{G1}, k_{G12}, k_{G2}$ в 3 разных позах, установить газовую пружину (постоянного усилия) для механической разгрузки мотора |

---

## 20.6. Практические задачи

1. **Обратная кинематика 2-DOF руки:** Дана рука с длинами звеньев $L_1 = 0.60\text{ м}$ и $L_2 = 0.50\text{ м}$. Вычислите углы $(\theta_1, \theta_2)$ в градусах для целевой точки $(x = 0.70\text{ м},\; y = 0.40\text{ м})$ для обеих конфигураций: **Elbow-Up** и **Elbow-Down**. Проверьте оба решения через уравнения прямой кинематики.
2. **Сопряжённая гравитация:** Для 2-DOF руки из задачи 1 известно, что $k_{G1} = 0.65\text{ В}$, $k_{G12} = 0.40\text{ В}$, $k_{G2} = 0.35\text{ В}$. Вычислите напряжения удержания $(u_{g,1}, u_{g,2})$ для двух поз: (а) рука вытянута горизонтально вперёд ($\theta_1 = 0^\circ, \theta_2 = 0^\circ$); (б) плечо под углом $\theta_1 = 60^\circ$, а предплечье сложено назад ($\theta_2 = 120^\circ$). Во сколько раз снизилась нагрузка на плечо во второй позе?
3. **Итерации Shoot-on-the-Move:** Робот находится в точке $(2.0,\; 1.0)\text{ м}$ и движется со скоростью $\vec{v}_{\text{robot}} = (0.0,\; +3.0)\text{ м/с}$ (параллельно цели). Реальная цель расположена в точке $(5.0,\; 1.0)\text{ м}$. Пусть время полёта аппроксимируется линейно как $t_{\text{tof}}(d) = 0.12 \cdot d$ (в секундах). Выполните вручную 2 итерации расчёта виртуальной цели $\vec{p}_{\text{virtual}}$, виртуальной дистанции $d_{\text{virtual}}$ и угла упреждения $\theta_{\text{aim}}$.
4. **Непрерывный vs Каскадный лифт:** Каретка лифта имеет массу $2.5\text{ кг}$, первая подвижная ступень — $1.8\text{ кг}$, вторая — $1.5\text{ кг}$. Привод на 1 моторе с шкивом радиуса $r = 0.025\text{ м}$ и редуктором $10:1$. Рассчитайте статический крутящий момент на валу мотора для непрерывного лифта на всех трёх участках высоты и сравните с каскадным лифтом той же массы.
5. **Надёжный интейк:** Спроектируйте конечный автомат для интейка с автоматическим центрированием (indexing) игрового элемента: (1) забор на 100% мощности, (2) детекция по `CANrange` или току статора, (3) плавная доводка на 25% мощности до второго датчика `beamBreak` у входа в шутер, (4) удержание с нулевой мощностью и аварийный реверс при заклинивании более 0.5 с.
