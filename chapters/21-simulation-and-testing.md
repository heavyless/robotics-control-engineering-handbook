# Глава 21. Симуляция и тестирование систем управления

В спортивной робототехнике (FRC, FTC, WRO) время доступа к физическому роботу — самый дефицитный ресурс. Механики перебирают редуктор, электрики переобжимают CAN-шину, а до выезда на соревнования остаётся три дня. Команды, которые пишут и отлаживают алгоритмы управления только на «железе», неизбежно выходят на поле с сырым кодом. Инженерный подход решает эту проблему через **физическую симуляцию (Hardware-in-the-Loop / Software-in-the-Loop)** и **автоматизированное модульное тестирование (Unit Testing)**.

В этой главе мы разберём математические модели симуляторов WPILib, научимся писать собственный симулятор на Python с интегрированием методом Рунге — Кутты 4-го порядка (RK4), настроим визуализацию в AdvantageScope и покроем критические узлы управления (PID, кинематику, одометрию) автотестами в JUnit 5 и `pytest`.

---

## 21.1. Зачем нужна физическая симуляция и уровни тестирования

Тестирование систем управления принято разделять на четыре уровня — от самого быстрого и абстрактного до полевых испытаний:

```mermaid
flowchart LR
    A["1. Unit Tests\n(JUnit / pytest)\n< 1 сек"] --> B["2. SIL Simulation\n(WPILib Sim / Python RK4)\nРеальное время"]
    B --> C["3. HIL / Replay\n(RoboRIO / AdvantageKit)\nПроверка I/O"]
    C --> D["4. Field Testing\n(Реальный робот)\nФинальная калибровка"]
```

| Уровень | Что проверяем | Скорость итерации | Типовые находимые ошибки |
| :--- | :--- | :--- | :--- |
| **Unit Tests** | Знаки обратных связей, кинематика, обёртка углов $[-\pi, \pi]$, насыщение интегратора | Миллисекунды (CI/CD при каждом `git push`) | Перепутан знак ошибки PID, деление на ноль, ошибка в матрице одометрии |
| **SIL (Software-in-the-Loop)** | Динамика механизмов, профили движения, FSM, автономные траектории | Секунды (на ноутбуке программиста) | Неустойчивость замкнутого контура, неверные $k_G, k_V$, выход за лимиты |
| **HIL / Deterministic Replay** | Тайминги шины CAN, поведение на реальных логах, отказы датчиков | Минуты | Переполнение буфера, перегруз цикла 20 мс, рассинхронизация датчиков |
| **Field Testing** | Трение ковра, люфты, просадка АКБ, сцепление колёс | Часы | Нелинейное трение покоя, пробуксовка, механические резонансы |

> [!IMPORTANT]
> Симуляция не заменяет финальную настройку коэффициентов на реальном роботе, но позволяет прийти к роботу с **уже работающей архитектурой, правильными знаками датчиков и на 80–90% подобранными коэффициентами Feedforward и PID**.

---

## 21.2. Физическая симуляция механизмов в WPILib

WPILib предоставляет библиотеку `edu.wpi.first.wpilibj.simulation`, построенную на пространстве состояний (State-Space). В основе каждого физического симулятора лежит линейная или линеаризованная система дифференциальных уравнений:

$$\dot{\mathbf{x}} = \mathbf{A}\mathbf{x} + \mathbf{B}\mathbf{u}$$

где $\mathbf{x}$ — вектор состояния механизма (например, положение и скорость), $\mathbf{u}$ — входное напряжение на моторе (с учётом просадки аккумулятора), а матрицы $\mathbf{A}$ и $\mathbf{B}$ автоматически выводятся из параметров электродвигателя (`DCMotor`: $K_t$, $K_v$, $R$, $I_{\text{free}}$), передаточного числа $G$ и инерции/массы нагрузки.

### 21.2.1. Лифт (`ElevatorSim`)

Для вертикального лифта с массой каретки $m$, радиусом барабана $r$, передаточным числом $G$ (отношение оборотов мотора к оборотам барабана) и $N$ одинаковыми моторами уравнение динамики имеет вид:

$$\ddot{y} = -\frac{G^2 K_t}{m r^2 R K_v} \dot{y} + \frac{G K_t}{m r R} u - g$$

где $g = 9.80665\,\text{м/с}^2$ (если включена симуляция гравитации `simulateGravity = true`). В матричной форме:

$$\frac{d}{dt}\begin{bmatrix} y \\ \dot{y} \end{bmatrix} = \begin{bmatrix} 0 & 1 \\ 0 & -\frac{G^2 K_t}{m r^2 R K_v} \end{bmatrix} \begin{bmatrix} y \\ \dot{y} \end{bmatrix} + \begin{bmatrix} 0 \\ \frac{G K_t}{m r R} \end{bmatrix} u + \begin{bmatrix} 0 \\ -g \end{bmatrix}$$

### 21.2.2. Однозвенный манипулятор (`SingleJointedArmSim`)

Для рычага с моментом инерции $J$, длиной до центра масс $L_{\text{cm}}$ и массой $m$ добавляется нелинейный момент тяжести, зависящий от угла $\theta$ (где $\theta = 0$ — горизонталь):

$$\ddot{\theta} = -\frac{G^2 K_t}{J R K_v} \dot{\theta} + \frac{G K_t}{J R} u - \frac{m g L_{\text{cm}}}{J} \cos(\theta)$$

Из-за члена $\cos(\theta)$ `SingleJointedArmSim` интегрирует систему численно методом Рунге — Кутты 4-го порядка (`NumericalIntegration.rkdp` / `rk4`), а не матричной экспонентой.

### 21.2.3. Маховик (`FlywheelSim`) и дифференциальная база (`DifferentialDrivetrainSim`)

* **`FlywheelSim`** описывает систему первого порядка по угловой скорости $\omega$ с моментом инерции $J$:
  $$\dot{\omega} = -\frac{G^2 K_t}{J R K_v}\omega + \frac{G K_t}{J R} u$$
  Позволяет тестировать регуляторы скорости шутера (Feedforward + Bang-Bang / PID) и оценивать падение скорости при вылете игрового элемента (добавлением импульсного возмущения момента).
* **`DifferentialDrivetrainSim`** моделирует 7-мерный вектор состояния $\mathbf{x} = [x, y, \theta, v_l, v_r, s_l, s_r]^T$ с учётом массы робота $m$, момента инерции $J$, ширины колеи $b$ и опционального гауссовского шума измерений (`VecBuilder.fill(...)`).

### Пример: полная симуляция лифта и батареи в Java (WPILib)

Ниже приведён рабочий класс подсистемы лифта с физической симуляцией, моделью просадки напряжения батареи (`RoboRioSim` + `BatterySim`) и экспортом 2D-визуализации `Mechanism2d` для AdvantageScope.

```java
package frc.robot.subsystems;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.simulation.EncoderSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class SimulatedElevatorSubsystem extends SubsystemBase {
  // Физические константы механизма
  private static final double kGearing = 10.0;
  private static final double kCarriageMassKg = 4.5;
  private static final double kDrumRadiusMeters = Units.inchesToMeters(1.0);
  private static final double kMinHeightMeters = 0.0;
  private static final double kMaxHeightMeters = 1.4;

  // Исполнительные устройства и датчики
  private final PWMSparkMax m_motor = new PWMSparkMax(0);
  private final Encoder m_encoder = new Encoder(0, 1);

  // Регулятор: Trapezoid Profile + PID + Feedforward
  private final ProfiledPIDController m_controller = new ProfiledPIDController(
      24.0, 0.0, 0.8,
      new TrapezoidProfile.Constraints(2.0, 4.5));
  private final ElevatorFeedforward m_feedforward =
      new ElevatorFeedforward(0.15, 0.48, 4.2, 0.12);

  // Физическая модель для симуляции (2 мотора NEO)
  private final ElevatorSim m_elevatorSim = new ElevatorSim(
      DCMotor.getNEO(2),
      kGearing,
      kCarriageMassKg,
      kDrumRadiusMeters,
      kMinHeightMeters,
      kMaxHeightMeters,
      true,
      0.0,
      VecBuilder.fill(0.002) // Гауссов шум энкодера: sigma = 2 мм
  );
  private final EncoderSim m_encoderSim = new EncoderSim(m_encoder);

  // Визуализация Mechanism2d для Glass / AdvantageScope
  private final Mechanism2d m_mech2d = new Mechanism2d(0.8, 1.8);
  private final MechanismRoot2d m_mechRoot = m_mech2d.getRoot("ElevatorRoot", 0.4, 0.1);
  private final MechanismLigament2d m_elevatorLigament =
      m_mechRoot.append(new MechanismLigament2d("ElevatorStage", 0.1, 90.0));

  public SimulatedElevatorSubsystem() {
    // Настройка расстояния на один импульс энкодера (2048 CPR)
    m_encoder.setDistancePerPulse(2.0 * Math.PI * kDrumRadiusMeters / 2048.0);
    SmartDashboard.putData("ElevatorSim", m_mech2d);
  }

  public void setGoalMeters(double goalMeters) {
    m_controller.setGoal(goalMeters);
  }

  @Override
  public void periodic() {
    double pidOutput = m_controller.calculate(m_encoder.getDistance());
    double ffOutput = m_feedforward.calculate(m_controller.getSetpoint().velocity);
    double totalVolts = Math.max(-12.0, Math.min(12.0, pidOutput + ffOutput));
    m_motor.setVoltage(totalVolts);

    // Обновляем визуализацию (длина сегмента = текущая высота)
    m_elevatorLigament.setLength(0.1 + m_encoder.getDistance());
  }

  @Override
  public void simulationPeriodic() {
    // 1. Подаём напряжение (учитывая просадку батареи) в физическую модель
    m_elevatorSim.setInput(m_motor.get() * RobotController.getBatteryVoltage());

    // 2. Шаг интегрирования dt = 20 мс
    m_elevatorSim.update(0.020);

    // 3. Обновляем показания виртуального энкодера
    m_encoderSim.setDistance(m_elevatorSim.getPositionMeters());

    // 4. Моделируем просадку аккумулятора под током нагрузки
    RoboRioSim.setVInVoltage(
        BatterySim.calculateDefaultBatteryLoadedVoltage(m_elevatorSim.getCurrentDrawAmps()));
  }
}
```

> [!TIP]
> Обратите внимание на параметр `VecBuilder.fill(0.002)` в конструкторе `ElevatorSim`. Добавление реалистичного шума измерений позволяет заранее увидеть, не «дребезжит» ли дифференциальная составляющая $K_d$ вашего PID-регулятора.

---

## 21.3. Визуализация симуляции в AdvantageScope

**AdvantageScope** (разработка команды FRC 6328 Mechanical Advantage) — де-факто отраслевой стандарт визуализации телеметрии и симуляции в FRC и продвинутых командах FTC. В отличие от простого просмотра графиков, AdvantageScope позволяет в реальном времени (через NetworkTables 4) или по логам (`.wpilog`) наблюдать:

1. **Line Graph** — графики `Setpoint` vs `Measurement`, выходного напряжения, тока и времени цикла.
2. **2D Field / 3D Field** — положение робота (`Pose2d` / `Pose3d`) на реальном 3D-поле сезона, включая траектории, цели зрения (AprilTags) и игровые элементы.
3. **Articulated 3D Mechanisms** — отображение движущихся CAD-моделей лифта, руки и шутера через массив `Pose3d[]` (компоненты робота относительно базы).
4. **Swerve Tab** — визуализация желаемых и фактических векторов модулей Swerve (`SwerveModuleState[]`), мгновенно выявляющая инверсию угла поворота модуля.
5. **Mechanism2d** — лёгкая 2D-схема сочленений (как в коде выше), не требующая экспорта тяжёлых `.glb` CAD-файлов.

### Подключение симулятора к AdvantageScope

```mermaid
flowchart LR
    SIM["WPILib Simulator\n(gradlew simulateJava)"] -->|NT4 localhost:5810| AS["AdvantageScope"]
    LOG["Лог-файл (.wpilog)"] -->|File -> Open| AS
    AS --> V1["3D Field\n(Pose3d + CAD)"]
    AS --> V2["Line Graph\n(PID / Current)"]
    AS --> V3["Swerve / Mech2d"]
```

Для публикации 3D-позы лифта или манипулятора достаточно отправлять `Pose3d` через `StructPublisher` (новый стандарт WPILib 2024+, гораздо компактнее и быстрее массивов `double[]`):

```java
private final StructPublisher<Pose3d> m_carriagePosePub =
    NetworkTableInstance.getDefault()
        .getStructTopic("SmartDashboard/Elevator/CarriagePose3d", Pose3d.struct)
        .publish();

// В periodic():
m_carriagePosePub.set(new Pose3d(0.0, 0.0, m_encoder.getDistance(), new Rotation3d()));
```

---

## 21.4. Написание собственного физического симулятора на Python (метод RK4)

В WRO, FTC (или при проектировании нестандартных механизмов с нелинейным трением, упругими звеньями, пружинами и сложной аэродинамикой) готовых классов WPILib может не хватить. В этом случае инженер пишет собственный симулятор на Python.

### Почему нельзя использовать метод Эйлера?

Простейший явный метод Эйлера $\mathbf{x}_{k+1} = \mathbf{x}_k + \Delta t \cdot f(\mathbf{x}_k, \mathbf{u}_k)$ имеет локальную ошибку порядка $O(\Delta t^2)$ и глобальную $O(\Delta t)$. Для колебательных систем (маятник, рука робота, PID с высоким $K_p$) метод Эйлера **искусственно накачивает энергию**, делая устойчивую систему численно неустойчивой.

### Метод Рунге — Кутты 4-го порядка (RK4)

Классический метод RK4 вычисляет взвешенное среднее четырёх наклонов на шаге $\Delta t$ (локальная ошибка $O(\Delta t^5)$, глобальная $O(\Delta t^4)$):

$$\begin{aligned}
\mathbf{k}_1 &= f(\mathbf{x}_k, \mathbf{u}_k) \\
\mathbf{k}_2 &= f\!\left(\mathbf{x}_k + \frac{\Delta t}{2}\mathbf{k}_1, \mathbf{u}_k\right) \\
\mathbf{k}_3 &= f\!\left(\mathbf{x}_k + \frac{\Delta t}{2}\mathbf{k}_2, \mathbf{u}_k\right) \\
\mathbf{k}_4 &= f(\mathbf{x}_k + \Delta t\,\mathbf{k}_3, \mathbf{u}_k) \\
\mathbf{x}_{k+1} &= \mathbf{x}_k + \frac{\Delta t}{6}\bigl(\mathbf{k}_1 + 2\mathbf{k}_2 + 2\mathbf{k}_3 + \mathbf{k}_4\bigr)
\end{aligned}$$

### Практический пример: симулятор однозвенной руки с нелинейным трением и PID+FF

```python
import math
from dataclasses import dataclass
import numpy as np


@dataclass
class ArmParams:
    mass_kg: float = 2.5           # Масса руки
    length_m: float = 0.55         # Расстояние до центра масс
    inertia_kg_m2: float = 0.32    # Момент инерции J
    gear_ratio: float = 60.0       # Передаточное число G
    kt: float = 0.0184             # Константа момента мотора (Н*м/А), напр. NEO 550
    kv_rad: float = 115.2          # Константа скорости (рад/(с*В))
    resistance_ohm: float = 0.12   # Сопротивление обмотки R
    coulomb_friction_nm: float = 0.35  # Сухое трение на выходном валу
    viscous_friction: float = 0.08     # Вязкое трение (Н*м*с/рад)
    g: float = 9.80665


class ArmSimulator:
    """Физический симулятор однозвенного манипулятора на RK4."""

    def __init__(self, params: ArmParams, theta0: float = 0.0, omega0: float = 0.0):
        self.p = params
        self.state = np.array([theta0, omega0], dtype=float)  # [theta, omega]
        self.min_angle = -math.radians(15.0)
        self.max_angle = math.radians(135.0)

    def derivatives(self, state: np.ndarray, voltage: float) -> np.ndarray:
        theta, omega = state
        p = self.p
        # Ограничение напряжения батареи
        u = float(np.clip(voltage, -12.0, 12.0))

        # Противо-ЭДС на валу мотора
        motor_omega = omega * p.gear_ratio
        current = (u - motor_omega / p.kv_rad) / p.resistance_ohm
        motor_torque = p.gear_ratio * p.kt * current

        # Момент гравитации (theta = 0 — горизонталь)
        gravity_torque = p.mass_kg * p.g * p.length_m * math.cos(theta)

        # Гладкая аппроксимация кулоновского трения (tanh предотвращает дребезг у нуля)
        friction_torque = (
            p.coulomb_friction_nm * math.tanh(omega / 0.05)
            + p.viscous_friction * omega
        )

        alpha = (motor_torque - gravity_torque - friction_torque) / p.inertia_kg_m2
        return np.array([omega, alpha], dtype=float)

    def step_rk4(self, voltage: float, dt: float = 0.02, substeps: int = 4) -> np.ndarray:
        """Выполняет шаг симуляции dt с разбиением на substeps для высокой точности."""
        h = dt / substeps
        for _ in range(substeps):
            x = self.state
            k1 = self.derivatives(x, voltage)
            k2 = self.derivatives(x + 0.5 * h * k1, voltage)
            k3 = self.derivatives(x + 0.5 * h * k2, voltage)
            k4 = self.derivatives(x + h * k3, voltage)
            self.state = x + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

            # Жёсткие механические упоры
            if self.state[0] < self.min_angle:
                self.state[0] = self.min_angle
                self.state[1] = max(0.0, self.state[1])
            elif self.state[0] > self.max_angle:
                self.state[0] = self.max_angle
                self.state[1] = min(0.0, self.state[1])

        return self.state.copy()


if __name__ == "__main__":
    sim = ArmSimulator(ArmParams(), theta0=0.0)
    target = math.radians(60.0)
    kp, kd, kg = 14.0, 1.2, 1.45  # PID + гравитационный Feedforward

    for step in range(150):  # 3 секунды при dt = 20 мс
        theta, omega = sim.state
        error = target - theta
        u = kp * error - kd * omega + kg * math.cos(theta)
        sim.step_rk4(u, dt=0.02)
        if step % 25 == 0:
            print(f"t={step*0.02:4.2f}s | angle={math.degrees(theta):6.2f} deg | u={u:5.2f} V")
```

Использование `substeps = 4` (внутренний шаг $h = 5\,\text{мс}$ при цикле контроллера $\Delta t = 20\,\text{мс}$) точно воспроизводит физику реального робота: контроллер обновляет напряжение раз в 20 мс (Zero-Order Hold), тогда как физика развивается непрерывно.

---

## 21.5. Автоматизированное тестирование (Unit Tests) систем управления

Модульные тесты (Unit Tests) — это страховка от регрессий. В ночь перед квалификацией кто-то «поправит знак энкодера» или «оптимизирует одометрию», и без тестов вы узнаете о баге только когда робот врежется в борт в автономном периоде.

### Что обязательно нужно покрывать юнит-тестами?

1. **PID-регулятор**: направление реакции на положительную/отрицательную ошибку, ограничение интегратора (anti-windup), корректность `enableContinuousInput` (переход через $\pm 180^\circ$).
2. **Кинематика** (Differential, Mecanum, Swerve): прямая и обратная кинематика должны быть взаимообратны ($K^{-1}(K(\mathbf{v})) = \mathbf{v}$), десатурация скоростей колёс сохраняет направление вектора скорости.
3. **Одометрия**: движение по прямой на 1 м, разворот на месте на $90^\circ$, движение по дуге (проверка экспоненты позы `Pose2d.exp`).
4. **Замкнутый контур с симулятором**: тест сходимости — за $T$ секунд ошибка положения механизма должна стать меньше допуска $\varepsilon$ без перерегулирования выше $M_p$.

### Пример 1: Юнит-тесты в Java (JUnit 5 + WPILib)

```java
package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveOdometry;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import org.junit.jupiter.api.Test;

class ControlSystemsTest {
  private static final double kEps = 1e-4;

  @Test
  void testPidContinuousInputWraparound() {
    PIDController pid = new PIDController(1.0, 0.0, 0.0);
    pid.enableContinuousInput(-180.0, 180.0);

    // Цель +175°, текущее -175° -> кратчайший путь -10°, а не +350°!
    double output = pid.calculate(-175.0, 175.0);
    assertEquals(-10.0, output, kEps, "PID должен выбирать кратчайшую дугу через ±180°");
  }

  @Test
  void testDifferentialKinematicsRoundTrip() {
    DifferentialDriveKinematics kinematics = new DifferentialDriveKinematics(0.60);
    ChassisSpeeds expected = new ChassisSpeeds(2.5, 0.0, 1.2);

    DifferentialDriveWheelSpeeds wheelSpeeds = kinematics.toWheelSpeeds(expected);
    ChassisSpeeds actual = kinematics.toChassisSpeeds(wheelSpeeds);

    assertEquals(expected.vxMetersPerSecond, actual.vxMetersPerSecond, kEps);
    assertEquals(expected.omegaRadiansPerSecond, actual.omegaRadiansPerSecond, kEps);
  }

  @Test
  void testOdometryStraightAndQuarterTurn() {
    DifferentialDriveOdometry odometry =
        new DifferentialDriveOdometry(Rotation2d.fromDegrees(0.0), 0.0, 0.0);

    // Проезд 2.0 метра строго прямо
    Pose2d pose = odometry.update(Rotation2d.fromDegrees(0.0), 2.0, 2.0);
    assertEquals(2.0, pose.getX(), 1e-3);
    assertEquals(0.0, pose.getY(), 1e-3);

    // Разворот на месте на +90° (CCW), центр базы остаётся в (2.0, 0.0)
    pose = odometry.update(Rotation2d.fromDegrees(90.0), 1.5, 2.5);
    assertEquals(2.0, pose.getX(), 1e-3);
    assertEquals(0.0, pose.getY(), 1e-3);
    assertEquals(90.0, pose.getRotation().getDegrees(), 1e-3);
  }
}
```

### Пример 2: Юнит-тесты на Python (`pytest`) для симулятора и регулятора

```python
import math
import pytest
from arm_sim import ArmParams, ArmSimulator


def wrap_angle_rad(angle: float) -> float:
    """Нормализация угла в диапазон [-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@pytest.mark.parametrize("raw,expected", [
    (0.0, 0.0),
    (3.0 * math.pi / 2.0, -math.pi / 2.0),
    (-3.0 * math.pi / 2.0, math.pi / 2.0),
    (math.radians(370.0), math.radians(10.0)),
])
def test_wrap_angle(raw, expected):
    assert math.isclose(wrap_angle_rad(raw), expected, abs_tol=1e-6)


def test_arm_closed_loop_convergence():
    """Проверяет, что PID+FF приводит руку к 60° за 1.5 с без сильного перерегулирования."""
    sim = ArmSimulator(ArmParams(), theta0=0.0)
    target = math.radians(60.0)
    kp, kd, kg = 14.0, 1.2, 1.45

    max_theta = -math.inf
    for _ in range(75):  # 1.5 с
        theta, omega = sim.state
        u = kp * (target - theta) - kd * omega + kg * math.cos(theta)
        sim.step_rk4(u, dt=0.02)
        max_theta = max(max_theta, sim.state[0])

    final_error_deg = abs(math.degrees(target - sim.state[0]))
    overshoot_deg = math.degrees(max_theta - target)

    assert final_error_deg < 2.0, f"Слишком большая установившаяся ошибка: {final_error_deg:.2f}°"
    assert overshoot_deg < 6.0, f"Чрезмерное перерегулирование: {overshoot_deg:.2f}°"
```

### Пример 3: Быстрый тест дискретного фильтра/PID на C++ (GoogleTest / WPILib C++)

```cpp
#include <gtest/gtest.h>
#include <frc/controller/PIDController.h>

TEST(ControlSuite, IntegratorZonePreventsWindup) {
  frc::PIDController pid{1.0, 5.0, 0.0, 20_ms};
  pid.SetIZone(0.1);  // Интегратор работает только при |error| <= 0.1

  // Большая ошибка 2.0 м: интеграл не должен накапливаться
  double u1 = pid.Calculate(0.0, 2.0);
  double u2 = pid.Calculate(0.0, 2.0);
  EXPECT_NEAR(u1, 2.0, 1e-6);
  EXPECT_NEAR(u2, 2.0, 1e-6);
}
```

---

## 21.6. Чеклист перед выходом из симуляции на реального робота

- [ ] **Знаки и единицы СИ**: все модели используют метры, радианы, секунды, вольты и амперы. Положительное напряжение увеличивает показание энкодера (`positive voltage -> positive velocity`).
- [ ] **Реалистичные ограничения**: в симуляцию заложены просадка батареи (`BatterySim`), токовые лимиты (например, 40 A на NEO) и механические упоры.
- [ ] **Шум датчиков**: добавлен гауссов шум энкодеров и гироскопа — контроллер остаётся устойчивым и не перегревает моторы.
- [ ] **Тест потери датчика**: проверено поведение при обрыве энкодера или NaN от камеры (см. Главу 23).
- [ ] **CI/CD**: запуск `./gradlew test` (Java/C++) или `pytest` (Python) проходит за < 15 секунд перед каждым слиянием ветки (`git merge`).
- [ ] **Визуальная проверка**: прогон всех автономных маршрутов в AdvantageScope подтверждает отсутствие выезда за границы поля и столкновений механизмов друг с другом.

---

## 21.7. Практические задачи

1. **Моделирование маховика с возмущением.** Напишите на Python (с интегрированием RK4) симулятор маховика шутера ($J = 0.004\,\text{кг}\cdot\text{м}^2$, $G = 1.5$, 2 мотора Kraken X60). В момент $t = 2.0\,\text{с}$ сымитируйте вылет мяча (импульс тормозящего момента $-3.5\,\text{Н}\cdot\text{м}$ длительностью $40\,\text{мс}$). Сравните время восстановления скорости до 99% от уставки для регуляторов: (а) только Feedforward, (б) FF + P, (в) FF + PI с ограничением интегратора.
2. **Влияние шага интегрирования.** Для симулятора `ArmSimulator` из раздела 21.4 замените RK4 на явный метод Эйлера. Найдите максимальный шаг $\Delta t$, при котором система с $K_p = 40$, $K_d = 0.2$ сохраняет устойчивость для метода Эйлера и для RK4. Объясните расхождение.
3. **Юнит-тест Swerve-кинематики.** Напишите тест на JUnit 5 или `pytest`, который проверяет `SwerveDriveKinematics.desaturateWheelSpeeds`: убедитесь, что после масштабирования скоростей модулей отношение $v_y / v_x$ (направление движения робота) сохраняется с точностью $10^{-5}$.
4. **Задержка датчика (Latency) в симуляторе.** Модифицируйте `ArmSimulator` так, чтобы энкодер выдавал положение с задержкой 40 мс (кольцевой буфер на 2 такта). Определите, во сколько раз приходится снизить $K_d$, чтобы избежать автоколебаний.
5. **Интеграционный тест автономии в WPILib.** Используя `SimulatedElevatorSubsystem` и `SimHooks.stepTiming(0.02)`, напишите JUnit-тест, который запускает команду подъёма лифта на высоту $1.2\,\text{м}$, прогоняет 150 тактов симуляции и проверяет, что лифт достиг цели с точностью $\pm 2\,\text{см}$ и напряжение батареи не просело ниже $9.5\,\text{В}$.
