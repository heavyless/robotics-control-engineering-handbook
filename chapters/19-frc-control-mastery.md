# Глава 19. Мастерство управления в FRC

FIRST Robotics Competition (FRC) — вершина школьной инженерной робототехники. Робот массой до **56.7 кг (125 фунтов)** без бамперов и батареи, приводимый в движение бесколлекторными моторами суммарной мощностью в несколько киловатт (Kraken X60, NEO Vortex, Falcon 500), разгоняется до 5.5 м/с за полсекунды на поле $16.5 \times 8.2\text{ м}$. Управляется эта машина промышленным контроллером **NI roboRIO 2.0** (двухъядерный ARM Cortex-A9 под Real-Time Linux) с библиотекой **WPILib** (Java / C++).

В отличие от WRO и FTC, в FRC главный цикл roboRIO работает на скромной частоте **50 Гц** ($\Delta t = 20\text{ мс}$). Пытаться крутить высокоточный PID для 60-килограммового шасси или высокооборотного шутера на 50 Гц — гарантированный путь к нестабильности. Поэтому вся современная архитектура FRC строится на **распределённом управлении реального времени**:
- **Аппаратные замкнутые контуры (1 кГц)** исполняются прямо на микроконтроллерах внутри регуляторов моторов (**TalonFX / Kraken X60** по Phoenix 6 и **SparkMAX / SparkFlex** по REVLib).
- **Высокоскоростная CAN-шина** (включая **CAN FD / CANivore** с пропускной способностью 5 Мбит/с) переносит телеметрию, команды и синхронизированную одометрию с частотой **250 Гц**.
- **Слияние сенсоров (`SwerveDrivePoseEstimator`)** объединяет высокочастотную одометрию Swerve Drive с многокамерным зрением по AprilTag (Limelight / PhotonVision) через расширенный фильтр Калмана (EKF).

В этой главе мы разберём полный стек управления современного FRC-робота: от кинематики Swerve Drive и FOC-контроллеров до настройки CANivore, локализации с AprilTag и планирования траекторий в **PathPlanner** и **Choreo**.

---

## 19.1. Архитектура Swerve Drive: кинематика, оптимизация и дискретизация

**Swerve Drive** (независимый привод и поворот каждого из 4 колёс) стал безоговорочным стандартом FRC. Каждый из 4 модулей (MK4i, MK4n, SDS, WCP Swerve X) содержит:
1. **Drive Motor** (тяговый мотор, например Kraken X60) — задаёт линейную скорость колеса $v_i$;
2. **Azimuth / Steer Motor** (рулевой мотор) — поворачивает вилку колеса на угол $\alpha_i$;
3. **Абсолютный магнитный энкодер** (CTRE CANcoder) — хранит истинный «ноль» модуля даже после выключения питания.

### Обратная кинематика Swerve

Пусть $i$-й модуль расположен в точке $(x_i, y_i)$ относительно центра вращения робота (в стандартной системе координат WPILib: $+X$ — вперёд, $+Y$ — влево, $+\omega$ — против часовой стрелки). Для желаемого вектора скоростей корпуса $(v_x, v_y, \omega)$ вектор скорости $i$-го колеса равен:

$$\begin{bmatrix} v_{x,i} \\ v_{y,i} \end{bmatrix} = \begin{bmatrix} v_x - \omega y_i \\ v_y + \omega x_i \end{bmatrix}$$

Отсюда целевая линейная скорость и угол поворота $i$-го модуля:

$$v_i = \sqrt{v_{x,i}^2 + v_{y,i}^2}, \qquad \alpha_i = \text{atan2}(v_{y,i},\; v_{x,i})$$

### Три критических инженерных нюанса Swerve Drive

1. **Оптимизация угла модуля (`SwerveModuleState.optimize`):**
   Если модуль смотрит на $0^\circ$, а нужно поехать под углом $175^\circ$, рулевому мотору не нужно поворачивать колесо на $175^\circ$. Достаточно довернуть его на $-5^\circ$ и **инвертировать скорость** тягового мотора ($v_i \leftarrow -v_i$). Максимальный поворот колеса при этом никогда не превышает $90^\circ$.
2. **Косинусная компенсация (Cosine Scaling):**
   Пока модуль ещё не успел довернуться до целевого угла $\alpha_i$ (ошибка угла $\Delta\alpha_i = \alpha_i - \alpha_{\text{meas}, i}$), подача полной скорости $v_i$ толкает робота в неверном направлении (возникает «рывок вбок»). Умножение скорости на $\cos(\Delta\alpha_i)$ гарантирует, что проекция тяги вдоль ошибочного направления гасится:
   $$v_{i,\text{cmd}} = v_i \cdot \cos(\Delta\alpha_i)$$
3. **Дискретизация скоростей второго порядка (`ChassisSpeeds.discretize`):**
   При одновременном движении по прямой и быстром вращении ($\omega \neq 0$) за один шаг roboRIO ($\Delta t = 20\text{ мс}$) робот успевает повернуться на угол $\Delta\theta = \omega \Delta t$. Если считать кинематику без учёта этого поворота, траектория «уплывает» по дуге (skew). В WPILib 2024+ метод `ChassisSpeeds.discretize(vx, vy, omega, dt)` решает эту задачу через экспоненциальное отображение $\mathfrak{se}(2)$:

```java
// Преобразование Field-Centric -> Robot-Centric -> Дискретизация 2-го порядка -> Состояния модулей
ChassisSpeeds fieldSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
    vxMetersPerSec, vyMetersPerSec, omegaRadPerSec, currentGyroAngle
);
ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(fieldSpeeds, 0.020);
SwerveModuleState[] targetStates = kinematics.toSwerveModuleStates(discreteSpeeds);
SwerveDriveKinematics.desaturateWheelSpeeds(targetStates, MAX_LINEAR_SPEED_MPS);
```

### Полный контур управления одним Swerve-модулем

На практике каждый из 4 модулей Swerve Drive инкапсулируется в отдельный класс `SwerveModule`, который выполняет:
1. Чтение абсолютного угла с CANcoder (используемого при старте или в режиме `FusedCANcoder` для постоянной коррекции);
2. Оптимизацию угла поворота (`optimize`) и косинусное масштабирование (`cosineScale`);
3. Перевод линейной скорости колеса (м/с) в угловую скорость мотора (об/с) с учётом передаточного числа $G_{\text{drive}}$ и радиуса колеса $R_w$:
   $$\omega_{\text{motor}} = \frac{v_{\text{wheel}}}{2\pi R_w} \cdot G_{\text{drive}}$$
4. Отправку команд в аппаратные 1-кГц контуры тягового и рулевого моторов.

```java
package frc.robot.subsystems.swerve;

import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

/**
 * Боевой модуль Swerve Drive (Kraken X60 + CANcoder + Phoenix 6).
 */
public class SwerveModule {
    private final TalonFX driveMotor;
    private final TalonFX steerMotor;
    private final CANcoder cancoder;

    private final VelocityTorqueCurrentFOC driveVelocityReq = new VelocityTorqueCurrentFOC(0);
    private final PositionVoltage steerPositionReq = new PositionVoltage(0);

    private static final double WHEEL_CIRCUMFERENCE_M = Math.PI * 0.1016; // 4-дюймовое колесо

    public SwerveModule(int driveId, int steerId, int encoderId, String canBus) {
        this.driveMotor = new TalonFX(driveId, canBus);
        this.steerMotor = new TalonFX(steerId, canBus);
        this.cancoder = new CANcoder(encoderId, canBus);
    }

    public Rotation2d getSteerAngle() {
        return Rotation2d.fromRotations(steerMotor.getPosition().getValueAsDouble());
    }

    public SwerveModulePosition getPosition() {
        double distMeters = driveMotor.getPosition().getValueAsDouble() * WHEEL_CIRCUMFERENCE_M;
        return new SwerveModulePosition(distMeters, getSteerAngle());
    }

    /** Применение целевого состояния с оптимизацией и косинусной компенсацией. */
    public void setDesiredState(SwerveModuleState desiredState) {
        Rotation2d currentAngle = getSteerAngle();

        // 1. Оптимизация: поворот не более чем на 90 градусов
        desiredState.optimize(currentAngle);

        // 2. Косинусная компенсация: снижаем тягу, пока модуль разворачивается
        desiredState.cosineScale(currentAngle);

        // 3. Подача уставок в аппаратные 1 кГц контуры контроллеров
        double wheelRps = desiredState.speedMetersPerSecond / WHEEL_CIRCUMFERENCE_M;
        driveMotor.setControl(driveVelocityReq.withVelocity(wheelRps));
        steerMotor.setControl(steerPositionReq.withPosition(desiredState.angle.getRotations()));
    }
}
```

---

## 19.2. Аппаратные замкнутые контуры на борту контроллеров моторов (1 kHz, MotionMagic, FOC)

Перенос PID и профилирования скорости с roboRIO (50 Гц) внутрь контроллера мотора (**1000 Гц** на TalonFX / Kraken X60 и SparkMAX / SparkFlex) снижает фазовое запаздывание в **20 раз** и разгружает шину CAN.

### Сравнение платформ: Phoenix 6 (CTRE) vs REVLib (REV Robotics)

| Характеристика | CTRE TalonFX / Kraken X60 (Phoenix 6) | REV SparkMAX / SparkFlex (REVLib) |
| :--- | :--- | :--- |
| Частота внутреннего PID | **1000 Гц** (до 2 кГц в токовом контуре) | **1000 Гц** |
| Векторное управление (FOC) | Да (**Phoenix Pro FOC**, +15% пикового момента) | Базовая синусоидальная коммутация |
| Аппаратный профилировщик | **MotionMagic** (трапеция + S-curve / Jerk + Expo) | **MAXMotion** (трапецеидальный профиль) |
| Режим управления моментом | `TorqueCurrentFOC` (прямое задание тока в Амперах!) | DutyCycle / Voltage / Velocity |
| Интеграция с CANcoder | **FusedCANcoder** (аппаратное слияние внутри мотора) | Через альтернативный/абсолютный порт энкодера |

### Магия `TorqueCurrentFOC` и `MotionMagicExpo` в Phoenix 6

Традиционные PID-регуляторы управляют **напряжением (Voltage)**. Но момент электродвигателя пропорционален **току** ($\tau = k_t \cdot I$), а не напряжению ($V = I R + k_v \omega$). При управлении по напряжению противо-ЭДС ($k_v \omega$) и просадка батареи вносят нелинейности.

В режиме **`TorqueCurrentFOC`** (Field-Oriented Control, доступном с лицензией Phoenix Pro) регулятор задаёт **целевой ток в Амперах**:

$$I_{\text{cmd}} = k_P \cdot e + k_I \int e\,dt + k_D \cdot \dot{e} + k_S \cdot \text{sign}(v_{\text{ref}}) + k_G \cdot f(\theta) + k_V \cdot v_{\text{ref}} + k_A \cdot a_{\text{ref}}$$

Поскольку ток напрямую определяет момент (и ускорение $a = \tau / J$), отклик системы становится **абсолютно независимым от напряжения батареи** (пока напряжение выше противо-ЭДС), а КПД на низких оборотах и удержании груза вырастает на 10–15%.

### Конфигурация TalonFX (Kraken X60) на Phoenix 6 (Java)

```java
package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

public class ElevatorTalonFX {
    private final TalonFX leader = new TalonFX(14, "canivore");
    private final MotionMagicTorqueCurrentFOC mmRequest =
        new MotionMagicTorqueCurrentFOC(0).withSlot(0);

    public ElevatorTalonFX() {
        TalonFXConfiguration cfg = new TalonFXConfiguration();

        // Передаточное число: 9 оборотов мотора = 1 оборот шкива (SensorToMechanismRatio)
        cfg.Feedback.SensorToMechanismRatio = 9.0;

        // Контур PID + Feedforward в единицах Тока (Амперы)
        cfg.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        cfg.Slot0.kG = 14.5;  // Ампер для удержания каретки против гравитации
        cfg.Slot0.kS = 2.0;   // Ампер для преодоления статического трения
        cfg.Slot0.kV = 0.0;   // В TorqueCurrentFOC kV обычно близок к 0 (только вязкое трение)
        cfg.Slot0.kA = 1.8;   // Ампер на (об/с^2) ускорения механизма
        cfg.Slot0.kP = 85.0;  // Ампер на 1 оборот ошибки
        cfg.Slot0.kI = 0.0;
        cfg.Slot0.kD = 8.5;   // Ампер на (об/с) скорости ошибки

        // Профиль MotionMagic (в единицах механизма: об/с, об/с^2, об/с^3)
        cfg.MotionMagic.MotionMagicCruiseVelocity = 12.0;
        cfg.MotionMagic.MotionMagicAcceleration = 32.0;
        cfg.MotionMagic.MotionMagicJerk = 180.0; // S-curve для защиты ремней/тросов

        // Ограничение тока статора для защиты редуктора и батареи от brownout
        cfg.CurrentLimits.StatorCurrentLimit = 80.0;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimit = 50.0;
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;

        cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        cfg.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        leader.getConfigurator().apply(cfg);
    }

    public void setHeightRotations(double targetMechanismRotations) {
        leader.setControl(mmRequest.withPosition(targetMechanismRotations));
    }
}
```

### Конфигурация SparkMAX / SparkFlex (NEO / NEO Vortex) на REVLib (C++ WPILib)

Многие команды FRC используют моторы **REV NEO** или **NEO Vortex** с контроллерами **SparkMAX / SparkFlex** и библиотекой **REVLib 2025+** (новая архитектура `SparkMaxConfig` / `ClosedLoopConfig`). Ниже приведён пример настройки аппаратного 1-кГц контура `MAXMotion` с компенсацией гравитации на **C++ WPILib**:

```cpp
#include <rev/SparkFlex.h>
#include <rev/config/SparkFlexConfig.h>
#include <units/voltage.h>

class RevElevatorSubsystem {
public:
    RevElevatorSubsystem(int canId)
        : m_motor(canId, rev::spark::SparkLowLevel::MotorType::kBrushless),
          m_controller(m_motor.GetClosedLoopController()) {

        rev::spark::SparkFlexConfig cfg{};
        cfg.SetIdleMode(rev::spark::SparkBaseConfig::IdleMode::kBrake)
           .SmartCurrentLimit(60)
           .VoltageCompensation(12.0);

        // Конвертация оборотов мотора в метры высоты каретки
        constexpr double kMetersPerMotorRev = 0.015;
        cfg.encoder.PositionConversionFactor(kMetersPerMotorRev)
                   .VelocityConversionFactor(kMetersPerMotorRev / 60.0);

        // Аппаратный 1 кГц PID + MAXMotion профилировщик
        cfg.closedLoop.SetFeedbackSensor(rev::spark::ClosedLoopConfig::FeedbackSensor::kPrimaryEncoder)
                      .Pid(12.5, 0.0, 0.4)
                      .OutputRange(-0.85, 1.0);

        cfg.closedLoop.maxMotion.MaxVelocity(2.2)        // м/с
                                .MaxAcceleration(6.5)    // м/с^2
                                .AllowedClosedLoopError(0.01);

        m_motor.Configure(
            cfg,
            rev::spark::SparkBase::ResetMode::kResetSafeParameters,
            rev::spark::SparkBase::PersistMode::kPersistParameters
        );
    }

    void SetTargetMeters(double targetMeters) {
        // Подача целевой позиции + постоянный Gravity Feedforward (kG = 0.65 В)
        m_controller.SetReference(
            targetMeters,
            rev::spark::SparkBase::ControlType::kMAXMotionPositionControl,
            rev::spark::ClosedLoopSlot::kSlot0,
            0.65, // arbFeedforward в Вольтах
            rev::spark::SparkClosedLoopController::ArbFFUnits::kVoltage
        );
    }

private:
    rev::spark::SparkFlex m_motor;
    rev::spark::SparkClosedLoopController m_controller;
};
```

### Идентификация параметров через WPILib SysId

Вместо слепого подбора $k_S, k_V, k_A, k_G$ в FRC используется встроенный инструмент **SysIdRoutine**:
1. **Quasistatic Test (Forward / Reverse):** напряжение плавно нарастает со скоростью ~0.5 В/с (почти нулевое ускорение) — точно выделяются $k_S$ (трение покоя) и $k_V$ (скоростная константа).
2. **Dynamic Test (Forward / Reverse):** подаётся ступенька напряжения (например, 7 В) — по крутизне разгона выделяется инерционная константа $k_A$.
3. Логи (`.wpilog` или `.hoot` из Phoenix 6 SignalLogger) загружаются в приложение **WPILib SysId**, которое методом наименьших квадратов выдаёт точные коэффициенты Feedforward и оптимальные LQR/PID-коэффициенты под заданный допустимый допуск ошибки!

---

## 19.3. Настройка CAN-шины, CANivore и 250 Гц одометрии

В FRC все контроллеры моторов, CANcoder, Pigeon 2.0 IMU и PDH (Power Distribution Hub) объединены в последовательную шину **CAN (Controller Area Network)**.

### Проблема перегрузки штатной CAN-шины roboRIO

Штатная шина roboRIO работает по классическому стандарту CAN 2.0 (1 Мбит/с). Если на неё повесить 8 моторов Swerve, 4 CANcoder, Pigeon 2 и ещё 6 моторов механизмов (19 устройств), загрузка шины (bus utilization) легко превышает **80–90%**. При загрузке выше 75% начинаются потери пакетов, задержки команд управления и ошибки `CAN Frame Not Received`.

### Инженерные правила архитектуры CAN в FRC

1. **Вынесение Swerve на CANivore (CAN FD):**
   Устройство **CTRE CANivore** подключается к roboRIO по USB и создаёт отдельную шину **CAN FD** (скорость полезной нагрузки до 5 Мбит/с). Все 8 моторов Swerve, 4 CANcoder и Pigeon 2 переносятся на CANivore. В результате:
   - Загрузка CANivore падает до 20–30% даже при **250 Гц** опросе одометрии;
   - Штатная шина roboRIO обслуживает только PDH и механизмы, оставаясь загруженной менее чем на 30%.
2. **Оптимизация частоты Status Frames (`optimizeBusUtilization`):**
   По умолчанию каждый контроллер шлёт десятки служебных фреймов (температура, напряжение, сырой ток, ошибки) с частотой 50–100 Гц. В Phoenix 6 обязателен вызов:
   ```java
   BaseStatusSignal.setUpdateFrequencyForAll(250.0, drivePos, driveVel, steerPos, steerVel);
   motor.optimizeBusUtilization(); // Глушит все неиспользуемые фреймы до 4 Гц
   ```
3. **Выделенный поток одометрии 250 Гц (`waitForAll`):**
   На CANivore сигналы одометрии всех 4 модулей и Pigeon 2 синхронизированы по времени (Timesync). В отдельном Java-потоке с повышенным приоритетом вызывается `BaseStatusSignal.waitForAll(0.02, allSignals)`, который просыпается ровно раз в **4 мс (250 Гц)** и скармливает данные в `SwerveDrivePoseEstimator` с минимальной ошибкой интегрирования.

```mermaid
flowchart TB
    RIO["NI roboRIO 2.0 (Главный цикл 50 Гц)"]
    RIO -- "CAN 2.0 (1 Мбит/с)" --> MECH["Механизмы: Лифт, Шутер, Интейк + PDH"]
    RIO -- "USB" --> CANV["CTRE CANivore (CAN FD 5 Мбит/с)"]
    CANV --> SW["4x Swerve Modules (8x Kraken + 4x CANcoder)"]
    CANV --> IMU["Pigeon 2.0 IMU"]
    SW -- "Timesync 250 Гц" --> ODOM["Поток одометрии (250 Гц)"]
    IMU -- "Timesync 250 Гц" --> ODOM
    CAM["2x Orange Pi / Limelight (AprilTag 30-60 Гц)"] -- "NetworkTables + Timestamp" --> EKF["SwerveDrivePoseEstimator (EKF)"]
    ODOM --> EKF
    EKF --> CTRL["PathPlanner / Choreo / Shoot-on-the-Move"]
```

---

## 19.4. `SwerveDrivePoseEstimator` + Vision (AprilTag EKF)

Даже идеальная 250-герцовая одометрия Swerve Drive накапливает ошибку при столкновениях с другими 60-килограммовыми роботами, наезде на игровые элементы (ноты, кораллы, мячи) или пробуксовке при максимальном ускорении.

Для абсолютной глобальной локализации на поле FRC расставлены фидуциальные маркеры **AprilTag** с точно известными 3D-координатами. Камеры (Limelight 3G/4 или Arducam OV9281 на Orange Pi 5 с **PhotonVision**) вычисляют глобальную позу робота $(x_{\text{vis}}, y_{\text{vis}}, \theta_{\text{vis}})$ с задержкой (latency) 15–35 мс.

### Как работает `SwerveDrivePoseEstimator` в WPILib

Это **Extended Kalman Filter (EKF) с буфером истории (latency compensation)**:
1. **Prediction (250 Гц):** на каждом шаге одометрии обновляется текущая поза и сохраняется в кольцевой буфер с меткой времени $t_k$.
2. **Vision Update (30–60 Гц):** когда приходит кадр зрения с меткой времени из прошлого $t_{\text{cam}} = t_{\text{now}} - \tau_{\text{latency}}$, фильтр:
   - откатывается в буфере к моменту $t_{\text{cam}}$;
   - выполняет Калмановское слияние позы одометрии и позы камеры с учётом матриц стандартных отклонений $\mathbf{Q}$ (шум одометрии) и $\mathbf{R}$ (шум зрения);
   - «перепроигрывает» (replays) всю историю одометрии от $t_{\text{cam}}$ до $t_{\text{now}}$, получая актуальную исправленную позу без фазового запаздывания!

### Динамическая матрица доверия (Dynamic Standard Deviations)

Главная ошибка при работе с AprilTag — доверять зрению с постоянными стандартными отклонениями. Одиночный AprilTag с расстояния 5 метров под острым углом может «прыгать» на $\pm 40\text{ см}$ (эффект *Pose Ambiguity*).

Чемпионское правило фильтрации измерений зрения:
1. **Отбрасывать (Reject):**
   - кадры с 1 тегом и `poseAmbiguity > 0.2`;
   - кадры, выходящие за границы поля ($x < 0$ или $x > 16.54\text{ м}$);
   - кадры во время быстрого вращения робота ($|\omega| > 2\pi\text{ рад/с}$ — смазывание картинки / rolling shutter).
2. **Масштабировать стандартное отклонение квадратично от расстояния $d$ и обратно числу тегов $N_{\text{tags}}$:**

$$\sigma_{x,y} = \sigma_0 \cdot \frac{d^2}{N_{\text{tags}}}$$

3. **Доверять гироскопу (Pigeon 2) по углу $\theta$:** в `addVisionMeasurement` передают очень большое стандартное отклонение для угла ($\sigma_\theta = 9999999$), используя камеру (или режим **MegaTag2** на Limelight, который сам принимает угол от Pigeon 2) только для коррекции $(x, y)$.

```java
// Интеграция PhotonVision / Limelight с динамическими stdDevs в SwerveDrivePoseEstimator
public void addVisionEstimate(Pose2d visionPose, double timestampSec, int tagCount, double avgDistMeters, double omegaRadPerSec) {
    // 1. Жёсткая фильтрация выбросов
    if (tagCount == 0 || Math.abs(omegaRadPerSec) > Math.toRadians(360.0)) {
        return;
    }
    if (tagCount == 1 && avgDistMeters > 3.5) {
        return; // Одиночный дальний тег слишком шумный
    }

    // 2. Динамический расчёт стандартных отклонений (метры, метры, радианы)
    double xyStdDev = (tagCount >= 2 ? 0.15 : 0.45) * (avgDistMeters * avgDistMeters) / tagCount;
    double thetaStdDev = 9999999.0; // Курс берём с Pigeon 2.0 (дрейф < 0.5 град/матч)

    poseEstimator.addVisionMeasurement(
        visionPose,
        timestampSec,
        VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev)
    );
}
```

---

## 19.5. Интеграция с PathPlanner и Choreo

В современном FRC (15-секундный автоном + автовыравнивание в TeleOp) доминируют два инструмента генерации траекторий: **PathPlanner** и **Choreo**.

### PathPlanner vs Choreo: фундаментальное отличие

| Критерий | PathPlanner | Choreo |
| :--- | :--- | :--- |
| Принцип генерации | Геометрические кубические сплайны Безье + кинематическое ограничение скорости | **Численная оптимизация траекторий (Optimal Control / CasADi)** с учётом физической модели моторов, массы, момента инерции и трения колёс |
| Скорость прохождения | Высокая (зависит от ручной настройки max accel) | **Теоретический минимум времени** для данного робота (физически оптимальный разгон и торможение в дугах) |
| Ускорения по осям | Кинематические профили | Точные **Feedforward-силы** $(F_x, F_y)$ на каждый модуль в каждый момент времени! |
| Удобство в TeleOp | On-the-fly Pathfinding (A* вокруг препятствий поля) | Преимущественно предрасчитанные автономы |

**Золотой стандарт 2024–2026:** генерировать оптимальные траектории в **Choreo**, а исполнять и оркестрировать их (Event Markers, автоотзеркаливание Red/Blue альянса, on-the-fly доводка к цели в TeleOp) через **PathPlanner AutoBuilder** (PathPlanner нативно умеет загружать `.traj` файлы из Choreo!).

### Контроллер следования за траекторией Choreo с Feedforward

В отличие от простого PID по $(x, y, \theta)$, семпл Choreo (`SwerveSample`) в момент времени $t$ даёт не только целевую позу $(x_d, y_d, \theta_d)$, но и **целевые скорости** $(v_{x,d}, v_{y,d}, \omega_d)$ и **вектор сил** $(F_{x,d}, F_{y,d})$:

$$\begin{aligned}
v_{x,\text{cmd}} &= v_{x,d} + K_{p,xy} \cdot (x_d - x) \\
v_{y,\text{cmd}} &= v_{y,d} + K_{p,xy} \cdot (y_d - y) \\
\omega_{\text{cmd}} &= \omega_d + K_{p,\theta} \cdot \text{angleWrap}(\theta_d - \theta)
\end{aligned}$$

```java
// Следование за траекторией Choreo в WPILib
public void followChoreoSample(SwerveSample sample) {
    Pose2d pose = getEstimatedPose();

    double vx = sample.vx + xController.calculate(pose.getX(), sample.x);
    double vy = sample.vy + yController.calculate(pose.getY(), sample.y);
    double omega = sample.omega + headingController.calculate(pose.getRotation().getRadians(), sample.heading);

    // Передаём скорости и опциональные силы feedforward (sample.moduleForcesX/Y) в Swerve
    driveFieldRelative(vx, vy, omega, sample.moduleForcesX(), sample.moduleForcesY());
}
```

### Настройка PathPlanner AutoBuilder и On-the-Fly Pathfinding

В реальном матче автовыравнивание в TeleOp (например, нажатием одной кнопки подъехать точно к стойке скоринга на расстоянии 2 см с учётом AprilTag) строится через `AutoBuilder.pathfindThenFollowPath`:

```java
// Регистрация AutoBuilder в конструкторе SwerveSubsystem
AutoBuilder.configure(
    this::getEstimatedPose,              // Поставщик позы из EKF
    this::resetPose,                     // Сброс одометрии в начале автонома
    this::getRobotRelativeSpeeds,        // Текущие скорости шасси
    (speeds, feedforwards) -> driveRobotRelative(speeds, feedforwards),
    new PPHolonomicDriveController(
        new PIDConstants(5.0, 0.0, 0.0), // Translation PID (X, Y)
        new PIDConstants(5.0, 0.0, 0.0)  // Rotation PID (Theta)
    ),
    robotConfig,                         // Масса, MOI, трение колёс (из PathPlanner GUI)
    () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
    this
);
```

Такой подход объединяет **глобальное зрение (AprilTag)**, **250-герцовую одометрию**, **оптимальные траектории Choreo** и **динамический обход препятствий PathPlanner** в единую бесшовную систему управления.

---

## 19.6. Разбор реальных боевых ошибок на соревнованиях FRC

| № | Симптом на поле | Истинная причина | Инженерное решение |
| :-: | :--- | :--- | :--- |
| 1 | Робот «отключается» на 0.5 с при резком старте Swerve + подъёме лифта (Brownout) | Суммарный пусковой ток 8 Kraken X60 + механизмов просадил батарею ниже 6.8 В (порог отключения roboRIO) | Жёсткие лимиты `SupplyCurrentLimit` (40–60 A на тяговые моторы) и `StatorCurrentLimit` (80–100 A); проверка внутреннего сопротивления батареи (< 0.018 Ом) |
| 2 | В автономе на красном альянсе (Red Alliance) робот едет в стену вместо центра поля | Не настроено зеркалирование траекторий (`shouldFlipPath`) или неверно инвертирован угол гироскопа на старте | Проверять `DriverStation.getAlliance()` и использовать единую систему координат WPILib (Blue Origin) с автоматическим флипом в AutoBuilder |
| 3 | После сильного удара в защите робот на 2 секунды «телепортируется» на карте на 1.5 м в сторону | Ложное распознавание одиночного AprilTag на краю кадра с высокой `poseAmbiguity` | Отбрасывать 1-tag кадры с `ambiguity > 0.2` или `dist > 3.5 м`; использовать Limelight MegaTag2 (с привязкой к гироскопу) |
| 4 | Колёса Swerve при старте автонома смотрят вразнобой, и первые 0.3 с робот дёргается | Офсеты магнитных энкодеров (CANcoder MagnetOffset) сбились после замены модуля в питах или не применились из-за CAN-ошибки | Хранить офсеты в коде (не только во Flash CANcoder), проверять `StatusCode.isOK()` при конфигурировании с 5 ретраями |
| 5 | Задержка телеуправления (input lag) ~150 мс, ошибки `Loop overrun` в Driver Station | Тяжёлая логика (аллокация массивов, синхронные логи, чтение неоптимизированных CAN-сигналов) внутри `robotPeriodic()` | Использовать AdvantageKit / SignalLogger (асинхронная запись на USB), профилировать через `Tracer` и вынести одометрию на 250 Гц поток |

---

## 19.7. Практические задачи

1. **Кинематика Swerve Drive:** Робот имеет квадратную базу с расстоянием между центрами модулей $0.60 \times 0.60\text{ м}$ (т.е. $x_i = \pm 0.30\text{ м},\; y_i = \pm 0.30\text{ м}$). Робот движется с $v_x = 3.0\text{ м/с},\; v_y = 0,\; \omega = 4.0\text{ рад/с}$. Вычислите целевую скорость $v_i$ и угол $\alpha_i$ для переднего левого ($FL: +0.3, +0.3$) и заднего правого ($BR: -0.3, -0.3$) модулей. Если максимальная скорость колеса $v_{\max} = 4.5\text{ м/с}$, примените денормализацию (`desaturateWheelSpeeds`).
2. **Оптимизация и Cosine Scaling:** Текущий угол модуля $\alpha_{\text{meas}} = 20^\circ$, а кинематика требует $\alpha_{\text{target}} = 160^\circ$ и $v = 4.0\text{ м/с}$. Найдите оптимизированный целевой угол и скорость после `SwerveModuleState.optimize`, а затем вычислите мгновенную команду скорости с учётом косинусной компенсации.
3. **Энергетика и Brownout:** Аккумулятор FRC имеет ЭДС $E = 12.6\text{ В}$ и внутреннее сопротивление $R_{\text{int}} = 0.022\text{ Ом}$ (включая провода и контакты главного автомата). Какой максимальный суммарный ток $I_{\max}$ может потреблять робот, прежде чем напряжение на клеммах roboRIO упадёт до порога brownout $V_{\text{min}} = 6.8\text{ В}$? Как изменятся ваши лимиты `SupplyCurrentLimit` для 4 тяговых моторов, если механизмы в пике потребляют 80 А?
4. **Настройка EKF для AprilTag:** Камера обнаружила 2 AprilTag на среднем расстоянии $d = 2.5\text{ м}$, а через секунду — 1 AprilTag на расстоянии $d = 4.0\text{ м}$. Во сколько раз увеличится дисперсия $\sigma_{x,y}^2$ (вес в матрице $\mathbf{R}$ фильтра Калмана) во втором случае по формуле из раздела 19.4?
5. **Расчёт MotionMagic с S-curve (Jerk):** Лифту нужно подняться на $1.2\text{ м}$ с максимальной скоростью $v_{\max} = 2.4\text{ м/с}$ и ускорением $a_{\max} = 8.0\text{ м/с}^2$. Сравните время подъёма для трапецеидального профиля ($J = \infty$) и S-curve профиля с ограничением рывка $J = 40\text{ м/с}^3$. На сколько миллисекунд S-curve медленнее и почему команды FRC всё равно выбирают его?
