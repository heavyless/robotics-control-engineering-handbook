# Глава 18. Мастерство управления в FTC

FIRST Tech Challenge (FTC) — это переход от компактной робототехники к полноценному встраиваемому программированию на **Java** (или Kotlin) под управлением Android (REV Control Hub). В FTC заезд состоит из **30-секундного автонома** и **2-минутного телеуправления (TeleOp)**, где робот массой 12–18 кг с 8 моторами и 12 сервоприводами должен совершать быстрые, плавные и точные циклы на поле $3.66 \times 3.66\text{ м}$ ($12 \times 12\text{ футов}$).

Если в WRO главным врагом является освещение зала, то в FTC главный скрытый враг — **латентность шины I2C/RS-485 внутри REV Control Hub** и **деградация частоты цикла управления**. Команды, которые пишут наивный код с прямым чтением энкодеров и IMU в каждой строке, получают цикл 20–30 Гц, на котором любой PIDF-регулятор и планировщик траекторий превращаются в нестабильную кашу.

В этой главе мы разберём инженерные практики топовых команд FTC: разгон цикла до 200+ Гц через `LynxModule Bulk Caching`, одометрию Mecanum с трёхколёсными dead-wheels (и интеграцию с Road Runner / Pedro Pathing), управление линейными лифтами с компенсацией гравитации ($k_G$), автоматизацию захватов и неблокирующие конечные автоматы (FSM).

---

## 18.1. Оптимизация времени цикла: LynxModule Bulk Caching и 200+ Hz

Внутри REV Control Hub процессор Android (Linux) общается с двумя микроконтроллерами управления периферией (встроенным Lynx-модулем и внешним Expansion Hub) по последовательному протоколу **RS-485** на скорости 460.8 кбит/с.

### Почему наивный код «тормозит»

Каждый отдельный вызов `motor.getCurrentPosition()`, `motor.getVelocity()`, `digitalChannel.getState()` или `analogInput.getVoltage()` порождает **синхронную транзакцию запрос–ответ** по шине RS-485, занимающую **~2.5–3.5 мс**.
Если в цикле `loop()` опрашиваются 4 энкодера, 2 датчика касания и 1 лифт:
$$T_{\text{loop}} \approx 7 \times 3\text{ мс} + 5\text{ мс (запись моторов)} \approx 26\text{ мс} \implies f_s \approx 38\text{ Гц}$$

А если добавить чтение встроенного BNO055/BHI260AP IMU по шине **I2C** (~5–7 мс на запрос), частота падает ниже **30 Гц**.

### Решение: `BulkCachingMode.MANUAL`

Протокол Lynx позволяет одним пакетом (`getBulkInputData`) считать **сразу все** энкодеры, цифровые и аналоговые входы, а также скорости моторов с одного хаба за **~2.5–3.0 мс** вместо 20+ мс!

В FTC SDK есть три режима кэширования:
- `OFF` — каждый вызов идёт по шине (медленно, по умолчанию).
- `AUTO` — кэш обновляется автоматически при повторном чтении одного и того же датчика (удобно, но легко случайно сбросить кэш лишний раз внутри итерации).
- `MANUAL` — **золотой стандарт**. Вы сами сбрасываете кэш ровно 1 раз в начале каждой итерации цикла, гарантируя одно пакетное чтение на хаб за тик.

| Конфигурация чтения (1 Control Hub + 1 Expansion Hub) | Типичное $T_{\text{loop}}$ | Частота $f_s$ | Пригодность для PID / Pathing |
| :--- | :---: | :---: | :--- |
| `BulkCachingMode.OFF` + чтение IMU каждый тик | 30–45 мс | 22–33 Гц | Плохо (сильный фазовый лаг) |
| `BulkCachingMode.MANUAL` + чтение IMU каждый тик | 10–14 мс | 70–100 Гц | Приемлемо |
| `BulkCachingMode.MANUAL` + 3-wheel odometry (без IMU) | 3.5–5.5 мс | 180–285 Гц | Отлично (уровень мирового финала) |
| `MANUAL` + 3-wheel + кеширование записи моторов (deadband) | **2.5–4.0 мс** | **250–400 Гц** | **Максимум для REV Hardware** |

> **Критическая оптимизация записи:** Запись мощности `motor.setPower(p)` тоже стоит ~1.5–2 мс по RS-485! Если мощность мотора изменилась меньше чем на `0.005` (и не равна точно `0.0`), **не отправляйте команду на хаб**. Кэширование записей (write caching) ускоряет цикл ещё на 30–40%.

```java
package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.List;

/**
 * Обёртка над DcMotorEx с кэшированием записи для снижения нагрузки на RS-485.
 */
public class CachingMotor {
    private final DcMotorEx motor;
    private double lastPower = Double.NaN;
    private static final double EPSILON = 0.005;

    public CachingMotor(DcMotorEx motor) {
        this.motor = motor;
    }

    public void setPower(double power) {
        // Всегда отправляем 0.0 и крайние значения ±1.0 для гарантированной остановки/максимума
        boolean forceWrite = (power == 0.0 || Math.abs(power) >= 1.0);
        if (Double.isNaN(lastPower) || forceWrite || Math.abs(power - lastPower) > EPSILON) {
            motor.setPower(power);
            lastPower = power;
        }
    }

    public int getCurrentPosition() {
        return motor.getCurrentPosition(); // Берётся из Bulk-кэша (0 мс)
    }

    public double getVelocity() {
        return motor.getVelocity();        // Берётся из Bulk-кэша (0 мс)
    }
}

/**
 * Инициализация и обновление Manual Bulk Caching для всех хабов.
 */
public class BulkReadManager {
    private final List<LynxModule> allHubs;

    public BulkReadManager(HardwareMap hardwareMap) {
        this.allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    /** Вызывать строго 1 раз в начале каждой итерации loop() / while (opModeIsActive()). */
    public void clearCache() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }
}
```

---

## 18.2. Архитектура Mecanum + Dead-Wheel одометрия

Подавляющее большинство роботов FTC используют 4-колёсную **Mecanum-базу** (голономное шасси с роликами под $45^\circ$). Она позволяет одновременно двигаться вперёд ($v_x$), вбок ($v_y$, strafe) и вращаться ($\omega$).

### Обратная кинематика Mecanum (с сохранением пропорций)

Для заданных нормированных команд $v_x, v_y, \omega \in [-1, 1]$ (где $+x$ — вперёд, $+y$ — влево, $+\omega$ — против часовой стрелки):

$$\begin{aligned}
p_{FL} &= v_x - v_y - \omega \\
p_{BL} &= v_x + v_y - \omega \\
p_{FR} &= v_x + v_y + \omega \\
p_{BR} &= v_x - v_y + \omega
\end{aligned}$$

Если $\max(|p_{FL}|, |p_{BL}|, |p_{FR}|, |p_{BR}|) > 1.0$, все четыре мощности делятся на этот максимум (денормализация), чтобы сохранить направление вектора движения и не потерять вращение при насыщении моторов.

Для **Field-Centric** (ориентированного на поле) управления вектор $(v_x^{\text{field}}, v_y^{\text{field}})$ поворачивается на угол $-\theta$ (текущий курс робота):

$$\begin{bmatrix} v_x^{\text{robot}} \\ v_y^{\text{robot}} \end{bmatrix} = \begin{bmatrix} \cos\theta & \sin\theta \\ -\sin\theta & \cos\theta \end{bmatrix} \begin{bmatrix} v_x^{\text{field}} \\ v_y^{\text{field}} \end{bmatrix}$$

### Почему энкодеры ведущих колёс не подходят для одометрии

Ролики Mecanum-колёс проскальзывают по пенополиуретановым матам FTC при любом ускорении и особенно при боковом движении (strafe), давая ошибку 10–25%. Поэтому в FTC используют **подпружиненные неприводные колёса одометрии (dead wheels)** — маленькие омни-колёса, сидящие на высокоразрешающих энкодерах (например, REV Through Bore Encoder — 8192 тика/оборот или GoBILDA Pinpoint/Odometry Pods).

### Математика 3-колёсной одометрии с экспоненциальной картой (Pose Exponential)

Расположим три dead-wheel энкодера:
- **Левый продольный** ($L$) на расстоянии $+y_L$ от центра;
- **Правый продольный** ($R$) на расстоянии $-y_R$ от центра (колея $B = y_L + y_R$);
- **Поперечный (strafe)** ($S$) со смещением $x_S$ вдоль оси $X$ от центра вращения.

За один шаг цикла $\Delta t$ (при 200 Гц это 5 мс) энкодеры измеряют малые приращения пути в дюймах или метрах: $\Delta L, \Delta R, \Delta S$.

Приращение угла и локальных перемещений в системе робота:

$$\Delta\theta = \frac{\Delta R - \Delta L}{B}$$

$$\Delta x_{\text{local}} = \frac{\Delta L + \Delta R}{2}$$

$$\Delta y_{\text{local}} = \Delta S - x_S \cdot \Delta\theta$$

Обратите внимание на член $-x_S \cdot \Delta\theta$: при повороте на месте поперечное колесо, смещённое от центра на $x_S$, тоже крутится, описывая дугу радиуса $x_S$. Вычитая этот вклад, мы получаем чистое боковое смещение!

Чтобы избежать ошибки прямолинейной аппроксимации на дугах, в **Road Runner** и **Pedro Pathing** применяется **экспоненциальное отображение $\exp(\mathfrak{se}(2))$** (интегрирование по дуге окружности):

$$\begin{bmatrix} \Delta x_{\text{arc}} \\ \Delta y_{\text{arc}} \end{bmatrix} = \begin{bmatrix} \dfrac{\sin\Delta\theta}{\Delta\theta} & -\dfrac{1 - \cos\Delta\theta}{\Delta\theta} \\[8pt] \dfrac{1 - \cos\Delta\theta}{\Delta\theta} & \dfrac{\sin\Delta\theta}{\Delta\theta} \end{bmatrix} \begin{bmatrix} \Delta x_{\text{local}} \\ \Delta y_{\text{local}} \end{bmatrix}$$

При $|\Delta\theta| < 10^{-6}$ используется разложение в ряд Тейлора: $\frac{\sin\Delta\theta}{\Delta\theta} \approx 1 - \frac{\Delta\theta^2}{6}$ и $\frac{1 - \cos\Delta\theta}{\Delta\theta} \approx \frac{\Delta\theta}{2}$. Затем вектор поворачивается на текущий глобальный угол $\theta_k$ и прибавляется к позе $(x_k, y_k, \theta_k)$.

### Road Runner vs Pedro Pathing vs GoBILDA Pinpoint

| Инструмент | Основной алгоритм следования | Преимущества | Когда выбирать |
| :--- | :--- | :--- | :--- |
| **Road Runner v1.0** | Time-parameterized сплайны + Feedforward + Ramsete/Holonomic PID | Проверенная экосистема, строгий профиль ускорений, встроенный тюнер | Когда важна предсказуемость по времени и классические профили |
| **Pedro Pathing** | Кривые Безье + реактивный **Centripetal Force Correction** (векторный контроллер) | Невероятно плавные и быстрые дуги, минимальный overshoot на высоких скоростях | Для скоростных цикличных автономов (Into The Deep и новее) |
| **GoBILDA Pinpoint** | Внешний I2C-компьютер одометрии (1500 Гц внутри, 2 dead-wheels + встроенный IMU) | Разгружает Control Hub, нет дрейфа по углу, 1 чтение за тик | Если не хочется терять 3 порта энкодеров и возиться с калибровкой 3-го колеса |

---

## 18.3. Управление линейными слайдами и лифтами: PIDF + $k_G$

Практически в каждом сезоне FTC роботу нужен телескопический линейный лифт (Viper Slides / Misumi SAR2 / SAR3), поднимающий манипулятор на высоту до 1–1.5 метров за 0.5–0.8 секунды.

### Физика лифта и почему чистый PID не работает

На вертикальный или наклонный (под углом $\alpha$ к горизонту) лифт действует постоянная сила тяжести:

$$F_g = m g \sin\alpha$$

Если использовать обычный PD-регулятор, то для удержания лифта на весу ему потребуется постоянная ненулевая ошибка $e_{ss} = \frac{F_g}{K_p}$ (лифт провисает ниже цели). Если добавить большой $K_i$, при быстром подъёме накопится интеграл (windup) и лифт жёстко ударится в верхний ограничитель или будет раскачиваться.

### Правильный закон управления: PD + Gravity Feedforward ($k_G$) + Motion Profile

Компенсируем гравитацию **явным постоянным слагаемым** $k_G$ (в единицах мощности $[-1, 1]$), а при движении добавляем скоростную и ускорительную составляющие feedforward:

$$u(t) = K_p \cdot (x_{\text{ref}} - x) + K_d \cdot (v_{\text{ref}} - v) + k_G + k_S \cdot \text{sign}(v_{\text{ref}}) + k_V \cdot v_{\text{ref}} + k_A \cdot a_{\text{ref}}$$

где:
- $k_G$ — минимальная мощность удержания лифта в равновесии (находится экспериментально: подавайте мощность с шагом `0.01`, пока лифт не перестанет опускаться и не начнёт ползти вверх; обычно $k_G \in [0.04,\; 0.12]$);
- $k_S$ — компенсация статического трения в тросах и подшипниках;
- $(x_{\text{ref}}, v_{\text{ref}}, a_{\text{ref}})$ — текущая точка асимметричного трапецеидального профиля (быстрый подъём, более мягкое опускание, чтобы не порвать нить Dyneema).

```java
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;

/**
 * Контроллер линейного лифта FTC с PIDF + kG, программными лимитами и автообнулением.
 */
public class LinearSlideSubsystem {
    private final DcMotorEx leftSlide;
    private final DcMotorEx rightSlide;
    private final TouchSensor bottomLimit;

    // Коэффициенты (настраиваются в FTC Dashboard в реальном времени)
    public static double kP = 0.0085;
    public static double kD = 0.0004;
    public static double kG = 0.075;      // Компенсация гравитации
    public static double MAX_TICKS = 2400.0;
    public static double MIN_TICKS = 0.0;

    private double targetTicks = 0.0;
    private double lastError = 0.0;
    private double lastTimeSec = 0.0;
    private boolean manualOverride = false;

    public LinearSlideSubsystem(DcMotorEx left, DcMotorEx right, TouchSensor bottomLimit) {
        this.leftSlide = left;
        this.rightSlide = right;
        this.bottomLimit = bottomLimit;

        // Критично: используем RUN_WITHOUT_ENCODER для внешнего контроля напряжения/PID!
        leftSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftSlide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightSlide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        leftSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setTarget(double ticks) {
        manualOverride = false;
        targetTicks = Math.max(MIN_TICKS, Math.min(MAX_TICKS, ticks));
    }

    public double getPosition() {
        return leftSlide.getCurrentPosition();
    }

    public boolean atTarget(double toleranceTicks) {
        return Math.abs(targetTicks - getPosition()) <= toleranceTicks;
    }

    /** Вызывать каждый тик цикла (200+ Hz). */
    public void update(double nowSec) {
        if (manualOverride) return;

        // Аппаратное обнуление при касании концевика внизу
        if (bottomLimit.isPressed() && targetTicks <= 10.0) {
            if (Math.abs(leftSlide.getCurrentPosition()) > 5) {
                leftSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                leftSlide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            setBothPower(0.0);
            lastError = 0.0;
            lastTimeSec = nowSec;
            return;
        }

        double dt = (lastTimeSec == 0.0) ? 0.005 : Math.max(nowSec - lastTimeSec, 0.001);
        lastTimeSec = nowSec;

        double pos = getPosition();
        double error = targetTicks - pos;
        double derivative = (error - lastError) / dt;
        lastError = error;

        double power = kP * error + kD * derivative + kG;

        // Ограничение скорости опускания, чтобы не прослабить трос
        power = Math.max(-0.65, Math.min(1.0, power));
        setBothPower(power);
    }

    private void setBothPower(double power) {
        leftSlide.setPower(power);
        rightSlide.setPower(power);
    }
}
```

> **Почему `RUN_WITHOUT_ENCODER`, а не `RUN_TO_POSITION`?** Встроенный в прошивку REV Hub режим `RUN_TO_POSITION` работает с фиксированной низкой частотой обновления, не поддерживает feedforward по гравитации $k_G$ и не даёт сглаживать профиль скорости. На двухмоторном лифте `RUN_TO_POSITION` на каждом моторе часто приводит к «борьбе» моторов друг с другом и перегреву.

---

## 18.4. Захват и ориентирование игровых элементов

В современном FTC (Centerstage, Into The Deep и др.) время цикла (cycle time) — главный показатель эффективности. Робот должен подобрать элемент с пола, определить его цвет/ориентацию и переложить в скоринг-механизм (transfer) за доли секунды.

### Сенсорная автоматизация захвата

1. **Оптический датчик расстояния и цвета (REV Color Sensor V3):**
   - Используется как датчик приближения (`getDistance(DistanceUnit.MM)`) и цветовой фильтр для автоматического выброса элементов чужого альянса (anti-foul rejection).
   - **Осторожно с I2C!** Не опрашивайте Color Sensor V3 на каждом тике 250-герцового цикла. Читайте его **только в состоянии активного забора (`INTAKING`)** и не чаще 1 раза в 25–30 мс (троттлинг по таймеру).
2. **Детекция тока мотора интейка:**
   - В `DcMotorEx` метод `getCurrent(CurrentUnit.AMPS)` читает ток с хаба. При заклинивании игрового элемента в роликах ток резко подскакивает выше `5.5–7.0 A`. Автоматический кратковременный реверс на 150 мс спасает робота от штрафа за захват двух элементов одновременно.
3. **Ориентирование сервоприводом (Wrist / Turret):**
   - Сервоприводы в FTC не имеют обратной связи по положению (если не установлен внешний потенциометр или Axon Servo с аналоговым выходом). Поэтому переход между позициями в автомате всегда сопровождается **таймером ожидания** (например, 180 мс на поворот кисти) с учётом реальной скорости сервы (~$0.10\text{ с} / 60^\circ$).

---

## 18.5. Конечные автоматы (FSM) в `OpMode` и `LinearOpMode`

Главная архитектурная ошибка начинающих FTC-команд — использование блокирующих вызовов `sleep(500)` в TeleOp или внутри параллельных действий в автономе. Пока программа спит в `sleep(500)`, водитель **полностью теряет управление шасси**, а PID-контроллер лифта **перестаёт обновляться** (и лифт падает вниз!).

### Правило неблокирующего цикла

Вся логика подсистем строится вокруг **конечного автомата (Finite State Machine, FSM)**, который вызывается в главном цикле каждые 4–5 мс и **никогда не блокирует поток**.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> EXTEND_INTAKE: Нажата кнопка A
    EXTEND_INTAKE --> INTAKING: Слайды выдвинуты
    INTAKING --> RETRACT_TRANSFER: Датчик увидел элемент
    INTAKING --> IDLE: Отмена водителем
    RETRACT_TRANSFER --> CLAMP_OUTTAKE: Слайды дома + таймер 150 мс
    CLAMP_OUTTAKE --> LIFT_TO_SCORE: Клешня закрыта + таймер 120 мс
    LIFT_TO_SCORE --> READY_TO_SCORE: Лифт в цели (err < 25 ticks)
    READY_TO_SCORE --> DEPOSIT: Нажата кнопка B
    DEPOSIT --> RETURN_HOME: Таймер сброса 200 мс
    RETURN_HOME --> IDLE: Лифт на концевике
```

### Пример неблокирующего FSM в TeleOp

```java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Main TeleOp FSM")
public class MainTeleOpFSM extends OpMode {

    enum RobotState {
        IDLE,
        INTAKING,
        TRANSFER_CLAMP,
        LIFTING,
        READY_TO_SCORE,
        DEPOSITING,
        RETURNING
    }

    private RobotState state = RobotState.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime loopClock = new ElapsedTime();

    private BulkReadManager bulkManager;
    private LinearSlideSubsystem slides;
    // ... остальные подсистемы (drive, intake, claw)

    @Override
    public void init() {
        bulkManager = new BulkReadManager(hardwareMap);
        // Инициализация подсистем...
    }

    @Override
    public void start() {
        loopClock.reset();
        stateTimer.reset();
    }

    @Override
    public void loop() {
        // 1. Один пакетный сброс кэша в начале каждого тика
        bulkManager.clearCache();
        double now = loopClock.seconds();

        // 2. Шасси работает ВСЕГДА, независимо от состояния манипулятора
        updateMecanumDrive();

        // 3. Обновление неблокирующего конечного автомата
        switch (state) {
            case IDLE:
                if (gamepad1.right_trigger > 0.2) {
                    setIntakePower(1.0);
                    transitionTo(RobotState.INTAKING);
                }
                break;

            case INTAKING:
                if (hasGamePiece()) {
                    setIntakePower(0.0);
                    closeOuttakeClaw();
                    transitionTo(RobotState.TRANSFER_CLAMP);
                } else if (gamepad1.b) {
                    setIntakePower(0.0);
                    transitionTo(RobotState.IDLE);
                }
                break;

            case TRANSFER_CLAMP:
                // Неблокирующее ожидание 140 мс на смыкание сервопривода
                if (stateTimer.milliseconds() >= 140) {
                    slides.setTarget(2100);
                    transitionTo(RobotState.LIFTING);
                }
                break;

            case LIFTING:
                if (slides.atTarget(30)) {
                    transitionTo(RobotState.READY_TO_SCORE);
                }
                break;

            case READY_TO_SCORE:
                if (gamepad1.a) {
                    openOuttakeClaw();
                    transitionTo(RobotState.DEPOSITING);
                }
                break;

            case DEPOSITING:
                if (stateTimer.milliseconds() >= 200) {
                    slides.setTarget(0);
                    transitionTo(RobotState.RETURNING);
                }
                break;

            case RETURNING:
                if (slides.atTarget(25)) {
                    transitionTo(RobotState.IDLE);
                }
                break;
        }

        // 4. Обновление замкнутых контуров подсистем на каждом тике
        slides.update(now);
    }

    private void transitionTo(RobotState next) {
        state = next;
        stateTimer.reset();
    }

    // Заглушки методов подсистем для компактности примера
    private void updateMecanumDrive() {}
    private void setIntakePower(double p) {}
    private boolean hasGamePiece() { return false; }
    private void closeOuttakeClaw() {}
    private void openOuttakeClaw() {}
}
```

### Интеграция с `LinearOpMode` (Автоном)

В автономе (`LinearOpMode`) многие команды используют библиотеку **FTCLib** (Command-Based архитектура, портированная из WPILib) или цикл `while (opModeIsActive())`, внутри которого одновременно вызываются:
1. `bulkManager.clearCache()`;
2. `follower.update()` (Road Runner / Pedro Pathing);
3. `slides.update(now)`;
4. `autoFSM.update()` (конечный автомат шагов автонома).

Такой паттерн позволяет поднимать лифт **во время движения робота** к корзине (параллельное выполнение), сокращая время автонома на 5–8 секунд и добавляя 2–3 лишних скоринг-цикла.

---

## 18.6. Разбор реальных боевых ошибок на соревнованиях FTC

| № | Симптом на поле | Истинная причина | Инженерное решение |
| :-: | :--- | :--- | :--- |
| 1 | В начале матча лифт работает идеально, а к 2-й минуте недоезжает 5 см или бьётся в верхний упор | Просадка напряжения батареи с 13.5 В до 11.8 В меняет эффективный коэффициент $k_G$ и $K_p$ | Ввести **компенсацию напряжения**: умножать выходную мощность на $12.0 / V_{\text{batt}}$ (читая напряжение раз в 200 мс!) |
| 2 | Одометрия идеально едет по прямой, но при повороте на $360^\circ$ смещается вбок на 10 см | Неточно измерено смещение поперечного колеса $x_S$ (forward offset) | Провести калибровку вращением на месте (Spin Test) и подобрать $x_S = \Delta S / \Delta\theta$ |
| 3 | Во время TeleOp при включении датчика цвета управление шасси становится «кисельным» | Color Sensor V3 опрашивается по I2C на каждом тике + включена телеметрия с 20 строками | Опрашивать I2C не чаще 30 Гц и только в нужных состояниях; ограничить отправку `telemetry.update()` до 10–15 Гц |
| 4 | После столкновения с соперником робот «потерял» ноль лифта и порвал трос | Механический проскок троса на шкиве или перезагрузка хаба при электростатическом разряде (ESD) | Установить аппаратный концевик внизу для автообнуления + программный лимит + антистатический ремешок заземления |
| 5 | Моторы Mecanum на левой и правой стороне имеют разную скорость при одинаковом `setPower` | На одном хабе подключены 4 мотора, а на другом — 0 (неравномерная просадка шины питания) или разное трение в цепях | Распределить тяговые нагрузки равномерно, использовать PID по скорости или компенсацию напряжения |

---

## 18.7. Практические задачи

1. **Бюджет времени цикла:** У робота 1 Control Hub и 1 Expansion Hub. На Control Hub висят 3 dead-wheel энкодера и 4 мотора шасси; на Expansion Hub — 2 мотора лифта, 1 концевик и 1 датчик цвета I2C. Оцените частоту цикла $f_s$ в трёх сценариях: (а) `BulkCachingMode.OFF`, (б) `MANUAL` с чтением датчика цвета каждый тик, (в) `MANUAL` с чтением датчика цвета раз в 30 мс и write-кэшированием моторов.
2. **Калибровка 3-колёсной одометрии:** Робот повернулся строго на 5 полных оборотов против часовой стрелки ($\Delta\theta = 10\pi\text{ рад}$). При этом левый энкодер прошёл $-188.5\text{ дюймов}$, правый $+188.5\text{ дюймов}$, а поперечный $+141.4\text{ дюйма}$. Вычислите эффективную колею $B$ и продольное смещение поперечного колеса $x_S$.
3. **Компенсация напряжения для лифта:** На свежезаряженной батарее ($13.2\text{ В}$) лифт висит в равновесии при $k_G = 0.070$. Какую мощность нужно подать при просадке батареи до $11.5\text{ В}$, чтобы удержать лифт в равновесии без статической ошибки? Напишите формулу компенсации напряжения.
4. **Интеграция Field-Centric:** Робот повёрнут на угол $\theta = 60^\circ$ (против часовой стрелки относительно поля). Водитель отклонил стик строго «вперёд по полю» ($v_x^{\text{field}} = 1.0,\; v_y^{\text{field}} = 0.0,\; \omega = 0$). Вычислите нормированные мощности всех четырёх Mecanum-моторов ($p_{FL}, p_{BL}, p_{FR}, p_{BR}$).
5. **Проектирование неблокирующего FSM:** Напишите диаграмму состояний и Java-каркас FSM для автонома, который одновременно: (1) едет по кривой Безье к зоне забора, (2) за 0.4 с до прибытия опускает лифт в позицию `0`, (3) включает интейк и ждёт датчик цвета, (4) при обнаружении чужого цвета делает 250-миллисекундный реверс интейка, не останавливая телеметрию и одометрию.
