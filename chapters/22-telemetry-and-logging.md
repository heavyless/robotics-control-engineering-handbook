# Глава 22. Телеметрия, логирование и разбор полётов

«У нас робот в матче почему-то поехал не туда!» — самая бесполезная фраза в пит-зоне соревнований. Без телеметрии и логов поиск причины превращается в гадание на кофейной гуще: то ли отвалился провод CAN, то ли просел аккумулятор, то ли камера поймала блик прожектора.

Инженерный подход к спортивной робототехнике опирается на принцип **«чёрного ящика» (Flight Data Recorder)**: каждый цикл управления (каждые 10–20 мс) робот записывает в энергонезависимую память все входы датчиков, внутренние состояния регуляторов и выходные команды. В этой главе мы изучим инструменты телеметрии для FRC, FTC и WRO, концепцию детерминированного воспроизведения (Replay) и методику быстрого постматчевого анализа.

---

## 22.1. Архитектура телеметрии и логирования

Важно различать два потока данных:
* **Онлайн-телеметрия (Live Telemetry)** — передача данных по Wi-Fi/Bluetooth на ноутбук оператора во время отладки. Имеет ограничения по пропускной способности (в FRC лимит FMS — **4 Мбит/с** на весь трафик, включая камеру!) и может терять пакеты.
* **Логирование на борт (On-board Logging)** — запись бинарного файла на USB-флешку / SD-карту робота. Не зависит от качества Wi-Fi, сохраняет каждый цикл управления с микросекундной меткой времени и служит главным источником истины после матча.

```mermaid
flowchart TD
    HW["Датчики и контроллеры\n(CAN, IMU, Vision, Battery)"] --> LOOP["Цикл управления\n(20 мс / 50 Гц)"]
    LOOP -->|"Сырые входы и выходы"| LOG["Бортовой логгер\n(.wpilog / .csv)"]
    LOOP -->|"С прореживанием\nили ключевые каналы"| NT["Сетевая телеметрия\n(NT4 / FTC Dashboard)"]
    LOG --> USB["USB / SD-карта\n(Чёрный ящик)"]
    NT --> DASH["Ноутбук / Driver Station\n(AdvantageScope / FtcDashboard)"]
    USB -->|"После матча"| REPLAY["Разбор полётов\nи Deterministic Replay"]
```

---

## 22.2. Стек FRC: NetworkTables 4, WPILog и AdvantageKit

### 22.2.1. NetworkTables 4 (NT4) и WPILog

В WPILib (FRC) основным протоколом обмена является **NetworkTables 4 (NT4)** (поверх WebSockets + MessagePack). В отличие от устаревшего NT3, NT4 использует строгую типизацию (`DoublePublisher`, `StructPublisher`), поддерживает метки времени сервера и позволяет клиентам подписываться только на нужные топики.

**WPILog (`DataLogManager`)** — встроенный бинарный формат логов `.wpilog`, оптимизированный для минимального влияния на время цикла (запись происходит в отдельном низкоприоритетном потоке). Включив две строки в `Robot.robotInit()`, команда автоматически получает запись всех записей NetworkTables, событий Driver Station (джойстики, режимы матча) и системных сообщений консоли:

```java
// В Robot.java -> robotInit()
DataLogManager.start(); // Автоматически ищет USB-накопитель, иначе пишет в /home/lvuser/logs
DriverStation.startDataLog(DataLogManager.getLog());
```

Для высокочастотных данных (например, Swerve-одометрия на 250 Гц), которые не нужно гонять по сети во время матча, используют прямой `DoubleLogEntry` или `StructLogEntry`:

```java
private final DoubleLogEntry m_wheelVelLog =
    new DoubleLogEntry(DataLogManager.getLog(), "/Shooter/VelocityRPM");

// В periodic():
m_wheelVelLog.append(m_encoder.getRate());
```

### 22.2.2. AdvantageKit и детерминированный Replay

**AdvantageKit** (FRC 6328) выводит логирование на уровень аэрокосмической отрасли благодаря концепции **детерминированного воспроизведения (Deterministic Replay)**.

Идея проста, но требует строгой архитектурной дисциплины:
1. Весь код робота делится на **IO-слой** (чтение реальных датчиков и запись в моторы) и **логику управления** (PID, одометрия, FSM, планировщик).
2. На каждом такте цикла AdvantageKit **сначала** считывает все входы от датчиков в структуру `@AutoLog` (`inputs`) и **сохраняет их в лог-файл**.
3. Вся логика робота имеет право обращаться **только** к этим залогированным входам (включая время через `Timer.getFPGATimestamp()`).

Что это даёт? Если в четвертьфинале робот сбился с траектории, вы скачиваете `.wpilog` с робота, запускаете код на ноутбуке в режиме `REPLAY`, и AdvantageKit «скармливает» вашей программе **те же самые показания датчиков** с точностью до бита! Вы можете:
* Добавить новые `Logger.recordOutput(...)` для отладки переменных, которые даже не логировались во время матча.
* Изменить коэффициенты фильтра или логику FSM, перезапустить Replay и проверить, как бы повёл себя робот в том же самом матче (для алгоритмов оценки состояния, например, фильтра Калмана или Vision Pose Estimator).

```java
// Пример IO-структуры AdvantageKit
public interface ShooterIO {
  @AutoLog
  class ShooterIOInputs {
    public double velocityRadPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  default void updateInputs(ShooterIOInputs inputs) {}
  default void setVoltage(double volts) {}
}

// В подсистеме ShooterSubsystem:
@Override
public void periodic() {
  io.updateInputs(inputs);
  Logger.processInputs("Shooter", inputs); // В REAL пишет в лог, в REPLAY читает из лога!

  double outputVolts = controller.calculate(inputs.velocityRadPerSec, setpointRadPerSec);
  io.setVoltage(outputVolts);

  Logger.recordOutput("Shooter/SetpointRadPerSec", setpointRadPerSec);
  Logger.recordOutput("Shooter/ErrorRadPerSec", setpointRadPerSec - inputs.velocityRadPerSec);
}
```

Ниже показана разница потоков данных в режимах `REAL` и `REPLAY` — именно эта изоляция гарантирует побитовую воспроизводимость (bit-exact replay):

```mermaid
sequenceDiagram
    participant HW as Реальное железо (CAN/DIO)
    participant IO as ShooterIO (Hardware/Replay)
    participant LOG as AdvantageKit Logger
    participant SUB as ShooterSubsystem (PID/FF)

    Note over HW,SUB: Режим REAL (на матче)
    SUB->>IO: updateInputs(inputs)
    IO->>HW: Чтение энкодера, тока, напряжения
    HW-->>IO: Сырые данные
    SUB->>LOG: processInputs("Shooter", inputs)
    LOG->>LOG: Запись inputs в .wpilog
    SUB->>SUB: Расчёт PID + FF
    SUB->>IO: setVoltage(u)
    SUB->>LOG: recordOutput("Setpoint", "Error")

    Note over HW,SUB: Режим REPLAY (на ноутбуке)
    SUB->>LOG: processInputs("Shooter", inputs)
    LOG-->>SUB: Подстановка inputs из .wpilog
    SUB->>SUB: Повторный расчёт PID + FF (новый код!)
    SUB->>LOG: recordOutput(...) -> новый .wpilog
```

### 22.2.3. Логирование на C++ (WPILib `DataLog` + NT4)

Командам FRC на C++ важно избегать динамических аллокаций строк (`std::string`) внутри 20-миллисекундного цикла. Создавайте объекты `DoubleLogEntry` и `DoublePublisher` один раз в конструкторе подсистемы:

```cpp
#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTableInstance.h>
#include <wpi/DataLog.h>
#include <frc/DataLogManager.h>

class ArmTelemetry {
 public:
  ArmTelemetry() {
    auto& log = frc::DataLogManager::GetLog();
    m_angleLog = wpi::log::DoubleLogEntry(log, "/Arm/AngleRad");
    m_setpointLog = wpi::log::DoubleLogEntry(log, "/Arm/SetpointRad");
    m_currentLog = wpi::log::DoubleLogEntry(log, "/Arm/StatorCurrentAmps");

    auto table = nt::NetworkTableInstance::GetDefault().GetTable("Arm");
    m_anglePub = table->GetDoubleTopic("AngleRad").Publish();
    m_setpointPub = table->GetDoubleTopic("SetpointRad").Publish();
  }

  void Update(double angleRad, double setpointRad, double currentAmps) {
    // В бортовой лог пишем на полной частоте цикла (50 Гц)
    m_angleLog.Append(angleRad);
    m_setpointLog.Append(setpointRad);
    m_currentLog.Append(currentAmps);

    // В сеть публикуем только ключевые графики
    m_anglePub.Set(angleRad);
    m_setpointPub.Set(setpointRad);
  }

 private:
  wpi::log::DoubleLogEntry m_angleLog;
  wpi::log::DoubleLogEntry m_setpointLog;
  wpi::log::DoubleLogEntry m_currentLog;
  nt::DoublePublisher m_anglePub;
  nt::DoublePublisher m_setpointPub;
};
```

---

## 22.3. Стек FTC: FtcDashboard и расширенная телеметрия

В **FIRST Tech Challenge (FTC)** стандартная телеметрия Driver Hub выводит лишь текст, что почти бесполезно для настройки PID и анализа переходных процессов. Индустриальный стандарт в FTC — библиотека **FTC Dashboard** (`com.acmerobotics.dashboard`).

FTC Dashboard поднимает веб-сервер прямо на Control Hub (порт `8080`, адрес `http://192.168.43.1:8080/dash`) и предоставляет:
* **Графики в реальном времени** для любых числовых полей `TelemetryPacket`.
* **Горячую настройку констант** через аннотацию `@Config` — можно менять $K_p, K_i, K_d$ прямо в браузере без перекомпиляции и перезагрузки кода!
* **2D-карту поля (`FieldOverlay`)** — отображение траектории Road Runner / Pedro Pathing и реального положения робота.
* **Поток с веб-камеры** (OpenCV / AprilTag) для отладки компьютерного зрения.

```java
package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config // Все public static поля появятся в веб-интерфейсе для живой настройки!
@TeleOp(name = "SlidePIDTuning")
public class SlidePIDTuningOpMode extends LinearOpMode {
  public static double kP = 0.008;
  public static double kD = 0.0004;
  public static double kG = 0.12;
  public static int TARGET_TICKS = 1500;

  @Override
  public void runOpMode() {
    FtcDashboard dashboard = FtcDashboard.getInstance();
    telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

    DcMotorEx slideMotor = hardwareMap.get(DcMotorEx.class, "slideMotor");
    slideMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
    slideMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

    ElapsedTime timer = new ElapsedTime();
    double prevError = 0.0;
    double prevTime = 0.0;

    waitForStart();
    timer.reset();

    while (opModeIsActive()) {
      double now = timer.seconds();
      double dt = Math.max(now - prevTime, 1e-4);
      int pos = slideMotor.getCurrentPosition();

      double error = TARGET_TICKS - pos;
      double deriv = (error - prevError) / dt;
      double power = kP * error + kD * deriv + kG;
      slideMotor.setPower(Math.max(-1.0, Math.min(1.0, power)));

      // Отправка пакета для графиков в FtcDashboard
      TelemetryPacket packet = new TelemetryPacket();
      packet.put("target_ticks", TARGET_TICKS);
      packet.put("actual_ticks", pos);
      packet.put("power", power);
      packet.put("loop_ms", dt * 1000.0);
      dashboard.sendTelemetryPacket(packet);

      prevError = error;
      prevTime = now;
    }
  }
}
```

> [!WARNING]
> **Перед официальным матчем FTC обязательно отключайте передачу видеопотока и тяжелой телеметрии** или используйте `FtcDashboard.setTelemetryTransmissionInterval(50)`, чтобы не перегружать Wi-Fi канал между Control Hub и Driver Hub.

---

## 22.4. Стек WRO: логирование в файл на SPIKE Prime и EV3

На контроллерах **LEGO SPIKE Prime** (MicroPython / Pybricks) и **EV3** (ev3dev / Python) нет мощного Wi-Fi канала во время заезда, а память флеш-накопителя ограничена. Тем не менее, запись компактного CSV-лога в буфер ОЗУ с последующим сбросом на диск (или вывод в консоль через Bluetooth/USB после заезда) — один из самых эффективных приёмов для команд WRO.

### Почему нельзя писать на флеш-память SPIKE Prime на каждом такте?

Запись в файловую систему MicroPython (`f.write(...)` + `f.flush()`) может вызывать задержку до 15–40 мс из-за стирания страниц Flash-памяти, что моментально сломает PID-регулятор линии или гироскопа. Правильный паттерн — **кольцевой или предвыделенный буфер в ОЗУ** и сохранение файла после завершения проезда.

```python
# Пример для Pybricks / MicroPython на SPIKE Prime / EV3
import utime


class FlightLogger:
    """Быстрый in-memory логгер для WRO, не тормозящий цикл PID."""

    def __init__(self, max_samples: int = 1500):
        self.max_samples = max_samples
        self.buffer = []  # Список кортежей (t_ms, target, actual, u, batt_mv)
        self.t0 = utime.ticks_ms()

    def log(self, target: float, actual: float, output: float, batt_mv: int) -> None:
        if len(self.buffer) < self.max_samples:
            t_ms = utime.ticks_diff(utime.ticks_ms(), self.t0)
            self.buffer.append((t_ms, round(target, 2), round(actual, 2),
                                round(output, 1), batt_mv))

    def save_csv(self, filename: str = "run_log.csv") -> None:
        """Вызывается ПОСЛЕ остановки робота в конце заезда."""
        with open(filename, "w") as f:
            f.write("t_ms,target,actual,output,batt_mv\n")
            for row in self.buffer:
                f.write("{},{},{},{},{}\n".format(*row))
```

После заезда файл `run_log.csv` выгружается на ноутбук и строится в Python (`matplotlib`) или загружается прямо в AdvantageScope (через импорт CSV), позволяя увидеть, в какой миллисекунде робот потерял линию или просел по напряжению.

---

## 22.5. Ключевые метрики для мониторинга систем управления

Чтобы лог был полезен, а не превращался в свалку из 500 бессмысленных сигналов, каждый механизм должен логировать обязательный «золотой набор» метрик:

| Метрика | Единицы | Что показывает | Порог тревоги (Red Flag) |
| :--- | :--- | :--- | :--- |
| **Setpoint vs Actual** | м, рад, об/мин | Качество отслеживания цели и перерегулирование | Статическая ошибка $> 2\%$ или незатухающие колебания |
| **Output Voltage / Duty** | В или $[-1, 1]$ | Запас по управлению (Control Authority) | Постоянное насыщение $\pm 12\,\text{В}$ (механизму не хватает мощности) |
| **Stator / Supply Current** | А | Механическая нагрузка, трение, заклинивание | Ток близок к $I_{\text{stall}}$ при скорости $\approx 0$ дольше $200\,\text{мс}$ |
| **Loop Time ($\Delta t$)** | мс | Детерминизм выполнения кода и нагрузка на CPU | FRC: $> 22\,\text{мс}$ (overrun); FTC: $> 15\,\text{мс}$; WRO: $> 10\,\text{мс}$ |
| **Battery Voltage** | В | Состояние АКБ и риск перезагрузки (Brownout) | FRC: $< 7.5\,\text{В}$ (риск brownout $6.8\,\text{В}$); FTC: $< 10.5\,\text{В}$ |
| **CAN / Bus Utilization** | % / ошибки | Качество проводки и контактов | Utilization $> 85\%$ или ненулевой счётчик `txFullCount` / `busOff` |

### Расчёт просадки напряжения батареи (Brownout Budget)

Свинцово-кислотный аккумулятор FRC (номинал $V_{\text{oc}} \approx 12.6\,\text{В}$, внутреннее сопротивление $R_{\text{int}} \approx 0.015\text{–}0.025\,\Omega$) и Li-Ion/NiMH батареи FTC подчиняются закону Ома для полной цепи:

$$V_{\text{batt}}(t) = V_{\text{oc}} - I_{\text{total}}(t) \cdot R_{\text{int}}$$

Если суммарный пусковой ток 4 модулей Swerve и лифта достигает $I_{\text{total}} = 220\,\text{А}$ на старой батарее с $R_{\text{int}} = 0.028\,\Omega$, напряжение падает до:

$$V_{\text{batt}} = 12.5 - 220 \cdot 0.028 = 6.34\,\text{В} < 6.8\,\text{В (порог Brownout RoboRIO!)}$$

**Вывод из лога:** если на графике `BatteryVoltage` видны глубокие провалы, синхронные с пиками `DriveCurrent`, проблема не в «плохой батарее», а в отсутствии **токовых лимитов (Current Limits)** и **ограничителей скорости нарастания (SlewRateLimiter)**.

---

## 22.6. Методика постматчевого разбора полётов (Post-Match Triage)

На соревнованиях между квалификационными матчами бывает всего 10–15 минут. Хаотичный просмотр логов отнимает драгоценное время. Используйте строгий 5-шаговый алгоритм разбора:

```mermaid
flowchart TD
    S1["Шаг 1: Здоровье системы\n(Battery Voltage, Loop Time, Brownout, CAN)"] --> Q1{"Есть аномалии\nпитания/шины?"}
    Q1 -->|Да| F1["К электрикам!\n(Батарея, провода CAN, Current Limits)"]
    Q1 -->|Нет| S2["Шаг 2: Входы и режимы\n(DS Mode, Джойстики, Состояние FSM)"]
    S2 --> S3["Шаг 3: Датчики и Одометрия\n(IMU, Энкодеры, Vision Jump)"]
    S3 --> S4["Шаг 4: Контур управления\n(Setpoint vs Actual, Output Volts, Current)"]
    S4 --> S5["Шаг 5: Гипотеза и фиксация\n(Воспроизвести в Replay / Симуляторе)"]
```

1. **Проверьте здоровье платформы (30 сек).** Откройте `BatteryVoltage`, `BrownedOut`, `LoopTimeMs` и `CANBusErrorCount`. Если был перезапуск контроллера или перегруз цикла до 150 мс (например, из-за сборки мусора Java GC), всё остальное поведение робота — лишь следствие.
2. **Сверьте намерение оператора/автономии (1 мин).** Посмотрите сигналы джойстиков и переходы состояний FSM (`CurrentState`). Часто оказывается, что робот «не поднял руку», потому что водитель случайно не отпустил кнопку-модификатор или концевик ложно сработал.
3. **Проверьте правдоподобность датчиков (1 мин).** Нет ли скачков одометрии (например, Vision выдал ложный AprilTag с другого конца поля), не залип ли энкодер на константе, не дрейфует ли гироскоп?
4. **Анализируйте графики контура управления (2 мин).** Наложите `Setpoint`, `Actual`, `AppliedVolts` и `StatorCurrent` на одну ось времени:
   * `AppliedVolts` высокий, `StatorCurrent` высокий, `Actual` не меняется $\rightarrow$ **механическое заклинивание**.
   * `AppliedVolts` высокий, `StatorCurrent` $\approx 0$, `Actual` не меняется $\rightarrow$ **обрыв фазы мотора, сгоревший предохранитель или сорванный штифт/шестерня**.
   * `AppliedVolts` $\approx 0$, `Setpoint != Actual` $\rightarrow$ **ошибка в коде** (команда не запущена, инвертирован лимит, сработал watchdog).
5. **Подтвердите исправление (до следующего матча).** Если используете AdvantageKit — прогоните Replay. Внесите правку, прогоните юнит-тесты и проверьте механизм на стенде.

### Автоматический анализатор логов на Python

Вместо ручного поиска пиков на графиках после каждого заезда удобно запускать короткий скрипт, который за 1 секунду вычисляет RMSE, время нарастания, перерегулирование и число просадок батареи:

```python
import csv
import math
from pathlib import Path


def analyze_run_log(csv_path: str, brownout_mv: int = 7500) -> dict:
    """Вычисляет метрики качества переходного процесса из CSV-лога."""
    times, targets, actuals, batts = [], [], [], []
    with Path(csv_path).open("r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            times.append(float(row["t_ms"]) / 1000.0)
            targets.append(float(row["target"]))
            actuals.append(float(row["actual"]))
            batts.append(int(row["batt_mv"]))

    n = len(times)
    if n < 2:
        raise ValueError("Слишком мало точек в логе")

    errors = [t - a for t, a in zip(targets, actuals)]
    rmse = math.sqrt(sum(e * e for e in errors) / n)
    dts_ms = [(times[i] - times[i - 1]) * 1000.0 for i in range(1, n)]
    max_dt_ms = max(dts_ms)
    min_batt_v = min(batts) / 1000.0
    brownout_frames = sum(1 for b in batts if b < brownout_mv)

    # Перерегулирование относительно финальной уставки
    final_target = targets[-1]
    peak = max(actuals) if final_target >= actuals[0] else min(actuals)
    overshoot_pct = (
        abs(peak - final_target) / max(abs(final_target - actuals[0]), 1e-6) * 100.0
        if (peak - final_target) * (final_target - actuals[0]) > 0
        else 0.0
    )

    return {
        "samples": n,
        "rmse": round(rmse, 4),
        "steady_state_error": round(errors[-1], 4),
        "overshoot_pct": round(overshoot_pct, 2),
        "max_loop_ms": round(max_dt_ms, 2),
        "min_batt_v": round(min_batt_v, 2),
        "brownout_frames": brownout_frames,
    }
```

### Соглашения по именованию каналов телеметрии

Чтобы AdvantageScope и скрипты анализа работали без путаницы на протяжении всего сезона, закрепите единый стандарт именования:
* **Иерархия:** `/<Subsystem>/<Signal><Unit>` — например, `/Elevator/HeightMeters`, `/Shooter/VelocityRPM`, `/Drive/OdometryPose2d`.
* **Единицы измерения в имени:** всегда указывайте `Meters`, `Rad`, `Deg`, `Volts`, `Amps`, `Ms` прямо в названии топика.
* **Разделение входов и выходов:** сырые датчики складывайте в `RealInputs/<Subsystem>/...`, а расчётные цели и команды — в `RealOutputs/<Subsystem>/...`.

---

## 22.7. Чеклист настройки телеметрии перед соревнованиями

- [ ] На роботе установлена проверенная USB-флешка / SD-карта со свободным местом минимум 4 ГБ (отформатирована в FAT32/exFAT).
- [ ] Логирование запускается автоматически при старте программы без участия водителя.
- [ ] Настроена автоматическая ротация старых логов, чтобы диск не переполнился к плей-офф.
- [ ] Все ключевые подсистемы логируют четвёрку: `Setpoint`, `Measurement`, `AppliedVolts`, `StatorCurrent`.
- [ ] Время цикла (`LoopTimeMs`) и напряжение батареи (`BatteryVoltage`) выведены на главный экран AdvantageScope / Dashboard.
- [ ] В сетевой телеметрии отключены тяжёлые отладочные массивы и лишние видеопотоки (соблюдается лимит полосы FMS).
- [ ] У программистов настроен скрипт быстрого скачивания последнего лога с робота за 10 секунд (`scp` / AdvantageScope Download Logs).

---

## 22.8. Практические задачи

1. **Диагностика по симптомам лога.** После матча в логе лифта вы видите: `Setpoint = 1.1 м`, `Actual = 0.2 м`, `AppliedVolts = 11.8 В`, `StatorCurrent = 2.1 А`, `MotorVelocity = 5200 RPM`. Поставьте точный инженерный диагноз: это проблема кода, электрики или механики? Обоснуйте по каждой цифре.
2. **Расчёт просадки батареи.** Робот оснащён 4 тяговыми моторами (пиковый ток по $50\,\text{А}$ каждый) и 2 моторами лифта (по $35\,\text{А}$). Внутреннее сопротивление АКБ $R_{\text{int}} = 0.022\,\Omega$, напряжение холостого хода $V_{\text{oc}} = 12.4\,\text{В}$. Вычислите минимальное напряжение на шине при одновременном старте всех механизмов. Какой токовый лимит нужно выставить на тяговые моторы, чтобы гарантированно не опуститься ниже $8.5\,\text{В}$?
3. **Анализ джиттера цикла.** В логе FRC обнаружены регулярные пики `LoopTimeMs` до 85 мс каждые 12 секунд, сопровождающиеся кратковременным рывком робота на траектории. Назовите две наиболее вероятные причины в Java (JVM) и способы их устранения.
4. **Оптимизация трафика телеметрии.** Команда отправляет по NetworkTables 60 переменных типа `double` и 4 структуры `Pose3d` (по 56 байт) с частотой 50 Гц. Оцените объём сетевого трафика (в кбит/с) без учёта заголовков протокола. Впишется ли этот поток в жёсткий лимит FRC FMS (4 Мбит/с), если параллельно идёт видеопоток 1.5 Мбит/с?
5. **Скрипт постматчевого анализа на Python.** Напишите скрипт, который читает файл `run_log.csv` (формат из раздела 22.4) и автоматически вычисляет метрики качества переходного процесса: время нарастания $t_r$ (от 10% до 90%), перерегулирование $M_p$ (%), установившуюся ошибку $e_{ss}$ и минимальное напряжение батареи, выводя сводный отчёт в консоль.
