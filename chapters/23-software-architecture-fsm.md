# Глава 23. Архитектура ПО робота

Даже идеально настроенный LQR-регулятор и безупречный планировщик траекторий бесполезны, если архитектура программы представляет собой «спагетти» из вложенных `if-else`, глобальных флагов и прямых вызовов моторов из десятка мест. В реальном матче одновременно происходят десятки событий: водитель нажимает кнопку выброса, пока рука ещё не доехала до цели, датчик захвата дребезжит, а мяч застревает в интейке.

В этой главе мы рассмотрим проверенные промышленные паттерны архитектуры ПО спортивного робота: **конечные автоматы (FSM)**, **Command-Based архитектуру**, **слой аппаратной абстракции (HAL / IO Interface)**, **сторожевые таймеры заклинивания (Stall Watchdog)** и **стратегии отказоустойчивости (Graceful Degradation)** при потере датчиков.

---

## 23.1. Конечные автоматы (Finite State Machines, FSM)

**Конечный автомат (FSM)** — математическая модель поведения, в которой система в каждый момент времени находится ровно в одном из конечного множества состояний $S = \{s_0, s_1, \dots, s_n\}$, а переходы между ними происходят детерминированно по событиям или условиям $E$ согласно функции переходов $\delta: S \times E \to S$.

### Почему FSM критически важен для механизмов (Superstructure)?

Вместо того чтобы вручную управлять тремя подсистемами (интейк, лифт, захват) через отдельные кнопки и рисковать механическим столкновением, все скоординированные действия объединяются в один **Superstructure FSM**.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> INTAKING : "btnIntake && !hasPiece"
    INTAKING --> CARRYING : "beamBreak || currentSpike (t > 80ms)"
    INTAKING --> IDLE : "timeout > 4.0s || cancel"
    CARRYING --> PREPARING_SCORE : "btnScorePressed"
    PREPARING_SCORE --> SCORING : "elevatorAtGoal && armAtGoal"
    SCORING --> RETRACTING : "pieceReleased && t > 150ms"
    RETRACTING --> IDLE : "elevatorAtHome"
    INTAKING --> JAM_RECOVERY : "stallWatchdogTriggered"
    JAM_RECOVERY --> IDLE : "t > 350ms"
```

### Таблица переходов (Transition Table)

Проектирование любого автомата начинается с **таблицы переходов** до написания первой строчки кода. Она сразу выявляет «висячие» состояния и забытые аварийные выходы:

| Текущее состояние | Триггер / Условие перехода | Следующее состояние | Выходное действие (Entry / Periodic) | Таймаут безопасности |
| :--- | :--- | :--- | :--- | :--- |
| `IDLE` | Нажата кнопка захвата И детали нет | `INTAKING` | Лифт вниз, интейк на втягивание $+8\,\text{В}$ | Нет |
| `INTAKING` | Фотодатчик перекрыт $> 60\,\text{мс}$ | `CARRYING` | Интейк удержание $+1.2\,\text{В}$, лифт в транзит | $4.0\,\text{с} \to$ `IDLE` |
| `INTAKING` | Сработал Stall Watchdog | `JAM_RECOVERY` | Реверс интейка $-6\,\text{В}$ | $0.35\,\text{с} \to$ `IDLE` |
| `CARRYING` | Нажата кнопка сброса | `PREPARING_SCORE` | Лифт $\to h_{\text{score}}$, рука $\to \theta_{\text{score}}$ | $2.5\,\text{с} \to$ `IDLE` |
| `PREPARING_SCORE` | `atGoal()` для лифта И руки | `SCORING` | Выброс детали $-10\,\text{В}$ | $1.0\,\text{с} \to$ `RETRACTING` |
| `SCORING` | Датчик свободен $> 150\,\text{мс}$ | `RETRACTING` | Выключить ролики, вернуть механизмы | $0.5\,\text{с} \to$ `RETRACTING` |

### Реализация FSM: `enum` + `Timer` + детерминированный `update()` (Java — FTC/FRC)

```java
package frc.robot.subsystems;

import edu.wpi.first.wpilibj.Timer;

public class SuperstructureFSM {
  public enum State {
    IDLE,
    INTAKING,
    CARRYING,
    PREPARING_SCORE,
    SCORING,
    RETRACTING,
    JAM_RECOVERY
  }

  private State m_state = State.IDLE;
  private final Timer m_stateTimer = new Timer();

  public SuperstructureFSM() {
    m_stateTimer.start();
  }

  public State getState() {
    return m_state;
  }

  private void transitionTo(State nextState) {
    if (m_state != nextState) {
      m_state = nextState;
      m_stateTimer.restart();
    }
  }

  /**
   * Вызывается строго 1 раз за цикл управления (20 мс).
   * Никаких блокирующих циклов while() или sleep()!
   */
  public void update(
      boolean wantIntake,
      boolean wantScore,
      boolean hasGamePiece,
      boolean isJammed,
      boolean mechAtGoal,
      boolean mechAtHome) {

    double elapsed = m_stateTimer.get();

    switch (m_state) {
      case IDLE:
        if (wantIntake && !hasGamePiece) {
          transitionTo(State.INTAKING);
        } else if (hasGamePiece) {
          transitionTo(State.CARRYING);
        }
        break;

      case INTAKING:
        if (isJammed) {
          transitionTo(State.JAM_RECOVERY);
        } else if (hasGamePiece) {
          transitionTo(State.CARRYING);
        } else if (!wantIntake || elapsed > 4.0) {
          transitionTo(State.IDLE);
        }
        break;

      case CARRYING:
        if (wantScore) {
          transitionTo(State.PREPARING_SCORE);
        } else if (!hasGamePiece) {
          transitionTo(State.IDLE);
        }
        break;

      case PREPARING_SCORE:
        if (mechAtGoal) {
          transitionTo(State.SCORING);
        } else if (elapsed > 2.5) {
          transitionTo(State.RETRACTING); // Защита от зависания, если датчик сбился
        }
        break;

      case SCORING:
        if ((!hasGamePiece && elapsed > 0.15) || elapsed > 0.8) {
          transitionTo(State.RETRACTING);
        }
        break;

      case RETRACTING:
        if (mechAtHome || elapsed > 2.0) {
          transitionTo(State.IDLE);
        }
        break;

      case JAM_RECOVERY:
        if (elapsed > 0.35) {
          transitionTo(State.IDLE);
        }
        break;
    }
  }
}
```

> [!TIP]
> **Главное правило FSM:** внутри `update()` **никогда** не используйте `Thread.sleep()` или блокирующие циклы `while()`. Каждый вызов обязан завершаться за доли миллисекунды, иначе остановятся остальные подсистемы (шасси, одометрия, защита батареи).

---

## 23.2. Command-Based архитектура (Subsystems, Commands, Triggers)

В FRC (WPILib `CommandScheduler`) и современных библиотеках FTC (FTCLib / NextFTC) широко применяется **Command-Based программирование** — декларативный паттерн, разделяющий *что делает железо* и *когда оно это делает*.

```mermaid
flowchart LR
    TRG["Triggers / Buttons\n(Джойстик, датчики)"] -->|"onTrue / whileTrue"| CMD["Commands\n(Сценарии действий)"]
    SCH["CommandScheduler\n(Цикл 20 мс)"] -->|"Проверка конфликтов\nRequirements"| CMD
    CMD -->|"Вызов методов"| SUB["Subsystems\n(Владение железом\n+ периодический PID)"]
```

### Три кита Command-Based архитектуры

1. **Subsystem (Подсистема)** — инкапсулирует физический узел (моторы, датчики, регуляторы) и гарантирует **взаимное исключение (Mutual Exclusion)**: в один момент времени подсистемой может управлять только одна команда.
2. **Command (Команда)** — конечное действие с жизненным циклом: `initialize()` $\to$ `execute()` (каждые 20 мс) $\to$ `isFinished()` $\to$ `end(boolean interrupted)`. Команды легко объединять в композиции (`SequentialCommandGroup`, `ParallelCommandGroup`, `ParallelRaceGroup`, `withTimeout(...)`).
3. **Trigger (Триггер)** — декларативная привязка любого булева условия (нажатие кнопки, срабатывание концевика, вход робота в зону поля) к запуску или отмене команды.

### Пример композиции команд и триггеров (WPILib Java)

```java
// В RobotContainer.java -> configureBindings()
// При нажатии кнопки A: параллельно поднимаем лифт и разворачиваем руку,
// ждём готовности (с таймаутом 1.8 с), затем выбрасываем деталь на 0.3 с.
m_driverController.a().onTrue(
    Commands.parallel(
        m_elevator.goToHeightCommand(1.15),
        m_arm.goToAngleCommand(Math.toRadians(45.0))
    )
    .withTimeout(1.8)
    .andThen(m_intake.ejectCommand().withTimeout(0.3))
    .andThen(m_elevator.goToHeightCommand(0.05))
);

// Автоматический триггер по датчику: как только деталь попала в интейк, мигнуть LED
new Trigger(m_intake::hasGamePiece)
    .debounce(0.06)
    .onTrue(m_leds.blinkGreenCommand(0.5));
```

### FSM vs Command-Based: что выбрать?

| Критерий | FSM (Конечный автомат) | Command-Based |
| :--- | :--- | :--- |
| **Сложность координации** | Идеален для тесно связанных механизмов (лифт + рука + захват) | Идеален для независимых подсистем и автономных цепочек |
| **Предсказуемость переходов** | Максимальная (всегда 1 активное состояние) | Требует внимания к `Requirements` и `interrupted` |
| **Отладка по логам** | 1 строковая переменная `Superstructure/State` | Нужно логировать активные команды на каждой подсистеме |
| **Лучшая практика (Pro)** | **Гибрид:** автономные маршруты и кнопки на Command-Based, а сложный механизм (Superstructure) внутри — на FSM! |

---

## 23.3. Слой аппаратной абстракции (IO Interface)

Чтобы один и тот же код управления работал **на реальном роботе**, **в физическом симуляторе** и **в режиме AdvantageKit Replay**, подсистема никогда не должна напрямую создавать экземпляры `TalonFX`, `SparkMax` или `DcMotorEx`. Вместо этого вводится **интерфейс аппаратного ввода-вывода (IO Interface)**.

```mermaid
classDiagram
    class ElevatorSubsystem {
        -ElevatorIO io
        -ElevatorIOInputs inputs
        -ProfiledPIDController pid
        +periodic()
        +setGoal(double meters)
    }
    class ElevatorIO {
        <<interface>>
        +updateInputs(ElevatorIOInputs inputs)
        +setVoltage(double volts)
        +stop()
    }
    class ElevatorIOTalonFX {
        -TalonFX leader
        -TalonFX follower
        +updateInputs(ElevatorIOInputs inputs)
        +setVoltage(double volts)
    }
    class ElevatorIOSim {
        -ElevatorSim sim
        +updateInputs(ElevatorIOInputs inputs)
        +setVoltage(double volts)
    }
    ElevatorSubsystem --> ElevatorIO
    ElevatorIO <|.. ElevatorIOTalonFX
    ElevatorIO <|.. ElevatorIOSim
```

### Реализация IO-слоя на Python (подходит для WRO / RobotPy / прототипирования)

```python
from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass
class FlywheelInputs:
    velocity_rad_s: float = 0.0
    applied_volts: float = 0.0
    current_amps: float = 0.0
    sensor_healthy: bool = True


class FlywheelIO(ABC):
    @abstractmethod
    def update_inputs(self, inputs: FlywheelInputs) -> None:
        ...

    @abstractmethod
    def set_voltage(self, volts: float) -> None:
        ...


class FlywheelIOSim(FlywheelIO):
    """Симуляторная реализация: работает на ноутбуке без робота."""
    def __init__(self, j_kg_m2: float = 0.005, kv: float = 50.0):
        self._omega = 0.0
        self._volts = 0.0
        self._j = j_kg_m2
        self._kv = kv

    def update_inputs(self, inputs: FlywheelInputs) -> None:
        dt = 0.02
        # Упрощённая модель первого порядка
        alpha = (self._volts * 0.8 - self._omega / self._kv) / self._j
        self._omega += alpha * dt
        inputs.velocity_rad_s = self._omega
        inputs.applied_volts = self._volts
        inputs.current_amps = abs(self._volts) * 2.5
        inputs.sensor_healthy = True

    def set_voltage(self, volts: float) -> None:
        self._volts = max(-12.0, min(12.0, volts))
```

Благодаря этому разделению, при смене моторов (например, с REV NEO на CTRE Kraken X60) или переходе с реального железа на симуляцию вы заменяете **только один класс `*IO`**, не трогая ни строчки в алгоритмах управления!

---

## 23.4. Защита от заклинивания (Current / Velocity Watchdog)

Механическое заклинивание (попадание элемента в шестерни, удар о борт, перекос лифта) при работе PID-регулятора смертельно опасно для электроники: ошибка велика, PID выкручивает напряжение до $12\,\text{В}$, ток достигает пускового $I_{\text{stall}}$, и через 2–5 секунд обмотки мотора сгорают или срабатывает автомат питания.

### Критерий обнаружения заклинивания

Нельзя определять заклинивание **только** по высокому току — при нормальном разгоне пусковой ток тоже велик! Надёжный сторожевой таймер (Stall Watchdog) проверяет **одновременно три условия**, выдержанные в течение времени антидребезга $T_{\text{debounce}}$ (обычно $150\text{–}300\,\text{мс}$):

$$\text{Stall}(t) \iff \Bigl(|u(t)| > u_{\min}\Bigr) \;\land\; \Bigl(I(t) > I_{\text{thresh}}\Bigr) \;\land\; \Bigl(|\omega(t)| < \omega_{\min}\Bigr) \quad \forall \tau \in [t - T_{\text{debounce}},\, t]$$

### Реализация Stall Watchdog на C++ (WPILib / Arduino / embedded)

```cpp
#include <cmath>

class StallWatchdog {
 public:
  StallWatchdog(double currentThreshAmps,
                double minVelThreshold,
                double minCommandVolts,
                double debounceSeconds)
      : m_currentThresh(currentThreshAmps),
        m_minVel(minVelThreshold),
        m_minVolts(minCommandVolts),
        m_debounceSec(debounceSeconds) {}

  // Вызывается каждый цикл управления с шагом dt (сек)
  bool Update(double appliedVolts, double currentAmps, double velocity, double dt) {
    bool rawStall = (std::abs(appliedVolts) > m_minVolts) &&
                    (std::abs(currentAmps) > m_currentThresh) &&
                    (std::abs(velocity) < m_minVel);

    if (rawStall) {
      m_accumulatedSec += dt;
    } else {
      // Плавный сброс защищает от прерывистого проскальзывания муфты
      m_accumulatedSec = std::max(0.0, m_accumulatedSec - 2.0 * dt);
    }

    if (m_accumulatedSec >= m_debounceSec) {
      m_tripped = true;
    }
    return m_tripped;
  }

  void Reset() {
    m_accumulatedSec = 0.0;
    m_tripped = false;
  }

  bool IsTripped() const { return m_tripped; }

 private:
  double m_currentThresh;
  double m_minVel;
  double m_minVolts;
  double m_debounceSec;
  double m_accumulatedSec = 0.0;
  bool m_tripped = false;
};
```

> [!CAUTION]
> Программный Stall Watchdog **дополняет**, но не заменяет аппаратные токовые лимиты внутри контроллера мотора (`StatorCurrentLimit` в TalonFX, `setSmartCurrentLimit` в SparkMAX). Аппаратный лимит реагирует за микросекунды, программный — за сотни миллисекунд и отвечает за логику выхода из аварии (реверс, откат, уведомление водителя).

---

## 23.5. Отказоустойчивость при потере датчика (Graceful Degradation)

В плей-офф датчик обязательно оторвёт, зальёт светом или пропадёт пакет по CAN/I2C. Хрупкий код в этот момент либо падает с `NullPointerException`, либо начинает бесконтрольно вращать манипулятор до разрушения конструкции. **Грациозная деградация (Graceful Degradation)** — заранее спроектированная лестница резервных режимов.

```mermaid
flowchart TD
    L0["Уровень 0 (Норма)\nЗамкнутый контур: Абсолютный энкодер + Vision + IMU"] -->|"Обрыв камеры / NaN"| L1["Уровень 1 (Без Vision)\nОдометрия по энкодерам + IMU"]
    L1 -->|"Отвал IMU / Гироскопа"| L2["Уровень 2 (Без IMU)\nДифференциальная кинематика / Robot-Relative Drive"]
    L0 -->|"Обрыв абсолютного энкодера руки"| L3["Уровень 3 (Относительный энкодер)\nВстроенный энкодер мотора + концевик хоуминга"]
    L3 -->|"Обрыв всех энкодеров"| L4["Уровень 4 (Open-Loop Manual)\nПрямое управление со стика с лимитом 30% мощности + kG"]
```

### Как программно обнаружить отказ датчика?

1. **Проверка границ (Range Check):** абсолютный энкодер выдаёт `NaN`, `Infinity`, или значение вне физически возможного диапазона $[\theta_{\min} - \delta, \theta_{\max} + \delta]$.
2. **Проверка «залипания» (Frozen Sensor Check):** подаётся напряжение $|u| > 3\,\text{В}$ дольше $250\,\text{мс}$, ток в норме (не stall), но показание датчика изменилось на ровно $0.000$ — обрыв сигнального провода энкодера!
3. **Проверка скорости изменения (Spike / Innovation Gate):** камера выдала прыжок позы робота на $3.5\,\text{м}$ за $20\,\text{мс}$ ($v = 175\,\text{м/с}$ — физически невозможно) $\to$ измерение отбрасывается.
4. **Флаги шины (Health Flags):** проверка статуса `StatusCode.isOK()` (CTRE Phoenix 6), `getLastError()` (REVLib) или таймаута I2C (FTC).

### Таблица уровней деградации для типовых подсистем

| Подсистема | Основной режим | Триггер отказа | Резервный режим (Fallback) |
| :--- | :--- | :--- | :--- |
| **Swerve / Mecanum** | Field-Relative (IMU) | Отвал IMU / дрейф $> 10^\circ/\text{с}$ | Автоматическое переключение на **Robot-Relative** + сигнал на LED/джойстик (rumble) |
| **Лифт / Рука** | Profiled PID + FF по абсолютному энкодеру | `NaN` или залипание энкодера | Переход на встроенный энкодер мотора; если и он мёртв — **ручное управление Open-Loop** (ограничение $\pm 4\,\text{В}$ + $k_G$) |
| **Шутер** | Velocity PID + FF | Отказ тахометра / энкодера | **Чистый Feedforward** $u = k_S + k_V \omega_{\text{target}}$ (работает с точностью $\sim 5\text{–}8\%$ даже без датчика!) |
| **Локализация** | Fusion: Одометрия + AprilTags | Камера недоступна / > 200 мс без кадров | Чистая колёсная одометрия + IMU (отключение коррекции Vision) |

---

## 23.6. Архитектурный чеклист перед релизом кода

- [ ] В коде нет блокирующих вызовов (`Thread.sleep`, `delay`, длинных `while`) внутри циклов управления.
- [ ] Все сложные многошаговые механизмы описаны через FSM с явными таймаутами на каждом состоянии.
- [ ] Железо изолировано за IO-интерфейсами; код собирается и запускается в симуляторе без физического робота.
- [ ] На каждом механизме настроены **аппаратные токовые лимиты** и программный **Stall Watchdog**.
- [ ] У оператора есть кнопка аварийного ручного перехвата (**Manual Override**), отключающая замкнутые контуры при поломке датчика.
- [ ] Состояния деградации (потеря IMU, потеря энкодера, потеря камеры) протестированы вручную (выдергиванием разъёма датчика на стенде!).

---

## 23.7. Практические задачи

1. **Проектирование FSM для шутера с фидером.** Составьте Mermaid-диаграмму и таблицу переходов для подсистемы стрельбы с 5 состояниями: `IDLE`, `SPINNING_UP`, `READY_TO_FIRE`, `FEEDING`, `UNJAMMING`. Укажите точные условия переходов (гистерезис по скорости маховика, фотодатчик мяча, таймауты).
2. **Обнаружение «залипшего» энкодера.** Напишите на Java или Python класс `EncoderHealthMonitor`, который отслеживает обрыв энкодера лифта (подаётся $|u| > 3.5\,\text{В}$, но $|\Delta x| < 1\,\text{мм}$ в течение $0.25\,\text{с}$, при этом ток $I < 15\,\text{А}$, чтобы отличить обрыв датчика от механического заклинивания).
3. **Рефакторинг в IO-слой.** Возьмите класс `SimulatedElevatorSubsystem` из Главы 21 и разделите его на три файла: интерфейс `ElevatorIO`, реальную реализацию `ElevatorIOHardware` и симуляторную `ElevatorIOSim`, оставив в `ElevatorSubsystem` только логику управления.
4. **Безопасное переключение Field-Relative $\to$ Robot-Relative.** Реализуйте метод расчёта `ChassisSpeeds` для Swerve/Mecanum, который при потере связи с IMU (`!imu.isConnected()`) автоматически переходит в Robot-Relative, включает вибрацию контроллера водителя на $0.5\,\text{с}$ и не допускает резкого скачка угла при восстановлении связи.
5. **Тестирование конфликтов Command-Based.** Объясните, что произойдёт в `CommandScheduler`, если две параллельные команды в `ParallelCommandGroup` объявят одну и ту же подсистему `ArmSubsystem` в своих `Requirements`. Как правильно организовать совместную работу команд?
