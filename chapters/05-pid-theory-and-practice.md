# Глава 5. Глубокая теория и практика PID-регулятора

PID-регулятор (Proportional–Integral–Derivative) остаётся самым распространённым законом управления в промышленной и спортивной робототехнике. Несмотря на кажущуюся простоту формулы из трёх слагаемых, на практике именно ошибки в деталях дискретной реализации — неверный расчёт производной, интегральное насыщение, отсутствие обработки разрыва угла или нестабильный шаг цикла — становятся причиной 80% проблем с механизмами на соревнованиях WRO, FTC и FRC.

В этой главе мы разберём PID-регулятор от непрерывной физической модели до промышленной дискретной реализации, устойчивой к шуму, насыщению актуаторов и скачкам уставки.

---

## 5.1. Непрерывная форма и физический смысл P, I, D

Пусть $r(t)$ — желаемое состояние системы (**уставка**, *setpoint*), а $y(t)$ — измеренное состояние (**обратная связь**, *measurement* / *process variable*). Ошибка регулирования определяется как:

$$e(t) = r(t) - y(t)$$

Классический (параллельный) непрерывный PID-регулятор формирует управляющее воздействие $u(t)$ (напряжение на моторе, скважность ШИМ или требуемый момент):

$$u(t) = K_p \, e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt}$$

где:
- $K_p$ — пропорциональный коэффициент (*proportional gain*);
- $K_i$ — интегральный коэффициент (*integral gain*);
- $K_d$ — дифференциальный коэффициент (*derivative gain*).

В классической теории автоматического управления (ТАУ) часто используется также **стандартная (зависимая) форма**:

$$u(t) = K_p \left( e(t) + \frac{1}{T_i}\int_0^t e(\tau)\,d\tau + T_d \frac{de(t)}{dt} \right)$$

где $T_i = K_p / K_i$ — постоянная времени интегрирования, а $T_d = K_d / K_p$ — постоянная времени дифференцирования. В робототехнике (WPILib, FTC SDK, PyBricks, контроллеры TalonFX / SPARK MAX) практически повсеместно применяется **параллельная форма**, так как она позволяет независимо включать и настраивать каналы $P$, $I$ и $D$.

### Механическая аналогия: система «масса — пружина — демпфер»

Чтобы обрести инженерную интуицию, представим тележку массы $m$, движущуюся по прямой без трения под действием силы $F = u(t)$, приложенной регулятором. Если цель $r = \text{const}$ и $K_i = 0$, то уравнение движения:

$$m \ddot{y} = K_p (r - y) - K_d \dot{y}$$

Перенесём все слагаемые с $y$ в левую часть:

$$m \ddot{y} + K_d \dot{y} + K_p y = K_p r$$

Это классическое уравнение гармонического осциллятора с демпфированием:

| Составляющая PID | Механический эквивалент | Физическая роль в механизме робота |
| :--- | :--- | :--- |
| **$P$-канал** ($K_p e$) | Пружина жёсткостью $K_p$ | Создаёт восстанавливающую силу, пропорциональную отклонению от цели. Определяет быстродействие и «жёсткость» удержания. |
| **$D$-канал** ($K_d \dot{e}$) | Вязкий демпфер (амортизатор) с вязкостью $K_d$ | Противодействует скорости изменения ошибки. Гасит перерегулирование (*overshoot*) и колебания (*ringing*). |
| **$I$-канал** ($K_i \int e\,dt$) | Медленно подстраиваемое смещение нуля пружины | Накапливает память о прошлых ошибках. Устраняет статическую ошибку (*steady-state error*), вызванную трением, гравитацией или постоянным возмущением. |

Из уравнения осциллятора сразу следуют собственная частота $\omega_n$ и коэффициент демпфирования $\zeta$:

$$\omega_n = \sqrt{\frac{K_p}{m}}, \qquad \zeta = \frac{K_d}{2\sqrt{K_p m}}$$

- При $\zeta < 1$ система **недодемпфирована** (*underdamped*): быстро достигает цели, но проскакивает её с затухающими колебаниями.
- При $\zeta = 1$ система **критически демпфирована** (*critically damped*): максимально быстрый выход на цель без перерегулирования.
- При $\zeta > 1$ система **передемпфирована** (*overdamped*): подходит к цели плавно, но медленно, «вяло».

> **Важный вывод:** увеличение $K_p$ ускоряет отклик ($\omega_n \propto \sqrt{K_p}$), но одновременно **снижает демпфирование** ($\zeta \propto 1/\sqrt{K_p}$). Поэтому после повышения $K_p$ почти всегда требуется пропорционально увеличить $K_d$.

```mermaid
flowchart LR
    R["Уставка r(t)"] --> SUM((" + / - "))
    SUM -->|"e(t)"| P["P: Kp * e(t)"]
    SUM -->|"e(t)"| I["I: Ki * integral e(t) dt"]
    SUM -->|"e(t)"| D["D: Kd * de(t)/dt"]
    P --> ADD((" + "))
    I --> ADD
    D --> ADD
    ADD -->|"u(t)"| SAT["Насыщение clamp(u, u_min, u_max)"]
    SAT --> PLANT["Механизм (Plant)"]
    PLANT -->|"y(t)"| SENS["Датчик (Энкодер / Гироскоп)"]
    SENS -->|"-y(t)"| SUM
```

---

## 5.2. Дискретная реализация и влияние шага цикла $\Delta t$

Микроконтроллер робота (roboRIO, REV Control Hub, LEGO SPIKE/EV3 Hub) не работает в непрерывном времени. Он опрашивает датчики и обновляет команды моторам в дискретные моменты времени $t_k$ с шагом $\Delta t_k = t_k - t_{k-1}$:

- **FRC (roboRIO):** стандартный цикл `20 ms` ($50\text{ Гц}$), аппаратный цикл на TalonFX / SPARK MAX — `1 ms` ($1000\text{ Гц}$).
- **FTC (Control Hub):** цикл `OpMode` обычно `5–20 ms` ($50–200\text{ Гц}$), зависит от числа обращений к шине I2C/Lynx.
- **WRO (PyBricks / EV3 / SPIKE Prime):** цикл Python обычно `5–10 ms` ($100–200\text{ Гц}$).

Переход к дискретному времени требует численного интегрирования и дифференцирования:

### Дискретный интеграл

1. **Метод левых/правых прямоугольников (Backward Euler):**
   $$I_k = I_{k-1} + K_i \, e_k \, \Delta t_k$$
   Прост в реализации, но при большом $\Delta t$ вносит дополнительную фазовую задержку.

2. **Метод трапеций (Tustin / Bilinear transform):**
   $$I_k = I_{k-1} + K_i \, \frac{e_k + e_{k-1}}{2} \, \Delta t_k$$
   Точнее аппроксимирует непрерывный интеграл и сохраняет устойчивость на более низких частотах цикла.

### Дискретная производная

Простейшая обратная разность:

$$D_k = K_d \, \frac{e_k - e_{k-1}}{\Delta t_k}$$

### Проблема джиттера (Jitter) и переменного $\Delta t$

Критическая ошибка новичков — писать `integral += error` и `derivative = error - prev_error` без умножения/деления на `dt`. В этом случае коэффициенты $K_i$ и $K_d$ жёстко привязываются к частоте цикла: если цикл замедлится с `10 ms` до `20 ms` (например, из-за сборки мусора GC в Java или лишнего чтения I2C в FTC), эффективный $K_i$ упадёт вдвое, а $K_d$ вырастет вдвое, что легко срывает систему в автоколебания.

Всегда измеряйте реальный $\Delta t_k$ по монотонным часам (`System.nanoTime()`, `Timer.getFPGATimestamp()`, `StopWatch` в PyBricks) и защищайте код от нулевого или аномально большого $\Delta t$ (например, при первом запуске цикла или после паузы):

```text
если dt <= 1e-6 или dt > 0.2:
    пропустить обновление D и I (сбросить prev_measurement)
```

---

## 5.3. Derivative Kick и Derivative-on-Measurement

Рассмотрим, что произойдёт в классической формуле $D_k = K_d \frac{e_k - e_{k-1}}{\Delta t}$, когда пилот или автономная программа мгновенно меняет уставку $r_k$ с $0^\circ$ на $90^\circ$ (ступенчатое воздействие, *step input*).

В момент переключения измеренная позиция $y_k$ ещё не успела измениться ($y_k = y_{k-1} = 0^\circ$), но ошибка скачкообразно выросла с $0$ до $90^\circ$. При $\Delta t = 0.02\text{ с}$ производная ошибки равна:

$$\frac{e_k - e_{k-1}}{\Delta t} = \frac{90 - 0}{0.02} = 4500\;^\circ/\text{с}$$

Умноженная на $K_d$, эта величина вызывает гигантский кратковременный импульс напряжения — **удар производной** (*derivative kick*). В реальном роботе это приводит к резкому рывку редуктора, проскальзыванию ремней/колёс и ложному срабатыванию защиты по току.

### Решение: производная по измерению (Derivative-on-Measurement)

Раскроем производную ошибки:

$$\frac{de(t)}{dt} = \frac{d(r(t) - y(t))}{dt} = \frac{dr(t)}{dt} - \frac{dy(t)}{dt}$$

Если уставка $r(t)$ кусочно-постоянна, то почти везде $\frac{dr}{dt} = 0$, кроме точек скачка, где она равна бесконечности (дельта-функция Дирака). Отбросив $\frac{dr}{dt}$, получаем:

$$D_k = -K_d \, \frac{y_k - y_{k-1}}{\Delta t_k}$$

Знак «минус» физически абсолютно корректен: если механизм движется вперёд ($\dot{y} > 0$), демпфер тормозит его ($D < 0$), независимо от того, как резко изменилась уставка.

> **Исключение:** если вы используете генератор траекторий (*Motion Profiling*, см. Часть III), где уставка $r(t)$ гладкая и задаёт не только позицию, но и целевую скорость $\dot{r}(t)$, то предпочтительнее формула **ошибки по скорости**:
> $$D_k = K_d \, (\dot{r}_k - \dot{y}_k)$$
> В этом случае $D$-канал не тормозит механизм при движении с заданной профилем скоростью, а гасит только отклонение реальной скорости от профильной.

### Фильтрация производной (Low-Pass Filter на $D$-канале)

Дифференцирование — это фильтр высоких частот. Квантование энкодера (ступеньки по 1 тику) и шум гироскопа усиливаются в $1/\Delta t$ раз. Например, при разрешении энкодера $0.5^\circ$ и цикле $200\text{ Гц}$ единичный тик даёт всплеск скорости $100^\circ/\text{с}$.

Чтобы $D$-канал не вызывал высокочастотный звон моторов (*D-chatter*), на оценку скорости накладывают экспоненциальный фильтр нижних частот первого порядка (IIR Low-Pass Filter):

$$v_{\text{raw}, k} = \frac{y_k - y_{k-1}}{\Delta t_k}$$

$$v_{\text{filt}, k} = \alpha \, v_{\text{raw}, k} + (1 - \alpha) \, v_{\text{filt}, k-1}$$

где коэффициент сглаживания $\alpha \in (0, 1]$ вычисляется через постоянную времени фильтра $\tau_f$ (или частоту среза $f_c = \frac{1}{2\pi \tau_f}$):

$$\alpha = \frac{\Delta t_k}{\tau_f + \Delta t_k}$$

Типичные значения $\tau_f$ в спортивной робототехнике: `0.02–0.05 s` (частота среза $3–8\text{ Гц}$) для массивных лифтов/рук и `0.005–0.015 s` для быстрых турелей и маховиков. Если датчик аппаратно выдаёт точную скорость (например, `getVelocity()` на TalonFX / CANcoder / встроенный энкодер SPIKE Prime), используйте её напрямую вместо численной разности позиций!

---

## 5.4. Интегральное насыщение (Integrator Windup) и Anti-Windup

Любой актуатор имеет физические пределы: мотор не может выдать больше $12\text{ В}$ (или $100\%$ ШИМ). Допустим, лифт должен подняться на $1.5\text{ м}$, или робот упёрся бампером в борт поля. Ошибка $e(t)$ остаётся большой и положительной длительное время, а управляющий сигнал уже упёрся в предел $u_{\max}$.

В наивном PID-регуляторе интегратор продолжает бесконтрольно расти: $I_k \to +\infty$. Это явление называется **интегральным насыщением** (*integrator windup*). Когда механизм наконец доходит до цели ($e = 0$), накопленный огромный интеграл продолжает толкать мотор вперёд с полной силой. Чтобы «разрядить» интегратор, механизм обязан проскочить цель и долго находиться в области отрицательной ошибки — возникает колоссальное перерегулирование и потеря управляемости.

Существует три промышленных метода борьбы с windup:

### Метод 1. Ограничение интеграла и $I$-зона (Clamping + I-Zone)

1. **Ограничение накопленного вклада (Integral Clamping):**
   $$I_k = \operatorname{clamp}(I_k, I_{\min}, I_{\max})$$
   Обычно задают $I_{\max}$ так, чтобы $I$-канал не мог выдать более $15–30\%$ максимального напряжения (достаточно для компенсации трения, но недостаточно для «уноса» механизма).
2. **Зона интегрирования ($I$-zone):** интегрирование включается только тогда, когда $|e_k| \le e_{\text{izone}}$. Пока механизм далеко от цели, работают только $P$, $D$ и Feedforward; $I$ подключается лишь на финальном доведении.
3. **Условное интегрирование (Conditional Integration):** прекращаем накапливать интеграл, если выход регулятора насыщен **и** ошибка имеет тот же знак, что и насыщение (то есть интеграл пытается загнать систему ещё глубже в насыщение):
   $$\text{если } (u_{\text{raw}} > u_{\max} \text{ и } e_k > 0) \text{ или } (u_{\text{raw}} < u_{\min} \text{ и } e_k < 0) \implies I_k = I_{k-1}$$
   Если же ошибка сменила знак и помогает выйти из насыщения, интегрирование разрешено.

### Метод 2. Обратный пересчёт (Back-Calculation / Tracking Anti-Windup)

Более элегантный и гладкий метод из промышленной автоматики. Вычисляется разница между ненасыщенным выходом $u_{\text{raw}}$ и реальным насыщенным выходом $u_{\text{sat}} = \operatorname{clamp}(u_{\text{raw}}, u_{\min}, u_{\max})$:

$$e_{\text{sat}} = u_{\text{sat}} - u_{\text{raw}}$$

Эта разница подаётся обратно на вход интегратора с коэффициентом $K_b = \frac{1}{T_t}$ (где $T_t$ — постоянная времени отслеживания, обычно $T_t \approx \sqrt{T_i T_d}$ или $K_b \approx K_i / K_p$):

$$I_k = I_{k-1} + \left( K_i \, e_k + K_b \, (u_{\text{sat}} - u_{\text{raw}}) \right) \Delta t_k$$

Когда насыщения нет ($u_{\text{sat}} = u_{\text{raw}}$), дополнительное слагаемое равно нулю. При насыщении оно плавно «стравливает» избыток интеграла, удерживая $u_{\text{raw}}$ вблизи границы насыщения.

```mermaid
flowchart LR
    E["e(t)"] --> P["Kp"]
    E --> I_SUM((" + "))
    I_SUM --> INT["Интегратор 1/s"]
    INT --> SUM((" + "))
    P --> SUM
    D["-Kd * dy/dt (LPF)"] --> SUM
    SUM -->|"u_raw"| SAT["Clamp [u_min, u_max]"]
    SAT -->|"u_sat"| OUT["Выход на мотор"]
    SAT -->|"+"| DIFF((" + / - "))
    SUM -->|"-"| DIFF
    DIFF -->|"u_sat - u_raw"| KB["Kb = 1/Tt"]
    KB --> I_SUM
```

---

## 5.5. Deadband, Tolerance и Continuous Input (Wrap-Around)

### Зона нечувствительности (Deadband) и допуск (Tolerance)

Не путайте два разных понятия:
- **Допуск достижения цели (Tolerance):** логический флаг `atSetpoint()`, говорящий планировщику автономного режима, что можно переходить к следующему шагу. В хорошем контроллере проверяется **и позиционная, и скоростная ошибка**:
  $$|e_k| \le \varepsilon_{\text{pos}} \quad \text{и} \quad |\dot{y}_k| \le \varepsilon_{\text{vel}}$$
  Проверка только по позиции опасна: механизм может пролететь через целевую точку на высокой скорости, флаг `atSetpoint()` сработает на 1 цикл, и робот выбросит игровой элемент мимо цели.
- **Зона нечувствительности выхода (Output Deadband / Stiction Deadband):** если $|e_k| \le \varepsilon_{\text{dead}}$, выход обнуляется (или сбрасывается $I$), чтобы мотор не «жужжал» на месте, нагреваясь на статическом трении.

### Непрерывный вход (Continuous Input / Angle Wrap-Around)

При управлении углом поворота робота (гироскоп), турелью или поворотным модулем *swerve* возникает разрыв координат на границе $\pm 180^\circ$ (или $\pm \pi\text{ рад}$).

Если робот смотрит на $+179^\circ$, а цель $-179^\circ$, наивная формула $e = r - y$ даст:

$$e = -179^\circ - 179^\circ = -358^\circ$$

Вместо того чтобы довернуть на $+2^\circ$, робот начнёт вращаться на целый оборот в противоположную сторону!

Чтобы исправить это, ошибку необходимо «обернуть» (*wrap*) в диапазон $[-M/2, +M/2)$, где $M$ — период (например, $360^\circ$ или $2\pi$):

$$e_{\text{wrapped}} = \operatorname{mod}\left( (r - y) + \frac{M}{2},\; M \right) - \frac{M}{2}$$

В языках программирования оператор `%` для отрицательных чисел работает по-разному (в Java и C++ `-1 % 360 == -1`, а в Python `-1 % 360 == 359`). Универсальная безопасная реализация для диапазона $[-\pi, \pi)$:

```text
error = fmod(error + pi, 2*pi)
if error < 0:
    error += 2*pi
error -= pi
```

> **Важно:** при использовании `derivative-on-measurement` разность $y_k - y_{k-1}$ для углового датчика **тоже нужно оборачивать** в $[-\pi, \pi)$! Иначе при прохождении через границу $\pm 180^\circ$ вы получите ложный всплеск скорости $360^\circ / \Delta t$.

---

## 5.6. Продакшн-реализации PID-регулятора (Java, Python, C++)

Ниже приведены полные, готовые к использованию реализации расширенного PID-регулятора, включающие:
- `derivative-on-measurement` с фильтром нижних частот;
- `anti-windup` (conditional integration + clamping + $I$-zone);
- поддержку `continuous input` (wrap-around);
- проверку `atSetpoint()` по позиции и скорости.

### 1. Java (WPILib / FTC SDK)

```java
package frc.robot.control;

public class AdvancedPIDController {
    private double kP, kI, kD;
    private double iZone = Double.POSITIVE_INFINITY;
    private double maxIntegralOutput = 1.0;
    private double outputMin = -1.0, outputMax = 1.0;
    private double derivativeFilterTau = 0.02; // секунды

    private boolean continuous = false;
    private double minInput = -Math.PI, maxInput = Math.PI;

    private double posTolerance = 0.05;
    private double velTolerance = Double.POSITIVE_INFINITY;

    private double integralSum = 0.0;
    private double prevMeasurement = 0.0;
    private double filteredVelocity = 0.0;
    private double lastError = 0.0;
    private boolean initialized = false;

    public AdvancedPIDController(double kP, double kI, double kD) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
    }

    public void setOutputLimits(double min, double max) {
        this.outputMin = min;
        this.outputMax = max;
    }

    public void setIntegratorConfig(double iZone, double maxIntegralOutput) {
        this.iZone = Math.abs(iZone);
        this.maxIntegralOutput = Math.abs(maxIntegralOutput);
    }

    public void setDerivativeFilterTau(double tauSeconds) {
        this.derivativeFilterTau = Math.max(0.0, tauSeconds);
    }

    public void enableContinuousInput(double minInput, double maxInput) {
        this.continuous = true;
        this.minInput = minInput;
        this.maxInput = maxInput;
    }

    public void setTolerance(double posTolerance, double velTolerance) {
        this.posTolerance = posTolerance;
        this.velTolerance = velTolerance;
    }

    public void reset() {
        integralSum = 0.0;
        filteredVelocity = 0.0;
        lastError = 0.0;
        initialized = false;
    }

    private double wrapDelta(double delta) {
        if (!continuous) return delta;
        double range = maxInput - minInput;
        double half = range / 2.0;
        double wrapped = (delta + half) % range;
        if (wrapped < 0) wrapped += range;
        return wrapped - half;
    }

    public double calculate(double measurement, double setpoint, double dt) {
        double error = wrapDelta(setpoint - measurement);
        lastError = error;

        if (!initialized || dt <= 1e-6 || dt > 0.2) {
            prevMeasurement = measurement;
            filteredVelocity = 0.0;
            initialized = true;
            double pOnly = kP * error;
            return Math.max(outputMin, Math.min(outputMax, pOnly));
        }

        // 1. P-канал
        double pTerm = kP * error;

        // 2. D-канал (Derivative-on-Measurement + LPF)
        double deltaY = wrapDelta(measurement - prevMeasurement);
        double rawVelocity = deltaY / dt;
        double alpha = (derivativeFilterTau > 0.0)
                ? dt / (derivativeFilterTau + dt)
                : 1.0;
        filteredVelocity = alpha * rawVelocity + (1.0 - alpha) * filteredVelocity;
        double dTerm = -kD * filteredVelocity;

        // 3. Предварительный выход для проверки насыщения (Conditional Integration)
        double rawOutput = pTerm + integralSum + dTerm;
        boolean saturatingHigh = (rawOutput >= outputMax) && (error > 0);
        boolean saturatingLow  = (rawOutput <= outputMin) && (error < 0);

        // 4. I-канал с I-zone, Conditional Integration и Clamping
        if (Math.abs(error) <= iZone) {
            if (!saturatingHigh && !saturatingLow) {
                integralSum += kI * error * dt;
                integralSum = Math.max(-maxIntegralOutput,
                        Math.min(maxIntegralOutput, integralSum));
            }
        } else {
            integralSum = 0.0;
        }

        prevMeasurement = measurement;

        double total = pTerm + integralSum + dTerm;
        return Math.max(outputMin, Math.min(outputMax, total));
    }

    public boolean atSetpoint() {
        return initialized
                && Math.abs(lastError) <= posTolerance
                && Math.abs(filteredVelocity) <= velTolerance;
    }
}
```

### 2. Python (PyBricks для WRO — SPIKE Prime / EV3)

В PyBricks (MicroPython) важно минимизировать аллокации и использовать `StopWatch` для точного измерения $\Delta t$ в миллисекундах.

```python
from pybricks.tools import StopWatch


class AdvancedPID:
    def __init__(
        self,
        kp: float,
        ki: float = 0.0,
        kd: float = 0.0,
        output_min: float = -100.0,
        output_max: float = 100.0,
        izone: float = 1e9,
        max_i: float = 30.0,
        tau_d: float = 0.015,
        continuous_period: float = 0.0,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min = output_min
        self.output_max = output_max
        self.izone = abs(izone)
        self.max_i = abs(max_i)
        self.tau_d = max(0.0, tau_d)
        self.period = continuous_period  # 360.0 для гироскопа, 0.0 для линейной оси

        self._watch = StopWatch()
        self._last_ms = 0
        self._integral = 0.0
        self._prev_meas = 0.0
        self._filt_vel = 0.0
        self._initialized = False

    def reset(self):
        self._integral = 0.0
        self._filt_vel = 0.0
        self._initialized = False
        self._watch.reset()
        self._last_ms = 0

    def _wrap(self, delta: float) -> float:
        if self.period <= 0.0:
            return delta
        half = self.period * 0.5
        return ((delta + half) % self.period) - half

    def calculate(self, measurement: float, setpoint: float) -> float:
        now_ms = self._watch.time()
        dt = (now_ms - self._last_ms) / 1000.0
        self._last_ms = now_ms

        error = self._wrap(setpoint - measurement)

        if not self._initialized or dt <= 1e-4 or dt > 0.2:
            self._prev_meas = measurement
            self._filt_vel = 0.0
            self._initialized = True
            return max(self.output_min, min(self.output_max, self.kp * error))

        p_term = self.kp * error

        # Derivative-on-measurement с IIR-фильтром
        dy = self._wrap(measurement - self._prev_meas)
        raw_vel = dy / dt
        alpha = dt / (self.tau_d + dt) if self.tau_d > 0.0 else 1.0
        self._filt_vel = alpha * raw_vel + (1.0 - alpha) * self._filt_vel
        d_term = -self.kd * self._filt_vel

        # Back-calculation + I-zone
        raw_out = p_term + self._integral + d_term
        sat_out = max(self.output_min, min(self.output_max, raw_out))

        if abs(error) <= self.izone:
            # Back-calculation при насыщении (kb = 1 / tau_track)
            kb = (self.ki / self.kp) if self.kp > 1e-6 else 0.0
            self._integral += (self.ki * error + kb * (sat_out - raw_out)) * dt
            self._integral = max(-self.max_i, min(self.max_i, self._integral))
        else:
            self._integral = 0.0

        self._prev_meas = measurement
        total = p_term + self._integral + d_term
        return max(self.output_min, min(self.output_max, total))
```

### 3. C++ (WPILib C++ / встраиваемые контроллеры STM32)

```cpp
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>

class AdvancedPID {
public:
    AdvancedPID(double kp, double ki, double kd)
        : kP_(kp), kI_(ki), kD_(kd) {}

    void SetOutputLimits(double minOut, double maxOut) {
        outMin_ = minOut;
        outMax_ = maxOut;
    }

    void SetIntegratorLimits(double iZone, double maxIntegral) {
        iZone_ = std::abs(iZone);
        maxI_ = std::abs(maxIntegral);
    }

    void SetDerivativeFilterTau(double tauSec) {
        tauD_ = std::max(0.0, tauSec);
    }

    void EnableContinuousInput(double period) {
        period_ = std::abs(period);
    }

    void Reset() {
        integral_ = 0.0;
        filtVel_ = 0.0;
        initialized_ = false;
    }

    double Calculate(double measurement, double setpoint, double dt) {
        const double error = WrapDelta(setpoint - measurement);

        if (!initialized_ || dt <= 1e-6 || dt > 0.2) {
            prevMeas_ = measurement;
            filtVel_ = 0.0;
            initialized_ = true;
            return std::clamp(kP_ * error, outMin_, outMax_);
        }

        const double pTerm = kP_ * error;

        const double dy = WrapDelta(measurement - prevMeas_);
        const double rawVel = dy / dt;
        const double alpha = (tauD_ > 0.0) ? (dt / (tauD_ + dt)) : 1.0;
        filtVel_ = alpha * rawVel + (1.0 - alpha) * filtVel_;
        const double dTerm = -kD_ * filtVel_;

        const double rawOut = pTerm + integral_ + dTerm;
        const bool satHigh = (rawOut >= outMax_) && (error > 0.0);
        const bool satLow  = (rawOut <= outMin_) && (error < 0.0);

        if (std::abs(error) <= iZone_) {
            if (!satHigh && !satLow) {
                integral_ += kI_ * error * dt;
                integral_ = std::clamp(integral_, -maxI_, maxI_);
            }
        } else {
            integral_ = 0.0;
        }

        prevMeas_ = measurement;
        return std::clamp(pTerm + integral_ + dTerm, outMin_, outMax_);
    }

private:
    double WrapDelta(double delta) const {
        if (period_ <= 0.0) return delta;
        const double half = 0.5 * period_;
        double w = std::fmod(delta + half, period_);
        if (w < 0.0) w += period_;
        return w - half;
    }

    double kP_, kI_, kD_;
    double outMin_ = -12.0, outMax_ = 12.0; // Вольты
    double iZone_ = std::numeric_limits<double>::infinity();
    double maxI_ = 3.0;
    double tauD_ = 0.02;
    double period_ = 0.0;

    double integral_ = 0.0;
    double prevMeas_ = 0.0;
    double filtVel_ = 0.0;
    bool initialized_ = false;
};
```

---

## 5.7. Таблица диагностики проблем реализации PID

| Симптом на роботе | Вероятная причина в коде PID | Способ проверки и исправления |
| :--- | :--- | :--- |
| Мотор даёт резкий удар и трещит при смене уставки | **Derivative kick**: $D$-канал считает $(e_k - e_{k-1})/\Delta t$ при скачке $r_k$ | Перейти на `derivative-on-measurement` ($-K_d \dot{y}$) или подавать плавный профиль уставки |
| Робот проскакивает цель на 30–50% после долгого разгона или упора в препятствие | **Integrator windup**: $I$-канал накопился в состоянии насыщения | Добавить conditional integration / back-calculation и ограничить $I_{\max}$ |
| Мотор пищит, греется и мелко дрожит даже при малом $K_d$ | Усиление шума квантования энкодера в $D$-канале | Добавить LPF ($\tau_f \approx 0.01–0.03\text{ с}$) или читать аппаратную скорость датчика |
| Турель или робот при переходе через $180^\circ$ крутится на $358^\circ$ в обратную сторону | Отсутствует `continuous input` (wrap-around) для ошибки или для $\Delta y$ | Обернуть и $r - y$, и $y_k - y_{k-1}$ в $[-\pi, \pi)$ |
| При добавлении логирования или камер PID внезапно начинает колебаться | $I$ и $D$ не используют реальный $\Delta t$ | Измерять реальный $\Delta t$ по монотонному таймеру и передавать в `calculate()` |
| Автономная команда завершается до остановки механизма, «промахиваясь» | `atSetpoint()` проверяет только $|e| < \varepsilon_{\text{pos}}$ без скорости | Добавить условие $|\dot{y}| < \varepsilon_{\text{vel}}$ (или выдержку времени в допуске) |

---

## 5.8. Разбор типичных багов

### Баг №1: Инвертированный знак обратной связи (Положительная обратная связь)
Если энкодер крутится в «минус», когда мотор едет в «плюс», регулятор с $K_p > 0$ превращается в генератор разгона в упор. **Золотое правило проверки перед первым включением PID:** подайте вручную $+10\%$ мощности на мотор и убедитесь в телеметрии, что показание датчика **растёт**. Только после этого включайте замкнутый контур.

### Баг №2: Забытый `reset()` между вызовами команд
В FTC и FRC команды часто запускаются повторно (например, автонаведение турели по кнопке). Если не вызвать `pid.reset()` в `initialize()`, в памяти регулятора останутся старый `integralSum` и устаревший `prevMeasurement` пятисекундной давности, что вызовет мгновенный скачок на первом кадре.

### Баг №3: Использование `K_i` вместо компенсации гравитации
Попытка удержать тяжёлую руку или лифт на месте с помощью большого $K_i$ вместо гравитационного Feedforward $k_G$ (см. Главу 6) обречена на провал: рука будет сначала проваливаться вниз, затем медленно подниматься с перерегулированием и качаться вокруг цели.

---

## 5.9. Практические задачи

1. **Расчёт критического демпфирования.** Каретка лифта имеет эквивалентную массу $m = 4\text{ кг}$ (трением и гравитацией пренебречь). Вы установили $K_p = 100\text{ Н/м}$. Какое значение $K_d$ обеспечит критическое демпфирование ($\zeta = 1$)? Как изменится $\zeta$, если на каретку положить игровой элемент массой $2\text{ кг}$ без изменения коэффициентов?
2. **Анализ Derivative Kick.** Робот с $K_d = 0.15\text{ В}\cdot\text{с/рад}$ и циклом $50\text{ Гц}$ получает ступенчатую команду поворота турели на $\Delta r = 1.2\text{ рад}$. Какой импульс напряжения выдаст классический PID (derivative-on-error) в первый тик? Какой импульс выдаст `derivative-on-measurement`?
3. **Проектирование фильтра $D$-канала.** Энкодер на колесе имеет разрешение $1024\text{ тика/оборот}$. Цикл управления работает на частоте $200\text{ Гц}$. Найдите минимальный ненулевой скачок сырой скорости (в об/с) из-за квантования. Рассчитайте коэффициент $\alpha$ для IIR-фильтра с частотой среза $f_c = 10\text{ Гц}$.
4. **Wrap-around в C++/Java.** Напишите функцию `wrapAngleDeg(double deg)`, которая корректно приводит произвольный угол (включая $-725^\circ$ и $+540^\circ$) к полуинтервалу $[-180^\circ, 180^\circ)$. Проверьте её на граничных значениях $-180^\circ$, $+180^\circ$, $-181^\circ$, $+181^\circ$.
5. **Оценка Anti-Windup.** Механизм с $K_p = 2.0$, $K_i = 1.5$, $K_d = 0$, $u \in [-12, 12]\text{ В}$ застрял на $3\text{ секунды}$ при постоянной ошибке $e = 10\text{ рад}$. Какое значение накопит интегратор в наивном PID? Сколько секунд потребуется механизму при $e = -2\text{ рад}$, чтобы «разрядить» интегратор до нуля? Как изменится поведение при `maxIntegralOutput = 2.5 В`?
