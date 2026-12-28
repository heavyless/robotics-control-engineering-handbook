# Глава 27. Продвинутые и специализированные контроллеры: Lead-Lag, SMC, ADRC/DOB, MRAC и Fuzzy Logic

Когда классический ПИД-регулятор с упреждением (Feedforward + PID) упирается в физический потолок, на арену выходят специализированные архитектуры управления. Причины этого потолка на соревнованиях WRO, FLL, VEX, FTC и FRC всегда вполне осязаемы:

- **Жёсткие фазовые ограничения и резонансы конструкции** (длинный алюминиевый манипулятор, люфты в планетарном редукторе, упругость ремней), где увеличение $K_d$ лишь усиливает высокочастотный шум энкодера, а уменьшение $K_p$ делает систему вялой.
- **Сильные нелинейности и немоделируемые возмущения**: сухое трение в направляющих лифта, резкое изменение нагрузки при захвате тяжёлого игрового элемента, таран со стороны робота-соперника в FRC или VEX.
- **Дрейф параметров объекта в ходе матча**: просадка напряжения аккумулятора с 12.8 В до 10.5 В, нагрев обмоток моторов, износ колёс, изменение массы робота после сброса грузов.
- **Отсутствие точной математической модели**: в младших и средних лигах (WRO, FLL) или при управлении нелинейными датчиками (датчики цвета на бликующем покрытии, инфракрасные дальномеры) часто проще формализовать опыт инженера в виде лингвистических правил, чем идентифицировать дифференциальные уравнения объекта.

В этой главе мы разберём пять проверенных в промышленности и спортивной робототехнике контроллеров: **Lead-Lag**, **SMC**, **DOB/ADRC**, **MRAC** и **Fuzzy Logic**. Для каждого из них мы пройдём полный инженерный цикл: от строгой математики и физической интуиции до дискретизации и готового кода для реальных контроллеров.

---

## 27.1. Опережающе-запаздывающий компенсатор (Lead-Lag Compensator)

### Физическая интуиция

Классический ПИД-регулятор жёстко связывает усиление на низких частотах (интегратор), пропорциональное усиление и подъём фазы на высоких частотах (дифференциатор). Главная беда дифференциатора $K_d s$ в том, что его коэффициент усиления растёт до бесконечности при $\omega \to \infty$, безжалостно усиливая шум квантования энкодера и вибрации шасси.

**Опережающий компенсатор (Lead)** решает эту проблему элегантно: он добавляет положительный фазовый сдвиг (увеличивает запас по фазе, подавляет перерегулирование и ускоряет реакцию) **только в ограниченной полосе частот** вокруг частоты среза $\omega_c$, а на высоких частотах его усиление выходит на постоянную полку.

**Запаздывающий компенсатор (Lag)** действует зеркально: он поднимает усиление на низких частотах (уменьшая установившуюся ошибку почти так же эффективно, как интегратор, но без склонности к интегральному насыщению), не нарушая запас по фазе в районе частоты среза. Объединяя их последовательно, мы получаем **Lead-Lag компенсатор** — инструмент частотного синтеза (loop shaping).

### Математическая модель

Передаточная функция элементарного звена первого порядка записывается в стандартной форме:

$$C(s) = K \frac{1 + \tau_1 s}{1 + \tau_2 s} = K \frac{1 + \tau s}{1 + \alpha \tau s}$$

где $\tau = \tau_1$, а безразмерный параметр $\alpha = \frac{\tau_2}{\tau_1}$ определяет тип звена:

- **$0 < \alpha < 1$ ($\tau_1 > \tau_2$)** — **Lead (опережающее звено)**. Нуль $z = -1/\tau_1$ расположен ближе к мнимой оси, чем полюс $p = -1/\tau_2$. На диаграмме Боде звено даёт «горб» положительной фазы.
- **$\alpha > 1$ ($\tau_1 < \tau_2$)** — **Lag (запаздывающее звено)**. Полюс расположен ближе к мнимой оси, чем нуль. Звено ослабляет высокочастотное усиление в $\alpha$ раз (или, при пересчёте $K$, усиливает низкочастотную область в $\alpha$ раз).

Для Lead-звена ($0 < \alpha < 1$) фазовая характеристика равна:

$$\phi(\omega) = \arctan(\omega \tau) - \arctan(\omega \alpha \tau) = \arctan\left(\frac{\omega \tau (1 - \alpha)}{1 + \alpha \omega^2 \tau^2}\right)$$

Дифференцируя $\phi(\omega)$ по $\omega$ и приравнивая производную к нулю, находим частоту $\omega_m$, на которой достигается **максимальный добавочный фазовый сдвиг**:

$$\omega_m = \frac{1}{\tau \sqrt{\alpha}} = \frac{1}{\sqrt{\tau_1 \tau_2}}$$

Обратите внимание: $\omega_m$ — это среднее геометрическое частот нуля и полюса (ровно середина между ними на логарифмической шкале диаграммы Боде). Подставляя $\omega_m$ в выражение для фазы, получаем фундаментальную формулу расчёта максимального фазового опережения:

$$\sin \phi_m = \frac{1 - \alpha}{1 + \alpha} \quad \Longleftrightarrow \quad \phi_m = \arcsin\left(\frac{1 - \alpha}{1 + \alpha}\right)$$

Отсюда для заданного требуемого подъёма фазы $\phi_m$ (обычно в диапазоне $30^\circ\text{–}60^\circ$, поскольку при $\alpha < 0.05$ чрезмерно растёт высокочастотное усиление $1/\alpha$) параметр $\alpha$ вычисляется напрямую:

$$\alpha = \frac{1 - \sin \phi_m}{1 + \sin \phi_m}$$

При этом амплитудное усиление Lead-звена на частоте $\omega_m$ составляет:

$$|C_{\text{lead}}(j\omega_m)| = \frac{1}{\sqrt{\alpha}}$$

Чтобы новая частота среза разомкнутого контура совпала с $\omega_m$, необходимо выбрать $\omega_m$ там, где исходная АЧХ объекта $|G(j\omega)|$ имеет усиление $\sqrt{\alpha}$ (то есть $-10 \log_{10}(1/\alpha)$ дБ).

Полный **Lead-Lag компенсатор** представляет собой каскад двух звеньев:

$$C_{\text{LL}}(s) = K \cdot \underbrace{\frac{1 + \tau_{1a} s}{1 + \tau_{2a} s}}_{\text{Lead } (\tau_{1a} > \tau_{2a})} \cdot \underbrace{\frac{1 + \tau_{1b} s}{1 + \tau_{2b} s}}_{\text{Lag } (\tau_{1b} < \tau_{2b})}$$

```mermaid
flowchart LR
    R["Задание r(t)"] --> SUM((+ / -))
    SUM -->|"e(t)"| LEAD["Lead-звено (подъём фазы на ω_c)"]
    LEAD --> LAG["Lag-звено (усиление НЧ, точность)"]
    LAG -->|"u(t)"| PLANT["Объект G(s)"]
    PLANT -->|"y(t)"| OUT["Выход"]
    OUT --> SUM
```

### Билинейная дискретизация Тастина

Для реализации в микроконтроллере с периодом дискретизации $T_s$ (например, $T_s = 0.02\text{ с}$ в WPILib или $T_s = 0.01\text{ с}$ в VEX PROS) применяем **билинейное преобразование (метод Тастина)**:

$$s \approx \frac{2}{T_s} \frac{1 - z^{-1}}{1 + z^{-1}}$$

Подставим это выражение в $C(s) = K \frac{1 + \tau_1 s}{1 + \tau_2 s}$:

$$C(z) = \frac{U(z)}{E(z)} = K \frac{1 + \frac{2\tau_1}{T_s} \frac{1 - z^{-1}}{1 + z^{-1}}}{1 + \frac{2\tau_2}{T_s} \frac{1 - z^{-1}}{1 + z^{-1}}} = K \frac{(T_s + 2\tau_1) + (T_s - 2\tau_1) z^{-1}}{(T_s + 2\tau_2) + (T_s - 2\tau_2) z^{-1}}$$

Разделим числитель и знаменатель на $(T_s + 2\tau_2)$ и перейдём во временную область. Получаем компактное **разностное уравнение первого порядка**:

$$u[k] = -a_1 u[k-1] + b_0 e[k] + b_1 e[k-1]$$

где коэффициенты фильтра рассчитываются один раз при инициализации:

$$a_1 = \frac{T_s - 2\tau_2}{T_s + 2\tau_2}, \qquad b_0 = K \frac{T_s + 2\tau_1}{T_s + 2\tau_2}, \qquad b_1 = K \frac{T_s - 2\tau_1}{T_s + 2\tau_2}$$

> **Инженерный нюанс (Pre-warping):** Если частота среза $\omega_m$ приближается к частоте Найквиста ($\omega_m T_s > 0.3$), метод Тастина слегка сжимает частотную ось. Чтобы фазовый максимум попал строго в $\omega_m$, используйте предварительное искажение частоты: заменяйте $\frac{2}{T_s}$ на $\frac{\omega_m}{\tan(\omega_m T_s / 2)}$.

### Область применения в спортивной робототехнике

- **FRC / FTC:** Стабилизация турелей, поворотных механизмов (wrist/arm) и маховиков шутеров с заметной упругостью привода, когда $K_d$ вызывает акустический писк и перегрев моторов.
- **VEX (PROS):** Поворот шасси на месте и удержание угла тяжёлой стрелы, где частота обновления цикла 100 Гц идеально сочетается с компактным IIR-фильтром 1-го или 2-го порядка.

### Рабочий код: C++ (WPILib / PROS)

Ниже приведена самодостаточная реализация без привязки к сторонним библиотекам — её можно напрямую подключить как в FRC (WPILib), так и в VEX V5 (PROS):

```cpp
#pragma once
#include <algorithm>
#include <cmath>

class FirstOrderCompensator {
public:
    // C(s) = K * (1 + tau1 * s) / (1 + tau2 * s)
    FirstOrderCompensator(double K, double tau1, double tau2, double dt)
        : m_dt(dt) {
        configure(K, tau1, tau2, dt);
    }

    // Фабричный метод: синтез Lead-звена по требуемому фазовому запасу phi_m (в радианах)
    // и частоте среза omega_m (рад/с)
    static FirstOrderCompensator createLead(double K, double phi_m_rad, double omega_m, double dt) {
        double s = std::sin(phi_m_rad);
        double alpha = (1.0 - s) / (1.0 + s);          // 0 < alpha < 1
        double tau1 = 1.0 / (omega_m * std::sqrt(alpha));
        double tau2 = alpha * tau1;
        return FirstOrderCompensator(K, tau1, tau2, dt);
    }

    // Фабричный метод: синтез Lag-звена по усилению на НЧ (beta > 1)
    // и частоте нуля omega_z (обычно omega_z = 0.1 * omega_c)
    static FirstOrderCompensator createLag(double K, double beta, double omega_z, double dt) {
        double tau1 = 1.0 / omega_z;
        double tau2 = beta * tau1;
        return FirstOrderCompensator(K, tau1, tau2, dt);
    }

    void configure(double K, double tau1, double tau2, double dt) {
        m_dt = dt;
        const double denom = dt + 2.0 * tau2;
        m_a1 = (dt - 2.0 * tau2) / denom;
        m_b0 = K * (dt + 2.0 * tau1) / denom;
        m_b1 = K * (dt - 2.0 * tau1) / denom;
        reset();
    }

    void reset(double initialOutput = 0.0) {
        m_prevError = 0.0;
        m_prevOutput = initialOutput;
    }

    double update(double error) {
        double output = -m_a1 * m_prevOutput + m_b0 * error + m_b1 * m_prevError;
        m_prevError = error;
        m_prevOutput = output;
        return output;
    }

private:
    double m_dt;
    double m_a1{0.0}, m_b0{0.0}, m_b1{0.0};
    double m_prevError{0.0}, m_prevOutput{0.0};
};

// Каскадный Lead-Lag контроллер с ограничением выхода
class LeadLagController {
public:
    LeadLagController(const FirstOrderCompensator& lead,
                      const FirstOrderCompensator& lag,
                      double minOut = -12.0, double maxOut = 12.0)
        : m_lead(lead), m_lag(lag), m_minOut(minOut), m_maxOut(maxOut) {}

    double calculate(double setpoint, double measurement) {
        double error = setpoint - measurement;
        double uLead = m_lead.update(error);
        double uTotal = m_lag.update(uLead);
        return std::clamp(uTotal, m_minOut, m_maxOut);
    }

    void reset() {
        m_lead.reset();
        m_lag.reset();
    }

private:
    FirstOrderCompensator m_lead;
    FirstOrderCompensator m_lag;
    double m_minOut, m_maxOut;
};

/* Пример использования в WPILib (FRC, dt = 0.02 с) или PROS (VEX, dt = 0.01 с):
 * Требуется поднять фазу на 45 град (0.785 рад) на частоте среза 12 рад/с,
 * и увеличить НЧ-усиление в 5 раз с нулём на 1.2 рад/с:
 *
 *   auto lead = FirstOrderCompensator::createLead(1.0, 0.785, 12.0, 0.02);
 *   auto lag  = FirstOrderCompensator::createLag(2.5, 5.0, 1.2, 0.02);
 *   LeadLagController turretCtrl(lead, lag, -12.0, 12.0);
 *   double volts = turretCtrl.calculate(targetRad, encoderRad);
 */
```

---

## 27.2. Управление со скользящим режимом (Sliding Mode Control — SMC)

### Физическая интуиция

Представьте, что вы катите стальной шар по желобу, который ведёт точно в центр мишени. Даже если кто-то дует на шар сбоку или меняет его вес, стенки жёлоба не дают ему сойти с траектории — шар неизбежно соскользнёт в цель.

**Sliding Mode Control (SMC)** — это нелинейный робастный метод управления с переменной структурой, который строит такой «виртуальный жёлоб» в фазовом пространстве $(e, \dot{e})$. Работа контроллера состоит из двух фаз:
1. **Фаза достижения (Reaching phase):** мощное управляющее воздействие принудительно толкает состояние системы к заданной линии — **поверхности скольжения** $s = 0$.
2. **Фаза скольжения (Sliding phase):** попав на поверхность $s = 0$, система «прилипает» к ней и движется к нулевой ошибке строго по закону $\dot{e} + \lambda e = 0$, то есть экспоненциально затухает с постоянной времени $1/\lambda$, **полностью игнорируя** ограниченные внешние возмущения и ошибки модели.

### Математическая модель и доказательство устойчивости по Ляпунову

Рассмотрим механическую систему второго порядка (например, лифт, манипулятор или поворотное звено):

$$\ddot{x} = f(x, \dot{x}) + b \cdot u + d(t)$$

где $f(x, \dot{x})$ — известная (номинальная) динамика, $b > 0$ — коэффициент передачи привода, $u$ — управляющее воздействие (напряжение или момент), а $d(t)$ — неизвестное ограниченное возмущение (трение, недооценённая масса груза, внешний удар), такое что $|d(t)| \le D_{\max}$.

Определим ошибку слежения $e = x - x_d$ (или $x_d - x$; далее для строгости вывода примем $e = x - x_d$, тогда $\ddot{e} = \ddot{x} - \ddot{x}_d$). Введём **поверхность скольжения (sliding surface)**:

$$s = \dot{e} + \lambda e, \qquad \lambda > 0$$

Если удастся удержать $s(t) \equiv 0$, то дифференциальное уравнение $\dot{e} + \lambda e = 0$ гарантирует $e(t) = e(0) e^{-\lambda t} \to 0$.

Найдём производную функции скольжения:

$$\dot{s} = \ddot{e} + \lambda \dot{e} = f(x, \dot{x}) + b \cdot u + d(t) - \ddot{x}_d + \lambda \dot{e}$$

Разделим управление на две части: **эквивалентное управление** $u_{\text{eq}}$ (компенсирующее известную динамику при $d = 0$, чтобы $\dot{s} = 0$) и **переключающее управление** $u_{\text{sw}}$ (подавляющее возмущения и притягивающее траекторию к $s = 0$):

$$u = u_{\text{eq}} + u_{\text{sw}}$$

$$u_{\text{eq}} = \frac{1}{b}\left(\ddot{x}_d - f(x, \dot{x}) - \lambda \dot{e}\right), \qquad u_{\text{sw}} = -\frac{K}{b} \operatorname{sgn}(s)$$

Подставим $u$ в выражение для $\dot{s}$:

$$\dot{s} = d(t) - K \operatorname{sgn}(s)$$

**Доказательство устойчивости через функцию Ляпунова.** Выберем квадратичную функцию Ляпунова:

$$V(s) = \frac{1}{2} s^2 \ge 0$$

Её производная вдоль траекторий системы:

$$\dot{V}(s) = s \dot{s} = s \cdot d(t) - K |s| \le |s| (D_{\max} - K)$$

Если выбрать коэффициент переключения строго больше максимального возмущения:

$$K = D_{\max} + \eta, \qquad \eta > 0$$

то выполняется **условие скольжения (reaching condition)**:

$$\dot{V} = s \dot{s} \le -\eta |s| = -\eta \sqrt{2 V}$$

Интегрирование этого неравенства доказывает не просто асимптотическую устойчивость, а **достижение поверхности скольжения за конечное время**:

$$t_{\text{reach}} \le \frac{|s(0)|}{\eta}$$

### Проблема дребезга (Chattering) и пограничный слой

Идеальная функция знака $\operatorname{sgn}(s)$ в реальном цифровом контроллере с конечным шагом $T_s$ и люфтами редуктора вызывает **дребезг (chattering)** — высокочастотные переключения управления между $+K$ и $-K$. Это приводит к мгновенному перегреву моторов, срыву зубьев шестерён и возбуждению резонансов рамы.

Инженерное решение — замена разрывного $\operatorname{sgn}(s)$ на непрерывную функцию насыщения **$\operatorname{sat}(s / \Phi)$** с **пограничным слоем (boundary layer)** толщиной $\Phi > 0$:

$$u = u_{\text{eq}} - K_{\text{sw}} \operatorname{sat}\left(\frac{s}{\Phi}\right), \qquad \operatorname{sat}(z) = \begin{cases} 1, & z > 1 \\ z, & |z| \le 1 \\ -1, & z < -1 \end{cases}$$

Вне полосы $|s| > \Phi$ контроллер действует с максимальной жёсткостью, притягивая систему к границе слоя. Внутри полосы $|s| \le \Phi$ он превращается в гладкий пропорциональный регулятор по $s$ (эквивалентный PD-регулятору с высоким коэффициентом), полностью устраняя дребезг ценой малой гарантированной установившейся ошибки $|e_\infty| \le \Phi / \lambda$.

```mermaid
flowchart TD
    A["Измерение x, x_dot и задание x_d, x_d_dot, x_d_ddot"] --> B["Вычисление ошибки e = x - x_d, e_dot = x_dot - x_d_dot"]
    B --> C["Поверхность скольжения s = e_dot + lambda * e"]
    C --> D["u_eq = (x_d_ddot - f_hat - lambda * e_dot) / b"]
    C --> E["u_sw = -K_sw * sat(s / Phi)"]
    D --> F["Сумма u = clamp(u_eq + u_sw)"]
    E --> F
```

### Область применения в спортивной робототехнике

- **FRC / FTC:** Лифты и манипуляторы, которые то поднимают пустой захват, то тяжёлый игровой объект, при сильном сухом трении в телескопических каретках.
- **VEX / Робофутбол / Сумо:** Системы удержания курса или позиции при силовом контакте с противником, где важно «продавить» возмущение без долгого накопления интеграла.

### Рабочий код: C++ (FRC/VEX) и Python

**Реализация на C++ (с пограничным слоем и опциональным $\tanh$):**

```cpp
#pragma once
#include <algorithm>
#include <cmath>

class SlidingModeController {
public:
    SlidingModeController(double lambda, double kSwitch, double phi,
                          double bGain, double minOut = -12.0, double maxOut = 12.0)
        : m_lambda(lambda), m_kSwitch(kSwitch), m_phi(std::max(1e-6, phi)),
          m_bGain(bGain), m_minOut(minOut), m_maxOut(maxOut) {}

    // e = x - x_d; fHat — оценка известной динамики (например, гравитация и вязкое трение)
    double calculate(double x, double xDot,
                     double xRef, double xRefDot, double xRefDdot = 0.0,
                     double fHat = 0.0) const {
        const double e = x - xRef;
        const double eDot = xDot - xRefDot;

        // Поверхность скольжения
        const double s = eDot + m_lambda * e;

        // Эквивалентное управление (компенсация известной динамики)
        const double uEq = (xRefDdot - fHat - m_lambda * eDot) / m_bGain;

        // Переключающее управление с пограничным слоем (anti-chattering)
        const double satS = std::clamp(s / m_phi, -1.0, 1.0);
        const double uSw = -(m_kSwitch / m_bGain) * satS;

        return std::clamp(uEq + uSw, m_minOut, m_maxOut);
    }

private:
    double m_lambda;   // Наклон поверхности скольжения (1/с)
    double m_kSwitch;  // Амплитуда переключения > D_max
    double m_phi;      // Толщина пограничного слоя
    double m_bGain;    // Усиление канала управления (b)
    double m_minOut, m_maxOut;
};
```

**Реализация на Python (симуляция манипулятора со скачкообразным изменением массы груза и сухим трением):**

```python
import math

class SlidingModeController:
    def __init__(self, lam: float, k_switch: float, phi: float,
                 b_gain: float, u_limit: float = 12.0, smooth_tanh: bool = False):
        self.lam = lam
        self.k_switch = k_switch
        self.phi = max(1e-6, phi)
        self.b_gain = b_gain
        self.u_limit = u_limit
        self.smooth_tanh = smooth_tanh

    def step(self, x: float, x_dot: float,
             x_ref: float, x_ref_dot: float = 0.0, x_ref_ddot: float = 0.0,
             f_hat: float = 0.0) -> float:
        e = x - x_ref
        e_dot = x_dot - x_ref_dot
        s = e_dot + self.lam * e

        u_eq = (x_ref_ddot - f_hat - self.lam * e_dot) / self.b_gain

        if self.smooth_tanh:
            switch_term = math.tanh(s / self.phi)
        else:
            switch_term = max(-1.0, min(1.0, s / self.phi))

        u_sw = -(self.k_switch / self.b_gain) * switch_term
        u = u_eq + u_sw
        return max(-self.u_limit, min(self.u_limit, u))

# Демонстрационный прогон: лифт с неизвестным сухим трением и ударом в t = 1.0 с
if __name__ == "__main__":
    dt = 0.01
    smc = SlidingModeController(lam=8.0, k_switch=18.0, phi=0.25, b_gain=4.0, u_limit=12.0)
    x, v = 0.0, 0.0
    for step_idx in range(200):
        t = step_idx * dt
        # Возмущение: сухое трение + резкая нагрузка (груз пойман в t = 1.0 с)
        friction = -2.5 * (1.0 if v > 0 else (-1.0 if v < 0 else 0.0))
        payload_dist = -6.0 if t >= 1.0 else 0.0
        u = smc.step(x, v, x_ref=1.0, f_hat=-9.81)
        acc = -9.81 + 4.0 * u + friction + payload_dist
        v += acc * dt
        x += v * dt
    print(f"Финальная позиция: {x:.4f} м (цель: 1.0000 м)")
```

---

## 27.3. Наблюдатель возмущений (DOB) и ADRC (Active Disturbance Rejection Control)

### Физическая интуиция

При проектировании ПИД-регулятора мы ждём, пока ошибка накопится в интеграторе, чтобы скомпенсировать трение, гравитацию или удар соперника. Это **пассивная** борьба с возмущениями — контроллер всегда реагирует с запозданием.

**Disturbance Observer (DOB)** и его эволюционное развитие **ADRC (Active Disturbance Rejection Control)**, предложенное Цзинцин Ханем и приведённое к линейной инженерной форме Чжицяном Гао, используют **активное подавление возмущений**. Идея поразительно проста:

> Вместо того чтобы пытаться точно смоделировать трение, нелинейную гравитацию, просадку батареи, люфт и внешние удары по отдельности, мы объединяем **всё, что отличается от идеального двойного интегратора**, в единый сигнал — **суммарное возмущение $f(t)$**. Затем мы в реальном времени оцениваем $f(t)$ с помощью наблюдателя и вычитаем его прямо из управляющего сигнала.

В результате реальный нелинейный механизм с трением и переменной массой для внешнего регулятора выглядит как идеальная, абсолютно линейная точка без трения $\ddot{y} \approx u_0$.

### Математическая модель: от DOB к Linear ADRC с 3-порядковым LESO

В классическом **DOB** возмущение оценивается обращением номинальной модели $P_n(s)$ через фильтр нижних частот $Q(s)$ (обеспечивающий физическую реализуемость $Q(s) P_n^{-1}(s)$ и подавление шума):

$$\hat{d}(s) = Q(s) \left( P_n^{-1}(s) Y(s) - U(s) \right)$$

Однако в цифровой робототехнике намного удобнее и мощнее формулировка **Linear ADRC (LADRC)** в пространстве состояний. Рассмотрим типовой механический объект второго порядка:

$$\ddot{y} = -a_1 \dot{y} - a_0 y + w(t) + b \cdot u$$

Выберем номинальную оценку коэффициента при управлении $b_0 \approx b$ и сгруппируем **все** неизвестные члены (внутреннюю динамику, ошибку оценки $b - b_0$, внешние силы $w(t)$) в **суммарное возмущение $f(t)$**:

$$\ddot{y} = f(t) + b_0 u, \qquad \text{где } f(t) = -a_1 \dot{y} - a_0 y + w(t) + (b - b_0) u$$

Ключевой трюк ADRC — **расширение вектора состояния**. Объявим само возмущение $f(t)$ третьей переменной состояния:

$$x_1 = y, \qquad x_2 = \dot{y}, \qquad x_3 = f(t)$$

Тогда система записывается в расширенной форме (предполагая, что $f(t)$ дифференцируемо, $\dot{f} = h(t)$):

$$\begin{cases} \dot{x}_1 = x_2 \\ \dot{x}_2 = x_3 + b_0 u \\ \dot{x}_3 = h(t) \end{cases}$$

Для оценки $\hat{x} = [z_1, z_2, z_3]^T \approx [y, \dot{y}, f]^T$ строим **линейный расширенный наблюдатель состояния 3-го порядка (3rd-order LESO)** типа Люенбергера:

$$\begin{cases} \varepsilon = y - z_1 \\ \dot{z}_1 = z_2 + \beta_1 \varepsilon \\ \dot{z}_2 = z_3 + \beta_2 \varepsilon + b_0 u \\ \dot{z}_3 = \beta_3 \varepsilon \end{cases}$$

По методу параметризации Гао все три полюса наблюдателя помещаются в одну точку $-\omega_o$ (где $\omega_o$ — **полоса пропускания наблюдателя**, рад/с). Характеристический полином ошибки наблюдателя:

$$\lambda^3 + \beta_1 \lambda^2 + \beta_2 \lambda + \beta_3 = (\lambda + \omega_o)^3 = \lambda^3 + 3\omega_o \lambda^2 + 3\omega_o^2 \lambda + \omega_o^3$$

Отсюда коэффициенты наблюдателя задаются **одним-единственным параметром $\omega_o$**:

$$\beta_1 = 3\omega_o, \qquad \beta_2 = 3\omega_o^2, \qquad \beta_3 = \omega_o^3$$

Получив мгновенную оценку возмущения $z_3 \approx f(t)$, мы формируем закон управления с **компенсацией возмущения** и обычным ПД-регулятором с полосой пропускания контроллера $\omega_c$:

$$u_0 = k_p (r - z_1) - k_d z_2, \qquad k_p = \omega_c^2, \qquad k_d = 2 \zeta \omega_c \quad (\text{обычно } \zeta = 1 \Rightarrow k_d = 2\omega_c)$$

$$u = \frac{u_0 - z_3}{b_0}$$

Подставляя $u$ в $\ddot{y} = f + b_0 u$, видим магию:

$$\ddot{y} = (f - z_3) + u_0 \approx u_0 = \omega_c^2 (r - y) - 2\omega_c \dot{y}$$

Замкнутая система ведёт себя как эталонный критически демпфированный фильтр второго порядка с временем переходного процесса $t_s \approx 4 / \omega_c$! На практике настройка сводится всего к трём понятным числам:
1. $b_0$ — примерное ускорение механизма на 1 В (или 1 ед. управления); точность в пределах $\pm 30\text{–}50\%$ вполне достаточна.
2. $\omega_c$ — желаемая скорость реакции контроллера (рад/с).
3. $\omega_o \approx (3 \dots 5) \omega_c$ — быстродействие наблюдателя (ограничено сверху шумом энкодера и частотой цикла $1/T_s$; обычно $\omega_o T_s \le 0.4$).

```mermaid
flowchart LR
    R["Задание r"] --> PD["PD-закон: u0 = kp*(r - z1) - kd*z2"]
    PD --> COMP["Компенсация: u = (u0 - z3) / b0"]
    COMP -->|"u"| PLANT["Реальный механизм + возмущения f(t)"]
    PLANT -->|"y"| LESO["3-order LESO (полоса ω_o)"]
    COMP -->|"u"| LESO
    LESO -->|"z1 ≈ y, z2 ≈ y_dot"| PD
    LESO -->|"z3 ≈ f(t)"| COMP
```

### Область применения в спортивной робототехнике

- **FRC / FTC:** Практически идеальная замена PID+FF для поворотных манипуляторов (arms), лифтов (elevators) и маховиков шутеров (flywheels). ADRC **автоматически** компенсирует $\cos\theta$ гравитации, сухое трение $k_S$, просадку напряжения батареи и резкое падение скорости маховика при прохождении мяча/кольца через шутер — без кропотливой системной идентификации `SysId`!
- **VEX:** Удержание угла тяжёлого захвата и стабилизация скорости маховика.

### Рабочий код: Java (FTC/FRC) и C++

**Реализация на Java (подходит напрямую для FTC SDK и FRC WPILib):**

```java
public class LinearADRC2ndOrder {
    private final double b0;
    private final double kp;
    private final double kd;
    private final double beta1, beta2, beta3;
    private final double minOut, maxOut;

    // Состояния расширенного наблюдателя: z1 ≈ y, z2 ≈ y_dot, z3 ≈ f(t)
    private double z1 = 0.0;
    private double z2 = 0.0;
    private double z3 = 0.0;
    private double lastU = 0.0;
    private boolean initialized = false;

    /**
     * @param b0     Номинальное усиление объекта (ускорение на единицу управления)
     * @param omegaC Полоса контроллера (рад/с), например 8..20
     * @param omegaO Полоса наблюдателя (рад/с), обычно (3..5) * omegaC
     * @param minOut Нижний предел управления (например, -12.0 В или -1.0)
     * @param maxOut Верхний предел управления (например, +12.0 В или +1.0)
     */
    public LinearADRC2ndOrder(double b0, double omegaC, double omegaO,
                              double minOut, double maxOut) {
        this.b0 = b0;
        this.kp = omegaC * omegaC;
        this.kd = 2.0 * omegaC; // критическое демпфирование (zeta = 1.0)
        this.beta1 = 3.0 * omegaO;
        this.beta2 = 3.0 * omegaO * omegaO;
        this.beta3 = omegaO * omegaO * omegaO;
        this.minOut = minOut;
        this.maxOut = maxOut;
    }

    public void reset(double currentMeasurement) {
        z1 = currentMeasurement;
        z2 = 0.0;
        z3 = 0.0;
        lastU = 0.0;
        initialized = true;
    }

    public double calculate(double setpoint, double measurement, double dt) {
        if (!initialized) {
            reset(measurement);
        }

        // 1. Обновление 3-порядкового LESO (метод Эйлера; для точности используйте dt <= 0.02 с)
        double errObs = measurement - z1;
        double dz1 = z2 + beta1 * errObs;
        double dz2 = z3 + beta2 * errObs + b0 * lastU;
        double dz3 = beta3 * errObs;

        z1 += dz1 * dt;
        z2 += dz2 * dt;
        z3 += dz3 * dt;

        // 2. Расчёт управления с мгновенной компенсацией возмущения z3
        double u0 = kp * (setpoint - z1) - kd * z2;
        double u = (u0 - z3) / b0;

        // 3. Ограничение выхода (важно подавать в LESO именно насыщенный lastU — это встроенный anti-windup!)
        u = Math.max(minOut, Math.min(maxOut, u));
        lastU = u;
        return u;
    }

    public double getEstimatedPosition()    { return z1; }
    public double getEstimatedVelocity()    { return z2; }
    public double getEstimatedDisturbance() { return z3; }
}
```

**Реализация на C++ (с улучшенным полунеявным интегрированием для устойчивости на высоких $\omega_o$):**

```cpp
#pragma once
#include <algorithm>

class LinearADRC {
public:
    LinearADRC(double b0, double omegaC, double omegaO,
               double minOut = -12.0, double maxOut = 12.0)
        : m_b0(b0),
          m_kp(omegaC * omegaC),
          m_kd(2.0 * omegaC),
          m_beta1(3.0 * omegaO),
          m_beta2(3.0 * omegaO * omegaO),
          m_beta3(omegaO * omegaO * omegaO),
          m_minOut(minOut), m_maxOut(maxOut) {}

    void reset(double y0) {
        m_z1 = y0;
        m_z2 = 0.0;
        m_z3 = 0.0;
        m_uPrev = 0.0;
        m_init = true;
    }

    double update(double r, double y, double dt) {
        if (!m_init) reset(y);

        // 2 подшага интегрирования (sub-stepping) повышают запас устойчивости LESO при dt = 20 мс
        const int substeps = 2;
        const double h = dt / substeps;
        for (int i = 0; i < substeps; ++i) {
            const double e = y - m_z1;
            const double dz1 = m_z2 + m_beta1 * e;
            const double dz2 = m_z3 + m_beta2 * e + m_b0 * m_uPrev;
            const double dz3 = m_beta3 * e;
            m_z1 += dz1 * h;
            m_z2 += dz2 * h;
            m_z3 += dz3 * h;
        }

        const double u0 = m_kp * (r - m_z1) - m_kd * m_z2;
        double u = (u0 - m_z3) / m_b0;
        u = std::clamp(u, m_minOut, m_maxOut);
        m_uPrev = u; // Передача реального (насыщенного) u в наблюдатель предотвращает windup
        return u;
    }

    double disturbance() const { return m_z3; }

private:
    double m_b0, m_kp, m_kd;
    double m_beta1, m_beta2, m_beta3;
    double m_minOut, m_maxOut;
    double m_z1{0.0}, m_z2{0.0}, m_z3{0.0}, m_uPrev{0.0};
    bool m_init{false};
};
```

> **Ключевой секрет реализации ADRC:** В наблюдатель LESO нужно подавать **уже ограниченное** (насыщенное) значение `lastU` (а не сырое `u` до `clamp`). Если мотор упёрся в $\pm 12\text{ В}$, наблюдатель «видит» это ограничение и не раздувает оценку возмущения $z_3$ — тем самым обеспечивается естественный anti-windup.

---

## 27.4. Адаптивное управление с эталонной моделью (Model Reference Adaptive Control — MRAC)

### Физическая интуиция

SMC и ADRC являются **робастными** методами: их параметры фиксированы, и они «силой» или «оценкой возмущения» подавляют отличия реального объекта от номинала. **Адаптивное управление (MRAC)** идёт другим путём: оно **на лету перенастраивает собственные коэффициенты усиления**, чтобы поведение реального робота в точности совпадало с поведением виртуального «идеального робота» — **эталонной модели (Reference Model)**.

Представьте маховик шутера или привод шасси, у которого в конце матча аккумулятор просел на 20%, или манипулятор, который захватил груз, увеличивший момент инерции в 3 раза. Вместо того чтобы мириться с изменившейся динамикой, MRAC сравнивает реальный выход $y(t)$ с выходом эталонной модели $y_m(t)$ и автоматически подкручивает коэффициенты $\theta(t)$ так, чтобы ошибка слежения $e = y - y_m$ обнулилась.

### Математическая модель: правило MIT и адаптация по Ляпунову

Рассмотрим базовый объект первого порядка с неизвестными (или медленно меняющимися) параметрами $a$ и $b > 0$ (например, угловая скорость маховика шутера или скорость привода):

$$\dot{y} = -a y + b u$$

Зададим **эталонную модель**, описывающую желаемую реакцию на команду $r(t)$:

$$\dot{y}_m = -a_m y_m + b_m r, \qquad a_m > 0, \; b_m > 0$$

Выберем закон управления с настраиваемыми параметрами $\theta = [\theta_r, \theta_y]^T$:

$$u = \theta_r r - \theta_y y = \theta^T \phi, \qquad \text{где регрессор } \phi = \begin{bmatrix} r \\ -y \end{bmatrix}$$

Если бы мы знали точные $a$ и $b$, идеальные параметры $\theta^*$ составили бы:

$$\theta_r^* = \frac{b_m}{b}, \qquad \theta_y^* = \frac{a_m - a}{b}$$

Обозначим ошибку слежения за эталонной моделью $e = y - y_m$ и ошибки параметров $\tilde{\theta} = \theta - \theta^*$.

#### 1. Правило MIT (градиентный спуск)

Исторически первый метод (разработанный в MIT для автопилотов) минимизирует квадратичный критерий $J(\theta) = \frac{1}{2} e^2$ методом градиентного спуска:

$$\dot{\theta} = -\gamma \frac{\partial J}{\partial \theta} = -\gamma e \frac{\partial e}{\partial \theta}$$

где $\frac{\partial e}{\partial \theta}$ — функция чувствительности. Проблема правила MIT в том, что оно **не гарантирует устойчивость** в замкнутом контуре: при большой амплитуде задающего сигнала $r(t)$ адаптация может пойти вразнос.

#### 2. Адаптация по Ляпунову (гарантированная устойчивость)

Выведем дифференциальное уравнение ошибки $e = y - y_m$:

$$\dot{e} = \dot{y} - \dot{y}_m = -a y + b(\theta_r r - \theta_y y) - (-a_m y_m + b_m r)$$

Добавив и вычтя $a_m y$ и подставив определения $\theta_r^*, \theta_y^*$, получим компактное уравнение:

$$\dot{e} = -a_m e + b \tilde{\theta}^T \phi$$

Выберем функцию Ляпунова, включающую и ошибку слежения, и ошибку оценки параметров:

$$V(e, \tilde{\theta}) = \frac{1}{2} e^2 + \frac{b}{2\gamma} \tilde{\theta}^T \tilde{\theta}, \qquad \gamma > 0$$

Продифференцируем $V$ по времени (учитывая $\dot{\tilde{\theta}} = \dot{\theta}$ при постоянных $\theta^*$):

$$\dot{V} = e \dot{e} + \frac{b}{\gamma} \tilde{\theta}^T \dot{\theta} = -a_m e^2 + b \tilde{\theta}^T \left( e \phi + \frac{1}{\gamma} \dot{\theta} \right)$$

Чтобы обнулить второе слагаемое (знак которого неизвестен), задаём **закон адаптации по Ляпунову**:

$$\dot{\theta} = -\gamma e \phi \quad \Longleftrightarrow \quad \begin{cases} \dot{\theta}_r = -\gamma_r e r \\ \dot{\theta}_y = +\gamma_y e y \end{cases}$$

Тогда производная функции Ляпунова становится строго неположительной:

$$\dot{V} = -a_m e^2 \le 0$$

Это гарантирует ограниченность $e(t)$ и $\theta(t)$ при **любой** амплитуде входного сигнала $r(t)$, а по лемме Барбалата гарантирует сходимость $e(t) \to 0$ при $t \to \infty$!

#### Инженерная защита: $\sigma$-модификация (Leakage)

В реальном роботе с шумом энкодера чистый интегратор $\dot{\theta} = -\gamma e \phi$ может со временем «уплыть» в бесконечность (parameter drift). Для защиты добавляют **$\sigma$-модификацию** (возврат к номинальным параметрам $\theta_0$) и зону нечувствительности по ошибке:

$$\dot{\theta} = -\gamma e \phi - \sigma (\theta - \theta_0), \qquad \sigma > 0$$

```mermaid
flowchart TD
    R["Задание r(t)"] --> RM["Эталонная модель y_m"]
    R --> CTRL["Адаптивный контроллер u = θ_r*r - θ_y*y"]
    CTRL -->|"u(t)"| PLANT["Робот (переменная масса / батарея)"]
    PLANT -->|"y(t)"| ERR(("e = y - y_m"))
    RM -->|"y_m(t)"| ERR
    ERR -->|"e(t)"| ADAPT["Закон Ляпунова: θ_dot = -γ*e*φ - σ*(θ - θ_0)"]
    R --> ADAPT
    PLANT -->|"y(t)"| ADAPT
    ADAPT -->|"Обновление θ_r, θ_y"| CTRL
```

### Область применения в спортивной робототехнике

- **FRC / FTC:** Маховики шутеров (автоматическая компенсация просадки напряжения батареи и износа компрессионных колёс без ручной перекалибровки между матчами), приводы шасси на разных покрытиях ковра.
- **VEX / Автономные платформы:** Подстройка коэффициентов привода при переходе с пустого робота на робота с максимальной загрузкой игровыми элементами.

### Рабочий код: Python (MRAC по Ляпунову с $\sigma$-модификацией)

```python
class LyapunovMRAC:
    """
    MRAC для объекта 1-го порядка (например, скорости маховика или привода)
    с адаптацией по Ляпунову, sigma-модификацией и ограничением параметров.
    """
    def __init__(self, a_m: float, b_m: float,
                 gamma_r: float, gamma_y: float,
                 theta_r0: float = 1.0, theta_y0: float = 0.0,
                 sigma: float = 0.05, deadzone: float = 0.02,
                 u_limit: float = 12.0):
        self.a_m = a_m
        self.b_m = b_m
        self.gamma_r = gamma_r
        self.gamma_y = gamma_y
        self.theta_r0 = theta_r0
        self.theta_y0 = theta_y0
        self.sigma = sigma
        self.deadzone = deadzone
        self.u_limit = u_limit

        self.theta_r = theta_r0
        self.theta_y = theta_y0
        self.y_m = 0.0

    def reset(self, y0: float = 0.0):
        self.y_m = y0
        self.theta_r = self.theta_r0
        self.theta_y = self.theta_y0

    def update(self, r: float, y: float, dt: float) -> float:
        # 1. Интегрируем эталонную модель: dy_m/dt = -a_m * y_m + b_m * r
        self.y_m += (-self.a_m * self.y_m + self.b_m * r) * dt

        # 2. Ошибка слежения за эталонной моделью
        e = y - self.y_m

        # 3. Закон адаптации по Ляпунову с deadzone и sigma-модификацией
        if abs(e) > self.deadzone:
            d_theta_r = -self.gamma_r * e * r - self.sigma * (self.theta_r - self.theta_r0)
            d_theta_y =  self.gamma_y * e * y - self.sigma * (self.theta_y - self.theta_y0)
            self.theta_r += d_theta_r * dt
            self.theta_y += d_theta_y * dt

            # Проекция (защита от выхода параметров за физические рамки)
            self.theta_r = max(0.05, min(10.0, self.theta_r))
            self.theta_y = max(-5.0, min(10.0, self.theta_y))

        # 4. Закон управления u = theta_r * r - theta_y * y
        u = self.theta_r * r - self.theta_y * y
        return max(-self.u_limit, min(self.u_limit, u))

# Демонстрация: на 3-й секунде батарея проседает на 30% и растёт момент инерции маховика
if __name__ == "__main__":
    dt = 0.01
    mrac = LyapunovMRAC(a_m=5.0, b_m=5.0, gamma_r=0.4, gamma_y=0.4,
                        theta_r0=1.0, theta_y0=0.0, sigma=0.02, deadzone=0.01)
    y = 0.0
    for k in range(600):
        t = k * dt
        r = 10.0 if (int(t) % 2 == 0) else 6.0  # переменное задание скорости (рад/с)
        # Имитация деградации системы при t >= 3.0 с
        a_real = 1.5 if t < 3.0 else 0.8
        b_real = 4.0 if t < 3.0 else 2.2
        u = mrac.update(r, y, dt)
        y += (-a_real * y + b_real * u) * dt
    print(f"y={y:.3f}, y_m={mrac.y_m:.3f}, theta_r={mrac.theta_r:.3f}, theta_y={mrac.theta_y:.3f}")
```

---

## 27.5. Нечёткий регулятор (Fuzzy Logic Controller — FLC)

### Физическая интуиция

Когда опытный инженер-робототехник объясняет новичку, как робот должен ехать по линии или тормозить перед препятствием, он редко говорит: «умножь ошибку на $0.43$ и прибавь $0.08$ от производной». Он говорит:
- *«Если робот **сильно ушёл влево** и **продолжает уходить влево**, резко крути вправо»*.
- *«Если робот **чуть-чуть правее линии**, но **быстро возвращается к центру**, почти не подруливай, иначе перелетишь»*.

**Нечёткая логика (Fuzzy Logic)** переводит именно такие экспертные рассуждения в строгую, гладкую нелинейную поверхность управления $u = \Phi(e, \dot{e})$. В отличие от жёстких условий `if-else`, где управление дёргается ступеньками, в нечётком регуляторе переменная может одновременно быть «на 70% маленькой положительной и на 30% нулевой», благодаря чему выходной сигнал получается абсолютно плавным.

### Математическая модель

Нечёткий регулятор типа Мамдани (Mamdani) состоит из четырёх последовательных этапов:

```mermaid
flowchart LR
    IN["Чёткие входы: e, e_dot"] --> FUZ["1. Фаззификация (функции принадлежности μ)"]
    FUZ --> INF["2. Вывод по базе правил 5×5 (min / max)"]
    INF --> AGG["3. Агрегация выходов правил"]
    AGG --> DEFUZ["4. Дефаззификация (Centroid)"]
    DEFUZ --> OUT["Чёткий выход u*"]
```

#### 1. Треугольные функции принадлежности (Fuzzification)

Введём 5 лингвистических термов для нормированных входов $e \in [-1, 1]$, $\dot{e} \in [-1, 1]$ и выхода $u \in [-1, 1]$:
- **NB** (*Negative Big*) — большое отрицательное
- **NS** (*Negative Small*) — малое отрицательное
- **ZE** (*Zero*) — ноль
- **PS** (*Positive Small*) — малое положительное
- **PB** (*Positive Big*) — большое положительное

Каждому терму соответствует треугольная функция принадлежности $\mu_{\text{tri}}(x; a, b, c)$:

$$\mu_{\text{tri}}(x; a, b, c) = \max\left(0, \;\min\left(\frac{x - a}{b - a}, \;\frac{c - x}{c - b}\right)\right)$$

Для равномерного разбиения на $[-1, 1]$ центры треугольников (синглтоны/пики) располагаются в точках $\{-1.0, \; -0.5, \; 0.0, \; +0.5, \; +1.0\}$, а крайние термы **NB** и **PB** имеют насыщение $1.0$ за пределами $[-1, 1]$.

#### 2. Матрица правил 5×5 (Rule Base)

Правила имеют вид: *«ЕСЛИ $e$ есть $A_i$ И $\dot{e}$ есть $B_j$, ТО $u$ есть $C_{ij}$»*. Для ошибки $e = r - y$ и её скорости $\dot{e}$ классическая диагонально-симметричная (кососимметричная) таблица управления выглядит так:

| $e \;\backslash\; \dot{e}$ | **NB** (быстро падает) | **NS** (падает) | **ZE** (почти не меняется) | **PS** (растёт) | **PB** (быстро растёт) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **NB** (сильно ниже цели) | **NB** | **NB** | **NB** | **NS** | **ZE** |
| **NS** (чуть ниже цели) | **NB** | **NB** | **NS** | **ZE** | **PS** |
| **ZE** (в цели) | **NB** | **NS** | **ZE** | **PS** | **PB** |
| **PS** (чуть выше цели) | **NS** | **ZE** | **PS** | **PB** | **PB** |
| **PB** (сильно выше цели) | **ZE** | **PS** | **PB** | **PB** | **PB** |

Обратите внимание на антидиагональ из **ZE**: если ошибка велика ($e = \text{PB}$), но стремительно уменьшается ($\dot{e} = \text{NB}$), регулятор заранее обнуляет воздействие, обеспечивая мощное нелинейное демпфирование без перерегулирования!

Степень активации (firing strength) правила $(i, j)$ вычисляется через оператор минимума (И по Заде):

$$w_{ij} = \min\left(\mu_{A_i}(e), \; \mu_{B_j}(\dot{e})\right)$$

#### 3. Дефаззификация методом центра тяжести (Centroid)

В непрерывной форме метод центра тяжести (Center of Gravity — CoG) вычисляет координату центра масс результирующей фигуры принадлежности $\mu_{\text{out}}(u)$:

$$u^* = \frac{\int_{u_{\min}}^{u_{\max}} u \cdot \mu_{\text{out}}(u)\, du}{\int_{u_{\min}}^{u_{\max}} \mu_{\text{out}}(u)\, du}$$

В микроконтроллерах для экономии процессорного времени широко применяют **дискретный Centroid** (или метод взвешенных центров выходных термов — Height/Sugeno-0 Centroid), где для каждого правила $k$ известен центр его выходного треугольника $c_k \in \{-1.0, -0.5, 0.0, 0.5, 1.0\}$:

$$u^* = \frac{\sum_{i=1}^{5} \sum_{j=1}^{5} w_{ij} \cdot c_{ij}}{\sum_{i=1}^{5} \sum_{j=1}^{5} w_{ij}}$$

При равномерном симметричном разбиении и одинаковой ширине выходных треугольников эта формула даёт гладкую, точную и молниеносную аппроксимацию непрерывного интегрального центроида.

### Область применения в спортивной робототехнике

- **WRO / FLL (PyBricks / SPIKE Prime / EV3):** Движение по сложной линии с резкими перекрёстками и инверсией, объезд препятствий по ультразвуковому датчику, точная стыковка к стенке — когда нелинейность датчиков освещённости и люфт пластиковых шестерён LEGO делают линейный ПИД капризным.
- **FTC / FRC:** Мягкое сглаживание ручного управления (teleop), автоматическое наведение на цель по камере (Limelight/AprilTags) при нелинейном поле зрения и задержках кадра.

### Рабочий код: Python (PyBricks / WRO / FLL) и Java (FTC/FRC)

**Реализация на Python (совместима с MicroPython / PyBricks для LEGO SPIKE Prime и EV3 — ноль внешних зависимостей!):**

```python
class FuzzyPDController:
    """
    Нечёткий 5x5 контроллер для PyBricks (WRO/FLL) и стандартного Python.
    Входы нормируются по e_max и de_max; выход масштабируется на u_max.
    """
    # Индексы термов: 0=NB, 1=NS, 2=ZE, 3=PS, 4=PB
    CENTERS = (-1.0, -0.5, 0.0, 0.5, 1.0)

    # Матрица правил 5x5: RULE_TABLE[e_idx][de_idx] -> u_idx
    RULE_TABLE = (
        (0, 0, 0, 1, 2),  # e = NB
        (0, 0, 1, 2, 3),  # e = NS
        (0, 1, 2, 3, 4),  # e = ZE
        (1, 2, 3, 4, 4),  # e = PS
        (2, 3, 4, 4, 4),  # e = PB
    )

    def __init__(self, e_max: float, de_max: float, u_max: float):
        self.e_max = e_max
        self.de_max = de_max
        self.u_max = u_max
        self.prev_e = 0.0

    @staticmethod
    def _tri(x: float, a: float, b: float, c: float) -> float:
        if x <= a or x >= c:
            return 0.0
        if x < b:
            return (x - a) / (b - a)
        return (c - x) / (c - b)

    def _fuzzify(self, x: float):
        # Насыщение на границах [-1, 1] для крайних термов NB и PB
        mu_nb = 1.0 if x <= -1.0 else self._tri(x, -1.5, -1.0, -0.5)
        mu_ns = self._tri(x, -1.0, -0.5, 0.0)
        mu_ze = self._tri(x, -0.5,  0.0, 0.5)
        mu_ps = self._tri(x,  0.0,  0.5, 1.0)
        mu_pb = 1.0 if x >=  1.0 else self._tri(x,  0.5,  1.0, 1.5)
        return (mu_nb, mu_ns, mu_ze, mu_ps, mu_pb)

    def calculate(self, error: float, dt: float) -> float:
        de = (error - self.prev_e) / dt if dt > 0 else 0.0
        self.prev_e = error

        # Нормировка в [-1, 1]
        en = max(-1.0, min(1.0, error / self.e_max))
        den = max(-1.0, min(1.0, de / self.de_max))

        mu_e = self._fuzzify(en)
        mu_de = self._fuzzify(den)

        # Вывод Мамдани (min) + дефаззификация Centroid
        num = 0.0
        den_sum = 0.0
        for i in range(5):
            if mu_e[i] == 0.0:
                continue
            for j in range(5):
                if mu_de[j] == 0.0:
                    continue
                w = mu_e[i] if mu_e[i] < mu_de[j] else mu_de[j]
                u_idx = self.RULE_TABLE[i][j]
                num += w * self.CENTERS[u_idx]
                den_sum += w

        u_norm = (num / den_sum) if den_sum > 1e-9 else 0.0
        return u_norm * self.u_max

# Пример использования для следования по линии на LEGO SPIKE Prime (PyBricks):
# fuzzy = FuzzyPDController(e_max=35.0, de_max=250.0, u_max=180.0)
# turn_rate = fuzzy.calculate(target_reflection - sensor.reflection(), dt=0.01)
# drive_base.drive(speed=250, turn_rate=turn_rate)
```

**Реализация на Java (FTC / FRC):**

```java
public class FuzzyPDController {
    private static final double[] CENTERS = {-1.0, -0.5, 0.0, 0.5, 1.0};
    private static final int[][] RULES = {
        {0, 0, 0, 1, 2},
        {0, 0, 1, 2, 3},
        {0, 1, 2, 3, 4},
        {1, 2, 3, 4, 4},
        {2, 3, 4, 4, 4}
    };

    private final double eMax, deMax, uMax;
    private double prevError = 0.0;

    public FuzzyPDController(double eMax, double deMax, double uMax) {
        this.eMax = eMax;
        this.deMax = deMax;
        this.uMax = uMax;
    }

    private static double tri(double x, double a, double b, double c) {
        if (x <= a || x >= c) return 0.0;
        return (x < b) ? (x - a) / (b - a) : (c - x) / (c - b);
    }

    private static double[] fuzzify(double x) {
        return new double[] {
            (x <= -1.0) ? 1.0 : tri(x, -1.5, -1.0, -0.5),
            tri(x, -1.0, -0.5, 0.0),
            tri(x, -0.5,  0.0, 0.5),
            tri(x,  0.0,  0.5, 1.0),
            (x >=  1.0) ? 1.0 : tri(x,  0.5,  1.0, 1.5)
        };
    }

    public double calculate(double error, double dt) {
        double de = (dt > 1e-6) ? (error - prevError) / dt : 0.0;
        prevError = error;

        double en  = Math.max(-1.0, Math.min(1.0, error / eMax));
        double den = Math.max(-1.0, Math.min(1.0, de / deMax));

        double[] muE  = fuzzify(en);
        double[] muDe = fuzzify(den);

        double num = 0.0, denom = 0.0;
        for (int i = 0; i < 5; i++) {
            if (muE[i] == 0.0) continue;
            for (int j = 0; j < 5; j++) {
                if (muDe[j] == 0.0) continue;
                double w = Math.min(muE[i], muDe[j]);
                num += w * CENTERS[RULES[i][j]];
                denom += w;
            }
        }
        double uNorm = (denom > 1e-9) ? (num / denom) : 0.0;
        return uNorm * uMax;
    }
}
```

---

## 27.6. Сводная инженерная таблица выбора контроллера

Выбор регулятора — это всегда компромисс между качеством математической модели, вычислительным бюджетом бортового компьютера, временем на настройку на соревнованиях и физическими ограничениями привода. Ниже приведена сводная матрица, охватывающая весь спектр контроллеров — от классического ПИД до оптимального управления (LQR/MPC).

| Контроллер | Требование к модели объекта | Робастность к возмущениям | Вычислительная сложность (на цикл) | Сложность настройки | Типичные платформы | Главный риск / ограничение | Когда выбирать в первую очередь |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **PID** | Не требуется | Средняя (запаздывание по $I$) | Минимальная ($O(1)$, ~5 ФЛОП) | Низкая | WRO, FLL, VEX, FTC, FRC | Насыщение интегратора, усиление шума в $D$, плох на нелинейностях | Базовая отправная точка для 80% простых осей |
| **FF + PID** | Хорошая (нужны $k_S, k_G, k_V, k_A$) | Средне-высокая | Минимальная ($O(1)$) | Средняя (требуется SysId) | VEX, FTC, FRC | Деградация при смене массы груза или просадке батареи | Лифты, руки, шутеры и шасси с известной физикой |
| **Lead-Lag** | Частотная характеристика (Боде) | Средняя | Очень низкая (IIR 1–2 порядка) | Средняя (нужен анализ фазы) | VEX (PROS), FTC, FRC | Слабо работает при сильной смене параметров объекта | Упругие механизмы, шумные энкодеры, нехватка запаса по фазе |
| **SMC** | Грубая (нужны $b$ и оценка $D_{\max}$) | **Очень высокая** (инвариантность) | Низкая ($O(1)$) | Средняя ($\lambda, K, \Phi$) | VEX, FTC, FRC | **Дребезг (chattering)** при малом $\Phi$, нагрев моторов | Сильное сухое трение, жёсткие удары, силовое удержание |
| **ADRC / DOB** | Минимальная (только оценка $b_0$) | **Очень высокая** (мгновенная компенсация) | Низкая (3–5 состояний LESO) | **Очень низкая** ($b_0, \omega_c, \omega_o$) | VEX, FTC, FRC | Усиление шума датчика при завышенной полосе $\omega_o$ | Лучший универсальный «апгрейд» вместо FF+PID без SysId |
| **MRAC** | Структура модели (порядок, знак $b$) | Высокая к медленному дрейфу параметров | Низкая ($O(n)$) | Средне-высокая ($\gamma, \sigma$) | FTC, FRC, ROS | Дрейф параметров при шуме, неустойчивость при слишком большом $\gamma$ | Просадка батареи, износ колёс, меняющаяся масса груза |
| **Fuzzy Logic** | **Не требуется** (экспертные правила) | Высокая к нелинейностям датчиков | Низкая–средняя (25 правил) | Средняя (подбор шкал и правил) | WRO, FLL (PyBricks), FTC | Нет простого аналитического доказательства устойчивости | Линия с бликами, датчики расстояния, интуитивные эвристики |
| **LQR** | Точная линейная модель $(A, B)$ | Высокая (гарант. запас фазы $\ge 60^\circ$) | Низкая в онлайне ($u = -Kx$) | Средняя (подбор матриц $Q, R$) | FTC, FRC, ROS | Требует точной модели и полного вектора состояния (или Калмана) | Связанные MIMO-системы (перевёрнутый маятник, 2-звенная рука) |
| **MPC** | Точная модель + явные ограничения | Высокая (пересчёт на горизонте) | **Высокая** (QP-солвер на каждом шаге) | Высокая | FRC (сопроцессор), ROS | Задержки вычислений, сложность отладки на соревнованиях | Сложные траектории с жёсткими ограничениями по току, углу и препятствиям |

---

## 27.7. Практические задачи

### Задача 1. Синтез дискретного Lead-компенсатора для турели FRC
Разомкнутая передаточная функция турели имеет запас по фазе всего $18^\circ$ на желаемой частоте среза $\omega_c = 15\text{ рад/с}$, что вызывает сильные колебания. Требуется увеличить запас по фазе на $\phi_m = 45^\circ$ строго на частоте $\omega_m = 15\text{ рад/с}$ при $K = 1.0$.
1. Рассчитайте параметр $\alpha$ и постоянные времени $\tau_1, \tau_2$.
2. Найдите коэффициенты разностного уравнения $a_1, b_0, b_1$ по методу Тастина для цикла WPILib $T_s = 0.02\text{ с}$.
3. Оцените, во сколько раз усилится высокочастотный шум энкодера (при $\omega \to \infty$) по сравнению с низкочастотным усилением.

### Задача 2. Расчёт параметров SMC и проверка условия Ляпунова
Телескопический лифт FTC описывается уравнением $\ddot{x} = -9.81 + 5.0 u + d(t)$, где $u \in [-12, 12]\text{ В}$. Известно, что при захвате максимального груза и с учётом трения в направляющих суммарная ошибка модели не превышает $|d(t)| \le 7.5\text{ м/с}^2$.
1. Выберите наклон поверхности скольжения $\lambda$ так, чтобы при скольжении ошибка уменьшалась в $e$ раз за $0.2\text{ с}$.
2. Выберите коэффициент переключения $K$, чтобы гарантировать достижение поверхности скольжения из состояния $|s(0)| = 2.0\text{ м/с}$ не дольше чем за $0.5\text{ с}$.
3. Какую максимальную толщину пограничного слоя $\Phi$ можно задать, чтобы установившаяся ошибка позиции не превышала $1.5\text{ см}$?

### Задача 3. Настройка 3-порядкового LESO для маховика шутера
Маховик шутера FRC раскручивается с ускорением $b_0 = 25\text{ рад/(с}^2\cdot\text{В)}$ при подаче напряжения. Цикл управления работает на частоте $50\text{ Гц}$ ($T_s = 0.02\text{ с}$). Необходимо, чтобы скорость маховика восстанавливалась после выстрела за время переходного процесса $t_s \approx 0.4\text{ с}$.
1. Определите требуемую полосу контроллера $\omega_c$ и полосу наблюдателя $\omega_o$ (проверьте условие дискретной устойчивости $\omega_o T_s \le 0.4$).
2. Вычислите численные значения коэффициентов $k_p, k_d, \beta_1, \beta_2, \beta_3$.
3. Объясните физически, что произойдёт с оценкой возмущения $z_3$ в момент, когда мяч зажмётся между маховиком и стенкой, и почему подача ненасыщенного $u$ в LESO приведёт к перерегулированию.

### Задача 4. Анализ сходимости и дрейфа в MRAC
Привод колёсной базы описывается моделью $\dot{v} = -2 v + 4 u$, а эталонная модель выбрана как $\dot{v}_m = -6 v_m + 6 r$.
1. Найдите идеальные значения параметров контроллера $\theta_r^*$ и $\theta_y^*$.
2. Во время матча напряжение батареи упало с 12 В до 9.6 В (фактическое $b$ уменьшилось на 20%). Какие новые установившиеся значения $\theta_r^*$ и $\theta_y^*$ найдёт MRAC?
3. Объясните, почему при постоянном задании $r(t) = 0$ и наличии белого шума на энкодере чистый закон $\dot{\theta} = -\gamma e \phi$ без $\sigma$-модификации опасен.

### Задача 5. Проектирование нечёткого контроллера для робота WRO
Робот WRO движется вдоль чёрной линии с помощью одного датчика отражённого света (диапазон 0–100%, граница линии — 50%). В ходе тестов выяснилось, что на прямых участках робот слегка виляет, а на крутых поворотах $90^\circ$ теряет линию.
1. Предложите значения масштабных коэффициентов `e_max`, `de_max`, `u_max` для класса `FuzzyPDController`.
2. Модифицируйте 5×5 матрицу правил так, чтобы сделать реакцию более мягкой вблизи нуля (`ZE`) и более агрессивной при больших ошибках (`NB`/`PB`), не нарушая симметрию.
3. Вычислите вручную выход $u^*$ методом Centroid для состояния $e_{\text{norm}} = 0.25$, $\dot{e}_{\text{norm}} = -0.25$.
