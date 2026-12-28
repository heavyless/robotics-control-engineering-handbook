# Глава 14. Одометрия и локализация на поле

Чтобы робот мог автономно перемещаться по сложной траектории, объезжать препятствия и точно прицеливаться в мишень с любой точки поля, система управления должна в каждый момент времени знать текущую **позу (pose)** робота $\hat{\mathbf{p}}_k = [\hat{x}_k, \hat{y}_k, \hat{\theta}_k]^T \in SE(2)$.

Процесс оценки положения по внутренним датчикам (энкодеры колёс, IMU) называется **одометрией (odometry / dead reckoning)**. Одометрия обладает высокой частотой обновления ($50\text{–}250\text{ Гц}$) и малым шумом на коротких интервалах, но неизбежно накапливает ошибку из-за проскальзывания, неровностей поля и столкновений. Слияние одометрии с внешними абсолютными измерениями (камеры и маркеры **AprilTags**) позволяет получить **локализацию (localization)** — глобально точную, недрейфующую оценку позы.

В этой главе мы разберём математику всех видов спортивной одометрии (дифференциальной, 2-wheel и 3-wheel dead-wheel в FTC, Swerve в FRC), объясним фундаментальную разницу между Эйлеровым интегрированием и экспонентой позы (`Pose Exponential / Twist2d`), а также построим конвейер слияния с AprilTags (Limelight / PhotonVision) на основе расширенного фильтра Калмана (EKF) с динамическими стандартными отклонениями.

---

## 14.1. Интегрирование позы: Эйлер против Pose Exponential (`Twist2d`)

Пусть за малый шаг времени $\Delta t$ прямая кинематика шасси дала приращения перемещения в локальной системе робота:

$$\Delta \mathbf{u} = \begin{bmatrix} \Delta x_R \\ \Delta y_R \\ \Delta \theta \end{bmatrix}$$

Задача одометрии — обновить глобальную позу $(x_k, y_k, \theta_k) \to (x_{k+1}, y_{k+1}, \theta_{k+1})$.

### Наивный метод Эйлера (и почему он ошибается)

Если просто повернуть вектор $(\Delta x_R, \Delta y_R)$ на угол $\theta_k$ (или средний угол $\theta_k + \frac{\Delta \theta}{2}$):

$$x_{k+1} = x_k + \Delta x_R \cos\theta_k - \Delta y_R \sin\theta_k$$
$$y_{k+1} = y_k + \Delta x_R \sin\theta_k + \Delta y_R \cos\theta_k$$
$$\theta_{k+1} = \theta_k + \Delta \theta$$

При движении по кривой (когда $\Delta \theta \ne 0$) робот перемещается **не по прямой хорде**, а по дуге окружности. Метод Эйлера первого порядка систематически «срезает» или «расширяет» повороты. При прохождении замкнутого квадрата со скруглёнными углами ошибка метода Эйлера легко достигает $5\text{–}15\text{ см}$ даже при идеальных энкодерах.

### Точное интегрирование по дуге: экспоненциальное отображение $SE(2)$ (Pose Exponential)

Предположим, что на интервале $\Delta t$ локальные линейная и угловая скорости постоянны (движение по дуге постоянной кривизны — **твист** $\boldsymbol{\xi} = [\Delta x_R, \Delta y_R, \Delta \theta]^T \in \mathfrak{se}(2)$). Тогда точное смещение в системе координат, совпадающей с позой в начале шага, вычисляется через **экспоненту позы**:

$$\begin{bmatrix} \Delta x_{\text{arc}} \\ \Delta y_{\text{arc}} \end{bmatrix} = \begin{bmatrix} \frac{\sin\Delta\theta}{\Delta\theta} & -\frac{1 - \cos\Delta\theta}{\Delta\theta} \\ \frac{1 - \cos\Delta\theta}{\Delta\theta} & \frac{\sin\Delta\theta}{\Delta\theta} \end{bmatrix} \begin{bmatrix} \Delta x_R \\ \Delta y_R \end{bmatrix}$$

При малых $|\Delta \theta| < 10^{-6}$ во избежание деления на ноль используют разложение в ряд Тейлора:

$$s = \frac{\sin\Delta\theta}{\Delta\theta} \approx 1 - \frac{\Delta\theta^2}{6}, \qquad c = \frac{1 - \cos\Delta\theta}{\Delta\theta} \approx \frac{\Delta\theta}{2}$$

После чего глобальная поза обновляется точным поворотом на $\theta_k$:

$$\begin{bmatrix} x_{k+1} \\ y_{k+1} \end{bmatrix} = \begin{bmatrix} x_k \\ y_k \end{bmatrix} + \begin{bmatrix} \cos\theta_k & -\sin\theta_k \\ \sin\theta_k & \cos\theta_k \end{bmatrix} \begin{bmatrix} \Delta x_{\text{arc}} \\ \Delta y_{\text{arc}} \end{bmatrix}, \qquad \theta_{k+1} = \theta_k + \Delta\theta$$

| Метод интегрирования | Точность на дуге | Сложность расчёта | Применение |
| :--- | :--- | :--- | :--- |
| **Euler (1-го порядка)** | Низкая (ошибка $O(\Delta\theta)$) | Минимальная | Не рекомендуется |
| **Midpoint / RK2 ($\theta + \Delta\theta/2$)** | Хорошая (ошибка $O(\Delta\theta^3)$) | Низкая | Простые роботы WRO |
| **Pose Exponential (`Twist2d`)** | **Точная** для постоянной кривизны | Низкая (2 триг. функции) | **Стандарт WPILib, Road Runner, Pedro Pathing** |

---

## 14.2. Дифференциальная одометрия (WRO и FRC Tank)

Для дифференциального привода за шаг $\Delta t$ измеряются приращения пути левого и правого колёс $\Delta s_L, \Delta s_R$:

$$\Delta x_R = \frac{\Delta s_L + \Delta s_R}{2}, \qquad \Delta y_R = 0$$

Для $\Delta \theta$ возможны два источника:
1. **Только энкодеры:** $\Delta \theta = \frac{\Delta s_R - \Delta s_L}{L_{\text{eff}}}$.
2. **Слияние с гироскопом (предпочтительно в FRC и WRO Spike Prime):** $\Delta \theta = \theta_{\text{gyro},k} - \theta_{\text{gyro},k-1}$.

Использование гироскопа полностью устраняет ошибки от неточно измеренной ширины колеи и проскальзывания колёс при повороте, так как $\Delta\theta$ берётся напрямую от IMU.

### Реализация дифференциальной одометрии с Pose Exponential (Python, PyBricks)

```python
import umath


class DifferentialOdometry:
    """Одометрия дифференциального робота с точным интегрированием по дуге (Twist2d)."""

    def __init__(self, wheel_diameter_mm: float, x0=0.0, y0=0.0, theta0_rad=0.0):
        self.mm_per_deg = (umath.pi * wheel_diameter_mm) / 360.0
        self.x = x0
        self.y = y0
        self.theta = theta0_rad
        self._prev_left_deg = 0.0
        self._prev_right_deg = 0.0
        self._prev_gyro_rad = theta0_rad

    def reset(self, left_deg: float, right_deg: float, gyro_rad: float, x=0.0, y=0.0, theta=0.0):
        self.x, self.y, self.theta = x, y, theta
        self._prev_left_deg = left_deg
        self._prev_right_deg = right_deg
        self._prev_gyro_rad = gyro_rad

    def update(self, left_deg: float, right_deg: float, gyro_rad: float) -> tuple[float, float, float]:
        ds_left = (left_deg - self._prev_left_deg) * self.mm_per_deg
        ds_right = (right_deg - self._prev_right_deg) * self.mm_per_deg
        d_theta = gyro_rad - self._prev_gyro_rad

        self._prev_left_deg = left_deg
        self._prev_right_deg = right_deg
        self._prev_gyro_rad = gyro_rad

        dx_local = 0.5 * (ds_left + ds_right)

        # Pose Exponential (dy_local = 0 для дифференциального привода)
        if abs(d_theta) < 1e-6:
            s = 1.0 - (d_theta * d_theta) / 6.0
            c = 0.5 * d_theta
        else:
            s = umath.sin(d_theta) / d_theta
            c = (1.0 - umath.cos(d_theta)) / d_theta

        dx_arc = s * dx_local
        dy_arc = c * dx_local

        cos_t = umath.cos(self.theta)
        sin_t = umath.sin(self.theta)
        self.x += dx_arc * cos_t - dy_arc * sin_t
        self.y += dx_arc * sin_t + dy_arc * cos_t
        self.theta += d_theta

        return self.x, self.y, self.theta
```

---

## 14.3. Dead-Wheel одометрия (2-Wheel и 3-Wheel, стандарт FTC)

На Mecanum-шасси в FTC колёса постоянно проскальзывают — использовать энкодеры приводных моторов для точного автономного периода невозможно (ошибка за 30 секунд достигает $30\text{–}60\text{ см}$). Отраслевой стандарт FTC — **пассивные измерительные колёса (Dead Wheels / Odometry Pods)**: подпружиненные тонкие омни-колёса с оптическими или магнитными энкодерами высокого разрешения (например, REV Through Bore — $8192\text{ CPR}$, goBILDA Pinpoint / OTOS). Так как на них нет крутящего момента, они не буксуют.

### 3-Wheel Dead-Wheel одометрия

Устанавливаются три измерительных колеса:
- **Левое продольное ($L$):** параллельно оси $X_R$, смещено на $+y_L$ влево от центра.
- **Правое продольное ($R$):** параллельно оси $X_R$, смещено на $-y_R$ вправо (ширина колеи одометров $W = y_L + y_R$).
- **Поперечное ($S$, Strafe / Perpendicular):** параллельно оси $Y_R$, смещено на $x_S$ вдоль оси $X_R$ (обычно $x_S < 0$, если колесо стоит сзади центра вращения).

```mermaid
graph TD
    subgraph Chassis["Вид сверху на шасси FTC (3-Wheel Odometry)"]
        direction LR
        L["Левый под (L)<br/>y = +W/2, ось X"]
        C["Центр робота<br/>(0, 0)"]
        R["Правый под (R)<br/>y = -W/2, ось X"]
        S["Поперечный под (S)<br/>x = x_S, ось Y"]
        L --- C --- R
        C --- S
    end
```

Пусть за шаг $\Delta t$ поды накрутили расстояния $\Delta L, \Delta R, \Delta S$.

1. **Угол поворота** вычисляется из разности параллельных подов:
   $$\Delta \theta = \frac{\Delta R - \Delta L}{W}$$

2. **Продольное локальное перемещение** (при симметричных $y_L = y_R = W/2$):
   $$\Delta x_R = \frac{\Delta L + \Delta R}{2}$$
   *(Если центр отслеживания смещён и $y_L \ne y_R$, то $\Delta x_R = \frac{y_R \Delta L + y_L \Delta R}{y_L + y_R}$.)*

3. **Поперечное локальное перемещение** требует **вычитания паразитного поворота**! При вращении робота на угол $\Delta \theta$ поперечный под, стоящий на плече $x_S$, проходит дугу длиной $x_S \cdot \Delta \theta$, даже если центр робота стоит на месте:
   $$\Delta y_R = \Delta S - x_S \cdot \Delta \theta$$

4. Далее вектор $[\Delta x_R, \Delta y_R, \Delta \theta]^T$ передаётся в формулу **Pose Exponential** (раздел 14.1).

### 2-Wheel Dead-Wheel + IMU одометрия

Чтобы сэкономить один энкодерный порт и место под шасси, используют **2-wheel одометрию**:
- Один продольный под ($P$, смещён по $Y$ на $y_P$).
- Один поперечный под ($S$, смещён по $X$ на $x_S$).
- Угол $\Delta \theta$ берётся от **IMU** (BNO055 / BHI260AP в Control Hub).

Локальные перемещения с компенсацией смещений обоих подов:

$$\Delta x_R = \Delta P + y_P \cdot \Delta \theta, \qquad \Delta y_R = \Delta S - x_S \cdot \Delta \theta$$

*(Знак $+y_P \Delta\theta$ соответствует $y_P > 0$ слева от центра: при повороте CCW на $+\Delta\theta$ левая сторона едет назад, т.е. $\Delta P = \Delta x_R - y_P \Delta\theta$.)*

> **Внимание (задержка I2C IMU):** В FTC чтение IMU по шине I2C занимает $5\text{–}7\text{ мс}$, тогда как bulk-read энкодеров — $< 1\text{ мс}$. В 2-wheel одометрии необходимо использовать быстрый SPI/UART IMU (или сопроцессор типа goBILDA Pinpoint Computer, опрашивающий энкодеры и встроенный IMU на частоте $1500\text{ Гц}$), иначе на быстрых поворотах возникнет рассинхронизация $\Delta\theta$ и $\Delta P, \Delta S$.

### Методика точной калибровки `trackWidth` ($W$) и `forwardOffset` ($x_S$) в FTC

1. **Калибровка масштаба (Ticks-to-Meters / Wheel Radius):**
   Прокатите робот строго по прямой вдоль рулетки на расстояние $D = 2.0\text{ м}$ (минимум 3 замера). Уточните коэффициент:
   $$k_{\text{new}} = k_{\text{old}} \cdot \frac{D_{\text{true}}}{D_{\text{measured}}}$$
2. **Калибровка ширины колеи $W$ (Track Width Tuner):**
   Поверните робот на месте на $N = 10$ полных оборотов ($20\pi\text{ рад}$) по контрольному ориентиру (или точному внешнему гироскопу). Измерьте накопленные $\Delta L_{\text{total}}, \Delta R_{\text{total}}$:
   $$W = \frac{\Delta R_{\text{total}} - \Delta L_{\text{total}}}{\Delta \theta_{\text{true}}}$$
3. **Калибровка продольного смещения $x_S$ (Forward Offset / Strafe Offset Tuner):**
   Во время того же теста вращения на месте на $N = 10$ оборотов запишите показание поперечного пода $\Delta S_{\text{total}}$:
   $$x_S = \frac{\Delta S_{\text{total}}}{\Delta \theta_{\text{true}}}$$
   Если $x_S$ откалиброван верно, то при вращении робота на месте на $3600^\circ$ оценка $(x, y)$ останется в пределах $\pm 1\text{ см}$ от $(0, 0)$.

### Реализация 3-Wheel одометрии (Java, FTC SDK)

```java
package org.firstinspires.ftc.teamcode.localization;

public class ThreeWheelOdometry {
    private final double trackWidthM;    // W = y_L + y_R
    private final double forwardOffsetM; // x_S (отрицательное, если под сзади центра)
    private final double metersPerTick;

    private double x = 0.0, y = 0.0, theta = 0.0;
    private int prevL = 0, prevR = 0, prevS = 0;

    public ThreeWheelOdometry(double trackWidthM, double forwardOffsetM,
                              double wheelRadiusM, double ticksPerRev) {
        this.trackWidthM = trackWidthM;
        this.forwardOffsetM = forwardOffsetM;
        this.metersPerTick = (2.0 * Math.PI * wheelRadiusM) / ticksPerRev;
    }

    public void update(int ticksL, int ticksR, int ticksS) {
        double dL = (ticksL - prevL) * metersPerTick;
        double dR = (ticksR - prevR) * metersPerTick;
        double dS = (ticksS - prevS) * metersPerTick;

        prevL = ticksL;
        prevR = ticksR;
        prevS = ticksS;

        double dTheta = (dR - dL) / trackWidthM;
        double dxLocal = 0.5 * (dL + dR);
        double dyLocal = dS - forwardOffsetM * dTheta;

        // Pose Exponential
        double s, c;
        if (Math.abs(dTheta) < 1e-6) {
            s = 1.0 - (dTheta * dTheta) / 6.0;
            c = 0.5 * dTheta;
        } else {
            s = Math.sin(dTheta) / dTheta;
            c = (1.0 - Math.cos(dTheta)) / dTheta;
        }

        double dxArc = s * dxLocal - c * dyLocal;
        double dyArc = c * dxLocal + s * dyLocal;

        double cosT = Math.cos(theta);
        double sinT = Math.sin(theta);

        x += dxArc * cosT - dyArc * sinT;
        y += dxArc * sinT + dyArc * cosT;
        theta = normalizeAngle(theta + dTheta);
    }

    private static double normalizeAngle(double rad) {
        return Math.atan2(Math.sin(rad), Math.cos(rad));
    }
}
```

---

## 14.4. Swerve-одометрия в FRC

В Swerve-шасси каждый из четырёх модулей выдаёт пройденный путь колеса $d_i$ (из встроенного энкодера приводного мотора) и текущий угол поворота вилки $\alpha_i$ (из CANCoder).

На каждом шаге одометрии вычисляются приращения положения каждого модуля:

$$\Delta d_i = d_{i,k} - d_{i,k-1}$$

Через псевдообратную матрицу прямой кинематики $J^+$ (из Главы 13) приращения модулей переводятся в локальный твист:

$$\begin{bmatrix} \Delta x_R \\ \Delta y_R \\ \Delta \theta_{\text{kin}} \end{bmatrix} = J^+ \begin{bmatrix} \Delta d_1 \cos\alpha_1 \\ \Delta d_1 \sin\alpha_1 \\ \vdots \\ \Delta d_4 \cos\alpha_4 \\ \Delta d_4 \sin\alpha_4 \end{bmatrix}$$

Как и в дифференциальном приводе, $\Delta\theta_{\text{kin}}$ заменяют на точное приращение гироскопа $\Delta\theta_{\text{gyro}}$ (Pigeon 2 / NavX), после чего применяют `Pose2d.exp(twist)`.

### Высокочастотный поток одометрии (250 Hz Odometry Thread)

Основной цикл управления FRC (roboRIO) работает на $50\text{ Гц}$ ($\Delta t = 20\text{ мс}$). При быстром развороте Swerve со скоростью $5\text{ м/с}$ и $6\text{ рад/с}$ за $20\text{ мс}$ углы колёс $\alpha_i$ успевают заметно повернуться, что вносит ошибку аппроксимации хордой.

В современных стеках FRC (CTRE Phoenix 6 CANivore / AdvantageKit) опрос CAN-сигналов энкодеров и Pigeon 2 выносят в отдельный поток с частотой **$250\text{ Гц}$** ($\Delta t = 4\text{ мс}$). На каждом цикле $50\text{ Гц}$ алгоритм `SwerveDrivePoseEstimator` прогоняет все $5$ накопленных за $20\text{ мс}$ отсчётов одометрии с точными временными метками FPGA. Это снижает дрейф Swerve-одометрии в $3\text{–}5$ раз.

---

## 14.5. Коррекция по AprilTags (Limelight, PhotonVision) и слияние датчиков

Даже идеальная Swerve- или Dead-Wheel-одометрия накапливает ошибку при столкновениях с другими роботами, переезде через рельеф поля (например, кабель-каналы или рампы) и микропроскальзываниях. В FRC и FTC на поле расставлены фидуциальные маркеры **AprilTags** (семейство `36h11`) с точно известными 3D-координатами в глобальной системе поля.

### Конвейер визуальной локализации (PnP → Robot Pose)

1. Камера (Limelight 3/4, Orange Pi + PhotonVision) детектирует 4 угла маркера в пикселях и решает задачу **Perspective-n-Point (PnP)**, получая 3D-трансформацию от камеры к тегу $T_{\text{cam} \to \text{tag}} \in SE(3)$.
2. Зная глобальную позу тега на карте поля $T_{\text{field} \to \text{tag}}$ и статическое крепление камеры на роботе $T_{\text{robot} \to \text{cam}}$ (из CAD), вычисляется глобальная поза робота:

$$T_{\text{field} \to \text{robot}} = T_{\text{field} \to \text{tag}} \cdot \left(T_{\text{cam} \to \text{tag}}\right)^{-1} \cdot \left(T_{\text{robot} \to \text{cam}}\right)^{-1}$$

3. Из 3D-трансформации извлекается проекция на плоскость поля `Pose2d` и **метка времени (timestamp)** момента захвата кадра:

$$t_{\text{capture}} = t_{\text{now}} - \text{latency}_{\text{capture}} - \text{latency}_{\text{pipeline}}$$

### Слияние в фильтре Калмана с компенсацией задержки (`SwerveDrivePoseEstimator`)

Камера имеет задержку обработки $20\text{–}60\text{ мс}$. Нельзя просто смешать «старую» позу от камеры с «текущей» позой одометрии — робот за $40\text{ мс}$ на скорости $4\text{ м/с}$ проедет $16\text{ см}$!

```mermaid
sequenceDiagram
    participant Odom as Одометрия (250 Гц)
    participant Buf as Кольцевой буфер поз (1.5 с)
    participant Cam as Камера (AprilTags, задержка 40 мс)
    participant EKF as PoseEstimator (EKF)

    Odom->>Buf: Сохранить позу p(t_k) и твист
    Cam->>EKF: Измерение z_vision с меткой t_capture
    EKF->>Buf: Интерполировать прошлую позу p(t_capture)
    EKF->>EKF: Вычислить невязку (z_vision - p(t_capture)) и матрицу усиления K
    EKF->>EKF: Обновить позу в момент t_capture
    Buf->>EKF: Перепроиграть (replay) все твисты одометрии от t_capture до t_now
```

### Динамические стандартные отклонения (Dynamic Standard Deviations)

Ключевой параметр EKF в WPILib — вектор стандартных отклонений измерения зрения $\boldsymbol{\sigma}_{\text{vision}} = [\sigma_x, \sigma_y, \sigma_\theta]^T$. Ошибка решения PnP растёт **квадратично** от расстояния $d$ до тега и резко падает при одновременном наблюдении нескольких тегов (**Multi-Tag PnP**).

Если задать постоянные малые $\sigma$, шумный дальний тег (с $4\text{–}5\text{ м}$) заставит оценку позы «прыгать», срывая автонаведение. Если задать слишком большие $\sigma$, робот будет медленно сходиться после столкновения.

**Промышленная эвристика динамических $\sigma$ (FRC):**

1. **Фильтрация выбросов (Rejection Gates):**
   - Отбрасывать кадр, если поза вышла за пределы поля или высота $|z_{\text{robot}}| > 0.25\text{ м}$.
   - Для одиночного тега (Single-Tag): отбрасывать, если `ambiguity > 0.2` (неоднозначность позы PnP) или расстояние $d > 4.0\text{ м}$.
   - Отбрасывать, если угловая скорость робота $|\omega| > 2\pi\text{ рад/с}$ (смазывание кадра — motion blur).
2. **Расчёт доверия ($\sigma_{xy}, \sigma_\theta$):**
   Пусть $n$ — количество видимых тегов, $\bar{d}$ — среднее расстояние до них (в метрах):
   $$\sigma_{xy} = k_{xy} \cdot \frac{\bar{d}^2}{n}, \qquad \sigma_\theta = \begin{cases} k_\theta \cdot \frac{\bar{d}^2}{n}, & \text{если } n \ge 2 \text{ (Multi-Tag)} \\ \infty \text{ (например, } 999999\text{)}, & \text{если } n = 1 \text{ или MegaTag2} \end{cases}$$
   Типичные стартовые коэффициенты: $k_{xy} \approx 0.02\text{–}0.05$, $k_\theta \approx 0.06\text{–}0.10$. В режиме **Limelight MegaTag2** угол робота от гироскопа передаётся *внутрь* камеры для однозначного решения PnP, поэтому $\sigma_\theta$ всегда ставят в $\infty$ (доверяя гироскопу, который точнее камеры на порядок).

### Реализация слияния Swerve + PhotonVision с динамическими $\sigma$ (Java, WPILib)

```java
package frc.robot.subsystems.vision;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import java.util.List;

public class VisionFusionHelper {
    private static final double FIELD_LENGTH_M = 16.54;
    private static final double FIELD_WIDTH_M = 8.21;
    private static final double MAX_Z_ERROR_M = 0.25;
    private static final double MAX_SINGLE_TAG_AMBIGUITY = 0.20;
    private static final double MAX_SINGLE_TAG_DIST_M = 4.0;

    public static class VisionMeasurement {
        public final Pose3d estimatedPose3d;
        public final double timestampSeconds;
        public final int tagCount;
        public final double avgTagDistMeters;
        public final double singleTagAmbiguity;

        public VisionMeasurement(Pose3d pose, double ts, int count, double avgDist, double amb) {
            this.estimatedPose3d = pose;
            this.timestampSeconds = ts;
            this.tagCount = count;
            this.avgTagDistMeters = avgDist;
            this.singleTagAmbiguity = amb;
        }
    }

    /**
     * Валидация измерения камеры и обновление SwerveDrivePoseEstimator
     * с динамическими стандартными отклонениями.
     */
    public static boolean fuseVisionMeasurement(
            SwerveDrivePoseEstimator poseEstimator,
            VisionMeasurement meas,
            double currentOmegaRadPs) {

        if (meas.tagCount == 0) return false;

        // 1. Отсев при быстром вращении (motion blur + ошибка синхронизации)
        if (Math.abs(currentOmegaRadPs) > Math.toRadians(360.0)) return false;

        Pose2d pose2d = meas.estimatedPose3d.toPose2d();

        // 2. Проверка физических границ поля и высоты Z
        if (pose2d.getX() < 0.0 || pose2d.getX() > FIELD_LENGTH_M
                || pose2d.getY() < 0.0 || pose2d.getY() > FIELD_WIDTH_M
                || Math.abs(meas.estimatedPose3d.getZ()) > MAX_Z_ERROR_M) {
            return false;
        }

        // 3. Строгий фильтр для одиночного AprilTag
        if (meas.tagCount == 1) {
            if (meas.singleTagAmbiguity > MAX_SINGLE_TAG_AMBIGUITY
                    || meas.avgTagDistMeters > MAX_SINGLE_TAG_DIST_M) {
                return false;
            }
        }

        // 4. Динамические стандартные отклонения: квадратичный рост от дистанции
        double xyStdDev = 0.03 * (meas.avgTagDistMeters * meas.avgTagDistMeters) / meas.tagCount;
        double thetaStdDev = (meas.tagCount >= 2)
                ? 0.08 * (meas.avgTagDistMeters * meas.avgTagDistMeters) / meas.tagCount
                : 9999999.0; // Одиночному тегу по углу не доверяем

        Matrix<N3, N1> stdDevs = VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev);
        poseEstimator.addVisionMeasurement(pose2d, meas.timestampSeconds, stdDevs);
        return true;
    }
}
```

---

## 14.6. Разбор типичных инженерных ошибок

1. **Неверная полярность (знак) `forwardOffset` в 3-wheel одометрии.**
   *Симптом:* при вращении робота на месте на $360^\circ$ оценочная позиция $(x, y)$ описывает круг радиусом $20\text{–}40\text{ см}$ и не возвращается в ноль.
   *Причина:* поперечный под стоит сзади центра ($x_S < 0$), а в формуле задан $+|x_S|$, либо перепутан знак энкодера поперечного пода.
   *Решение:* запустить тест вращения на месте и убедиться, что $\Delta S$ и $x_S \cdot \Delta\theta$ имеют **одинаковый знак** и взаимно уничтожаются в $\Delta y_R = \Delta S - x_S \Delta\theta$.

2. **Проскальзывание или зависание подпружиненного Dead-Wheel пода.**
   *Симптом:* робот точно отрабатывает повороты, но на резких стартах «недоезжает» или теряет $2\text{–}5\text{ см}$ по одной из осей.
   *Причина:* слабая пружина прижима (под отрывается от ковра при качке робота) или грязь/волокна ковра в подшипнике омни-колеса.
   *Решение:* обеспечить достаточный преднатяг пружины, использовать силиконовые ролики с высоким сцеплением и регулярно чистить оси.

3. **Ошибка знака `robotToCamera` (особенно угла наклона Pitch).**
   *Симптом:* при приближении к AprilTag позиция робота «плывёт» вперёд/назад или высота $Z$ уходит под пол.
   *Причина:* в системе WPILib (NWU: $+X$ вперёд, $+Y$ влево, $+Z$ вверх) поворот вверх (камера смотрит вверх на высокий тег) — это **отрицательный Pitch** по правилу правой руки вокруг оси $+Y$!
   *Решение:* всегда проверять `estimatedPose3d.getZ()` на неподвижном роботе с нескольких дистанций ($1\text{ м}, 2\text{ м}, 3\text{ м}$): при верном Pitch координата $Z$ должна оставаться в пределах $0.00 \pm 0.03\text{ м}$.

4. **Использование системного времени камеры вместо синхронизированного времени контроллера.**
   *Симптом:* при быстром движении оценка позы от камеры «тянет» робота назад по траектории.
   *Причина:* часы Orange Pi и roboRIO расходятся, или задержка экспозиции не вычтена из `timestamp`.
   *Решение:* использовать протокол синхронизации времени NetworkTables 4 (встроен в PhotonVision/Limelight) и проверять, что `latency` реально учитывает время экспозиции и передачи кадра.

5. **Игнорирование переполнения угла ($\pm \pi$ wrap-around) при расчёте $\Delta\theta$.**
   *Симптом:* при пересечении курса $180^\circ$ робот мгновенно «телепортируется» на десятки метров.
   *Причина:* вычисление `dTheta = currentTheta - prevTheta` без нормализации даёт скачок на $\pm 2\pi$ за один тик.
   *Решение:* всегда оборачивать разность углов: `dTheta = Math.atan2(Math.sin(a - b), Math.cos(a - b))` (или использовать непрерывный ненормализованный угол гироскопа).

---

## 14.7. Практические задачи

1. **Сравнение Эйлера и Pose Exponential.** Робот стартует в $(0, 0, 0)$ и за один шаг $\Delta t$ проходит дугу с локальными приращениями $\Delta x_R = 0.20\text{ м}, \Delta y_R = 0, \Delta \theta = 0.20\text{ рад}$. Вычислите новую позу $(x_1, y_1, \theta_1)$ методом Эйлера первого порядка и методом Pose Exponential. Какова ошибка метода Эйлера в миллиметрах?
2. **Калибровка 3-Wheel одометрии (FTC).** При тесте вращения робота на месте на ровно 5 полных оборотов против часовой стрелки получены показания: $\Delta L = -4.982\text{ м}$, $\Delta R = +5.018\text{ м}$, $\Delta S = -3.770\text{ м}$. Вычислите ширину колеи $W$ и продольное смещение поперечного пода $x_S$ (с учётом знака). Где расположен поперечный под — спереди или сзади центра вращения?
3. **2-Wheel одометрия с нецентрированным продольным подом.** В 2-wheel конфигурации продольный под стоит справа от центра ($y_P = -0.12\text{ м}$), а поперечный — спереди ($x_S = +0.15\text{ м}$). За шаг $\Delta t$ гироскоп зафиксировал $\Delta\theta = +0.10\text{ рад}$ (CCW), а поды измерили $\Delta P = +0.05\text{ м}$ и $\Delta S = +0.04\text{ м}$. Найдите истинные локальные перемещения центра робота $\Delta x_R$ и $\Delta y_R$.
4. **Компенсация задержки камеры.** Swerve-робот движется строго вперёд по оси $+X$ со скоростью $v_x = 4.2\text{ м/с}$. Камера Limelight обнаружила AprilTag с суммарной задержкой $45\text{ мс}$. На сколько сантиметров ошибётся локализация, если применить измерение камеры к текущей позе без буфера интерполяции по времени?
5. **Динамические стандартные отклонения EKF.** Используя формулу $\sigma_{xy} = 0.03 \cdot \bar{d}^2 / n$, вычислите $\sigma_{xy}$ для двух случаев: (а) один тег на расстоянии $3.5\text{ м}$; (б) два тега на среднем расстоянии $1.8\text{ м}$. Во сколько раз вес второго измерения (обратный дисперсии $1/\sigma_{xy}^2$) выше веса первого?
