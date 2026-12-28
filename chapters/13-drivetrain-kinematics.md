# Глава 13. Кинематика и динамика мобильных шасси

Выбор и математическое описание мобильного шасси (drivetrain) определяют предел манёвренности, точности позиционирования и тактических возможностей спортивного робота. В WRO, FTC и FRC применяются четыре фундаментальных класса колёсных баз: дифференциальный привод (Differential / Tank Drive), привод на колёсах Меканума (Mecanum Drive), поворотный привод (Swerve Drive) и всенаправленные шасси на омни-колёсах (3- и 4-колёсные Omni / Kiwi / X-Drive).

Цель этой главы — построить строгий кинематический и динамический аппарат для каждого типа шасси: от систем координат и ограничений неголономности до полных матриц прямой (Forward Kinematics) и обратной кинематики (Inverse Kinematics), алгоритмов оптимизации Swerve-модулей и десатурации скоростей, а также готовых реализаций на Java (WPILib / FTC SDK), Python (PyBricks) и C++.

---

## 13.1. Системы координат, голономность и вектор скоростей шасси

В современной робототехнике (стандарт REP-103 / WPILib) используются **правосторонние** декартовы системы координат:

- **Локальная система координат робота (Robot-Relative Frame, $\{R\}$)**:
  - Ось $+X_R$ направлена строго вперёд (по курсу носа робота).
  - Ось $+Y_R$ направлена строго влево.
  - Ось $+Z_R$ направлена вертикально вверх; положительный угол поворота $\theta$ и положительная угловая скорость $\omega$ отсчитываются **против часовой стрелки (CCW)**.
- **Глобальная система координат поля (Field-Relative Frame, $\{F\}$)**:
  - Начало координат $(0, 0)$ фиксировано в углу поля (например, синий угол в FRC или центр поля в FTC).
  - Поза робота описывается вектором $\mathbf{p} = [x, y, \theta]^T \in SE(2)$.

Состояние движения шасси в локальной системе задаётся вектором **обобщённых скоростей шасси (Chassis Speeds)**:

$$\mathbf{v}_R = \begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix}$$

где $v_x$ — продольная линейная скорость ($\text{м/с}$), $v_y$ — поперечная (стрейф) линейная скорость ($\text{м/с}$), $\omega$ — угловая скорость рыскания ($\text{рад/с}$).

Переход от глобальных команд (Field-Oriented Control, FOC) к локальным скоростям робота выполняется через матрицу поворота $R(-\theta)$:

$$\begin{bmatrix} v_{x,R} \\ v_{y,R} \\ \omega_R \end{bmatrix} = \begin{bmatrix} \cos\theta & \sin\theta & 0 \\ -\sin\theta & \cos\theta & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} v_{x,F} \\ v_{y,F} \\ \omega_F \end{bmatrix}$$

> **Инженерное правило:** Поле-ориентированное управление (Field-Oriented Control) критически зависит от точности и отсутствия дрейфа гироскопа (IMU). При вращении на высокой скорости $\omega$ возникает **фазовое запаздывание (skew)** — за время цикла управления $\Delta t$ робот успевает повернуться на $\omega \Delta t$, что вызывает паразитное искривление траектории стрейфа (подробнее — в разделе 13.4).

### Голономные и неголономные шасси

Мобильное шасси называется **голономным (holonomic)**, если количество управляемых степеней свободы равно числу степеней свободы на плоскости ($3$: $v_x, v_y, \omega$), и шасси способно мгновенно задавать любой вектор $\mathbf{v}_R$ без предварительного разворота.

**Неголономное (non-holonomic)** шасси (например, дифференциальный привод) имеет дифференциальное ограничение на скорость — так называемое условие отсутствия бокового проскальзывания:

$$v_y = -\dot{x}\sin\theta + \dot{y}\cos\theta = 0$$

| Тип шасси | Голономность | Число актуаторов | Типичная лига | Тяговое усилие (Traction) | Сложность механики и ПО |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Differential (Tank)** | Неголономное ($v_y = 0$) | 2 (или 4/6 спаренных) | WRO, FRC | Максимальное (100% на колёсах с высоким сцеплением) | Низкая |
| **Mecanum Drive** | Голономное | 4 независимых | FTC, реже FRC | Среднее (~50–70% при стрейфе из-за роликов 45°) | Средняя |
| **3-Wheel Omni (Kiwi)** | Голономное | 3 независимых | WRO (Open), учебные проекты | Низкое | Средняя |
| **4-Wheel Omni (X-Drive)** | Голономное | 4 независимых | FTC, VEX, WRO | Среднее (выше Mecanum на диагоналях) | Средняя |
| **Swerve Drive** | Голономное | 8 (4 тяговых + 4 поворотных) | FRC, топовые команды FTC | Максимальное (100% в любом направлении) | Высокая |

```mermaid
flowchart LR
    A["Команда пилота / Контроллера<br/>(vx_F, vy_F, omega)"] --> B["Field-to-Robot<br/>Поворот на -theta"]
    B --> C["Обратная кинематика<br/>(Inverse Kinematics)"]
    C --> D["Десатурация и оптимизация<br/>(Desaturation / Cosine Scaling)"]
    D --> E["Регуляторы скорости/угла<br/>моторов (PID + FF)"]
    E --> F["Физическое шасси<br/>(Колёса + грунт)"]
    F --> G["Энкодеры колёс + IMU"]
    G --> H["Прямая кинематика<br/>(Forward Kinematics)"]
    H --> I["Оценка скорости шасси<br/>(vx_R, vy_R, omega)"]
```

---

## 13.2. Дифференциальный привод (Differential / Tank Drive)

Дифференциальный привод — стандарт для WRO (LEGO Spike Prime / EV3) и классических «танковых» баз FRC (6-wheel drop-center West Coast Drive). Все колёса левого борта имеют одинаковую линейную скорость $v_L$, правого борта — $v_R$. Расстояние между центрами контакта левой и правой колеи называется **шириной колеи (track width)** и обозначается $L$ (или $W$).

### Обратная и прямая кинематика

В силу неголономного ограничения $v_y = 0$ вектор скоростей шасси сводится к паре $(v, \omega)$, где $v = v_x$.

**Обратная кинематика** (от скоростей шасси к линейным скоростям бортов):

$$\begin{bmatrix} v_L \\ v_R \end{bmatrix} = \begin{bmatrix} 1 & -\frac{L}{2} \\ 1 & +\frac{L}{2} \end{bmatrix} \begin{bmatrix} v \\ \omega \end{bmatrix}$$

Или в скалярной форме:

$$v_L = v - \frac{\omega L}{2}, \qquad v_R = v + \frac{\omega L}{2}$$

**Прямая кинематика** (от измеренных скоростей бортов к скоростям шасси):

$$\begin{bmatrix} v \\ \omega \end{bmatrix} = \begin{bmatrix} \frac{1}{2} & \frac{1}{2} \\ -\frac{1}{L} & \frac{1}{L} \end{bmatrix} \begin{bmatrix} v_L \\ v_R \end{bmatrix}$$

Отсюда мгновенный радиус поворота относительно центра масс (Instantaneous Center of Curvature, ICC) и кривизна $\kappa$:

$$R_{\text{ICC}} = \frac{L}{2} \cdot \frac{v_R + v_L}{v_R - v_L}, \qquad \kappa = \frac{\omega}{v} = \frac{2(v_R - v_L)}{L(v_R + v_L)}$$

### Динамика дифференциального привода и эффективная ширина колеи

На практике у 6-колёсной базы West Coast Drive (WCD) или 4-колёсной базы с жёсткими колёсами при повороте возникает **боковое проскальзывание (scrubbing)** передних и задних колёс. Из-за сил трения скольжения фактическая угловая скорость $\omega_{\text{real}}$ оказывается меньше кинематической $\omega_{\text{kin}}$.

Для компенсации вводят **эффективную ширину колеи (Effective Track Width)** $L_{\text{eff}} > L_{\text{geom}}$, которую определяют эмпирически: вращают робот на месте на $N$ полных оборотов (например, $N = 10$), измеряют пройденный путь колёс $\Delta s_L, \Delta s_R$ и реальный угол поворота по гироскопу $\Delta \theta_{\text{gyro}}$:

$$L_{\text{eff}} = \frac{\Delta s_R - \Delta s_L}{\Delta \theta_{\text{gyro}}}$$

В WRO, где используется 2 ведущих колеса и опорный шарик (caster), $L_{\text{eff}} \approx L_{\text{geom}}$ с точностью до $1\text{–}2\%$, однако проскальзывание шин при резком старте всё равно требует ограничения ускорения.

Динамическая модель дифференциального привода в пространстве состояний (для моторов с передаточным числом $G$, радиусом колеса $r$, массой робота $m$, моментом инерции $J$):

$$\dot{v} = \frac{F_L + F_R}{m}, \qquad \dot{\omega} = \frac{L}{2J}(F_R - F_L)$$

где тяговая сила борта $F_i = \frac{G \cdot \tau_i}{r}$, а момент двигателя $\tau_i = k_t \frac{u_i - k_v \omega_{m,i}}{R_m}$. Подставляя $\omega_{m,L} = \frac{G}{r}(v - \frac{L}{2}\omega)$ и $\omega_{m,R} = \frac{G}{r}(v + \frac{L}{2}\omega)$, получаем линейную систему $\dot{\mathbf{x}} = A\mathbf{x} + B\mathbf{u}$, которая напрямую используется в LQR и моделировании WPILib (`LinearSystemId.identifyDrivetrainSystem`).

### Реализация на Python (PyBricks для WRO)

```python
from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor
from pybricks.parameters import Port, Direction
from pybricks.tools import wait
import umath


class DifferentialKinematics:
    """Кинематика дифференциального привода для WRO (PyBricks)."""

    def __init__(self, track_width_mm: float, wheel_diameter_mm: float, max_wheel_speed_mm_s: float):
        self.track_width = track_width_mm
        self.wheel_circumference = umath.pi * wheel_diameter_mm
        self.max_speed = max_wheel_speed_mm_s

    def inverse(self, v_mm_s: float, omega_rad_s: float) -> tuple[float, float]:
        """Обратная кинематика с десатурацией (сохранение кривизны поворота)."""
        v_left = v_mm_s - omega_rad_s * (self.track_width / 2.0)
        v_right = v_mm_s + omega_rad_s * (self.track_width / 2.0)

        # Десатурация: пропорциональное масштабирование при превышении max_speed
        peak = max(abs(v_left), abs(v_right))
        if peak > self.max_speed:
            scale = self.max_speed / peak
            v_left *= scale
            v_right *= scale

        # Перевод из мм/с в град/с для моторов PyBricks
        deg_s_left = (v_left / self.wheel_circumference) * 360.0
        deg_s_right = (v_right / self.wheel_circumference) * 360.0
        return deg_s_left, deg_s_right

    def forward(self, deg_s_left: float, deg_s_right: float) -> tuple[float, float]:
        """Прямая кинематика: скорости моторов (град/с) -> (v мм/с, omega рад/с)."""
        v_left = (deg_s_left / 360.0) * self.wheel_circumference
        v_right = (deg_s_right / 360.0) * self.wheel_circumference
        v = 0.5 * (v_left + v_right)
        omega = (v_right - v_left) / self.track_width
        return v, omega
```

---

## 13.3. Привод на колёсах Меканума (Mecanum Drive)

Колесо Меканума имеет по периметру свободно вращающиеся обрезиненные ролики, оси которых повёрнуты на $\pm 45^\circ$ к оси вращения колеса. Благодаря этому вектор силы, передаваемой колесом на пол, направлен под углом $45^\circ$ к продольной оси робота.

### Геометрия и правило «X-конфигурации»

Для того чтобы робот мог вращаться вокруг вертикальной оси, ролики на **верхней** (видимой сверху) поверхности колёс должны образовывать фигуру **«X»** (а линии контакта с полом внизу — фигуру «O» / ромб, если смотреть сквозь пол). Если собрать колёса в обратную конфигурацию, робот потеряет возможность поворачиваться вокруг оси $Z$ (матрица кинематики станет вырожденной!).

Пусть центр масс робота находится в $(0,0)$, расстояние от центра до передней/задней оси равно $l_x$, а до левого/правого борта — $l_y$ (полная колёсная база $2l_x$, ширина колеи $2l_y$). Обозначим колёса:
1. $FL$ (Front-Left): $(+l_x, +l_y)$
2. $FR$ (Front-Right): $(+l_x, -l_y)$
3. $BL$ (Back-Left): $(-l_x, +l_y)$
4. $BR$ (Back-Right): $(-l_x, -l_y)$

### Полные матрицы обратной и прямой кинематики Mecanum

Пусть $r$ — радиус колеса, а $\omega_{FL}, \omega_{FR}, \omega_{BL}, \omega_{BR}$ — угловые скорости вращения колёс (положительное направление — движение вперёд). Введём геометрический коэффициент $K = l_x + l_y$.

**Обратная кинематика** (в терминах линейных касательных скоростей колёс $v_i = r \omega_i$):

$$\begin{bmatrix} v_{FL} \\ v_{FR} \\ v_{BL} \\ v_{BR} \end{bmatrix} = \begin{bmatrix} 1 & -1 & -(l_x + l_y) \\ 1 & +1 & +(l_x + l_y) \\ 1 & +1 & -(l_x + l_y) \\ 1 & -1 & +(l_x + l_y) \end{bmatrix} \begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix}$$

> **Проверка знаков (система REP-103: $+X$ вперёд, $+Y$ влево, $+\omega$ CCW):**
> - Движение влево ($v_y > 0$): $v_{FL} < 0, v_{FR} > 0, v_{BL} > 0, v_{BR} < 0$. Левые колёса крутятся «друг к другу», правые — «друг от друга».
> - Поворот против часовой стрелки ($\omega > 0$): $v_{FL} < 0, v_{BL} < 0, v_{FR} > 0, v_{BR} > 0$. Правый борт едет вперёд, левый — назад.

Поскольку матрица обратной кинематики $J \in \mathbb{R}^{4 \times 3}$ переопределена (4 уравнения на 3 неизвестных), **прямая кинематика** находится через псевдообратную матрицу Мура–Пенроуза $J^+ = (J^T J)^{-1} J^T$:

$$\begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix} = \frac{1}{4} \begin{bmatrix} 1 & 1 & 1 & 1 \\ -1 & 1 & 1 & -1 \\ -\frac{1}{l_x + l_y} & \frac{1}{l_x + l_y} & -\frac{1}{l_x + l_y} & \frac{1}{l_x + l_y} \end{bmatrix} \begin{bmatrix} v_{FL} \\ v_{FR} \\ v_{BL} \\ v_{BR} \end{bmatrix}$$

### Практическая проблема Mecanum в FTC: коэффициент стрейфа и смещённый центр масс

На резиновых ковриках FTC ролики Меканума проскальзывают в поперечном направлении значительно сильнее, чем в продольном. На практике вводят эмпирический **коэффициент компенсации стрейфа** $k_{\text{strafe}} \approx 1.1\text{–}1.2$:

$$v_{y,\text{cmd}} = k_{\text{strafe}} \cdot v_y$$

Кроме того, если центр масс смещён назад (например, тяжёлый лифт), передние колёса разгружаются, и при чистом стрейфе робот начинает самопроизвольно поворачиваться. В этом случае необходимо:
1. Включать замкнутый контур удержания курса (Heading Hold PID по IMU) во время стрейфа.
2. Использовать режим `RUN_USING_ENCODER` (скоростной PIDF на моторах), чтобы компенсировать разную нагрузку на переднюю и заднюю оси.

### Реализация Mecanum (Java, FTC SDK)

```java
package org.firstinspires.ftc.teamcode.drive;

import com.qualcomm.robotcore.hardware.DcMotorEx;

public class MecanumDriveKinematics {
    private final double lx; // половина колёсной базы, м
    private final double ly; // половина ширины колеи, м
    private final double strafeMultiplier; // обычно ~1.1 для ковров FTC

    public MecanumDriveKinematics(double wheelBaseMeters, double trackWidthMeters, double strafeMultiplier) {
        this.lx = wheelBaseMeters / 2.0;
        this.ly = trackWidthMeters / 2.0;
        this.strafeMultiplier = strafeMultiplier;
    }

    /**
     * Field-Oriented управление с десатурацией мощностей [-1, 1].
     * @param vxField желаемая скорость вперёд по полю [-1..1]
     * @param vyField желаемая скорость влево по полю [-1..1]
     * @param omega   желаемая угловая скорость CCW [-1..1]
     * @param headingRad текущий угол робота по IMU (рад, CCW+)
     * @return массив мощностей [FL, FR, BL, BR]
     */
    public double[] computeFieldOrientedPowers(
            double vxField, double vyField, double omega, double headingRad) {

        double cosH = Math.cos(headingRad);
        double sinH = Math.sin(headingRad);

        // Поворот вектора скорости в систему координат робота
        double vxRobot = vxField * cosH + vyField * sinH;
        double vyRobot = (-vxField * sinH + vyField * cosH) * strafeMultiplier;

        // Для нормализованного телеопа геометрический множитель можно нормировать к 1
        double fl = vxRobot - vyRobot - omega;
        double fr = vxRobot + vyRobot + omega;
        double bl = vxRobot + vyRobot - omega;
        double br = vxRobot - vyRobot + omega;

        // Десатурация: сохраняем пропорции всех 4 колёс
        double maxAbs = Math.max(
                Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))
        );
        if (maxAbs > 1.0) {
            fl /= maxAbs;
            fr /= maxAbs;
            bl /= maxAbs;
            br /= maxAbs;
        }
        return new double[]{fl, fr, bl, br};
    }

    /**
     * Точная обратная кинематика в м/с для автономных контроллеров.
     */
    public double[] inverseVelocities(double vxMps, double vyMps, double omegaRadPs) {
        double k = lx + ly;
        return new double[]{
            vxMps - vyMps - k * omegaRadPs, // FL
            vxMps + vyMps + k * omegaRadPs, // FR
            vxMps + vyMps - k * omegaRadPs, // BL
            vxMps - vyMps + k * omegaRadPs  // BR
        };
    }
}
```

---

## 13.4. Поворотный привод (Swerve Drive)

Swerve Drive — вершина мобильной кинематики в FRC и высших дивизионах FTC. Каждый из $N$ модулей (обычно $N = 4$) имеет два независимых двигателя:
- **Drive motor** — задаёт линейную скорость колеса $v_i$.
- **Steer / Azimuth motor** — поворачивает вилку колеса на произвольный угол $\alpha_i \in (-\pi, \pi]$ (с абсолютным энкодером CANCoder / MagEncoder для запоминания нуля при включении).

### Обратная кинематика Swerve

Пусть $i$-й модуль расположен в локальной системе робота в точке $\mathbf{r}_i = [x_i, y_i]^T$. Согласно формуле Эйлера для кинематики твёрдого тела, вектор линейной скорости точки крепления модуля равен:

$$\mathbf{v}_i = \mathbf{v}_{\text{lin}} + \boldsymbol{\omega} \times \mathbf{r}_i = \begin{bmatrix} v_x - \omega y_i \\ v_y + \omega x_i \end{bmatrix}$$

В матричной форме для $N = 4$ модулей:

$$\begin{bmatrix} v_{x,1} \\ v_{y,1} \\ \vdots \\ v_{x,N} \\ v_{y,N} \end{bmatrix} = \begin{bmatrix} 1 & 0 & -y_1 \\ 0 & 1 & x_1 \\ \vdots & \vdots & \vdots \\ 1 & 0 & -y_N \\ 0 & 1 & x_N \end{bmatrix} \begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix}$$

Затем декартов вектор $(v_{x,i}, v_{y,i})$ переводится в полярное состояние модуля $(v_i, \alpha_i)$:

$$v_i = \sqrt{v_{x,i}^2 + v_{y,i}^2}, \qquad \alpha_i = \operatorname{atan2}(v_{y,i}, v_{x,i})$$

> **Важно:** При смещении центра вращения (Center of Rotation, CoR) в произвольную точку $\mathbf{c} = [c_x, c_y]^T$ (например, вращение вокруг переднего бампера для обхода защитника) достаточно заменить $\mathbf{r}_i \to \mathbf{r}_i - \mathbf{c}$.

### Прямая кинематика Swerve

Для оценки фактического вектора скоростей шасси по показаниям модулей $(v_i, \alpha_i)$ сначала вычисляют компоненты $v_{x,i} = v_i \cos\alpha_i$ и $v_{y,i} = v_i \sin\alpha_i$, после чего решают переопределённую систему методом наименьших квадратов (псевдообратная матрица $J^+ \in \mathbb{R}^{3 \times 2N}$):

$$\begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix} = J^+ \begin{bmatrix} v_1 \cos\alpha_1 \\ v_1 \sin\alpha_1 \\ \vdots \\ v_N \cos\alpha_N \\ v_N \sin\alpha_N \end{bmatrix}$$

Для симметричного прямоугольного расположения модулей ($x_i = \pm l_x, y_i = \pm l_y$) эта формула упрощается до среднего арифметического проекций для $v_x, v_y$ и взвешенного среднего моментов для $\omega$.

### Четыре критических алгоритма промышленного Swerve-контроллера

Наивная реализация формул выше на реальном роботе приводит к дёрганью, пробуксовке и искривлению траектории. Профессиональный стек Swerve (WPILib / CTRE Phoenix 6 / YAGSL) обязательно включает четыре механизма:

#### 1. Оптимизация угла поворота модуля (Module Angle Optimization)
Поворот колеса на $180^\circ$ с одновременным инвертированием скорости $v_i \to -v_i$ физически эквивалентен исходному вектору скорости. Поэтому модуль **никогда не должен поворачиваться более чем на $90^\circ$** ($\frac{\pi}{2}$ рад).

Пусть $\Delta \alpha = \operatorname{wrap}_{(-\pi, \pi]}(\alpha_{\text{target}} - \alpha_{\text{current}})$. Если $|\Delta \alpha| > \frac{\pi}{2}$:

$$\alpha_{\text{opt}} = \operatorname{wrap}_{(-\pi, \pi]}(\alpha_{\text{target}} + \pi), \qquad v_{\text{opt}} = -v_{\text{target}}$$

#### 2. Косинусное масштабирование (Cosine Scaling)
Пока поворотный мотор (azimuth) ещё не успел довернуть колесо до целевого угла $\alpha_{\text{opt}}$ и существует ошибка $\Delta \alpha = \alpha_{\text{opt}} - \alpha_{\text{current}}$, подача полной тяги $v_{\text{opt}}$ заставит колесо толкать робот в неверном направлении, вызывая «рыскание» (scrubbing). Решение — умножать заданную скорость тяги на косинус ошибки угла:

$$v_{\text{cmd}} = v_{\text{opt}} \cdot \cos(\alpha_{\text{opt}} - \alpha_{\text{current}})$$

Когда ошибка равна $90^\circ$, $\cos(\pi/2) = 0$ — колесо не толкает робот вбок, а спокойно разворачивается на месте. Когда ошибка стремится к $0$, тяга плавно выходит на 100%.

#### 3. Десатурация скоростей (Wheel Speed Desaturation)
При одновременном быстром движении вперёд и вращении сумма $|v_{\text{lin}}| + |\omega| r_i$ для внешних модулей легко превышает физический предел $v_{\max}$. Если просто обрезать (`clamp`) скорость каждого колеса, изменится соотношение скоростей между модулями, и робот потеряет либо курс, либо угловую скорость.

Стандартная десатурация (WPILib `desaturateWheelSpeeds`) пропорционально масштабирует все модули:

$$v_{\text{peak}} = \max_i |v_i|; \quad \text{если } v_{\text{peak}} > v_{\max}, \text{ то } v_i \leftarrow v_i \cdot \frac{v_{\max}}{v_{\text{peak}}}$$

#### 4. Дискретизация скоростей второго порядка (Second-Order Kinematics / `ChassisSpeeds.discretize`)
При одновременном стрейфе и быстром вращении за время цикла управления $\Delta t$ (обычно $20\text{ мс}$ в FRC) робот поворачивается на угол $\Delta \theta = \omega \Delta t$. Если подать постоянные локальные скорости $(v_x, v_y, \omega)$, то за $\Delta t$ вектор $(v_x, v_y)$ повернётся вместе с роботом, и фактическое перемещение отклонится вбок (эффект **translational skew**).

Решение (введено в WPILib 2024): вычисляют желаемое смещение позы за шаг $\Delta t$ как прямую с поворотом:

$$\mathbf{p}_{\text{desired}} = \begin{bmatrix} v_x \Delta t \\ v_y \Delta t \\ \omega \Delta t \end{bmatrix}$$

и находят логарифм преобразования в $SE(2)$ (`Pose2d.log`), т.е. такой твист $(\tilde{v}_x, \tilde{v}_y, \tilde{\omega})$, интегрирование которого по дуге за время $\Delta t$ приведёт точно в $\mathbf{p}_{\text{desired}}$:

$$\tilde{\mathbf{v}} = \frac{1}{\Delta t} \log_{SE(2)}\!\left(\mathbf{p}_{\text{desired}}\right)$$

### Реализация Swerve-кинематики с оптимизацией и дискретизацией (Java, WPILib)

```java
package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;

public class AdvancedSwerveController {
    private final SwerveDriveKinematics kinematics;
    private final double maxModuleSpeedMps;
    private static final double LOOP_DT = 0.02; // 50 Гц цикл roboRIO

    public AdvancedSwerveController(double wheelBaseM, double trackWidthM, double maxModuleSpeedMps) {
        this.maxModuleSpeedMps = maxModuleSpeedMps;
        double hx = wheelBaseM / 2.0;
        double hy = trackWidthM / 2.0;

        this.kinematics = new SwerveDriveKinematics(
            new Translation2d(+hx, +hy), // Front Left
            new Translation2d(+hx, -hy), // Front Right
            new Translation2d(-hx, +hy), // Back Left
            new Translation2d(-hx, -hy)  // Back Right
        );
    }

    /**
     * Полный конвейер расчёта состояний модулей:
     * Field-Oriented -> Discretize -> IK -> Desaturate -> Optimize -> Cosine Scale.
     */
    public SwerveModuleState[] computeModuleStates(
            double vxFieldMps,
            double vyFieldMps,
            double omegaRadPs,
            Rotation2d robotHeading,
            Rotation2d[] currentModuleAngles) {

        // 1. Переход в локальную систему робота
        ChassisSpeeds robotSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                vxFieldMps, vyFieldMps, omegaRadPs, robotHeading);

        // 2. Компенсация skew (Second-Order Kinematics)
        ChassisSpeeds discretized = ChassisSpeeds.discretize(robotSpeeds, LOOP_DT);

        // 3. Обратная кинематика
        SwerveModuleState[] states = kinematics.toSwerveModuleStates(discretized);

        // 4. Десатурация скоростей
        SwerveDriveKinematics.desaturateWheelSpeeds(states, maxModuleSpeedMps);

        // 5. Оптимизация угла (<= 90 deg) и Cosine Scaling
        for (int i = 0; i < states.length; i++) {
            states[i].optimize(currentModuleAngles[i]);
            states[i].cosineScale(currentModuleAngles[i]);
        }
        return states;
    }

    /**
     * Ручная реализация оптимизации угла (для понимания внутренностей).
     */
    public static SwerveModuleState optimizeManual(SwerveModuleState desired, Rotation2d currentAngle) {
        Rotation2d delta = desired.angle.minus(currentAngle);
        if (Math.abs(delta.getDegrees()) > 90.0) {
            return new SwerveModuleState(
                -desired.speedMetersPerSecond,
                desired.angle.rotateBy(Rotation2d.kPi)
            );
        }
        return desired;
    }
}
```

---

## 13.5. Всенаправленные Omni-шасси (3-колёсное Kiwi и 4-колёсное X-Drive)

В отличие от колёс Меканума, у **омни-колёс (omni-wheels)** оси роликов расположены строго перпендикулярно ($90^\circ$) к оси вращения колеса. Это позволяет колесу свободно скользить поперёк своей плоскости вращения практически без трения.

### Общая формула обратной кинематики для $N$-колёсного Omni-шасси

Пусть $i$-е омни-колесо расположено на расстоянии $R_i$ от центра робота под полярным углом $\phi_i$, а единичный вектор направления его положительного качения (касательный к окружности радиуса $R_i$) направлен под углом $\psi_i = \phi_i + \frac{\pi}{2}$ (против часовой стрелки):

$$v_i = -v_x \sin\phi_i + v_y \cos\phi_i + R_i \omega$$

### 1. Трёхколёсное шасси (3-Wheel Kiwi Drive)

Колёса разнесены на $120^\circ$: $\phi_1 = 0^\circ$ (спереди, катится влево), $\phi_2 = 120^\circ$, $\phi_3 = 240^\circ$ на одинаковом радиусе $R$ (либо симметрично с $\phi_1 = 90^\circ, \phi_2 = 210^\circ, \phi_3 = 330^\circ$ — классическая «Y»-ориентация, где переднее колесо расположено строго сзади или спереди).

Для симметричной ориентации $\phi_1 = 90^\circ, \phi_2 = 210^\circ, \phi_3 = 330^\circ$ (одно колесо сзади/сбоку, два спереди под $\pm 30^\circ$):

$$\begin{bmatrix} v_1 \\ v_2 \\ v_3 \end{bmatrix} = \begin{bmatrix} -1 & 0 & R \\ \frac{1}{2} & -\frac{\sqrt{3}}{2} & R \\ \frac{1}{2} & +\frac{\sqrt{3}}{2} & R \end{bmatrix} \begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix}$$

Поскольку матрица $3 \times 3$ квадратная и невырожденная, **прямая кинематика** вычисляется точным обращением:

$$\begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix} = \begin{bmatrix} -\frac{2}{3} & \frac{1}{3} & \frac{1}{3} \\ 0 & -\frac{1}{\sqrt{3}} & \frac{1}{\sqrt{3}} \\ \frac{1}{3R} & \frac{1}{3R} & \frac{1}{3R} \end{bmatrix} \begin{bmatrix} v_1 \\ v_2 \\ v_3 \end{bmatrix}$$

### 2. Четырёхколёсное X-Drive шасси (4-Wheel Holonomic Omni)

Четыре омни-колеса устанавливаются по углам квадрата со стороной $2l$ (расстояние до центра $R = \sqrt{2}l$) и повёрнуты на $45^\circ$ к осям робота. Пусть все 4 вектора положительного вращения направлены против часовой стрелки по касательной к описанной окружности ($\phi_1 = 45^\circ, \phi_2 = 135^\circ, \phi_3 = 225^\circ, \phi_4 = 315^\circ$):

$$\begin{bmatrix} v_1 \\ v_2 \\ v_3 \\ v_4 \end{bmatrix} = \begin{bmatrix} -\frac{\sqrt{2}}{2} & \frac{\sqrt{2}}{2} & R \\ -\frac{\sqrt{2}}{2} & -\frac{\sqrt{2}}{2} & R \\ \frac{\sqrt{2}}{2} & -\frac{\sqrt{2}}{2} & R \\ \frac{\sqrt{2}}{2} & \frac{\sqrt{2}}{2} & R \end{bmatrix} \begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix}$$

Заметим любопытное свойство X-Drive: при движении строго вперёд ($v_x > 0, v_y = 0$) максимальная скорость шасси равна $\sqrt{2} \cdot v_{\text{wheel,max}}$ — робот едет на **41.4% быстрее**, чем на тех же моторах с прямыми колёсами, но с пропорционально меньшим тяговым усилием ($\frac{1}{\sqrt{2}}$)!

### Реализация обобщённой Omni-кинематики (C++)

```cpp
#include <array>
#include <cmath>
#include <algorithm>

struct ChassisSpeeds {
    double vx;    // м/с (вперёд)
    double vy;    // м/с (влево)
    double omega; // рад/с (CCW)
};

template <size_t N>
class OmniKinematics {
public:
    // phi_rad[i] — полярный угол позиции колеса (рад), R — расстояние от центра (м)
    OmniKinematics(const std::array<double, N>& phi_rad, double radius_m, double max_wheel_mps)
        : phi_(phi_rad), R_(radius_m), max_speed_(max_wheel_mps) {}

    std::array<double, N> inverse(const ChassisSpeeds& cmd) const {
        std::array<double, N> wheel_v{};
        double peak = 0.0;

        for (size_t i = 0; i < N; ++i) {
            wheel_v[i] = -cmd.vx * std::sin(phi_[i])
                         + cmd.vy * std::cos(phi_[i])
                         + R_ * cmd.omega;
            peak = std::max(peak, std::abs(wheel_v[i]));
        }

        // Десатурация скоростей
        if (peak > max_speed_) {
            const double scale = max_speed_ / peak;
            for (double& v : wheel_v) {
                v *= scale;
            }
        }
        return wheel_v;
    }

private:
    std::array<double, N> phi_;
    double R_;
    double max_speed_;
};
```

---

## 13.6. Разбор типичных инженерных ошибок

1. **Перепутанные оси координат (CW vs CCW и $+Y$ влево vs вправо).**
   *Симптом:* при команде «вправо» робот едет влево, или при повороте по часовой стрелке Field-Oriented управление «закручивает» робот по спирали.
   *Причина:* джойстик на геймпаде обычно отдаёт $+Y$ вниз, а $+X$ вправо; некоторые гироскопы (например, старый NavX) возвращают положительный угол по часовой стрелке (CW+).
   *Решение:* строго инвертировать входные оси в самом начале конвейера (в слое `OI / Teleop`) и во всей остальной математике придерживаться единого стандарта REP-103 ($+X$ вперёд, $+Y$ влево, $+\theta$ CCW).

2. **Сборка колёс Меканума в «O-конфигурацию» сверху.**
   *Симптом:* робот едет вперёд/назад и стрейфит, но при попытке повернуть на месте лишь вибрирует и почти не вращается.
   *Причина:* векторы сил от всех четырёх колёс проходят через геометрический центр робота — плечо момента равно нулю.
   *Решение:* проверить визуально сверху: ролики должны образовывать букву **X**, сходящуюся к центру шасси.

3. **Отсутствие десатурации (использование `clamp` вместо пропорционального масштабирования).**
   *Симптом:* робот едет на максимальной скорости вперёд и полностью перестаёт реагировать на команду поворота $\omega$.
   *Причина:* все колёса уже упёрлись в $+1.0$ (или $v_{\max}$); добавление $+\omega$ к правому борту обрезается до $1.0$, и правый борт не ускоряется.
   *Решение:* всегда делить весь вектор скоростей колёс на $\max_i |v_i| / v_{\max}$ при превышении предела.

4. **Перегрев и «борьба» поворотных моторов Swerve при нулевой скорости.**
   *Симптом:* когда пилот отпускает стики, Swerve-модули резко дёргаются в угол $0^\circ$ (так как $\operatorname{atan2}(0, 0) = 0$).
   *Решение:* при $|v_i| < 0.01 \cdot v_{\max}$ удерживать **предыдущий** угол модуля (или переводить модули в «X-brake» позицию $\pm 45^\circ$ по кнопке защиты).

5. **Игнорирование азимутального смещения (Zero Offset) в Swerve.**
   *Симптом:* робот едет под постоянным углом (например, $15^\circ$ в сторону) или модули «дерутся» друг с другом.
   *Решение:* калибровать абсолютные энкодеры с помощью жёсткой линейки/упора при строго параллельных колёсах и хранить `angleOffset` для каждого модуля в константах.

---

## 13.7. Практические задачи

1. **Расчёт дифференциального привода (WRO).** Робот имеет диаметр колёс $d = 56\text{ мм}$ и ширину колеи $L = 140\text{ мм}$. Требуется проехать дугу радиусом $R = 350\text{ мм}$ влево с линейной скоростью центра $v = 280\text{ мм/с}$. Вычислите требуемые угловые скорости левого и правого моторов в $\text{град/с}$.
2. **Калибровка эффективной ширины колеи (FRC).** При 10 полных оборотах дифференциального робота на месте левый энкодер показал $-18.42\text{ м}$, правый $+18.46\text{ м}$, а гироскоп зафиксировал $3592^\circ$. Определите эффективную ширину колеи $L_{\text{eff}}$. Во сколько раз она отличается от геометрической $L_{\text{geom}} = 0.56\text{ м}$ и почему?
3. **Прямая кинематика Mecanum (FTC).** Робот Mecanum имеет $l_x = 0.18\text{ м}, l_y = 0.16\text{ м}$. В некоторый момент энкодеры зафиксировали касательные скорости колёс: $v_{FL} = 0.4\text{ м/с}$, $v_{FR} = 1.2\text{ м/с}$, $v_{BL} = 1.0\text{ м/с}$, $v_{BR} = 0.6\text{ м/с}$. Найдите вектор скоростей шасси $[v_x, v_y, \omega]^T$.
4. **Swerve-оптимизация и Cosine Scaling (FRC).** Модуль Swerve находится в точке $(+0.3, +0.3)\text{ м}$, текущий угол колеса $\alpha_{\text{curr}} = 120^\circ$. Поступила команда $v_x = 2.0\text{ м/с}, v_y = -1.0\text{ м/с}, \omega = 3.0\text{ рад/с}$. Вычислите необработанные $(v, \alpha)$, затем примените оптимизацию угла и cosine scaling. Какую линейную скорость следует подать на приводной мотор в этот цикл?
5. **Сравнение X-Drive и Mecanum.** Докажите аналитически, что при одинаковых моторах (максимальная касательная скорость колеса $v_{\max}$) максимальная скорость движения X-Drive строго вперёд в $\sqrt{2}$ раз выше, чем у Mecanum, а максимальная скорость движения по диагонали $45^\circ$ у X-Drive равна $v_{\max}$ (при работе только двух колёс). Оцените соотношение максимальных тяговых сил в обоих случаях.
