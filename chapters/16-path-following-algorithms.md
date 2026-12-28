# Глава 16. Алгоритмы следования по траектории (Path Following Algorithms)

Генерация идеальной 2D-траектории (Глава 15) и точная локализация (Глава 14) сами по себе не заставят робота ехать без ошибок: проскальзывание колёс, просадка аккумулятора, неточности стартовой установки и толчки соперников неизбежно уводят робота с заданной линии. Задача **алгоритма следования по траектории (path / trajectory follower)** — замкнуть контур обратной связи, преобразуя ошибку между текущей позой робота $\mathbf{p} = [x, y, \theta]^T$ и опорным путём в команды скоростей шасси $[v_x, v_y, \omega]^T$.

В этой главе мы разберём геометрию построения гладких путей (кривые Безье и кубические сплайны Эрмита), а затем детально изучим четыре главных контроллера спортивной робототехники:
1. **Pure Pursuit** (геометрический контроллер с точкой опережения — стандарт FTC, WRO и VEX);
2. **Ramsete Controller** (нелинейный контроллер для дифференциального привода — стандарт FRC Tank);
3. **LTV Unicycle Controller** (линейный нестационарный LQR-контроллер для дифференциального привода — современная замена Ramsete в WPILib);
4. **Holonomic Drive Controller** (трёхосевой контроллер с независимым курсом для Swerve и Mecanum).

---

## 16.1. Геометрия гладких траекторий: кривые Безье и кубические сплайны Эрмита

Чтобы колёса и поворотные приводы не испытывали резких скачков кривизны, путь должен быть как минимум **$C^1$-непрерывным** (непрерывна касательная / направление движения), а в идеале **$C^2$-непрерывным** (непрерывна кривизна $\kappa$, а значит, и угловая скорость $\omega$).

### Кубические кривые Безье (Cubic Bézier Curves)

Задаются четырьмя контрольными точками $\mathbf{P}_0, \mathbf{P}_1, \mathbf{P}_2, \mathbf{P}_3$ (где $\mathbf{P}_0$ — старт, $\mathbf{P}_3$ — финиш, а $\mathbf{P}_1, \mathbf{P}_2$ задают касательные векторы):

$$\mathbf{B}(u) = (1-u)^3 \mathbf{P}_0 + 3(1-u)^2 u \mathbf{P}_1 + 3(1-u) u^2 \mathbf{P}_2 + u^3 \mathbf{P}_3, \qquad u \in [0, 1]$$

Первая и вторая производные (необходимы для расчёта курса и кривизны $\kappa(u)$):

$$\mathbf{B}'(u) = 3(1-u)^2(\mathbf{P}_1 - \mathbf{P}_0) + 6(1-u)u(\mathbf{P}_2 - \mathbf{P}_1) + 3u^2(\mathbf{P}_3 - \mathbf{P}_2)$$
$$\mathbf{B}''(u) = 6(1-u)(\mathbf{P}_2 - 2\mathbf{P}_1 + \mathbf{P}_0) + 6u(\mathbf{P}_3 - 2\mathbf{P}_2 + \mathbf{P}_1)$$

Кривые Безье используются в **PathPlanner (FRC)** и **Pedro Pathing (FTC)**, поскольку пользователю интуитивно удобно перетаскивать контрольные ручки (handles) в графическом редакторе.

### Кубические и квинтические сплайны Эрмита (Hermite Splines)

В сплайне Эрмита напрямую задаются начальная и конечная точки $\mathbf{P}_0, \mathbf{P}_1$ и векторы касательных (скоростей) в них $\mathbf{T}_0, \mathbf{T}_1$:

$$\mathbf{H}(u) = h_{00}(u)\mathbf{P}_0 + h_{10}(u)\mathbf{T}_0 + h_{01}(u)\mathbf{P}_1 + h_{11}(u)\mathbf{T}_1$$

где базисные полиномы Эрмита:

$$h_{00}(u) = 2u^3 - 3u^2 + 1, \qquad h_{10}(u) = u^3 - 2u^2 + u$$
$$h_{01}(u) = -2u^3 + 3u^2, \qquad h_{11}(u) = u^3 - u^2$$

Кубический сплайн Эрмита математически эквивалентен кубической кривой Безье (с $\mathbf{T}_0 = 3(\mathbf{P}_1 - \mathbf{P}_0)$ и $\mathbf{T}_1 = 3(\mathbf{P}_3 - \mathbf{P}_2)$). Для обеспечения непрерывности кривизны ($C^2$) в WPILib и Road Runner применяют **квинтические сплайны Эрмита (Quintic Hermite Splines, 5-я степень)**, где на стыках дополнительно приравнивают вторые производные $\mathbf{P}''(0), \mathbf{P}''(1)$.

---

## 16.2. Pure Pursuit (Алгоритм чистой погони)

**Pure Pursuit** — геометрический алгоритм следования по пути (без жёсткой привязки ко времени — path following, а не trajectory tracking). Робот на каждом шаге ищет на пути **точку опережения (Lookahead Point)** $\mathbf{L} = (x_L, y_L)$, расположенную на расстоянии $L_d$ (Lookahead Distance) впереди по пути, и вычисляет дугу постоянной кривизны, соединяющую текущее положение робота с точкой $\mathbf{L}$.

```mermaid
flowchart LR
    A["Поза робота (x, y, theta)"] --> B["Поиск пересечения окружности<br/>радиуса L_d с отрезками пути"]
    B --> C["Точка опережения L = (x_L, y_L)"]
    C --> D["Перевод L в локальную<br/>систему робота (x_loc, y_loc)"]
    D --> E["Расчёт кривизны<br/>kappa = 2 * y_loc / L_d^2"]
    E --> F["Команда скоростей<br/>v, omega = v * kappa"]
```

### 1. Поиск пересечения окружности опережения с отрезком пути

Путь представляется в виде ломаной из точек $\mathbf{E}_0, \mathbf{E}_1, \dots, \mathbf{E}_N$. Для каждого отрезка от $\mathbf{E}$ к $\mathbf{F}$ и центра окружности (позиции робота) $\mathbf{C}$ радиуса $L_d$ введём векторы:

$$\mathbf{d} = \mathbf{F} - \mathbf{E}, \qquad \mathbf{f} = \mathbf{E} - \mathbf{C}$$

Точка на отрезке $\mathbf{P}(t) = \mathbf{E} + t\mathbf{d}$ ($t \in [0, 1]$) лежит на окружности радиуса $L_d$, если $\|\mathbf{P}(t) - \mathbf{C}\|^2 = L_d^2$. Это сводится к квадратному уравнению относительно $t$:

$$(\mathbf{d} \cdot \mathbf{d}) t^2 + 2(\mathbf{f} \cdot \mathbf{d}) t + (\mathbf{f} \cdot \mathbf{f} - L_d^2) = 0$$

Обозначив $a = \mathbf{d}\cdot\mathbf{d}$, $b = 2(\mathbf{f}\cdot\mathbf{d})$, $c = \mathbf{f}\cdot\mathbf{f} - L_d^2$, вычисляем дискриминант $\Delta = b^2 - 4ac$. Если $\Delta \ge 0$, корни равны:

$$t_{1,2} = \frac{-b \pm \sqrt{\Delta}}{2a}$$

Из всех корней $t \in [0, 1]$ на отрезках пути выбирается тот, который имеет **наибольший индекс прогресса** $(i + t)$ (чтобы робот всегда двигался вперёд по пути, а не разворачивался назад к уже пройденному пересечению).

### 2. Расчёт кривизны дуги

Переведём найденную точку опережения $\mathbf{L} = (x_L, y_L)$ в локальную систему координат робота (REP-103: $+X$ вперёд, $+Y$ влево):

$$y_{\text{loc}} = -(x_L - x)\sin\theta + (y_L - y)\cos\theta$$

Из элементарной геометрии (хорда длины $L_d$ в окружности радиуса $R$ с боковым смещением $y_{\text{loc}}$: $R^2 = (R - y_{\text{loc}})^2 + x_{\text{loc}}^2 \implies 2 R y_{\text{loc}} = x_{\text{loc}}^2 + y_{\text{loc}}^2 = L_d^2$) следует знаменитая **формула кривизны Pure Pursuit**:

$$\kappa = \frac{1}{R} = \frac{2 y_{\text{loc}}}{L_d^2}$$

Задав линейную скорость $v$ (например, из профиля скорости или пропорционально дистанции до финиша), получаем угловую скорость:

$$\omega = v \cdot \kappa = \frac{2 v \cdot y_{\text{loc}}}{L_d^2}$$

### 3. Динамический радиус опережения (Adaptive / Dynamic Lookahead)

Постоянное значение $L_d$ создаёт дилемму:
- **Малое $L_d$** даёт точное прохождение поворотов, но вызывает колебания (змейку) на высокой скорости.
- **Большое $L_d$** обеспечивает плавность на высокой скорости, но сильно «срезает» крутые углы.

Решение — **динамический Lookahead**, линейно зависящий от текущей скорости робота $v$:

$$L_d = \operatorname{clamp}\!\left(k_L \cdot |v|, \; L_{\min}, \; L_{\max}\right)$$

Типичные параметры: для FTC — $L_{\min} = 0.20\text{ м}, L_{\max} = 0.55\text{ м}, k_L \approx 0.25\text{ с}$; для WRO — $L_{\min} = 80\text{ мм}, L_{\max} = 200\text{ мм}$.

### Реализация Pure Pursuit (Python, PyBricks / Универсальный)

```python
import umath


class PurePursuitController:
    """Pure Pursuit с динамическим lookahead и поиском пересечения окружности с отрезком."""

    def __init__(self, path_points: list[tuple[float, float]],
                 l_min: float, l_max: float, k_lookahead: float):
        self.path = path_points
        self.l_min = l_min
        self.l_max = l_max
        self.k_l = k_lookahead
        self.last_segment_idx = 0

    def _find_lookahead(self, rx: float, ry: float, ld: float) -> tuple[float, float]:
        best_pt = self.path[-1]
        best_progress = -1.0

        # Ищем начиная с последнего активного сегмента, чтобы не возвращаться назад
        for i in range(self.last_segment_idx, len(self.path) - 1):
            ex, ey = self.path[i]
            fx, fy = self.path[i + 1]
            dx, dy = fx - ex, fy - ey
            fx_c, fy_c = ex - rx, ey - ry

            a = dx * dx + dy * dy
            if a < 1e-9:
                continue
            b = 2.0 * (fx_c * dx + fy_c * dy)
            c = fx_c * fx_c + fy_c * fy_c - ld * ld

            disc = b * b - 4.0 * a * c
            if disc < 0.0:
                continue

            sqrt_d = umath.sqrt(disc)
            for t in ((-b - sqrt_d) / (2.0 * a), (-b + sqrt_d) / (2.0 * a)):
                if 0.0 <= t <= 1.0:
                    progress = i + t
                    if progress > best_progress:
                        best_progress = progress
                        best_pt = (ex + t * dx, ey + t * dy)
                        self.last_segment_idx = i

        return best_pt

    def calculate(self, rx: float, ry: float, r_theta: float, target_v: float) -> tuple[float, float]:
        ld = max(self.l_min, min(self.l_max, self.k_l * abs(target_v)))
        lx, ly = self._find_lookahead(rx, ry, ld)

        # Перевод точки опережения в локальную систему робота (+Y влево)
        dx = lx - rx
        dy = ly - ry
        y_local = -dx * umath.sin(r_theta) + dy * umath.cos(r_theta)

        dist_sq = dx * dx + dy * dy
        if dist_sq < 1e-6:
            return 0.0, 0.0

        curvature = (2.0 * y_local) / dist_sq
        omega = target_v * curvature
        return target_v, omega
```

---

## 16.3. Ramsete Controller (Нелинейный контроллер для дифференциального привода)

В отличие от Pure Pursuit, **Ramsete** — это строгий нелинейный **trajectory-tracking** контроллер (привязанный ко времени $t$), математически доказанно асимптотически устойчивый по Ляпунову для неголономной модели уницикла (дифференциального привода).

Пусть в момент времени $t$ профиль траектории задаёт опорную позу $(x_d, y_d, \theta_d)$ и опорные скорости $(v_d, \omega_d)$.

### 1. Ошибка в локальной системе координат робота

$$\begin{bmatrix} e_x \\ e_y \\ e_\theta \end{bmatrix} = \begin{bmatrix} \cos\theta & \sin\theta & 0 \\ -\sin\theta & \cos\theta & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} x_d - x \\ y_d - y \\ \theta_d - \theta \end{bmatrix}$$

где $e_x$ — продольная ошибка (вперёд/назад), $e_y$ — поперечная ошибка (crosstrack error), $e_\theta$ — ошибка курса (нормализованная в $(-\pi, \pi]$).

### 2. Закон управления Ramsete

$$k = 2 \zeta \sqrt{\omega_d^2 + b v_d^2}$$
$$v = v_d \cos(e_\theta) + k \cdot e_x$$
$$\omega = \omega_d + k \cdot e_\theta + b \cdot v_d \cdot \operatorname{sinc}(e_\theta) \cdot e_y$$

где $\operatorname{sinc}(e_\theta) = \frac{\sin(e_\theta)}{e_\theta}$ (при $e_\theta \to 0$ равно $1$), а два настроечных параметра имеют физический смысл:
- $b > 0$ ($\text{рад}^2/\text{м}^2$) — аналог пропорционального усиления по боковой ошибке $e_y$ (стандартное значение WPILib: **$b = 2.0$**);
- $\zeta \in (0, 1)$ — коэффициент демпфирования (стандартное значение WPILib: **$\zeta = 0.7$**).

**Ключевая особенность Ramsete:** обратите внимание на множитель $v_d$ в члене $b \cdot v_d \cdot \operatorname{sinc}(e_\theta) \cdot e_y$. Когда $v_d \to 0$ (в конце траектории), коэффициент $k \to 0$ и коррекция боковой ошибки $e_y$ отключается! Это физически правильно для неголономного робота (стоя на месте, танковое шасси не может сместиться вбок), но означает, что Ramsete чувствителен к малым скоростям в самом начале и в самом конце пути.

---

## 16.4. LTV Unicycle Controller (Линейно-нестационарный LQR)

В WPILib (начиная с 2023 года) в качестве более предсказуемой и легко настраиваемой альтернативы Ramsete был введён **LTV Unicycle Controller** (Linear Time-Varying Unicycle Controller).

Если линеаризовать уравнения ошибки дифференциального привода вокруг текущей опорной линейной скорости $v_d(t)$:

$$\frac{d}{dt} \begin{bmatrix} e_x \\ e_y \\ e_\theta \end{bmatrix} = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0 & v_d \\ 0 & 0 & 0 \end{bmatrix} \begin{bmatrix} e_x \\ e_y \\ e_\theta \end{bmatrix} + \begin{bmatrix} 1 & 0 \\ 0 & 0 \\ 0 & 1 \end{bmatrix} \begin{bmatrix} u_v \\ u_\omega \end{bmatrix}$$

Для каждого значения скорости $v_d$ из таблицы (lookup table, предварительно вычисленной в конструкторе) решается дискретное алгебраическое уравнение Риккати (DARE) и находится оптимальная матрица обратной связи LQR $K(v_d) \in \mathbb{R}^{2 \times 3}$:

$$\begin{bmatrix} v \\ \omega \end{bmatrix} = \begin{bmatrix} v_d \\ \omega_d \end{bmatrix} + K(v_d) \begin{bmatrix} e_x \\ e_y \\ e_\theta \end{bmatrix}$$

**Главное преимущество LTV Unicycle перед Ramsete:** инженер настраивает не абстрактные $(b, \zeta)$, а **физические допуски** по теореме Брайсона — максимальные приемлемые ошибки `[q_x, q_y, q_theta]` (например, `0.0625 м, 0.125 м, 2.0 рад`) и пределы управляющих воздействий `[r_v, r_omega]` (например, `1.0 м/с, 2.0 рад/с`). При этом матрица $K(v_d)$ гарантирует оптимальный баланс между скоростью сходимости и плавностью.

---

## 16.5. Holonomic Drive Controller (Swerve и Mecanum)

Для голономных шасси (Swerve Drive, Mecanum Drive, Omni) задача следования по траектории радикально упрощается, потому что все три степени свободы $(x, y, \theta)$ **независимы**! Более того, угол курса робота $\theta_{\text{goal}}(t)$ может быть **полностью отвязан** от касательной траектории (например, робот едет по дуге, одновременно держа башню или шутер наведённым на цель).

Закон управления **Holonomic Drive Controller** объединяет глобальный Feedforward скорости из траектории с тремя независимыми PID-регуляторами по $(x, y, \theta)$ в глобальной системе поля, после чего переводит результат в локальную систему робота:

$$v_{x,F} = v_d \cos\phi_d + \text{PID}_x(x, x_d)$$
$$v_{y,F} = v_d \sin\phi_d + \text{PID}_y(y, y_d)$$
$$\omega_F = \omega_{\text{profile}} + \text{PID}_\theta(\theta, \theta_{\text{goal}})$$

где $\phi_d$ — направление касательной траектории (направление движения центра масс), а $\theta_{\text{goal}}$ — желаемый угол поворота корпуса робота (heading).

```java
package frc.robot.subsystems.drive;

import edu.wpi.first.math.controller.HolonomicDriveController;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

public class SwerveTrajectoryFollower {
    private final HolonomicDriveController controller;

    public SwerveTrajectoryFollower() {
        PIDController xPid = new PIDController(5.0, 0.0, 0.0);
        PIDController yPid = new PIDController(5.0, 0.0, 0.0);

        // Профилированный PID по углу с непрерывным входом (-pi, pi]
        ProfiledPIDController thetaPid = new ProfiledPIDController(
                4.5, 0.0, 0.1,
                new TrapezoidProfile.Constraints(Math.PI * 2.0, Math.PI * 4.0));
        thetaPid.enableContinuousInput(-Math.PI, Math.PI);

        this.controller = new HolonomicDriveController(xPid, yPid, thetaPid);
    }

    /**
     * Вычисляет локальные скорости шасси для Swerve/Mecanum.
     * @param currentPose текущая поза из SwerveDrivePoseEstimator
     * @param desiredState точка траектории в момент времени t
     * @param desiredHeading независимый целевой курс корпуса робота
     */
    public ChassisSpeeds calculate(
            Pose2d currentPose,
            Trajectory.State desiredState,
            Rotation2d desiredHeading) {

        return controller.calculate(currentPose, desiredState, desiredHeading);
    }
}
```

### Сравнительная таблица алгоритмов следования по траектории

| Алгоритм | Тип шасси | Привязка ко времени | Устойчивость к толчкам | Сложность настройки | Типичная лига |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Pure Pursuit** | Diff / Mecanum / Swerve | Нет (геометрический) | Высокая (мягко возвращается на путь) | Низкая ($L_d$) | FTC, WRO, VEX |
| **Ramsete** | Differential (Tank) | Да (trajectory) | Средняя (ослабевает при $v_d \to 0$) | Средняя ($b, \zeta$) | FRC Tank |
| **LTV Unicycle** | Differential (Tank) | Да (trajectory) | Высокая (оптимальный LQR) | Низкая (физические $Q, R$) | FRC Tank (WPILib 2023+) |
| **Holonomic Controller** | Swerve / Mecanum / Omni | Да (trajectory) | Высокая (3 независимых оси) | Низкая (3 PID) | FRC Swerve, FTC (Road Runner) |

### Реализация Ramsete Controller (C++)

```cpp
#include <cmath>

struct Pose2d {
    double x, y, theta;
};

struct TwistCmd {
    double v;     // линейная скорость (м/с)
    double omega; // угловая скорость (рад/с)
};

class RamseteController {
public:
    RamseteController(double b = 2.0, double zeta = 0.7) : b_(b), zeta_(zeta) {}

    TwistCmd calculate(const Pose2d& current, const Pose2d& desired,
                       double v_ref, double omega_ref) const {
        double dx = desired.x - current.x;
        double dy = desired.y - current.y;
        double dtheta = std::atan2(
            std::sin(desired.theta - current.theta),
            std::cos(desired.theta - current.theta)
        );

        // Ошибка в локальной системе координат робота
        double cos_t = std::cos(current.theta);
        double sin_t = std::sin(current.theta);
        double e_x =  dx * cos_t + dy * sin_t;
        double e_y = -dx * sin_t + dy * cos_t;

        double k = 2.0 * zeta_ * std::sqrt(omega_ref * omega_ref + b_ * v_ref * v_ref);
        double sinc = (std::abs(dtheta) < 1e-6)
            ? (1.0 - dtheta * dtheta / 6.0)
            : (std::sin(dtheta) / dtheta);

        double v = v_ref * std::cos(dtheta) + k * e_x;
        double omega = omega_ref + k * dtheta + b_ * v_ref * sinc * e_y;
        return {v, omega};
    }

private:
    double b_;
    double zeta_;
};
```

---

## 16.6. Разбор типичных инженерных ошибок

1. **Отсутствие `enableContinuousInput(-pi, pi)` в угловом PID голономного контроллера.**
   *Симптом:* при переходе угла через $\pm 180^\circ$ робот внезапно делает полный разворот на $360^\circ$ в противоположную сторону, срывая траекторию.
   *Причина:* разница между $+179^\circ$ и $-179^\circ$ вычисляется как $358^\circ$ вместо $2^\circ$.
   *Решение:* всегда включать непрерывный циклический вход на угловом контроллере (или вручную нормализовать ошибку курса через `atan2(sin(e), cos(e))`).

2. **«Застревание» Pure Pursuit при сходе с пути дальше радиуса $L_d$.**
   *Симптом:* робота толкнули на $0.6\text{ м}$ в сторону от линии при $L_d = 0.4\text{ м}$ — окружность опережения не пересекает ни один отрезок пути, и робот едет к последней точке или останавливается.
   *Решение:* если пересечений нет, временно выбирать **ближайшую точку на пути** (проекцию робота на ближайший отрезок) либо временно увеличивать $L_d$ до расстояния до ближайшего сегмента плюс запас.

3. **Перепутанные локальная и глобальная системы координат в `HolonomicDriveController`.**
   *Симптом:* робот начинает движение правильно, но после поворота на $90^\circ$ «улетает» в сторону от траектории.
   *Причина:* команды `vx, vy` из `HolonomicDriveController` уже возвращаются в **локальной системе робота** (`Robot-Relative`), а программист повторно применяет `fromFieldRelativeSpeeds()`.
   *Решение:* строго документировать и проверять систему координат на входе и выходе каждого контроллера.

4. **Попытка «вылечить» плохую одометрию агрессивными коэффициентами PID.**
   *Симптом:* робот дрожит на траектории, но всё равно промахивается мимо конечной точки на $10\text{–}15\text{ см}$.
   *Причина:* контроллер траектории следит за **оценкой позы** $\hat{\mathbf{p}}$, а не за истинным положением. Если энкодеры или гироскоп врут, идеальный PID просто идеально привезёт неверную оценку в цель.
   *Решение:* сначала откалибровать одометрию и Feedforward (Главы 13–14), и только потом настраивать $k_P$ траектории.

5. **Резкий скачок кривизны на стыке двух кубических кривых Безье.**
   *Симптом:* в середине S-образной траектории Swerve-модули резко дёргаются, а дифференциальный робот теряет курс.
   *Причина:* касательные $\mathbf{P}_2 - \mathbf{P}_3$ первого сегмента и $\mathbf{P}_0' - \mathbf{P}_1'$ второго сегмента не коллинеарны (нарушена $C^1$-непрерывность) или сильно различаются по длине.
   *Решение:* на стыках всегда делать контрольные ручки коллинеарными и близкими по длине, либо использовать квинтические сплайны Эрмита.

---

## 16.7. Практические задачи

1. **Кривизна Pure Pursuit.** Робот находится в позе $(1.0, 0.5, 0^\circ)$, точка опережения найдена в $(1.4, 0.8)$ (в метрах). Вычислите радиус опережения $L_d$, локальную координату $y_{\text{loc}}$, кривизну дуги $\kappa$ и требуемую угловую скорость $\omega$ при линейной скорости $v = 1.5\text{ м/с}$.
2. **Пересечение окружности с отрезком.** Отрезок пути задан точками $\mathbf{E} = (0, 0)$ и $\mathbf{F} = (2, 0)$. Робот находится в точке $\mathbf{C} = (0.5, 0.3)$ с радиусом опережения $L_d = 0.5\text{ м}$. Решите квадратное уравнение для $t$ и найдите координаты точки опережения, обеспечивающей движение вперёд (к $\mathbf{F}$).
3. **Расчёт отклика Ramsete Controller.** Дифференциальный робот движется по прямой со скоростью $v_d = 2.0\text{ м/с}, \omega_d = 0$, но сместился на $e_y = +0.10\text{ м}$ влево от траектории (ошибки $e_x = 0, e_\theta = 0$). При стандартных параметрах $b = 2.0, \zeta = 0.7$ вычислите выходные команды $v$ и $\omega$. Что произойдёт с $\omega$, если $v_d$ уменьшится до $0.1\text{ м/с}$?
4. **Кубическая кривая Безье.** Задана кубическая кривая Безье с контрольными точками $\mathbf{P}_0 = (0, 0), \mathbf{P}_1 = (1, 0), \mathbf{P}_2 = (1, 2), \mathbf{P}_3 = (2, 2)$. Вычислите положение $\mathbf{B}(0.5)$, вектор скорости $\mathbf{B}'(0.5)$ и касательный угол курса $\theta(0.5)$ в средней точке кривой.
5. **Независимое наведение в Holonomic Drive Controller.** Swerve-робот движется строго вдоль оси $+Y_F$ поля со скоростью $v_d = 2.5\text{ м/с}$ ($\phi_d = 90^\circ$), при этом его корпус повёрнут на угол $\theta = 45^\circ$ (и удерживает этот угол без ошибки, $\omega_F = 0$). Полагая нулевые ошибки положения ($e_x = e_y = 0$), найдите локальные скорости шасси $[v_{x,R}, v_{y,R}, \omega_R]^T$, которые выдаст `HolonomicDriveController`.
