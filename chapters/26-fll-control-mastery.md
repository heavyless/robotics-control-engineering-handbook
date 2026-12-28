# Глава 26. Мастерство управления в FLL (FIRST LEGO League — SPIKE Prime / PyBricks)

FIRST LEGO League (FLL) — это не «упрощённая версия WRO», а самостоятельная инженерная дисциплина со своей тактикой, физикой взаимодействия с полем и жёсткой экономикой времени. В отличие от WRO, где робот один раз покидает старт и 120 секунд работает без вмешательства человека, в FLL матч длится **150 секунд (2 минуты 30 секунд)** и строится вокруг **серии коротких высокоточных выездов (runs)** из двух зон запуска (Launch Areas) с пит-стопами для быстрой смены пассивных и активных насадок.

На региональном уровне команды часто проигрывают из-за «плавающих» траекторий: дома робот набирает 500 баллов, а на турнире дважды промахивается мимо рычага миссии на 15 мм и теряет 120 очков. На уровне мирового финала разница между 1-м и 20-м местом определяется тем, насколько системно команда применяет теорию управления: профилирование скорости, гироскопическую стабилизацию с защитой от пробуксовки, регулярный сброс накопленной ошибки на ориентирах поля и безотказную архитектуру Master-меню.

В этой главе мы разберём полный стек алгоритмов управления для FLL-робота на базе **LEGO SPIKE Prime** и прошивки **PyBricks** (MicroPython), позволяющей исполнять контуры управления с частотой $100\text{–}200\text{ Гц}$ и прямым доступом к IMU и сервоконтурам моторов.

---

## 26.1. Инженерная специфика FLL: 150-секундный матч и бюджет ошибок

### Экономика 150 секунд и пит-стопы

Типичный FLL-матч высокого уровня состоит из **6–8 выездов** (миссионных циклов), каждый из которых решает кластер из 2–4 соседних миссий. При этом время на смену насадок и установку робота в зоне запуска (пит-стоп) напрямую вычитается из полезного времени на поле.

| Статья бюджета времени | Среднее время на 1 цикл | Всего за 7 циклов | Доля от 150 с | Инженерный рычаг оптимизации |
| :--- | :---: | :---: | :---: | :--- |
| Смена насадки (Drop-On / Quick-Change) | 3.0–4.5 с | 21–31 с | 14–21% | Бесштифтовые пассивные/активные модули на замках |
| Установка робота в зоне запуска | 1.5–2.5 с | 11–18 с | 7–12% | Жёсткий упор-кондуктор (Launch Jig) по бортикам |
| Выбор программы и старт | 0.5–1.0 с | 4–7 с | 3–5% | Master-меню с автопереходом к следующему запуску |
| Полезная работа на поле | 13.0–16.0 с | 94–114 с | 63–76% | Трапецеидальный профиль + параллельная работа насадок |

Вывод очевиден: экономия всего 2 секунд на каждом из 7 пит-стопов даёт **+14 секунд** на поле — это полноценный дополнительный выезд на 60–80 баллов.

### Геометрия погрешности ручной установки

В зоне запуска оператор выставляет робота руками в условиях стресса и обратного отсчёта. Даже опытный пилот без механического кондуктора допускает начальное линейное смещение $\Delta x_0, \Delta y_0 \in [-5;\; +5]\text{ мм}$ и угловую ошибку $\Delta \theta_0 \in [-2^\circ;\; +2^\circ]$.

Если робот едет по прямой на расстояние $L$ без коррекции по внешним ориентирам, поперечное отклонение в целевой точке определяется выражением:

$$\Delta y_{\perp}(L) = \Delta y_0 + L \sin(\Delta \theta_0) \approx \Delta y_0 + L \cdot \Delta \theta_0 \quad (\text{при малых } \Delta\theta_0 \text{ в радианах})$$

Подставим типичные числа для стола FLL ($2362 \times 1143\text{ мм}$): при $L = 1200\text{ мм}$ и незаметной глазу угловой ошибке $\Delta\theta_0 = 2^\circ \approx 0.0349\text{ рад}$ получаем:

$$\Delta y_{\perp} = 5 + 1200 \cdot 0.0349 \approx 46.9\text{ мм}$$

Смещение почти на **5 сантиметров** гарантированно приводит к промаху мимо модели миссии или к столкновению с соседним препятствием. Причём даже идеальный гироскоп здесь **бессилен**: `hub.imu.heading()` фиксирует нулевой угол *в момент старта*, поэтому начальная угловая ошибка оператора $\Delta\theta_0$ навсегда «зашивается» в систему координат выезда, если не выполнить выравнивание.

> **Инженерное правило:** Никогда не проектируйте траекторию FLL длиной более $800\text{–}1000\text{ мм}$ от зоны запуска без **минимум одного сброса ошибки** (выравнивания по бортику, по чёрной линии или по механическому кондуктору модели).

### Разброс столов и освещения на турнирах

На тренировке робот ездит по одному и тому же столу. На официальном турнире команды выступают на 4–8 разных столах, между которыми неизбежно есть физические отличия:

| Фактор разброса | Типичный диапазон на турнире | Последствия для алгоритма | Способ компенсации |
| :--- | :---: | :--- | :--- |
| Освещённость и блики | $\pm 15\text{–}25$ ед. `reflection()` | Срыв PD по линии, ложное срабатывание Line Squaring | Min-Max калибровка перед матчами + светозащитные юбки датчиков |
| Положение мата на столе | Сдвиг $\pm 3\text{–}6\text{ мм}$ от бортика | Ошибка координат при упоре в борт | Упор по оси, перпендикулярной миссии, + доводка по линии мата |
| Волны винилового мата | Перепад высоты $2\text{–}5\text{ мм}$ | Потеря сцепления одного колеса, ложное срабатывание цвета | Центр тяжести строго над ведущей осью + опорные шарики/колёса с малым трением |
| Пыль и коэффициент трения | $\mu \in [0.45;\; 0.85]$ | Пробуксовка на старте/торможении, ошибка одометрии | Протирка шин спиртом/скотчем + ограничение ускорения в профиле |
| Застёжки Dual Lock под моделями | Сдвиг $\pm 3\text{ мм}$, люфт $\pm 2^\circ$ | Несовпадение узких захватов | Пассивные воронки-ловители (funnels) с допуском $\pm 15\text{ мм}$ |
| Просадка батареи SPIKE | $8.3\text{ В} \to 7.2\text{ В}$ | Падение скорости при управлении по ШИМ (`dc`) | Использование `motor.run()` (скоростной PID) вместо голого `dc()` |

### Цикл управления бюджетом ошибок в выезде

```mermaid
flowchart LR
    A["Запуск с кондуктора (Launch Jig)"] --> B["Гиро-перегон с профилем скорости"]
    B --> C{"Накопленная ошибка > 8 мм?"}
    C -- "Да" --> D["Сброс ошибки: Wall / Line Squaring"]
    D --> E["Подход к модели (Arc / Pivot Turn)"]
    C -- "Нет" --> E
    E --> F["Отработка активной/пассивной насадки"]
    F --> G["Возврат в Launch Area"]
```

---

## 26.2. Точная гироскопическая езда (`GyroDrive`)

Прямолинейное движение по энкодерам (без гироскопа) на колёсах LEGO даёт увод курса $1^\circ\text{–}3^\circ$ на каждый метр из-за микроразброса диаметров шин (до $\pm 0.3\text{ мм}$), неравномерного распределения массы насадки и люфта редукторов. Использование встроенного 6-осевого IMU хаба SPIKE Prime в замкнутом контуре по углу рыскания (yaw) решает эту проблему, но требует грамотного сочетания **PID-регулятора курса**, **трапецеидального профиля скорости** и **компенсации пробуксовки**.

### Математика PID по углу рыскания

Обозначим целевой курс $\theta_{\text{ref}}$ (в градусах), а текущее показание IMU — $\theta(k) = \text{hub.imu.heading()}$. В PyBricks `heading()` возвращает непрерывный (накопленный) угол в градусах (положительный по часовой стрелке при стандартной установке хаба), что избавляет от разрыва на $\pm 180^\circ$. Однако если целевой угол задаётся модульно, ошибку следует нормализовать:

$$e_\theta(k) = \operatorname{wrap}_{180}\!\bigl(\theta_{\text{ref}} - \theta(k)\bigr) = \bigl((\theta_{\text{ref}} - \theta(k) + 180) \bmod 360\bigr) - 180$$

Дискретный PID-регулятор рулевой коррекции $u_{\text{steer}}(k)$ (в град/с скорости мотора) на шаге с периодом $\Delta t$:

$$u_{\text{steer}}(k) = K_p \cdot e_\theta(k) + K_i \cdot I(k) - K_d \cdot \omega_{\text{gyro}}(k)$$

где:
- $I(k) = \operatorname{clamp}\!\bigl(I(k-1) + e_\theta(k)\Delta t,\; -I_{\max},\; +I_{\max}\bigr)$ — интегратор с анти-windup, компенсирующий асимметрию тяжёлой боковой насадки или перекос шасси;
- $\omega_{\text{gyro}}(k) = \frac{\theta(k) - \theta(k-1)}{\Delta t}$ (либо напрямую `hub.imu.angular_velocity(Axis.Z)` с учётом знака) — производная по **измерению**, а не по ошибке, что исключает «удар производной» (derivative kick) при смене $\theta_{\text{ref}}$.

Управляющие скорости левого и правого моторов при движении вперёд со скоростью $v_{\text{cmd}} > 0$:

$$v_L = v_{\text{cmd}} + u_{\text{steer}}, \qquad v_R = v_{\text{cmd}} - u_{\text{steer}}$$

При движении **задним ходом** ($v_{\text{cmd}} < 0$) знак коррекции в координатной системе шасси сохраняется (увеличение $v_L$ относительно $v_R$, т.е. менее отрицательное $v_L$ и более отрицательное $v_R$, поворачивает нос робота по часовой стрелке, увеличивая $\theta$ — это удобно проверить на практике: если нос сместился влево, $e_\theta > 0$, требуется поворот по часовой стрелке, значит левое колесо должно иметь большую алгебраическую скорость, чем правое).

### Трапецеидальный (и треугольный) профиль скорости по пройденному пути

Резкий старт на $v_{\max} = 700\text{ град/с}$ на пыльном мате вызывает мгновенную пробуксовку (wheel slip) на 15–30 мм, которая не видна энкодерам. Резкая остановка вызывает «клевок» тяжёлой насадки и проскальзывание шин.

Для FLL удобнее всего задавать трапецеидальный профиль не от времени, а **от пройденной дистанции $d$** и **оставшейся дистанции $d_{\text{rem}} = D - d$** (в мм), используя кинематическую формулу $v^2 = v_0^2 + 2 a s$:

$$v_{\text{accel}}(d) = \sqrt{v_{\min}^2 + 2\, a_{\text{acc}}\, d}$$

$$v_{\text{decel}}(d_{\text{rem}}) = \sqrt{v_{\min}^2 + 2\, a_{\text{dec}}\, \max(d_{\text{rem}}, 0)}$$

$$v_{\text{profile}}(d) = \min\!\bigl(v_{\max},\; v_{\text{accel}}(d),\; v_{\text{decel}}(d_{\text{rem}})\bigr)$$

Главное достоинство дистанционной формулировки:
1. Если дистанция $D$ мала и робот не успевает разогнаться до $v_{\max}$, профиль **автоматически вырождается в треугольный** без каких-либо отдельных веток `if/else`.
2. Если робот наехал на препятствие или тяжёлый груз замедлил его, профиль не «убегает вперёд» по времени и не устраивает рывок.
3. Порог $v_{\min}$ (обычно $60\text{–}90\text{ мм/с}$) преодолевает статическое трение (stiction) редукторов LEGO и гарантирует, что робот не «зависнет» за 2 мм до цели.

### Компенсация пробуксовки (Wheel Slip Detection)

Даже с трапецеидальным профилем пробуксовка возможна при толкании тяжёлой модели миссии или на пыльном участке мата. Её можно детектировать в реальном времени, сравнивая угловую скорость, предсказанную по энкодерам колёс, с реальной угловой скоростью IMU:

$$\hat{\omega}_{\text{enc}} = \frac{v_L^{\text{meas}} - v_R^{\text{meas}}}{W} \cdot \frac{180}{\pi} \quad [\text{град/с}]$$

$$\Delta \omega_{\text{slip}} = \bigl|\hat{\omega}_{\text{enc}} - \omega_{\text{gyro}}\bigr|$$

Если $|\Delta \omega_{\text{slip}}| > \omega_{\text{thresh}}$ (например, $25\text{ град/с}$):
- одно из колёс проскальзывает;
- регулятор **снижает** текущую допустимую скорость $v_{\max}$ на коэффициент демпфирования (например, на 30%), давая шине восстановить сцепление, и временно замораживает интегратор $I(k)$, чтобы не накопить ложную ошибку.

### Полная реализация `GyroDrive` на PyBricks

```python
from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor
from pybricks.parameters import Port, Direction, Stop, Axis
from pybricks.tools import wait, StopWatch
import umath


class GyroDrivetrain:
    """Точная платформа для FLL с гиро-PID, профилированием и защитой от пробуксовки."""

    def __init__(
        self,
        hub: PrimeHub,
        left_port: Port,
        right_port: Port,
        wheel_diameter_mm: float = 56.0,
        axle_track_mm: float = 128.0,
    ):
        self.hub = hub
        self.left = Motor(left_port, Direction.COUNTERCLOCKWISE)
        self.right = Motor(right_port, Direction.CLOCKWISE)
        self.wheel_d = wheel_diameter_mm
        self.track = axle_track_mm
        self.mm_per_deg = (umath.pi * wheel_diameter_mm) / 360.0
        self.deg_per_mm = 1.0 / self.mm_per_deg

        # Ожидание готовности и калибровки покоя IMU
        while not self.hub.imu.ready():
            wait(10)

    def reset_heading(self, angle: float = 0.0) -> None:
        self.hub.imu.reset_heading(angle)

    def heading(self) -> float:
        return self.hub.imu.heading()

    def _distance_mm(self) -> float:
        return 0.5 * (self.left.angle() + self.right.angle()) * self.mm_per_deg

    def stop_hold(self) -> None:
        self.left.hold()
        self.right.hold()

    def gyro_drive(
        self,
        distance_mm: float,
        target_heading: float = None,
        v_max: float = 350.0,      # мм/с
        v_min: float = 75.0,       # мм/с (выше порога трогания)
        accel: float = 550.0,      # мм/с^2
        decel: float = 450.0,      # мм/с^2
        kp: float = 5.5,           # (мм/с) / град
        ki: float = 0.15,          # (мм/с) / (град * с)
        kd: float = 0.45,          # (мм/с) / (град/с)
        i_limit: float = 40.0,     # ограничение интегратора (мм/с)
        slip_thresh_dps: float = 30.0,
        timeout_ms: int = 6000,
        brake: bool = True,
    ) -> float:
        """
        Прямолинейная езда по гироскопу с трапецеидальным профилем скорости
        и компенсацией пробуксовки.
        distance_mm > 0 — вперёд, < 0 — назад.
        Возвращает фактически пройденную дистанцию (мм).
        """
        if target_heading is None:
            target_heading = self.heading()

        direction = 1.0 if distance_mm >= 0 else -1.0
        target_dist = abs(distance_mm)

        self.left.reset_angle(0)
        self.right.reset_angle(0)

        watch = StopWatch()
        last_ms = watch.time()
        integral = 0.0
        prev_heading = self.heading()
        slip_scale = 1.0

        while watch.time() < timeout_ms:
            now_ms = watch.time()
            dt = max((now_ms - last_ms) / 1000.0, 0.002)
            last_ms = now_ms

            traveled = abs(self._distance_mm())
            remaining = target_dist - traveled
            if remaining <= 0.5:
                break

            # 1. Трапецеидальный (или треугольный) профиль скорости по дистанции
            v_acc = umath.sqrt(v_min * v_min + 2.0 * accel * traveled)
            v_dec = umath.sqrt(v_min * v_min + 2.0 * decel * max(remaining, 0.0))
            v_base = min(v_max * slip_scale, v_acc, v_dec)

            # 2. Детектор пробуксовки (сравнение энкодеров и IMU)
            v_l_meas = self.left.speed() * self.mm_per_deg
            v_r_meas = self.right.speed() * self.mm_per_deg
            omega_enc_dps = ((v_l_meas - v_r_meas) / self.track) * (180.0 / umath.pi)

            cur_heading = self.heading()
            omega_gyro_dps = (cur_heading - prev_heading) / dt
            prev_heading = cur_heading

            slip_err = abs(omega_enc_dps - omega_gyro_dps)
            if slip_err > slip_thresh_dps:
                # Снижаем темп, чтобы восстановить сцепление шин с матом
                slip_scale = max(0.55, slip_scale - 0.10)
                is_slipping = True
            else:
                slip_scale = min(1.0, slip_scale + 0.04)
                is_slipping = False

            # 3. PID-регулятор по углу рыскания (производная по измерению)
            err = target_heading - cur_heading
            if not is_slipping:
                integral += err * dt
                integral = max(-i_limit / max(ki, 1e-6), min(i_limit / max(ki, 1e-6), integral))

            steer_mm_s = kp * err + ki * integral - kd * omega_gyro_dps

            # Ограничиваем рулевую коррекцию, чтобы не насыщать моторы
            steer_mm_s = max(-220.0, min(220.0, steer_mm_s))

            v_cmd = direction * v_base
            v_left_dps = (v_cmd + steer_mm_s) * self.deg_per_mm
            v_right_dps = (v_cmd - steer_mm_s) * self.deg_per_mm

            self.left.run(v_left_dps)
            self.right.run(v_right_dps)
            wait(5)  # ~200 Гц контур управления

        if brake:
            self.stop_hold()
        return self._distance_mm()
```

---

## 26.3. Точные повороты в FLL: Tank Turn, Pivot Turn и Arc Turn

В FLL выбор типа поворота — не дело вкуса, а инструмент управления геометрией и сцеплением.

| Тип поворота | Радиус $R$ | Кинематика скоростей | Достоинства в FLL | Риски и ограничения |
| :--- | :---: | :--- | :--- | :--- |
| **Tank Turn** (на месте) | $R = 0$ | $v_L = -v_R$ | Минимальный габарит, разворот в тесной зоне | Максимальное боковое трение широких шин и опорных колёс |
| **Pivot Turn** (вокруг колеса) | $R = W/2$ | $v_{\text{in}} = 0$ (`hold`), $v_{\text{out}} = v$ | Точная фиксация одной стороны, предсказуемый вынос носа | Смещение центра робота на $W/2$ при повороте на $90^\circ$ |
| **Arc Turn** (по дуге) | $R > W/2$ | $\dfrac{v_{\text{in}}}{v_{\text{out}}} = \dfrac{R - W/2}{R + W/2}$ | Нет остановки, плавный заход в миссию с ходу, экономия 0.5–1 с | Требует точного знания колеи $W$ и свободного коридора |

### Кинематика поворота по дуге (Arc Turn)

Пусть робот с шириной колеи $W$ (расстояние между центрами пятен контакта левого и правого колёс) движется по окружности радиуса $R$ (измеренного от центра мгновенного вращения до геометрического центра ведущей оси) с линейной скоростью центра $v$ и угловой скоростью $\omega = v / R$.

Для **поворота налево** (левое колесо — внутреннее, правое — внешнее) радиусы их траекторий равны $R_L = R - W/2$ и $R_R = R + W/2$. Поскольку оба колеса движутся с одинаковой угловой скоростью $\omega$:

$$v_L = \omega \left(R - \frac{W}{2}\right), \qquad v_R = \omega \left(R + \frac{W}{2}\right)$$

Отсюда фундаментальное соотношение скоростей для **левого** Arc Turn:

$$\frac{v_L}{v_R} = \frac{R - W/2}{R + W/2}$$

Для **правого** Arc Turn (правое колесо — внутреннее) соотношение инвертируется:

$$\frac{v_R}{v_L} = \frac{R - W/2}{R + W/2} \iff \frac{v_L}{v_R} = \frac{R + W/2}{R - W/2}$$

Если задана максимальная скорость внешнего колеса $v_{\text{out}}$, то скорость внутреннего колеса вычисляется напрямую:

$$v_{\text{in}} = v_{\text{out}} \cdot \frac{R - W/2}{R + W/2}$$

При движении по дуге на угол $\Delta\theta$ (в радианах) центр робота проходит путь $s = R \cdot |\Delta\theta|$, но **завершать дугу в FLL всегда следует по показанию гироскопа $\theta_{\text{target}}$**, а не по энкодерам: даже 2% ошибки в измерении эффективной колеи $W_{\text{eff}}$ (из-за ширины протектора шины) дадут ошибку угла $1.8^\circ$ на каждом $90^\circ$ повороте, тогда как гироскоп замкнёт угол с точностью до $\pm 0.5^\circ$.

### Компенсация инерционного выбега (Overshoot & Coasting)

Главная причина неточных поворотов на SPIKE Prime — **инерционный выбег**. Если вращать робота со скоростью $\omega = 180\text{ град/с}$ и выдать команду `hold()` ровно в момент $\theta = \theta_{\text{target}}$, за время торможения и выборки люфта шестерён робот по инерции пролетит ещё $4^\circ\text{–}9^\circ$.

Физическая модель тормозного угла при постоянном тормозном угловом ускорении $\alpha_{\text{brake}}$:

$$\Delta \theta_{\text{brake}} = \frac{\omega^2}{2\,\alpha_{\text{brake}}}$$

На практике в PyBricks применяют двухступенчатую компенсацию:
1. **Пропорционально-корневое торможение**: по мере приближения к $\theta_{\text{target}}$ задаём угловую скорость $\omega_{\text{cmd}} = \min\!\bigl(\omega_{\max},\; \max(\omega_{\min},\; k_p \cdot |e_\theta|)\bigr)$, так что к последним $5^\circ$ робот подходит уже на ползучей скорости $\omega_{\min} \approx 25\text{–}35\text{ град/с}$.
2. **Упреждающий порог выбега (Lead Compensation)** + **фаза успокоения (Settle)**: учитываем текущую скорость $\omega_{\text{gyro}}$ через предиктор $\theta_{\text{pred}} = \theta + k_{\text{coast}} \cdot \omega_{\text{gyro}}$ (где $k_{\text{coast}} \approx 0.03\text{–}0.06\text{ с}$ подбирается экспериментально для массы вашего робота). Поворот считается завершённым только тогда, когда $|e_\theta| \le \varepsilon_{\text{tol}}$ удерживается непрерывно в течение $T_{\text{settle}} = 60\text{–}100\text{ мс}$.

### Реализация Tank, Pivot и Arc Turn на PyBricks

```python
class FLLTurns:
    """Точные повороты Tank, Pivot и Arc с компенсацией инерционного выбега."""

    def __init__(self, dt: GyroDrivetrain):
        self.dt = dt

    def tank_turn(
        self,
        target_heading: float,
        max_speed_dps: float = 360.0,
        min_speed_dps: float = 55.0,
        kp: float = 4.2,
        kd: float = 0.25,
        tol_deg: float = 0.7,
        settle_ms: int = 80,
        timeout_ms: int = 3000,
    ) -> float:
        """Разворот на месте (R = 0) с PD-доводкой и фазой успокоения."""
        watch = StopWatch()
        settle_start = None
        prev_h = self.dt.heading()
        last_ms = watch.time()

        while watch.time() < timeout_ms:
            now_ms = watch.time()
            dt = max((now_ms - last_ms) / 1000.0, 0.002)
            last_ms = now_ms

            cur_h = self.dt.heading()
            omega = (cur_h - prev_h) / dt
            prev_h = cur_h

            err = target_heading - cur_h
            if abs(err) <= tol_deg:
                self.dt.stop_hold()
                if settle_start is None:
                    settle_start = now_ms
                elif now_ms - settle_start >= settle_ms:
                    break
                wait(5)
                continue
            else:
                settle_start = None

            # PD-закон с компенсацией инерции через -kd * omega
            cmd = kp * err - kd * omega
            sign = 1.0 if cmd >= 0 else -1.0
            mag = max(min_speed_dps, min(max_speed_dps, abs(cmd)))

            self.dt.left.run(sign * mag)
            self.dt.right.run(-sign * mag)
            wait(5)

        self.dt.stop_hold()
        return self.dt.heading()

    def pivot_turn(
        self,
        target_heading: float,
        pivot_wheel: str = "left",   # "left" или "right" (неподвижное колесо)
        max_speed_dps: float = 420.0,
        min_speed_dps: float = 65.0,
        kp: float = 5.0,
        k_coast: float = 0.04,       # с, упреждение выбега
        tol_deg: float = 0.8,
        timeout_ms: int = 3000,
    ) -> float:
        """Поворот вокруг одного заблокированного колеса (R = W/2)."""
        watch = StopWatch()
        prev_h = self.dt.heading()
        last_ms = watch.time()

        # Жёстко удерживаем опорное колесо
        if pivot_wheel == "left":
            self.dt.left.hold()
            active = self.dt.right
            # Вперёд правым колесом -> нос идёт влево (уменьшение heading)
            dir_sign = -1.0
        else:
            self.dt.right.hold()
            active = self.dt.left
            # Вперёд левым колесом -> нос идёт вправо (увеличение heading)
            dir_sign = 1.0

        while watch.time() < timeout_ms:
            now_ms = watch.time()
            dt = max((now_ms - last_ms) / 1000.0, 0.002)
            last_ms = now_ms

            cur_h = self.dt.heading()
            omega = (cur_h - prev_h) / dt
            prev_h = cur_h

            # Прогноз угла с учётом инерционного выбега
            pred_err = target_heading - (cur_h + k_coast * omega)
            if abs(target_heading - cur_h) <= tol_deg and abs(omega) < 15.0:
                break

            cmd = kp * pred_err
            sign = 1.0 if cmd >= 0 else -1.0
            mag = max(min_speed_dps, min(max_speed_dps, abs(cmd)))
            active.run(dir_sign * sign * mag)
            wait(5)

        self.dt.stop_hold()
        return self.dt.heading()

    def arc_turn(
        self,
        target_heading: float,
        radius_mm: float,
        outer_speed_mm_s: float = 300.0,
        min_outer_mm_s: float = 90.0,
        forward: bool = True,
        k_coast: float = 0.035,
        timeout_ms: int = 4000,
    ) -> float:
        """
        Поворот по дуге заданного радиуса R (мм от центра робота) до target_heading.
        Соотношение скоростей: v_in / v_out = (R - W/2) / (R + W/2).
        """
        W = self.dt.track
        if radius_mm <= W / 2.0:
            raise ValueError("Для Arc Turn радиус R должен быть больше W/2")

        ratio = (radius_mm - W / 2.0) / (radius_mm + W / 2.0)
        start_h = self.dt.heading()
        turn_right = (target_heading > start_h) if forward else (target_heading < start_h)
        move_sign = 1.0 if forward else -1.0

        watch = StopWatch()
        prev_h = start_h
        last_ms = watch.time()

        while watch.time() < timeout_ms:
            now_ms = watch.time()
            dt = max((now_ms - last_ms) / 1000.0, 0.002)
            last_ms = now_ms

            cur_h = self.dt.heading()
            omega = (cur_h - prev_h) / dt
            prev_h = cur_h

            # Оставшийся угол с упреждением инерции
            rem = (target_heading - (cur_h + k_coast * omega))
            if (target_heading > start_h and rem <= 0.5) or (target_heading < start_h and rem >= -0.5):
                break

            # Плавное замедление на последних 25 градусах дуги
            decel_factor = min(1.0, abs(rem) / 25.0)
            v_out = max(min_outer_mm_s, outer_speed_mm_s * decel_factor)
            v_in = v_out * ratio

            if turn_right:
                v_l, v_r = v_out, v_in
            else:
                v_l, v_r = v_in, v_out

            self.dt.left.run(move_sign * v_l * self.dt.deg_per_mm)
            self.dt.right.run(move_sign * v_r * self.dt.deg_per_mm)
            wait(5)

        self.dt.stop_hold()
        return self.dt.heading()
```

---

## 26.4. Выравнивание робота на поле: сброс накопленной ошибки

В длинных выездах (например, поездка из левой зоны запуска к противоположному краю стола и обратно) даже идеальные `GyroDrive` и `ArcTurn` накапливают продольную и поперечную ошибку порядка $5\text{–}12\text{ мм}$. Профессиональные команды FLL **обнуляют** эту ошибку прямо посреди маршрута с помощью двух классических техник: **Line Squaring** и **Wall / Model Squaring**.

### Техника 1: Line Squaring (выравнивание по чёрно-белой границе)

Поле FLL богато прямыми чёрно-белыми линиями (обычно чёрная полоса шириной 20 мм с белыми кантами по краям). Если на передней части робота симметрично установлены два датчика цвета (левый $S_L$ и правый $S_R$) на расстоянии $B$ друг от друга, то мы можем выровнять робота **одновременно по углу и по продольной координате**, замкнув **два независимых PD-контура** — левый датчик управляет левым мотором, правый датчик управляет правым мотором.

#### Математическая модель

Пусть целевое нормализованное значение отражения на границе чёрного и белого равно $R_{\text{ref}} = 50.0$ (середина перехода). Ошибки левого и правого датчиков:

$$e_L(k) = R_{\text{norm}, L}(k) - R_{\text{ref}}, \qquad e_R(k) = R_{\text{norm}, R}(k) - R_{\text{ref}}$$

Управляющие воздействия на моторы (знак выбирается так, чтобы при нахождении датчика на белом, $e > 0$, соответствующее колесо ехало вперёд к чёрной границе, а при заезде на чёрное, $e < 0$, откатывалось назад):

$$u_L(k) = K_p \cdot e_L(k) + K_d \cdot \frac{e_L(k) - e_L(k-1)}{\Delta t}$$

$$u_R(k) = K_p \cdot e_R(k) + K_d \cdot \frac{e_R(k) - e_R(k-1)}{\Delta t}$$

Почему эта система сходится?
- Если робот повернут носом влево, левый датчик заезжает на чёрное ($e_L < 0 \Rightarrow u_L < 0$, откат назад), а правый остаётся на белом ($e_R > 0 \Rightarrow u_R > 0$, ход вперёд). Возникает восстанавливающий момент, разворачивающий робота параллельно линии.
- Когда оба датчика оказываются на границе ($|e_L| < \varepsilon$ и $|e_R| < \varepsilon$), линейная и угловая скорости зануляются.
- **Критическое условие геометрии:** датчики должны стоять **перед** (или **строго позади**) ведущей оси на одинаковом вылете, с разносом $B \ge 60\text{ мм}$. Чем больше база $B$ между датчиками, тем выше угловая точность выравнивания:

$$\Delta \theta_{\text{sq}} \approx \arctan\!\left(\frac{\Delta x_{\text{edge}}}{B}\right)$$

При погрешности определения границы $\Delta x_{\text{edge}} \approx 1.0\text{ мм}$ и базе $B = 80\text{ мм}$ точность угла составляет $\approx 0.7^\circ$!

#### Двухфазный алгоритм Line Squaring

1. **Фаза 1 (Захват границы):** робот едет к линии на умеренной скорости ($120\text{–}150\text{ мм/с}$), пока *любой* из датчиков не пересечёт порог $R_{\text{norm}} < 35$.
2. **Фаза 2 (Независимая PD-доводка):** включаются два независимых PD-контура до тех пор, пока $|e_L| \le \varepsilon$ и $|e_R| \le \varepsilon$ не выполняются одновременно в течение $T_{\text{settle}} = 120\text{ мс}$ (либо до истечения таймера безопасности `timeout_ms`). После успешного выравнивания можно обновить эталонный курс гироскопа: `hub.imu.reset_heading(known_line_angle)`.

```python
def line_square(
    dt: GyroDrivetrain,
    left_sensor,
    right_sensor,
    target_ref: float = 50.0,
    approach_speed_dps: float = 180.0,
    kp: float = 2.6,
    kd: float = 0.08,
    max_sq_dps: float = 140.0,
    tol: float = 4.0,
    settle_ms: int = 120,
    timeout_ms: int = 2500,
    known_heading: float = None,
) -> bool:
    """
    Двухфазное выравнивание по чёрно-белой границе двумя датчиками цвета.
    left_sensor / right_sensor должны иметь метод norm() -> [0..100].
    """
    watch = StopWatch()

    # Фаза 1: подход до касания линии любым датчиком (подход с белой стороны)
    while watch.time() < timeout_ms:
        if left_sensor.norm() < 35.0 or right_sensor.norm() < 35.0:
            break
        dt.left.run(approach_speed_dps)
        dt.right.run(approach_speed_dps)
        wait(5)

    # Фаза 2: независимые PD-контуры левого и правого моторов
    prev_el = left_sensor.norm() - target_ref
    prev_er = right_sensor.norm() - target_ref
    last_ms = watch.time()
    settle_start = None
    converged = False

    while watch.time() < timeout_ms:
        now_ms = watch.time()
        step_dt = max((now_ms - last_ms) / 1000.0, 0.002)
        last_ms = now_ms

        el = left_sensor.norm() - target_ref
        er = right_sensor.norm() - target_ref

        if abs(el) <= tol and abs(er) <= tol:
            dt.stop_hold()
            if settle_start is None:
                settle_start = now_ms
            elif now_ms - settle_start >= settle_ms:
                converged = True
                break
            wait(5)
            continue
        else:
            settle_start = None

        ul = kp * el + kd * (el - prev_el) / step_dt
        ur = kp * er + kd * (er - prev_er) / step_dt
        prev_el, prev_er = el, er

        ul = max(-max_sq_dps, min(max_sq_dps, ul))
        ur = max(-max_sq_dps, min(max_sq_dps, ur))

        dt.left.run(ul)
        dt.right.run(ur)
        wait(5)

    dt.stop_hold()
    if converged and known_heading is not None:
        dt.reset_heading(known_heading)
    return converged
```

### Техника 2: Wall / Mission Model Squaring (упор в бортик или модель)

Если у робота плоский задний (или передний) бампер на всю ширину шасси, самый быстрый и нечувствительный к освещению способ сбросить ошибку — **упереться в деревянный бортик стола** (или в массивную неподвижную модель миссии, закреплённую на Dual Lock).

Инженерные правила безопасного Wall Squaring:
1. **Ограничение момента (`duty_limit`)**: если ехать в бортик на 100% мощности, шины начнут пробуксовывать, робот будет «подпрыгивать» и перекашиваться, а модель миссии можно сдвинуть или сломать. Ограничиваем ШИМ на уровне `duty_limit = 35–45%`.
2. **Контроль остановки по обоим моторам**: упор завершён, когда *оба* мотора зафиксировали падение угловой скорости ниже порога (`abs(motor.speed()) < 15`) или сработал флаг `motor.stalled()` после начальной паузы разгона (`grace_ms = 200 мс`).
3. **Обязательный таймер безопасности (`timeout_ms`)**: даже если робот застрял на препятствии или не доехал до борта, алгоритм обязан выйти по таймауту (обычно $1200\text{–}1800\text{ мс}$), чтобы не сжечь весь остаток 150-секундного матча.

```python
def wall_square(
    dt: GyroDrivetrain,
    speed_dps: float = -220.0,   # < 0 для упора задним бампером, > 0 — передним
    duty_limit: int = 40,        # ограничение момента/тока (%)
    stall_speed_dps: float = 18.0,
    stall_confirm_ms: int = 120,
    grace_ms: int = 200,
    timeout_ms: int = 1800,
    known_heading: float = None,
) -> bool:
    """
    Механическое выравнивание упором в бортик или модель миссии
    с контролем остановки обоих моторов и таймером безопасности.
    """
    # Временно снижаем предел момента (скважности) для мягкого упора
    orig_l_limits = dt.left.control.limits()
    orig_r_limits = dt.right.control.limits()

    dt.left.control.limits(torque=int(orig_l_limits[2] * duty_limit / 100))
    dt.right.control.limits(torque=int(orig_r_limits[2] * duty_limit / 100))

    watch = StopWatch()
    stall_start = None
    squared = False

    dt.left.run(speed_dps)
    dt.right.run(speed_dps)

    while watch.time() < timeout_ms:
        now = watch.time()
        if now >= grace_ms:
            both_stalled = (
                (abs(dt.left.speed()) < stall_speed_dps or dt.left.stalled())
                and (abs(dt.right.speed()) < stall_speed_dps or dt.right.stalled())
            )
            if both_stalled:
                if stall_start is None:
                    stall_start = now
                elif now - stall_start >= stall_confirm_ms:
                    squared = True
                    break
            else:
                stall_start = None
        wait(10)

    dt.stop_hold()
    # Восстанавливаем штатные ограничения момента
    dt.left.control.limits(torque=orig_l_limits[2])
    dt.right.control.limits(torque=orig_r_limits[2])

    if squared and known_heading is not None:
        dt.reset_heading(known_heading)
    return squared
```

---

## 26.5. Высокоскоростной PD по линии, калибровка, активные насадки и Master-меню

### Калибровка отражённого света (Min-Max) на новом столе

Перед официальными матчами организаторы дают 5–10 минут на тренировочных столах. Команда запускает калибровочную подпрограмму: робот медленно прокатывается на 100 мм через чёрную линию, измеряет $R_{\min, i}$ и $R_{\max, i}$ для обоих датчиков и записывает 4 числа в энергонезависимую память хаба (`hub.system.storage`). При последующих запусках матчей значения считываются мгновенно, без повторной калибровки.

$$R_{\text{norm}, i} = \operatorname{clamp}\!\left(\frac{R_{\text{raw}, i} - R_{\min, i}}{R_{\max, i} - R_{\min, i}} \cdot 100,\; 0,\; 100\right)$$

```python
import ustruct
from pybricks.pupdevices import ColorSensor

class CalibratedSensor:
    """Датчик цвета с Min-Max нормализацией и сохранением в памяти хаба."""

    def __init__(self, port: Port, r_min: int = 12, r_max: int = 92):
        self.sensor = ColorSensor(port)
        self.r_min = r_min
        self.r_max = r_max

    def raw(self) -> int:
        return self.sensor.reflection()

    def norm(self) -> float:
        span = max(self.r_max - self.r_min, 1)
        val = (self.sensor.reflection() - self.r_min) * 100.0 / span
        return max(0.0, min(100.0, val))

def calibrate_and_save(hub: PrimeHub, dt: GyroDrivetrain, left_s: CalibratedSensor, right_s: CalibratedSensor):
    """Прокатка на 120 мм поперёк линии и запись калибровки в flash хаба."""
    l_min, l_max = 100, 0
    r_min, r_max = 100, 0
    dt.left.reset_angle(0)
    dt.right.reset_angle(0)
    dt.left.run(120)
    dt.right.run(120)

    while abs(dt._distance_mm()) < 120.0:
        lr, rr = left_s.raw(), right_s.raw()
        l_min, l_max = min(l_min, lr), max(l_max, lr)
        r_min, r_max = min(r_min, rr), max(r_max, rr)
        wait(5)

    dt.stop_hold()
    left_s.r_min, left_s.r_max = l_min, l_max
    right_s.r_min, right_s.r_max = r_min, r_max
    hub.system.storage(0, write=ustruct.pack("<4H", l_min, l_max, r_min, r_max))

def load_calibration(hub: PrimeHub, left_s: CalibratedSensor, right_s: CalibratedSensor):
    """Чтение сохранённой калибровки из flash хаба."""
    data = hub.system.storage(0, read=8)
    l_min, l_max, r_min, r_max = ustruct.unpack("<4H", data)
    if 0 <= l_min < l_max <= 100 and 0 <= r_min < r_max <= 100:
        left_s.r_min, left_s.r_max = l_min, l_max
        right_s.r_min, right_s.r_max = r_min, r_max
```

### Высокоскоростной PD по линии с адаптивной скоростью

В FLL следование по линии часто служит «рельсом» для гарантированного выхода на точку миссии. Вместо езды с постоянной медленной скоростью используют **адаптивный PD-регулятор**: на прямых участках (где ошибка $|e|$ мала) робот идёт на максимальной скорости $v_{\max}$, а на изгибах линии скорость автоматически снижается пропорционально $|e|$:

$$e(k) = R_{\text{norm}, L}(k) - R_{\text{norm}, R}(k) \quad \text{(для двух датчиков поверх линии)}$$

$$v_{\text{base}}(k) = \max\!\bigl(v_{\min},\; v_{\max} - k_v \cdot |e(k)|\bigr)$$

$$u(k) = K_p \cdot e(k) + K_d \cdot \frac{e(k) - e(k-1)}{\Delta t}$$

Для однодатчикового следования по кромке (когда второй датчик используется как детектор перпендикулярного перекрёстка-стопа) ошибка берётся как $e(k) = R_{\text{norm}}(k) - 50.0$, а знак $u(k)$ задаётся параметром `side` (`+1` — левая кромка, `-1` — правая кромка).

```python
def follow_line_pd(
    dt: GyroDrivetrain,
    follow_sensor: CalibratedSensor,
    stop_sensor: CalibratedSensor = None,
    distance_mm: float = 400.0,
    side: int = 1,              # +1: левая кромка чёрной линии, -1: правая
    v_max: float = 340.0,       # мм/с
    v_min: float = 120.0,       # мм/с
    kv: float = 3.5,            # снижение скорости на единицу ошибки
    kp: float = 3.2,
    kd: float = 0.14,
    stop_on_cross: bool = False,
    cross_thresh: float = 25.0,
    timeout_ms: int = 5000,
) -> float:
    """Высокоскоростной PD по кромке линии с адаптивной скоростью и стопом по перекрёстку."""
    dt.left.reset_angle(0)
    dt.right.reset_angle(0)
    watch = StopWatch()
    last_ms = watch.time()
    prev_err = follow_sensor.norm() - 50.0

    while watch.time() < timeout_ms:
        now_ms = watch.time()
        step_dt = max((now_ms - last_ms) / 1000.0, 0.002)
        last_ms = now_ms

        traveled = abs(dt._distance_mm())
        if traveled >= distance_mm:
            break
        if stop_on_cross and stop_sensor is not None and traveled > 40.0:
            if stop_sensor.norm() < cross_thresh:
                break

        err = follow_sensor.norm() - 50.0
        deriv = (err - prev_err) / step_dt
        prev_err = err

        v_base = max(v_min, v_max - kv * abs(err))
        steer = side * (kp * err + kd * deriv)

        dt.left.run((v_base + steer) * dt.deg_per_mm)
        dt.right.run((v_base - steer) * dt.deg_per_mm)
        wait(5)

    dt.stop_hold()
    return dt._distance_mm()
```

### Управление активными насадками по углу и моменту

Активные насадки в FLL приводятся средними (Medium) или большими (Large) моторами SPIKE Prime, подключёнными к переднему/заднему быстросъёмному валу («собачья кость» или шестерёнчатая муфта). Главные ошибки здесь — заклинивание механизма с проворотом 8-зубых шестерён и трата секунд на ожидание движения манипулятора.

Три инженерных приёма:
1. **Поиск механического нуля (`run_until_stalled`)**: при установке быстросъёмной насадки оператор не может выставить её с точностью до $1^\circ$. Команда `motor.run_until_stalled(speed, then=Stop.HOLD, duty_limit=35)` аккуратно доводит рычаг до механического упора, после чего `motor.reset_angle(0)` задаёт абсолютно повторяемую точку отсчёта.
2. **Ограничение момента при толкании/подъёме моделей**: задавайте `duty_limit` (обычно $30\text{–}60\%$) и неблокирующий запуск `wait=False`, контролируя либо целевой угол, либо `stalled()` + таймаут.
3. **Параллельное исполнение**: опускать или взводить манипулятор нужно **во время перегона** к миссии (`arm.run_target(500, 120, wait=False)` прямо перед вызовом `dt.gyro_drive(...)`), экономя по $0.8\text{–}1.5\text{ с}$ на каждой операции.

```python
class ActiveAttachment:
    """Безопасное управление активной насадкой по углу и моменту."""

    def __init__(self, port: Port, direction: Direction = Direction.CLOCKWISE):
        self.motor = Motor(port, direction)

    def home(self, speed_dps: int = -250, duty_limit: int = 35) -> int:
        """Калибровка нуля по механическому упору с ограничением момента."""
        angle = self.motor.run_until_stalled(speed_dps, then=Stop.HOLD, duty_limit=duty_limit)
        self.motor.reset_angle(0)
        return angle

    def move_to(
        self,
        target_deg: float,
        speed_dps: int = 450,
        duty_limit: int = 65,
        timeout_ms: int = 1800,
        wait_done: bool = True,
    ) -> bool:
        """Движение к целевому углу с защитой от заклинивания (timeout + torque limit)."""
        orig_torque = self.motor.control.limits()[2]
        self.motor.control.limits(torque=int(orig_torque * duty_limit / 100))
        self.motor.run_target(speed_dps, target_deg, then=Stop.HOLD, wait=False)

        if not wait_done:
            return True

        watch = StopWatch()
        ok = False
        while watch.time() < timeout_ms:
            if self.motor.done():
                ok = True
                break
            if watch.time() > 150 and self.motor.stalled():
                break
            wait(10)

        self.motor.hold()
        self.motor.control.limits(torque=orig_torque)
        return ok
```

### Архитектура Master-меню (6–8 запусков без перезагрузки)

Запускать отдельные файлы программ с ноутбука или перелистывать слоты штатной прошивки SPIKE на турнире — потеря 20–30 секунд и риск случайно запустить не ту программу. Стандарт де-факто на чемпионатах FLL в PyBricks — **единое Master-меню**:

- Все 6–8 выездов загружены в память хаба одним пакетом.
- Переключение между запусками — кнопками `Button.LEFT` и `Button.RIGHT`.
- Номер выбранного запуска отображается крупной цифрой/буквой на матрице $5\times 5$ (`hub.display.char()`), а цвет индикатора кнопки (`hub.light.on(color)`) визуально соответствует цвету насадки (например, зелёный — запуск №1, синий — №2, жёлтый — №3).
- Старт запуска — нажатие `Button.CENTER`.
- **Экстренное прерывание без перезагрузки**: штатно в PyBricks кнопка `Button.CENTER` завершает всю программу, вызывая `SystemExit`. Если переназначить кнопку полной остановки на `Button.BLUETOOTH` (или на одновременное нажатие двух кнопок), а `Button.CENTER` оставить как «мягкую» кнопку отмены/старта — либо ловить `SystemExit` вокруг вызова `run_fn()` — робот при неудачном старте мгновенно останавливает моторы и **возвращается в меню**, готовый к повторному пуску за 1 секунду!
- После успешного завершения запуска меню **автоматически переключается на следующий номер**, чтобы на пит-стопе пилоту оставалось только поставить насадку и нажать `CENTER`.

```mermaid
stateDiagram-v2
    [*] --> MenuIdle: "Загрузка калибровки и IMU"
    MenuIdle --> MenuIdle: "LEFT / RIGHT (смена индекса 1..7)"
    MenuIdle --> RunningMission: "CENTER (старт запуска)"
    RunningMission --> MenuIdle: "Успешное завершение (авто-индекс +1)"
    RunningMission --> SafeAbort: "Нажатие CENTER / SystemExit"
    SafeAbort --> MenuIdle: "Стоп всех моторов, индекс сохранён"
    MenuIdle --> [*]: "BLUETOOTH (выход из Master-меню)"
```

```python
from pybricks.parameters import Button, Color

def run_master_menu(hub: PrimeHub, dt: GyroDrivetrain, left_arm: ActiveAttachment, right_arm: ActiveAttachment, missions: list):
    """
    Master-меню для FLL на PyBricks.
    missions: список кортежей (символ_на_матрице, цвет_индикатора, функция_запуска).
    Кнопка CENTER запускает миссию и служит мягкой отменой (SystemExit -> возврат в меню).
    Кнопка BLUETOOTH — аварийный выход из всей программы.
    """
    # На время работы меню CENTER не убивает программу, а используется для запуска
    hub.system.set_stop_button(Button.BLUETOOTH)

    idx = 0
    n = len(missions)

    while True:
        label, color, mission_fn = missions[idx]
        hub.display.char(label)
        hub.light.on(color)

        # Ждём отпускания всех кнопок (антидребезг)
        while hub.buttons.pressed():
            wait(20)

        # Ожидание выбора пользователя
        while True:
            pressed = hub.buttons.pressed()
            if Button.RIGHT in pressed:
                idx = (idx + 1) % n
                break
            elif Button.LEFT in pressed:
                idx = (idx - 1) % n
                break
            elif Button.CENTER in pressed:
                while Button.CENTER in hub.buttons.pressed():
                    wait(10)

                # Во время выполнения миссии делаем CENTER кнопкой прерывания (SystemExit)
                hub.system.set_stop_button(Button.CENTER)
                hub.light.on(Color.WHITE)
                hub.display.off()

                aborted = False
                try:
                    dt.reset_heading(0.0)
                    mission_fn()
                except SystemExit:
                    aborted = True
                finally:
                    # Гарантированная остановка всех приводов
                    dt.left.stop()
                    dt.right.stop()
                    left_arm.motor.stop()
                    right_arm.motor.stop()
                    # Возвращаем BLUETOOTH как кнопку выхода из меню
                    hub.system.set_stop_button(Button.BLUETOOTH)

                if aborted:
                    # Краткий красный сигнал — остаёмся на том же запуске для повтора
                    hub.light.on(Color.RED)
                    wait(250)
                else:
                    # Успех — автоматически переходим к следующему запуску
                    idx = (idx + 1) % n
                break
            wait(20)
```

---

## 26.6. Разбор 6 типичных ошибок команд на FLL

| № | Типичная ошибка (симптом на турнире) | Физическая / алгоритмическая причина | Инженерное исправление |
| :-: | :--- | :--- | :--- |
| **1** | **«Дома всё идеально, а на турнире робот уходит в сторону на 4 см»** | Отсутствие сброса ошибки на длинном маршруте; ручная погрешность установки $\Delta\theta_0 = 2^\circ$ умножается на плечо $L = 1200\text{ мм}$. | Использовать механический кондуктор (Launch Jig) по бортику + вставлять `wall_square` или `line_square` каждые $700\text{–}900\text{ мм}$. |
| **2** | **«Line Squaring бесконечно дёргается на месте или уезжает с линии»** | Использованы сырые значения `reflection()` без Min-Max калибровки под прожекторы арены, либо слишком высок $K_p$ при нулевом $K_d$. | Калибровать `r_min`/`r_max` на столе турнира, закрыть датчики светозащитной юбкой, добавить $D$-составляющую и зону допуска `tol = 4.0`. |
| **3** | **«На новом столе повороты стабильно перелетают на 5°–8°»** | В коде поворота нет упреждения инерционного выбега и нет фазы торможения; резкое `hold()` с высокой скорости проскальзывает на пыльном мате. | Внедрить корневое/линейное снижение скорости перед целью, предиктор `k_coast * omega` и проверку `settle_ms` до выхода из функции. |
| **4** | **«Робот завис у миссии и сжёг оставшиеся 40 секунд матча»** | Вызов блокирующего `motor.run_target(..., wait=True)` на активной насадке без таймаута: насадка упёрлась в модель миссии за $3^\circ$ до цели и бесконечно ждёт завершения. | Всегда использовать неблокирующий запуск `wait=False` + цикл с `timeout_ms` и проверкой `motor.stalled()`, а также `duty_limit` для защиты шестерён. |
| **5** | **«Во второй половине матча робот стал недоезжать и срывать миссии»** | Использование прямого ШИМ (`motor.dc()`) вместо замкнутого скоростного контура (`motor.run()`) при просадке батареи с 8.3 В до 7.4 В, либо перегрев/дрейф IMU из-за старта без `imu.ready()`. | Управлять тягой через `motor.run()`, всегда ждать `hub.imu.ready()` при включении хаба, а перед важным матчем ставить аккумулятор с зарядом $\ge 85\%$. |
| **6** | **«Команда не успела запустить последние 2 миссии»** | Перезагрузка слотов или поиск файлов на хабе между заездами, медленные штифтовые крепления насадок и последовательная работа насадок (сначала приехал, потом 2 секунды опускает рычаг). | Внедрить Master-меню с автопереходом индекса и мягкой отменой, перейти на Drop-On насадки и запускать позиционирование насадок параллельно с `gyro_drive`. |

---

## 26.7. Практические задачи

### Задача 1. Бюджет ошибки ручной установки и кондуктор
Робот стартует из левой зоны запуска и едет по прямой по гироскопу к модели миссии, расположенной на расстоянии $L = 1350\text{ мм}$. Пассивная воронка захвата допускает суммарное поперечное отклонение не более $|\Delta y_{\max}| = 14\text{ мм}$.
1. Какую максимальную угловую ошибку установки $\Delta \theta_{0,\max}$ (в градусах) может допустить оператор, если линейная ошибка установки составляет $|\Delta y_0| = 3\text{ мм}$?
2. Насколько длинной должна быть упорная грань кондуктора (Launch Jig), чтобы при зазоре у одного края $1.5\text{ мм}$ угловая ошибка гарантированно не превышала найденное значение $\Delta \theta_{0,\max}$?

### Задача 2. Расчёт трапецеидального и треугольного профиля скорости
Для функции `gyro_drive` заданы параметры: $v_{\min} = 80\text{ мм/с}$, $v_{\max} = 400\text{ мм/с}$, $a_{\text{acc}} = 600\text{ мм/с}^2$, $a_{\text{dec}} = 450\text{ мм/с}^2$.
1. Найдите минимальную дистанцию $D_{\text{crit}}$, при которой робот успевает разогнаться до $v_{\max}$ и затормозить до $v_{\min}$ (граница между треугольным и трапецеидальным профилем).
2. Вычислите пиковую скорость $v_{\text{peak}}$ робота на коротком перегоне длиной $D = 200\text{ мм}$ и оцените время прохождения этого участка.

### Задача 3. Проектирование поворота по дуге (Arc Turn)
Робот имеет диаметр колёс $D_w = 56\text{ мм}$ и ширину колеи $W = 132\text{ мм}$. Ему нужно выполнить правый поворот по дуге на $90^\circ$ с радиусом по центру шасси $R = 260\text{ мм}$, при максимальной скорости внешнего колеса $v_{\text{out}} = 320\text{ мм/с}$.
1. Рассчитайте линейные скорости $v_L$ и $v_R$ (в мм/с) и угловые скорости моторов $\omega_L, \omega_R$ (в град/с) на участке установившегося движения.
2. Найдите длины дуг $s_L$ и $s_R$ (в мм), которые пройдёт каждое колесо, и оцените угловую ошибку поворота (в градусах), если бы команда останавливала дугу по энкодерам без гироскопа, а реальная эффективная колея $W_{\text{eff}}$ из-за ширины шин оказалась больше расчётной на $4\text{ мм}$.

### Задача 4. Точность выравнивания Line Squaring
Два датчика цвета установлены спереди робота на расстоянии $B = 96\text{ мм}$ друг от друга. После Min-Max калибровки на новом столе крутизна перехода чёрно-белой границы составляет $8.5\text{ ед./мм}$ (в нормализованной шкале $[0..100]$).
1. При допуске сходимости `tol = 4.0` ед. по каждому датчику вычислите максимальную возможную угловую погрешность выравнивания $\Delta \theta_{\max}$ (в градусах) в наихудшем случае (когда один датчик имеет ошибку $+4.0$, а другой $-4.0$).
2. На сколько миллиметров сместится робот в сторону на последующем перегоне длиной $L = 900\text{ мм}$ при этой наихудшей погрешности, и как изменится результат, если разнести датчики до $B = 128\text{ мм}$?

### Задача 5. Расчёт безопасного момента и таймаута активной насадки
Активный манипулятор FLL приводится средним мотором SPIKE Prime через повышающую момент редукцию $i = 3:1$ (ведущая шестерня 12 зубьев, ведомая 36 зубьев). Максимальный момент удержания (stall torque) среднего мотора на валу составляет $\tau_{\max} \approx 180\text{ мН}\cdot\text{м}$, а КПД пластиковой передачи LEGO $\eta \approx 0.85$. Рычаг длиной $r = 120\text{ мм}$ должен поднять груз модели миссии, требующий силы $F_{\text{load}} = 2.2\text{ Н}$ на конце рычага, и повернуть рычаг на $75^\circ$ со скоростью вала мотора $360\text{ град/с}$.
1. Какой минимальный процент `duty_limit` необходим, чтобы уверенно поднять груз с запасом по моменту $1.4\times$?
2. Рассчитайте номинальное время поворота рычага на $75^\circ$ (с учётом редукции $3:1$) и выберите обоснованное значение защитного таймера `timeout_ms` для функции `ActiveAttachment.move_to()`.
