# Глава 25. Мастерство управления в VEX V5 (PROS C++, VEXcode, LemLib)

Соревнования **VEX Robotics Competition (V5RC и VEXU)** предъявляют уникальные требования к инженеру по системам управления. Робот работает на поле размером $12 \times 12\text{ футов}$ ($3.66 \times 3.66\text{ м}$) с мягким покрытием из пенополиэтиленовых плиток, в условиях жёсткого лимита суммарной мощности приводов (**88 Вт** в V5RC) и плотного силового контакта с соперниками. За 15 секунд автономного периода в матче (или 60 секунд в **Autonomous Skills**) робот должен выполнить десятки манёвров с точностью до $1\text{–}2\text{ см}$ и $1^\circ$, несмотря на пробуксовку колёс, упругость покрытия, нагрев моторов и разброс давления в пневмосистеме.

В отличие от FRC, где основные контуры работают на 1 кГц внутри контроллеров моторов, в VEX V5 вычислительным центром служит **V5 Robot Brain** (двухъядерный ARM Cortex-A9 под управлением VEXos), общающийся с периферией по шине **Smart Ports (RS-485)** с базовым периодом обновления **10 мс (100 Гц)**. Главный выбор программного стека на соревнованиях высокого уровня — **PROS C++** (Purdue Robotics Operating System, открытое ядро на базе FreeRTOS) в связке с библиотекой управления движением **LemLib** либо собственным шаблонным стеком; для начального и среднего уровня также широко применяется **VEXcode Pro V5 / VEXcode V5** (C++ API `vex::motor`, `vex::inertial`).

В этой главе мы разберём всю вертикаль управления VEX V5: от физики V5 Smart Motors и 10-миллисекундного цикла VEXos до дуговой одометрии на tracking wheels, контроллеров `MoveToPoint` и **Boomerang (LemLib)**, управления маховиками, подъёмниками с гравитационной компенсацией и пневматикой.

---

## 25.1. Аппаратная платформа VEX V5: моторы, сенсоры и тайминг

### V5 Smart Motors: 11 Вт против 5.5 Вт и выбор картриджей

Каждый порт V5 Brain способен питать один мотор, но правила V5RC ограничивают суммарную номинальную мощность всех моторов на роботе значением **88 Вт**. Инженер может комбинировать моторы двух классов:
- **11W V5 Smart Motor** (основной привод: шасси, тяжёлые подъёмники, маховики) — сменный внутренний планетарный редуктор (картридж), ток отсечки **2.5 А**, встроенный оптический энкодер и датчик температуры;
- **5.5W V5 Smart Motor (EXP)** (вспомогательные механизмы: лёгкий интейк, захват, механизм Lady Brown) — фиксированный редуктор 200 RPM, ток отсечки **1.25 А**, масса вдвое ниже, а в лимите мощности два мотора 5.5 Вт заменяют один 11 Вт (например, популярная конфигурация: 6 × 11 Вт на шасси + 1 × 11 Вт на интейк + 2 × 5.5 Вт на рычаг и вспомогательный узел).

| Мотор / картридж | Передаточное число | Холостой ход $\omega_0$, RPM | Момент удержания $\tau_{\text{stall}}$, Н·м | Тик/оборот энкодера | Ток отсечки, А | Типичное применение |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **11W Red (Torque)** | 36:1 | 100 | 2.10 | 1800 | 2.5 | Тяжёлые рычаги, подъёмники, зацепы (hang) |
| **11W Green (Standard)** | 18:1 | 200 | 1.05 | 900 | 2.5 | Универсальный привод, прямой интейк |
| **11W Blue (Speed)** | 6:1 | 600 | 0.35 | 300 | 2.5 | 6-моторное шасси (через внешние шестерни 360/450 RPM), маховики |
| **5.5W EXP** | 18:1 | 200 | 0.52 | 900 | 1.25 | Лёгкие механизмы, верхний конвейер, 1-моторный рычаг |

### Кривые момента, мощности и тепловой троттлинг

В отличие от классического коллекторного мотора постоянного тока (где момент падает линейно от $\tau_{\text{stall}}$ до нуля по мере роста скорости), встроенный микроконтроллер V5 Smart Motor аппаратно ограничивает ток на уровне $I_{\max} = 2.5\text{ А}$ (для 11 Вт). В результате механическая характеристика состоит из двух участков:
1. **Зона ограничения тока ($0 \le \omega \le 0.5\,\omega_0$):** крутящий момент держится на плоском плато $\tau(\omega) \approx \tau_{\text{stall}}$, а механическая мощность линейно растёт: $P(\omega) = \tau_{\text{stall}} \cdot \omega$.
2. **Зона ограничения напряжения ($0.5\,\omega_0 < \omega \le \omega_0$):** противо-ЭДС начинает ограничивать ток, момент падает линейно к нулю, а мощность достигает пика $\approx 11\text{ Вт}$ в окрестности $50\text{–}65\%$ от холостого хода.

Критическая особенность V5 — **ступенчатый тепловой троттлинг (Thermal Throttling)**, зашитый в прошивку мотора. Как только температура обмоток превышает $55^\circ\text{C}$, контроллер принудительно режет максимальный ток:
- $T < 55^\circ\text{C}$: $100\%$ тока ($2.5\text{ А}$);
- $55^\circ\text{C} \le T < 60^\circ\text{C}$: $50\%$ тока ($1.25\text{ А}$);
- $60^\circ\text{C} \le T < 65^\circ\text{C}$: $25\%$ тока ($0.625\text{ А}$);
- $65^\circ\text{C} \le T < 70^\circ\text{C}$: $12.5\%$ тока ($0.3125\text{ А}$);
- $T \ge 70^\circ\text{C}$: мотор полностью отключается ($0\text{ А}$).

Внутриавтономная телеметрия температуры моторов (вывод на экран V5 Brain или контроллер оператора) обязательна: если шасси нагрелось до $55^\circ\text{C}$ на тренировке перед матчем, момент разгона падает вдвое, и все тайминги автонома рассыпаются.

### Управление напряжением (`move_voltage`) против встроенного PID (`move_velocity`)

Прошивка V5 Smart Motor имеет встроенный контур управления скоростью (`motor.move_velocity(rpm)` в PROS или `Motor.spin(fwd, rpm, vex::rpm)` в VEXcode). Однако при построении собственных регуляторов шасси (и внутри **LemLib**) встроенный PID мотора **необходимо полностью обходить**, подавая напряжение напрямую через `motor.move_voltage(mv)` в диапазоне $[-12000,\; +12000]\text{ мВ}$ (либо `Motor.spin(fwd, volts, vex::volt)` в VEXcode).

Причины три:
1. **Каскадная нестабильность:** если ваш внешний контроллер шасси (100 Гц) выдаёт команду скорости во внутренний PID мотора, два интегратора и скрытый slew-rate прошивки начинают конфликтовать, вызывая фазовое запаздывание и раскачку.
2. **Независимость от заряда батареи:** команда `move_voltage(12000)` стабилизирует подаваемое на обмотку напряжение (пока батарея V5 выдаёт $\ge 12.0\text{ В}$, а литий-железо-фосфатная батарея V5 держит $12.8\text{–}13.2\text{ В}$ почти на всём интервале разряда).
3. **Точное моделирование feedforward:** напряжение напрямую связано с ускорением и скоростью через уравнение двигателя:
   $$u = k_S \operatorname{sign}(v) + k_V v + k_A a$$

### Ключевые сенсоры V5 и цикл 10 мс

- **V5 Inertial Sensor (IMU):** 6-осевой MEMS-модуль (3-осевой гироскоп + 3-осевой акселерометр) с внутренним фильтром ориентации. После вызова `imu.reset()` требует **2–3 секунды полной неподвижности** для оценки смещения нуля (bias). Даже исправный IMU имеет систематическую ошибку масштаба порядка $0.5\text{–}1.5\%$ (при физическом повороте на $360^\circ$ датчик может показать $357^\circ$ или $363^\circ$), поэтому в серьёзных командах всегда вводят поправочный коэффициент `imuScale`.
- **V5 Rotation Sensor:** бесконтактный магнитный энкодер на эффекте Холла с разрешением **$0.01^\circ$** ($36\,000\text{ сантиградусов}$ на оборот). Поддерживает два режима: `get_position()` (накопленный многооборотный угол для tracking wheels) и `get_angle()` (абсолютный угол в диапазоне $[0,\; 36000)$ для рычагов и подъёмников, сохраняющий ноль после перезагрузки). По умолчанию обновляется каждые 20 мс, но вызов `rot.set_data_rate(5)` снижает период до **5 мс**.
- **V5 Optical Sensor & Distance Sensor:** оптический датчик измеряет тон (Hue $0\text{–}360^\circ$) и близость объекта (0–255) с управляемой белой подсветкой (`set_led_pwm(100)`) — основа автоматической сортировки игровых элементов по цвету. Лазерный дальномер (Time-of-Flight, 20–2000 мм, точность $\pm 15\text{ мм}$) используется как для детекции захвата, так и для **коррекции одометрии по бортам поля** в Autonomous Skills.

```mermaid
flowchart LR
    subgraph Hardware["Шина Smart Ports (RS-485, 10 мс)"]
        IMU["V5 IMU (10 мс)"]
        ROT["V5 Rotation Sensors (5 мс)"]
        OPT["Optical / Distance"]
        MOT["V5 Smart Motors (move_voltage)"]
    end

    subgraph Brain["V5 Brain — FreeRTOS (PROS C++)"]
        ODOM["Задача одометрии (10 мс, delay_until)"]
        POSE[("Pose (x, y, theta) + Mutex")]
        CTRL["Контроллер движения (MoveToPoint / Boomerang)"]
        MECH["Задача механизмов (Arm PID / TBH / Color Sort)"]
    end

    IMU --> ODOM
    ROT --> ODOM
    ODOM --> POSE
    POSE --> CTRL
    CTRL -->|"мВ (-12000..12000)"| MOT
    OPT --> MECH
    MECH -->|"мВ / Пневматика"| MOT
```

> **Правило жёсткого тайминга в PROS:** никогда не пишите просто `pros::delay(10)` в задачах одометрии и PID, если тело цикла занимает заметное время. Используйте `pros::Task::delay_until(&now, 10)` — функция гарантирует постоянный период $\Delta t = 10\text{ мс}$ без накопления фазового дрейфа.

---

## 25.2. Одометрия на tracking wheels: дуговое интегрирование и калибровка

Одометрия по встроенным энкодерам приводных моторов шасси в VEX V5 ненадёжна: при резких стартах, торможениях и столкновениях на мягких плитках приводные колёса пробуксовывают, накапливая ошибку в десятки сантиметров за несколько секунд. Решением служат **неприводные измерительные колёса (tracking wheels)** — компактные omni-колёса диаметром $2.0''$ ($50.8\text{ мм}$) или $2.75''$ ($69.85\text{ мм}$), подпружиненные к полу и соединённые с датчиками **V5 Rotation Sensor**.

### Сравнение конфигураций (1 / 2 / 3 колеса)

| Конфигурация | Состав сенсоров | Плюсы | Минусы |
| :--- | :--- | :--- | :--- |
| **1 колесо + IMU** | 1 продольное колесо + V5 IMU | Минимум места на днище | Не видит боковой снос (drift) при ударах и резких дугах |
| **2 колеса + IMU** | 1 продольное + 1 поперечное + V5 IMU | **Золотой стандарт V5RC**: компактно, фиксирует боковой снос, точный курс от IMU | Зависит от калибровки и дрейфа IMU |
| **3 колеса (+ IMU опционально)** | 2 продольных ($L, R$) + 1 поперечное ($S$) | Полностью автономна, курс считается из $(L, R)$ или сливается с IMU | Занимает много места под шасси, сложнее выдержать параллельность |

### Математика дугового интегрирования (Arc Integration)

Будем использовать стандартную правую декартову систему координат поля: ось $+X$ направлена вправо, ось $+Y$ — вперёд, угол $\theta$ отсчитывается **против часовой стрелки** от оси $+X$ (в библиотеке LemLib принят компасный угол по часовой стрелке от $+Y$, что эквивалентно замене $\sin \leftrightarrow \cos$ и знаку $\Delta\theta$).

На каждом шаге цикла $k$ ($\Delta t = 10\text{ мс}$) вычисляем приращения пути каждого измерительного колеса по разности показаний Rotation Sensor в сантиградусах:

$$\Delta d_i = \frac{\Delta \text{cdeg}_i}{36000} \cdot \pi D_w$$

где $D_w$ — эффективный диаметр измерительного колеса. Обозначим приращения:
- $\Delta L, \Delta R$ — левое и правое продольные колёса (в 2-колёсной схеме используется одно продольное колесо $\Delta V$ со смещением $o_v$ от центра вращения);
- $\Delta S$ — поперечное колесо со смещением $o_h$ от центра вращения (положительно, если колесо смещено **вперёд** от центра вдоль локальной оси $+y_{\text{loc}}$, и отрицательно, если смещено назад).

Приращение угла курса $\Delta\theta$:
- для **3-колёсной** схемы без IMU (расстояние между продольными колёсами $W = s_L + s_R$):
  $$\Delta\theta = \frac{\Delta R - \Delta L}{W}$$
- для **2-колёсной** схемы с IMU (предпочтительно):
  $$\Delta\theta = -(\theta_{\text{IMU}, k} - \theta_{\text{IMU}, k-1}) \cdot \text{imuScale}$$
  (знак минус переводит компасный угол V5 IMU по часовой стрелке в математический угол против часовой стрелки).

Предположим, что за 10 мс робот движется по дуге окружности постоянного радиуса. Тогда в локальной системе координат робота (где $x_{\text{loc}}$ — вправо, $y_{\text{loc}}$ — вперёд) перемещение центра робота выражается через **хорду дуги**:

- Если $|\Delta\theta| < 10^{-6}$ (прямолинейное движение, избегаем деления на ноль):
  $$\Delta x_{\text{loc}} = \Delta S, \qquad \Delta y_{\text{loc}} = \Delta V$$
- Если $|\Delta\theta| \ge 10^{-6}$:
  $$\Delta x_{\text{loc}} = 2 \sin\!\left(\frac{\Delta\theta}{2}\right) \left(\frac{\Delta S}{\Delta\theta} + o_h\right)$$
  $$\Delta y_{\text{loc}} = 2 \sin\!\left(\frac{\Delta\theta}{2}\right) \left(\frac{\Delta V}{\Delta\theta} + o_v\right)$$
  *(В 3-колёсной схеме вместо $\frac{\Delta V}{\Delta\theta} + o_v$ берут $\frac{\Delta L + \Delta R}{2\Delta\theta}$, если колёса симметричны, либо $\frac{\Delta R}{\Delta\theta} - s_R$).*

Перевод локального смещения в глобальную систему координат поля выполняется поворотом на **средний угол** $\theta_{\text{avg}} = \theta_{k-1} + \frac{\Delta\theta}{2}$:

$$\Delta X = \Delta y_{\text{loc}} \cos(\theta_{\text{avg}}) + \Delta x_{\text{loc}} \sin(\theta_{\text{avg}})$$
$$\Delta Y = \Delta y_{\text{loc}} \sin(\theta_{\text{avg}}) - \Delta x_{\text{loc}} \cos(\theta_{\text{avg}})$$

$$X_k = X_{k-1} + \Delta X, \qquad Y_k = Y_{k-1} + \Delta Y, \qquad \theta_k = \theta_{k-1} + \Delta\theta$$

### Процедура физической калибровки параметров

CAD-размеры всегда отличаются от реальных на $1\text{–}3\text{ мм}$ из-за деформации мягкой резины роликов и люфтов подшипников. Калибровка проводится в три шага:

1. **Калибровка `imuScale` (или `trackWidth`):** прижмите робот к жёсткой направляющей на полу, обнулите датчики, аккуратно проверните робот на месте ровно на **10 полных оборотов** ($3600^\circ = 20\pi\text{ рад}$) и снова прижмите к направляющей.
   $$\text{imuScale} = \frac{3600.0}{\theta_{\text{IMU, measured}}}, \qquad W_{\text{eff}} = \frac{\Delta R_{\text{total}} - \Delta L_{\text{total}}}{20\pi}$$
2. **Калибровка `horizontalOffset` ($o_h$) и `verticalOffset` ($o_v$):** в том же тесте на 10 оборотов на месте центр робота остаётся неподвижным ($\Delta x_{\text{loc}} = 0, \Delta y_{\text{loc}} = 0$). Следовательно, показания колёс напрямую дают их точные плечи:
   $$o_h = -\frac{\Delta S_{\text{total}}}{\Delta\theta_{\text{total}}}, \qquad o_v = -\frac{\Delta V_{\text{total}}}{\Delta\theta_{\text{total}}}$$
3. **Калибровка эффективного диаметра колеса $D_w$:** прокатите робот по прямой вдоль рулетки на расстояние $L_{\text{true}} = 2400\text{ мм}$ ($96''$) и сравните с измеренным $L_{\text{meas}}$:
   $$D_{w,\text{eff}} = D_{w,\text{nom}} \cdot \frac{L_{\text{true}}}{L_{\text{meas}}}$$

### Полный код задачи одометрии на C++ (PROS 4)

```cpp
#include "pros/imu.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include <cmath>
#include <memory>

struct Pose {
    double x = 0.0;      // метры (или дюймы, единообразно во всей программе)
    double y = 0.0;
    double theta = 0.0;  // радианы, 0 вдоль +X, CCW положительно
};

class Odometry {
public:
    struct Config {
        double wheelDiameter;     // эффективный диаметр tracking wheel, м
        double verticalOffset;    // o_v: смещение продольного колеса влево(+) / вправо(-) от центра, м
        double horizontalOffset;  // o_h: смещение поперечного колеса вперёд(+) / назад(-) от центра, м
        double trackWidth;        // W: база между L и R колёсами (для 3-wheel), м
        double imuScale = 1.0;    // поправочный коэффициент масштаба IMU
        bool useImu = true;
    };

    Odometry(pros::Rotation* vertL, pros::Rotation* vertR,
             pros::Rotation* horiz, pros::Imu* imu, Config cfg)
        : vertL_(vertL), vertR_(vertR), horiz_(horiz), imu_(imu), cfg_(cfg) {}

    void start() {
        if (vertL_) { vertL_->set_data_rate(5); vertL_->reset_position(); }
        if (vertR_) { vertR_->set_data_rate(5); vertR_->reset_position(); }
        if (horiz_) { horiz_->set_data_rate(5); horiz_->reset_position(); }

        prevL_ = readDist(vertL_);
        prevR_ = readDist(vertR_);
        prevS_ = readDist(horiz_);
        prevImuRad_ = readImuRad();

        task_ = std::make_unique<pros::Task>([this]() { this->loop(); });
    }

    Pose getPose() {
        mutex_.take();
        Pose p = pose_;
        mutex_.give();
        return p;
    }

    void setPose(double x, double y, double thetaRad) {
        mutex_.take();
        pose_ = {x, y, thetaRad};
        mutex_.give();
    }

private:
    static constexpr double PI = 3.14159265358979323846;

    double readDist(pros::Rotation* sensor) const {
        if (!sensor) return 0.0;
        // get_position() возвращает сантиградусы (36000 = 1 оборот)
        return (static_cast<double>(sensor->get_position()) / 36000.0) * PI * cfg_.wheelDiameter;
    }

    double readImuRad() const {
        if (!imu_) return 0.0;
        // V5 IMU: get_rotation() растёт по часовой стрелке -> инвертируем для CCW
        return -imu_->get_rotation() * cfg_.imuScale * (PI / 180.0);
    }

    void loop() {
        uint32_t now = pros::millis();
        while (true) {
            const double curL = readDist(vertL_);
            const double curR = readDist(vertR_);
            const double curS = readDist(horiz_);
            const double curImu = readImuRad();

            const double dL = curL - prevL_;
            const double dR = curR - prevR_;
            const double dS = curS - prevS_;

            double dTheta = 0.0;
            if (cfg_.useImu && imu_) {
                dTheta = curImu - prevImuRad_;
            } else if (vertL_ && vertR_ && cfg_.trackWidth > 1e-6) {
                dTheta = (dR - dL) / cfg_.trackWidth;
            }

            // Выбор продольного приращения: 3-колёсная (среднее L и R) или 2-колёсная (только vertL_)
            const double dV = (vertL_ && vertR_) ? 0.5 * (dL + dR) : dL;
            const double oV = (vertL_ && vertR_) ? 0.0 : cfg_.verticalOffset;

            double localX = 0.0;
            double localY = 0.0;
            if (std::fabs(dTheta) < 1e-6) {
                localX = dS;
                localY = dV;
            } else {
                const double chordFactor = 2.0 * std::sin(dTheta * 0.5);
                localX = chordFactor * (dS / dTheta + cfg_.horizontalOffset);
                localY = chordFactor * (dV / dTheta + oV);
            }

            mutex_.take();
            const double avgTheta = pose_.theta + 0.5 * dTheta;
            const double cosA = std::cos(avgTheta);
            const double sinA = std::sin(avgTheta);

            pose_.x += localY * cosA + localX * sinA;
            pose_.y += localY * sinA - localX * cosA;
            pose_.theta += dTheta;
            mutex_.give();

            prevL_ = curL;
            prevR_ = curR;
            prevS_ = curS;
            prevImuRad_ = curImu;

            pros::Task::delay_until(&now, 10); // Строгий период 10 мс
        }
    }

    pros::Rotation* vertL_;
    pros::Rotation* vertR_;
    pros::Rotation* horiz_;
    pros::Imu* imu_;
    Config cfg_;

    Pose pose_;
    pros::Mutex mutex_;
    std::unique_ptr<pros::Task> task_;

    double prevL_ = 0.0, prevR_ = 0.0, prevS_ = 0.0, prevImuRad_ = 0.0;
};
```

---

## 25.3. Lateral + Angular PID для движения к точке (`MoveToPoint`)

Для дифференциального шасси (Tank Drive, стандарт VEX V5) движение к целевой точке $(x_t, y_t)$ разделяют на два независимых PID-контура:
1. **Линейный контур (Lateral PID):** управляет поступательной скоростью $u_{\text{lin}}$ по расстоянию до цели $d = \sqrt{(x_t - x)^2 + (y_t - y)^2}$.
2. **Угловой контур (Angular PID):** управляет скоростью разворота $u_{\text{ang}}$ по угловой ошибке $\alpha$ между текущим курсом робота $\theta$ и направлением на цель $\theta_{\text{target}} = \text{atan2}(y_t - y,\; x_t - x)$.

### Косинусное масштабирование и приоритет угловой скорости

Если робот стоит перпендикулярно к цели ($\alpha = 90^\circ$), подача полного линейного сигнала $u_{\text{lin}}$ заставит его описать широкую петлю мимо точки. Умножение линейной команды на $\cos(\alpha)$ решает эту проблему:

$$u_{\text{lin, scaled}} = u_{\text{lin}} \cdot \cos(\alpha)$$

При $\alpha = 90^\circ$ линейная тяга равна нулю — робот сначала разворачивается к цели. При движении задним ходом (`forwards = false`) к курсу робота прибавляют $\pi$, а знак $u_{\text{lin}}$ инвертируют.

Вторая критическая проблема — **насыщение приводов (Desaturation)**. Пусть максимальное напряжение $u_{\max} = 12000\text{ мВ}$. Если линейный PID требует $12000\text{ мВ}$, а угловой PID требует $3000\text{ мВ}$ для удержания курса, наивное ограничение (`clamp(u_lin + u_ang, -12000, 12000)`) обрежет правый борт до $12000$, оставив разность бортов вдвое меньше требуемой, и робот потеряет управляемость по курсу. Правильное решение — **приоритет угловой скорости**:

$$u_{\text{ang}} \leftarrow \operatorname{clamp}(u_{\text{ang}},\; -u_{\max},\; u_{\max})$$
$$u_{\text{lin}} \leftarrow \operatorname{clamp}\!\left(u_{\text{lin}},\; -(u_{\max} - |u_{\text{ang}}|),\; u_{\max} - |u_{\text{ang}}|\right)$$
$$u_L = u_{\text{lin}} - u_{\text{ang}}, \qquad u_R = u_{\text{lin}} + u_{\text{ang}}$$

*(Знаки $\mp u_{\text{ang}}$ соответствуют математическому углу CCW: положительный поворот влево увеличивает правый борт и уменьшает левый.)*

### Slew Rate, зона ближнего подъезда и Exit Conditions

- **Slew Rate Limiter:** ограничивает изменение линейной команды $|\Delta u_{\text{lin}}| \le \Delta u_{\text{slew}}$ за один шаг 10 мс (например, $400\text{–}800\text{ мВ/тик}$). Устраняет пробуксовку и «козление» (wheelie) на старте, сохраняя точность одометрии.
- **Зона ближнего подъезда (`close`):** когда расстояние $d < d_{\text{close}}$ (обычно $0.18\text{–}0.20\text{ м}$, т. е. $7.5''$), функция $\text{atan2}$ становится сингулярной — малейшее боковое смещение на $5\text{ мм}$ меняет целевой угол на $90^\circ$, и робот начинает «дёргаться» на финише. При входе в зону `close` угловая команда замораживается ($u_{\text{ang}} = 0$), а робот доезжает остаток пути по проекции $\cos(\alpha)$.
- **Условия выхода (Exit Conditions, схема LemLib):** робот завершает манёвр при срабатывании любого из четырёх условий:

| Параметр | Типичное значение (Lateral) | Типичное значение (Angular) | Назначение |
| :--- | :---: | :---: | :--- |
| `smallError` / `smallErrorTimeout` | $0.025\text{ м}$ ($1''$) / $100\text{ мс}$ | $1^\circ$ / $100\text{ мс}$ | Точное удержание на цели |
| `largeError` / `largeErrorTimeout` | $0.075\text{ м}$ ($3''$) / $500\text{ мс}$ | $3^\circ$ / $500\text{ мс}$ | Страховка от мелких осцилляций на трении |
| `earlyExitRange` + `minSpeed` | $0.15\text{–}0.30\text{ м}$ / $4000\text{ мВ}$ | $10^\circ\text{–}15^\circ$ | **Motion Chaining**: плавный переход к следующей точке без остановки |
| `timeout` | $1500\text{–}3000\text{ мс}$ | $800\text{–}1500\text{ мс}$ | Жёсткая защита от зависания при столкновении |

### Реализация PID, ExitCondition и `moveToPoint` на C++ (PROS)

```cpp
#include "pros/motor_group.hpp"
#include <algorithm>
#include <cmath>

inline double wrapAngle(double rad) {
    constexpr double PI = 3.14159265358979323846;
    while (rad > PI)  rad -= 2.0 * PI;
    while (rad < -PI) rad += 2.0 * PI;
    return rad;
}

class PIDController {
public:
    struct Gains {
        double kP, kI, kD;
        double antiWindupRange = 0.0; // интегрируем только при |error| < antiWindupRange
        double slewRate = 0.0;        // макс. изменение выхода за шаг (0 = выкл)
    };

    explicit PIDController(Gains g) : g_(g) {}

    void reset() {
        integral_ = 0.0;
        prevError_ = 0.0;
        prevOutput_ = 0.0;
        firstStep_ = true;
    }

    double update(double error, double dt = 0.01) {
        // Интегральная составляющая с антивиндапом и сбросом при переходе через ноль
        if (g_.antiWindupRange > 0.0 && std::fabs(error) < g_.antiWindupRange) {
            integral_ += error * dt;
        }
        if ((error > 0.0 && prevError_ < 0.0) || (error < 0.0 && prevError_ > 0.0)) {
            integral_ = 0.0;
        }

        const double derivative = firstStep_ ? 0.0 : (error - prevError_) / dt;
        firstStep_ = false;
        prevError_ = error;

        double out = g_.kP * error + g_.kI * integral_ + g_.kD * derivative;

        if (g_.slewRate > 0.0) {
            const double delta = std::clamp(out - prevOutput_, -g_.slewRate, g_.slewRate);
            out = prevOutput_ + delta;
        }
        prevOutput_ = out;
        return out;
    }

private:
    Gains g_;
    double integral_ = 0.0;
    double prevError_ = 0.0;
    double prevOutput_ = 0.0;
    bool firstStep_ = true;
};

class ExitCondition {
public:
    ExitCondition(double smallErr, uint32_t smallTimeMs,
                  double largeErr, uint32_t largeTimeMs)
        : smallErr_(smallErr), smallTime_(smallTimeMs),
          largeErr_(largeErr), largeTime_(largeTimeMs) {}

    void reset() { smallStart_ = 0; largeStart_ = 0; }

    bool settled(double error) {
        const uint32_t now = pros::millis();
        const double absErr = std::fabs(error);

        if (absErr < smallErr_) {
            if (smallStart_ == 0) smallStart_ = now;
            if (now - smallStart_ >= smallTime_) return true;
        } else {
            smallStart_ = 0;
        }

        if (absErr < largeErr_) {
            if (largeStart_ == 0) largeStart_ = now;
            if (now - largeStart_ >= largeTime_) return true;
        } else {
            largeStart_ = 0;
        }
        return false;
    }

private:
    double smallErr_, largeErr_;
    uint32_t smallTime_, largeTime_;
    uint32_t smallStart_ = 0, largeStart_ = 0;
};

struct MoveParams {
    bool forwards = true;
    double maxVoltage = 12000.0;
    double minVoltage = 0.0;       // > 0 для motion chaining
    double earlyExitRange = 0.0;   // м, досрочный выход для motion chaining
};

void moveToPoint(Odometry& odom, pros::MotorGroup& left, pros::MotorGroup& right,
                 PIDController& latPID, PIDController& angPID,
                 ExitCondition& latExit,
                 double targetX, double targetY, uint32_t timeoutMs,
                 MoveParams params = {}) {
    latPID.reset();
    angPID.reset();
    latExit.reset();

    const uint32_t startTime = pros::millis();
    uint32_t now = startTime;
    bool close = false;
    constexpr double CLOSE_DIST = 0.19; // ~7.5 дюймов

    while (pros::millis() - startTime < timeoutMs) {
        const Pose p = odom.getPose();
        const double dx = targetX - p.x;
        const double dy = targetY - p.y;
        const double dist = std::hypot(dx, dy);

        if (dist < CLOSE_DIST) close = true;
        if (params.earlyExitRange > 0.0 && dist < params.earlyExitRange) break;
        if (latExit.settled(dist)) break;

        const double targetAngle = std::atan2(dy, dx);
        const double robotHeading = params.forwards ? p.theta : wrapAngle(p.theta + 3.14159265358979323846);
        const double angError = wrapAngle(targetAngle - robotHeading);

        // Косинусное масштабирование и заморозка угла в ближней зоне
        double latOut = latPID.update(dist) * std::cos(angError);
        double angOut = close ? 0.0 : angPID.update(angError);

        if (!params.forwards) latOut = -latOut;

        // Поддержание minVoltage для motion chaining
        if (params.minVoltage > 0.0 && std::fabs(latOut) < params.minVoltage) {
            latOut = (latOut >= 0.0) ? params.minVoltage : -params.minVoltage;
        }

        // Приоритет угловой скорости (Desaturation)
        angOut = std::clamp(angOut, -params.maxVoltage, params.maxVoltage);
        const double latCap = params.maxVoltage - std::fabs(angOut);
        latOut = std::clamp(latOut, -latCap, latCap);

        left.move_voltage(static_cast<int32_t>(latOut - angOut));
        right.move_voltage(static_cast<int32_t>(latOut + angOut));

        pros::Task::delay_until(&now, 10);
    }

    if (params.minVoltage == 0.0) {
        left.move_voltage(0);
        right.move_voltage(0);
    }
}
```

---

## 25.4. Boomerang Controller (подход LemLib с carrot point)

Обычный `moveToPoint` привозит робота в точку $(x_t, y_t)$, но **не контролирует конечный угол $\theta_t$**. Однако на турнирах VEX V5 почти каждый ключевой манёвр — захват мобильной цели (Mobile Goal), заезд к стене или матч-лоадеру — требует выйти на точку **под строго заданным углом** (полная целевая поза $(x_t, y_t, \theta_t)$).

Вместо тяжёлых оффлайн-генераторов сплайнов библиотека **LemLib** популяризировала элегантный реактивный алгоритм — **Boomerang Controller** (контроллер с «морковкой», carrot point).

### Геометрия и математика Carrot Point

Идея алгоритма проста: на каждом 10-миллисекундном шаге мы ставим промежуточную виртуальную цель — **carrot point** $(x_c, y_c)$ — позади целевой точки $(x_t, y_t)$ вдоль желаемого направления подхода $\theta_t$ на расстоянии, пропорциональном текущей дистанции $d$ до цели:

$$d = \sqrt{(x_t - x)^2 + (y_t - y)^2}$$

$$x_c = x_t - d \cdot \text{lead} \cdot \cos(\theta_t)$$
$$y_c = y_t - d \cdot \text{lead} \cdot \sin(\theta_t)$$

где $\text{lead} \in [0,\; 1)$ — безразмерный параметр кривизны (обычно $0.3\text{–}0.6$):
- при $\text{lead} = 0$ carrot point совпадает с целью (вырождается в `moveToPoint`);
- при увеличении $\text{lead}$ (например, $0.5\text{–}0.7$) робот заходит по более широкой дуге и раньше выравнивается на линию $\theta_t$;
- по мере приближения робота к цели ($d \to 0$) carrot point плавно «втягивается» в точку $(x_t, y_t)$ строго вдоль вектора $\theta_t$.

```mermaid
flowchart LR
    R["Робот (x, y, theta)"] -->|"Наведение на carrot (alpha)"| C["Carrot Point (x_c, y_c)"]
    C -->|"Расстояние d * lead"| T["Цель (x_t, y_t, theta_t)"]
    style C stroke-dasharray: 5 5
```

### Расчёт линейной и угловой команд, ограничение кривизны и анти-осцилляция

1. **Угловая команда ($u_{\text{ang}}$):**
   - Пока робот далеко (`!close`), угловой PID наводит робота на **carrot point**:
     $$\alpha_c = \operatorname{wrap}\!\left(\operatorname{atan2}(y_c - y,\; x_c - x) - \theta_{\text{eff}}\right)$$
   - Как только робот входит в зону ближнего подъезда (`close`, $d < d_{\text{close}} \approx 0.19\text{ м}$), угловой PID переключается на **финальный курс $\theta_t$**:
     $$\alpha_t = \operatorname{wrap}(\theta_t - \theta)$$
     Это гарантирует точное выравнивание на угол $\theta_t$ на последних сантиметрах пути.

2. **Ограничение скорости по кривизне (`horizontalDrift`):**
   При движении по крутой дуге на omni-колёсах центростремительное ускорение $a_c = v^2 |\kappa|$ вызывает боковой снос. Кривизна окружности, проходящей через робота по касательной к его курсу и через carrot point $(x_c, y_c)$, равна:
   $$\kappa = \frac{2 \sin(\alpha_c)}{d_c}, \qquad d_c = \sqrt{(x_c - x)^2 + (y_c - y)^2}$$
   Максимально допустимая команда (в единицах напряжения) ограничивается сверху величиной:
   $$u_{\text{curv}} = \sqrt{\frac{K_{\text{drift}}}{|\kappa| + \varepsilon}}$$
   В LemLib параметр `horizontalDrift` выбирают равным $2$ для шасси полностью на omni-колёсах и $8$ для шасси с центральными traction-колёсами (которые держат боковую нагрузку в разы лучше).

3. **Анти-осцилляция и контроль пересечения линии цели (`sameSide`):**
   Если робот в зоне `close` слегка перелетел перпендикуляр к вектору $\theta_t$, проходящий через цель, скалярное произведение вектора к цели на вектор курса меняет знак:
   $$s = (x_t - x)\cos(\theta_t) + (y_t - y)\sin(\theta_t)$$
   В зоне `close` линейная ошибка берётся как проекция на текущий курс (или курс цели) $e_{\text{lin}} = d \cos(\alpha_{\text{to\_target}})$, что позволяет роботу мягко сдать назад на $1\text{–}2\text{ см}$ без разворота на $180^\circ$. Дополнительно гистерезис флага `close` (устанавливается один раз и не сбрасывается) и совместная проверка `latExit.settled(dist) && angExit.settled(thetaErr)` полностью исключают колебания вокруг цели.

### Полный рабочий код Boomerang Controller на C++ (PROS)

```cpp
struct PoseParams {
    bool forwards = true;
    double lead = 0.45;            // 0.0 .. 0.8
    double horizontalDrift = 8.0;  // 2 (all-omni) .. 8 (traction center)
    double maxVoltage = 12000.0;
    double minVoltage = 0.0;
    double earlyExitRange = 0.0;
};

void moveToPose(Odometry& odom, pros::MotorGroup& left, pros::MotorGroup& right,
                PIDController& latPID, PIDController& angPID,
                ExitCondition& latExit, ExitCondition& angExit,
                double targetX, double targetY, double targetThetaRad,
                uint32_t timeoutMs, PoseParams params = {}) {
    latPID.reset();
    angPID.reset();
    latExit.reset();
    angExit.reset();

    const uint32_t startTime = pros::millis();
    uint32_t now = startTime;
    bool close = false;
    bool prevSameSide = true;
    constexpr double PI = 3.14159265358979323846;
    constexpr double CLOSE_DIST = 0.19; // ~7.5 дюймов

    // Коэффициент перевода horizontalDrift (в стиле LemLib) в лимит напряжения
    const double driftGain = params.horizontalDrift * 1.4e7;

    while (pros::millis() - startTime < timeoutMs) {
        const Pose p = odom.getPose();
        const double dxT = targetX - p.x;
        const double dyT = targetY - p.y;
        const double distToTarget = std::hypot(dxT, dyT);

        if (distToTarget < CLOSE_DIST) close = true;
        if (params.earlyExitRange > 0.0 && distToTarget < params.earlyExitRange) break;

        // 1. Вычисляем координаты carrot point позади цели вдоль targetThetaRad
        const double dirSign = params.forwards ? 1.0 : -1.0;
        const double carrotX = targetX - dirSign * distToTarget * params.lead * std::cos(targetThetaRad);
        const double carrotY = targetY - dirSign * distToTarget * params.lead * std::sin(targetThetaRad);

        // Проверка пересечения перпендикуляра к цели (для раннего выхода при chaining)
        const double projTarget = dxT * std::cos(targetThetaRad) + dyT * std::sin(targetThetaRad);
        const bool sameSide = (projTarget * dirSign) >= 0.0;
        if (!sameSide && prevSameSide && params.minVoltage > 0.0 && close) break;
        prevSameSide = sameSide;

        // 2. Угловая ошибка
        const double effHeading = params.forwards ? p.theta : wrapAngle(p.theta + PI);
        const double angleToCarrot = std::atan2(carrotY - p.y, carrotX - p.x);
        const double angleToTarget = std::atan2(dyT, dxT);
        const double finalThetaErr = wrapAngle(targetThetaRad - p.theta);

        // В дальней зоне целимся в carrot point, в ближней — выравниваемся на targetThetaRad
        const double angErr = close ? finalThetaErr : wrapAngle(angleToCarrot - effHeading);

        // Проверка завершения по обоим контурам
        if (close && latExit.settled(distToTarget) && angExit.settled(finalThetaErr)) break;

        // 3. Линейная ошибка с косинусным масштабированием
        const double distToCarrot = std::hypot(carrotX - p.x, carrotY - p.y);
        const double latErr = close
            ? distToTarget * std::cos(wrapAngle(angleToTarget - effHeading))
            : distToCarrot * std::cos(wrapAngle(angleToCarrot - effHeading));

        double latOut = latPID.update(latErr);
        double angOut = angPID.update(angErr);

        // 4. Ограничение линейной скорости по кривизне (защита от бокового сноса)
        if (!close && distToCarrot > 0.05) {
            const double alphaCarrot = wrapAngle(angleToCarrot - effHeading);
            const double curvature = std::fabs(2.0 * std::sin(alphaCarrot) / distToCarrot);
            const double maxCurvVolt = std::sqrt(driftGain / (curvature + 1e-4));
            latOut = std::clamp(latOut, -maxCurvVolt, maxCurvVolt);
        }

        if (!params.forwards) latOut = -latOut;

        if (params.minVoltage > 0.0 && std::fabs(latOut) < params.minVoltage) {
            latOut = (latOut >= 0.0) ? params.minVoltage : -params.minVoltage;
        }

        // 5. Приоритет угловой скорости
        angOut = std::clamp(angOut, -params.maxVoltage, params.maxVoltage);
        const double latCap = params.maxVoltage - std::fabs(angOut);
        latOut = std::clamp(latOut, -latCap, latCap);

        left.move_voltage(static_cast<int32_t>(latOut - angOut));
        right.move_voltage(static_cast<int32_t>(latOut + angOut));

        pros::Task::delay_until(&now, 10);
    }

    if (params.minVoltage == 0.0) {
        left.move_voltage(0);
        right.move_voltage(0);
    }
}
```

> **Использование в LemLib:** в готовой библиотеке LemLib тот же алгоритм вызывается одной строкой:
> `chassis.moveToPose(24, 48, 90, 2500, {.forwards = true, .horizontalDrift = 8, .lead = 0.45});`
> Помните лишь о системе координат LemLib: единицы — **дюймы и градусы**, $0^\circ$ направлен вдоль $+Y$, а угол растёт **по часовой стрелке**.

---

## 25.5. Swing Turns, Arc Turns и управление механизмами VEX

### Swing Turns и Arc Turns

**Swing Turn (поворот на одном борту)** — один борт шасси жёстко удерживается в режиме `pros::E_MOTOR_BRAKE_HOLD` (нулевая скорость), а второй борт отрабатывает угловой PID к целевому курсу $\theta_t$. Центр вращения смещается на заблокированный борт (радиус $R = W/2$). Это позволяет быстро «обогнуть» препятствие или прижать мобильную цель к борту поля без лишних поступательных движений.

**Arc Turn (движение по дуге заданного радиуса $R$)** — оба борта движутся вперёд (или назад) с фиксированным отношением скоростей, определяемым кинематикой дифференциального привода для ширины колеи $W$:

$$\frac{v_L}{v_R} = \frac{R - W/2}{R + W/2} \quad (\text{поворот влево, } R > 0)$$

Чтобы робот не сбивался с дуги из-за разного трения бортов, к базовым напряжениям $u_L = u_{\text{base}} \cdot \frac{R - W/2}{R + W/2}$ и $u_R = u_{\text{base}}$ добавляют корректирующий угловой контур по расчётной ошибке курса $\theta_{\text{ref}}(s) = \theta_0 + s / R$, где $s$ — пройденный путь по одометрии.

### Маховик (Flywheel): Bang-Bang против TBH (Take-Back-Half)

Маховик с высоким моментом инерции (например, 1–2 мотора Blue 600 RPM с повышающей передачей 1:5 до 3000 RPM) после каждого выстрела теряет 150–400 RPM. Классический PID с интегральной частью при такой ударной нагрузке «накачивает» интегратор и даёт сильный перелёт (overshoot) скорости, из-за чего следующий выстрел уходит выше цели.

1. **Модифицированный Bang-Bang:** пока $\omega < \omega_{\text{target}} - \delta$, на мотор подаётся полные $12000\text{ мВ}$ для максимально быстрого разгона; при $\omega \ge \omega_{\text{target}}$ подаётся расчётное напряжение удержания $V_{\text{hold}} = k_V \omega_{\text{target}}$ (а не ноль — чтобы не бить шестерни ударными нагрузками).
2. **Алгоритм TBH (Take-Back-Half):** специализированный регулятор скорости маховика. На каждом шаге выход интегрируется с коэффициентом $k_I$, но в момент **пересечения ошибки через ноль** выход берётся как среднее между текущим значением и сохранённой переменной `tbh`:

$$u_k = \operatorname{clamp}(u_{k-1} + k_I \cdot e_k,\; 0,\; 12000)$$
$$\text{если } \operatorname{sign}(e_k) \neq \operatorname{sign}(e_{k-1}): \quad u_k \leftarrow \frac{u_k + u_{\text{TBH}}}{2}, \quad u_{\text{TBH}} \leftarrow u_k$$

При первом разгоне `tbh` инициализируют величиной $2 V_{\text{hold}} - 12000$, чтобы после первого же пересечения уставки выход сразу попал точно в $V_{\text{hold}}$ без единого колебания!

```cpp
class FlywheelTBH {
public:
    FlywheelTBH(double kI, double kV) : kI_(kI), kV_(kV) {}

    void setTarget(double targetRpm) {
        targetRpm_ = targetRpm;
        // Аппроксимация напряжения удержания для мгновенной сходимости на первом пересечении
        const double vHold = std::clamp(kV_ * targetRpm_, 0.0, 12000.0);
        tbh_ = 2.0 * vHold - 12000.0;
        firstCross_ = true;
    }

    int32_t update(double currentRpm) {
        const double error = targetRpm_ - currentRpm;
        output_ = std::clamp(output_ + kI_ * error, 0.0, 12000.0);

        if ((error > 0.0 && prevError_ <= 0.0) || (error < 0.0 && prevError_ >= 0.0)) {
            if (firstCross_) {
                output_ = std::clamp(kV_ * targetRpm_, 0.0, 12000.0);
                firstCross_ = false;
            } else {
                output_ = 0.5 * (output_ + tbh_);
            }
            tbh_ = output_;
        }
        prevError_ = error;
        return static_cast<int32_t>(output_);
    }

private:
    double kI_, kV_;
    double targetRpm_ = 0.0, output_ = 0.0, tbh_ = 0.0, prevError_ = 0.0;
    bool firstCross_ = true;
};
```

### Подъёмники и рычажные механизмы (Lady Brown / Four-Bar) с гравитационной компенсацией

Для вращающегося рычага (например, популярного механизма **Lady Brown** для укладки колец на настенные стойки) момент силы тяжести зависит от угла $\theta$ относительно горизонтали: $\tau_g(\theta) = m g L_{\text{cm}} \cos(\theta)$. Обычный PD-регулятор без компенсации всегда «провисает» ниже уставки в горизонтальном положении и перелетает вверх при опускании.

Добавление **гравитационного feedforward** полностью линеаризует механизм:

$$u_{\text{arm}} = k_G \cos(\theta) + k_P (\theta_t - \theta) + k_D \frac{\Delta e}{\Delta t}$$

Коэффициент $k_G$ находится экспериментально за 1 минуту: переведите рычаг в горизонтальное положение ($\theta = 0^\circ$) и подберите минимальное напряжение $V_{\text{hold}}$ (в мВ), при котором рычаг не падает и не поднимается — это и есть $k_G$. Датчик **V5 Rotation Sensor**, установленный непосредственно на оси рычага (в режиме `get_angle()`), гарантирует абсолютный ноль независимо от люфта шестерён.

```cpp
enum class ArmState { REST, LOAD, SCORE, DESCORE };

class LadyBrownArm {
public:
    LadyBrownArm(pros::Motor& motor, pros::Rotation& rot, double kG, double kP, double kD)
        : motor_(motor), rot_(rot), kG_(kG), kP_(kP), kD_(kD) {}

    void setState(ArmState s) {
        switch (s) {
            case ArmState::REST:    targetDeg_ = -15.0; break;
            case ArmState::LOAD:    targetDeg_ = 18.5;  break;
            case ArmState::SCORE:   targetDeg_ = 142.0; break;
            case ArmState::DESCORE: targetDeg_ = 175.0; break;
        }
    }

    void step() {
        // Абсолютный угол в градусах относительно горизонта (с учётом монтажного смещения)
        double deg = static_cast<double>(rot_.get_angle()) / 100.0;
        if (deg > 270.0) deg -= 360.0; // корректная обработка отрицательных углов ниже горизонта

        const double err = targetDeg_ - deg;
        const double deriv = (err - prevErr_) / 0.01;
        prevErr_ = err;

        const double ff = kG_ * std::cos(deg * 3.14159265358979323846 / 180.0);
        const double cmd = std::clamp(ff + kP_ * err + kD_ * deriv, -12000.0, 12000.0);

        motor_.move_voltage(static_cast<int32_t>(cmd));
    }

private:
    pros::Motor& motor_;
    pros::Rotation& rot_;
    double kG_, kP_, kD_;
    double targetDeg_ = -15.0, prevErr_ = 0.0;
};
```

### Пневматика с задержками и неблокирующее управление

В VEX V5 пневмоцилиндры (одностороннего и двустороннего действия через соленоиды на 3-wire ADI портах, класс `pros::adi::Pneumatics`) имеют **физическую задержку срабатывания** $35\text{–}80\text{ мс}$, растущую по мере падения давления в ресивере от $100\text{ PSI}$ до $50\text{ PSI}$.
- **Захват мобильной цели (Mogo Clamp):** не ставьте `pros::delay(200)` прямо внутри функции движения — вызывайте срабатывание соленоида асинхронно за $50\text{–}70\text{ мс}$ до полной остановки робота (по расстоянию `dist < 0.08` или по сигналу Distance Sensor).
- **Сортировка по цвету (Color Sorting):** Optical Sensor фиксирует чужой цвет (например, `hue < 25 || hue > 340` для красного и `190 < hue < 245` для синего при `proximity > 200`), но точка сброса (выталкиватель или остановка хука) находится выше по конвейеру. Привязывайте момент срабатывания не к `pros::delay(ms)` (который плывёт при просадке скорости интейка), а к **пройденным тикам энкодера мотора интейка** ($\Delta \text{pos}_{\text{intake}} \ge N_{\text{ticks}}$) с последующим импульсом удержания $80\text{–}120\text{ мс}$.

---

## 25.6. Разбор 6 типичных ошибок на турнирах VEX V5

1. **Старт автонома до завершения калибровки IMU (`imu.reset()`):**
   - *Симптом:* сразу после сигнала судьи робот начинает бесконечно крутиться на месте или уезжает в случайную сторону.
   - *Причина:* вызов `imu.reset()` в `initialize()` асинхронен (либо робот тронули руками во время 2-секундной калибровки).
   - *Решение:* вызывать `imu.reset(true)` (блокирующий режим) в `initialize()`, вывести крупный индикатор `"IMU READY"` на экран Brain и запретить касаться робота, пока индикатор не станет зелёным.

2. **Использование `move_velocity` внутри кастомного PID или LemLib:**
   - *Симптом:* робот дёргается на финише, плохо держит дугу, перелетает цель при разных коэффициентах.
   - *Причина:* двойной контур регулирования — ваш PID борется со встроенным PID и скрытым сглаживанием прошивки V5 Smart Motor.
   - *Решение:* для всех замкнутых контуров шасси и рычагов использовать строго `move_voltage(mv)` (`±12000 мВ`).

3. **Тепловой троттлинг моторов шасси ($T > 55^\circ\text{C}$) перед важным матчем:**
   - *Симптом:* автоном, идеально работавший на тренировочном поле 10 раз подряд, в четвертьфинале внезапно не доезжает 15–20 см и не успевает выполнить последние два действия.
   - *Причина:* команда тренировала навыки вождения 15 минут без перерыва, моторы шасси нагрелись до $55^\circ\text{C}$, и прошивка урезала ток с $2.5\text{ А}$ до $1.25\text{ А}$.
   - *Решение:* выводить максимальную температуру моторов на экран пульта оператора (`controller.print`), держать на пит-стопе баллон со сжатым воздухом (без переворачивания!) и охлаждать шасси ниже $40^\circ\text{C}$ за 10 минут до матча.

4. **Дрейф цикла при `pros::delay(10)` и отсутствие мьютекса на `Pose`:**
   - *Симптом:* редкие скачки $D$-составляющей PID, «телепортация» одометрии раз в несколько минут.
   - *Причина:* `pros::delay(10)` ждёт 10 мс *после* выполнения кода (реальный период плавает от 11 до 14 мс), а чтение `double x, y, theta` из другой задачи FreeRTOS без `pros::Mutex` может прочитать обновлённый `x` со старым `theta` (torn read).
   - *Решение:* `pros::Task::delay_until(&now, 10)` во всех контурах управления и `pros::Mutex` (или атомарная копия) при доступе к `Pose`.

5. **Неоткалиброванный `imuScale` и отрыв tracking wheel на стыках плиток:**
   - *Симптом:* короткие 15-секундные автономы работают отлично, но в 60-секундном Autonomous Skills к 40-й секунде робот промахивается по углу на $5^\circ\text{–}8^\circ$ и по позиции на 15 см.
   - *Причина:* масштабная ошибка IMU ($1\%$ на 4 полных оборота за минуту даёт $14.4^\circ$ ошибки!), либо слабая резинка/пружина tracking pod позволяет колесу подпрыгивать при ударе о стык плиток.
   - *Решение:* обязательная 10-оборотная калибровка `imuScale` и `horizontalOffset`, жёсткий шарнир без бокового люфта на tracking pod и сброс координат по борту поля (Distance Sensor или физическое выравнивание бампером о стенку) в середине Skills.

6. **Отсутствие таймаутов и `largeErrorTimeout` в Exit Conditions:**
   - *Симптом:* на 4-й секунде автонома робот цепляет угол мобильной цели или сталкивается с соперником, недоезжает 4 см до `smallError` и стоит, уперевшись, до конца 15-секундного периода.
   - *Причина:* единственный критерий выхода — строгое попадание в `smallError` без жёсткого `timeoutMs` и без `largeErrorTimeout`.
   - *Решение:* задавать реалистичный `timeoutMs` для каждого движения (расчётное время + $400\text{–}600\text{ мс}$), настраивать `largeErrorTimeout` и при необходимости добавлять детектор заклинивания по скорости одометрии.

---

## 25.7. Практические задачи

### Задача 25.1. Тягово-скоростной расчёт 6-моторного шасси
Спроектировано 6-моторное шасси V5RC на моторах **11W Blue (600 RPM)** с внешней зубчатой передачей **36T → 48T** (ведущая 36 зубьев, ведомая 48 зубьев) и колёсами диаметром $3.25''$ ($82.55\text{ мм}$). Масса робота $m = 6.8\text{ кг}$, коэффициент сцепления колёс с плиткой $\mu = 0.75$.
1. Найдите скорость вращения колёс (RPM) и теоретическую максимальную линейную скорость робота (м/с).
2. Вычислите суммарную максимальную силу тяги всех 6 моторов на плато ограничения тока (при КПД зубчатой передачи $\eta = 0.90$) и сравните её с предельной силой трения $F_{\text{fr}} = \mu m g$. Будет ли шасси пробуксовывать при полном газе $12\text{ В}$?

### Задача 25.2. Калибровка `imuScale` и `horizontalOffset`
Робот с 2-колёсной одометрией ($D_w = 50.8\text{ мм}$) провернули строго на **10 полных оборотов по часовой стрелке** на месте. Показания датчиков до и после поворота:
- `imu.get_rotation()`: от $0.0^\circ$ до $3571.2^\circ$;
- `horizRot.get_position()`: от $0$ до $+198\,500\text{ сантиградусов}$.
1. Вычислите точный поправочный коэффициент `imuScale`.
2. Вычислите реальное смещение поперечного колеса `horizontalOffset` ($o_h$, в мм) и определите, спереди или сзади от центра вращения установлено это колесо в вашей системе координат.

### Задача 25.3. Расчёт шага Boomerang Controller
Робот находится в позе $(x, y, \theta) = (0.0\text{ м},\; 0.0\text{ м},\; 0^\circ)$ (смотрит вдоль $+X$). Целевая поза: $(x_t, y_t, \theta_t) = (1.0\text{ м},\; 1.0\text{ м},\; 90^\circ)$ (хотим прибыть в $(1, 1)$, смотря вдоль $+Y$). Параметр `lead = 0.5`.
1. Вычислите расстояние $d$ до цели и координаты carrot point $(x_c, y_c)$.
2. Найдите угловую ошибку $\alpha_c$ к carrot point и кривизну дуги $\kappa = \frac{2\sin(\alpha_c)}{d_c}$.
3. Как изменится траектория захода, если увеличить `lead` с $0.5$ до $0.75$?

### Задача 25.4. Настройка TBH-регулятора маховика
Маховик приводится одним мотором 11W Blue (600 RPM) через повышающую передачу 1:5 (максимум 3000 RPM). В установившемся режиме для поддержания целевой скорости $\omega_t = 2400\text{ RPM}$ требуется напряжение $V_{\text{hold}} = 9400\text{ мВ}$.
1. Найдите коэффициент $k_V$ и начальное значение `tbh` при первом старте с нуля, чтобы после первого пересечения уставки выход регулятора сразу установился на $9400\text{ мВ}$.
2. Объясните, что произойдёт с временем восстановления после выстрела, если выбрать $k_I$ слишком малым или слишком большим.

### Задача 25.5. Гравитационный feedforward и неблокирующий Color Sorter
1. Рычаг Lady Brown удерживается в горизонтальном положении ($\theta = 0^\circ$) при напряжении $u = 1450\text{ мВ}$, а в положении $\theta = 60^\circ$ (вверх от горизонта) для удержания требуется $725\text{ мВ}$. Запишите закон управления `u_arm` с гравитационной компенсацией и оцените напряжение удержания при $\theta = 135^\circ$ (запрокинут назад).
2. Спроектируйте конечный автомат (FSM) на C++ (PROS) для неблокирующей сортировки колец по цвету с использованием `pros::Optical` и энкодера мотора интейка, исключив любые вызовы `pros::delay()` внутри логики детекции.
