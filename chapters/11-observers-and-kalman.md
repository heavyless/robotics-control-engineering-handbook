# Глава 11. Наблюдатели состояний и фильтр Калмана

В Главе 10 мы построили оптимальный регулятор LQR $\mathbf{u}_k = \mathbf{K}(\mathbf{r}_k - \mathbf{x}_k)$, предполагая, что нам точно известен **весь** вектор состояния $\mathbf{x}_k$. В реальном спортивном роботе это почти никогда не так:

1. **Неполнота измерений:** на лифте или руке стоит энкодер положения, но нет прямого аналогового датчика скорости (а численное дифференцирование $(p_k - p_{k-1})/\Delta t$ усиливает шум квантования энкодера в $1/\Delta t = 50$ раз).
2. **Шум датчиков:** акселерометр вибрирует от работы интейка, камера (Limelight / PhotonVision) при определении AprilTag на расстоянии 5 метров «прыгает» на $\pm 10\text{ см}$, а гироскоп медленно дрейфует.
3. **Разная частота и ненадёжность сенсоров:** энкодеры обновляются с частотой 50–250 Гц, IMU — до 1000 Гц, а камера видит AprilTag эпизодически, с частотой 15–30 Гц и переменной задержкой.

Решением является **наблюдатель состояния (State Observer)** — математическая модель робота, работающая параллельно с реальным роботом в памяти контроллера и непрерывно объединяющая предсказания физической модели с измерениями всех доступных датчиков.

---

## 11.1. Наблюдатель Люенбергера (Luenberger Observer)

Идея Дэвида Люенбергера (1964) поразительно элегантна. Запустим в контроллере симуляцию модели (копию объекта) и будем корректировать её оценку $\hat{\mathbf{x}}_k$ пропорционально ошибке между **реальным** измерением $\mathbf{y}_k$ и **предсказанным** измерением $\hat{\mathbf{y}}_k = \mathbf{C}\hat{\mathbf{x}}_k$:

$$
\hat{\mathbf{x}}_{k+1} = \mathbf{A}_d \hat{\mathbf{x}}_k + \mathbf{B}_d \mathbf{u}_k + \mathbf{L} \left( \mathbf{y}_k - \mathbf{C}\hat{\mathbf{x}}_k \right)
$$

Величина $\tilde{\mathbf{y}}_k = \mathbf{y}_k - \mathbf{C}\hat{\mathbf{x}}_k$ называется **инновацией (innovation)** или невязкой измерения (measurement residual). Матрица $\mathbf{L} \in \mathbb{R}^{n \times p}$ — **матрица усиления наблюдателя (observer gain)**.

### Динамика ошибки оценки

Обозначим ошибку оценки $\mathbf{e}_k = \mathbf{x}_k - \hat{\mathbf{x}}_k$. Вычитая уравнение наблюдателя из уравнения реального объекта $\mathbf{x}_{k+1} = \mathbf{A}_d \mathbf{x}_k + \mathbf{B}_d \mathbf{u}_k$, получаем:

$$
\mathbf{e}_{k+1} = \left( \mathbf{A}_d - \mathbf{L}\mathbf{C} \right) \mathbf{e}_k
$$

Сравните это с уравнением замкнутой системы из Главы 10: $\mathbf{x}_{k+1} = (\mathbf{A}_d - \mathbf{B}_d\mathbf{K})\mathbf{x}_k$! Это знаменитая **дуальность управления и наблюдения (duality)**:
- Если пара $(\mathbf{A}_d, \mathbf{C})$ полностью наблюдаема, то выбором матрицы $\mathbf{L}$ можно разместить собственные значения матрицы $(\mathbf{A}_d - \mathbf{L}\mathbf{C})$ в любых желаемых точках внутри единичной окружности.
- Если все полюсы $(\mathbf{A}_d - \mathbf{L}\mathbf{C})$ лежат внутри единичной окружности, то $\mathbf{e}_k \to \mathbf{0}$ экспоненциально, независимо от начальной ошибки!

### Теорема разделения (Separation Principle)

Что произойдёт, если подать оценку $\hat{\mathbf{x}}_k$ из наблюдателя в LQR-регулятор $\mathbf{u}_k = -\mathbf{K}\hat{\mathbf{x}}_k$? Объединив векторы $[\mathbf{x}_k, \mathbf{e}_k]^T$, получаем блочно-треугольную матрицу:

$$
\begin{bmatrix} \mathbf{x}_{k+1} \\ \mathbf{e}_{k+1} \end{bmatrix} =
\begin{bmatrix} \mathbf{A}_d - \mathbf{B}_d\mathbf{K} & \mathbf{B}_d\mathbf{K} \\ \mathbf{0} & \mathbf{A}_d - \mathbf{L}\mathbf{C} \end{bmatrix}
\begin{bmatrix} \mathbf{x}_k \\ \mathbf{e}_k \end{bmatrix}
$$

Собственные значения блочно-треугольной матрицы равны объединению собственных значений диагональных блоков! Это означает **принцип разделения**:
> Регулятор ($\mathbf{K}$) и наблюдатель ($\mathbf{L}$) для линейной системы можно проектировать **полностью независимо** друг от друга. Объединение устойчивого регулятора и устойчивого наблюдателя гарантированно даёт устойчивую замкнутую систему (LQG — *Linear-Quadratic-Gaussian*).

На практике полюсы наблюдателя выбирают в $2\text{--}5$ раз быстрее полюсов регулятора, но при наличии сильного шума датчиков слишком большое усиление $\mathbf{L}$ пропустит шум в оценку. Как найти **оптимальный** компромисс между доверием модели и доверием шумному датчику? Эту задачу решает **фильтр Калмана**.

---

## 11.2. Дискретный линейный фильтр Калмана (Kalman Filter)

Рассмотрим линейную дискретную систему со случайными гауссовскими шумами:

$$
\mathbf{x}_{k} = \mathbf{A}_d \mathbf{x}_{k-1} + \mathbf{B}_d \mathbf{u}_{k-1} + \mathbf{w}_{k-1}, \qquad \mathbf{w}_k \sim \mathcal{N}(\mathbf{0}, \mathbf{Q}_k)
$$

$$
\mathbf{y}_k = \mathbf{C} \mathbf{x}_k + \mathbf{v}_k, \qquad \mathbf{v}_k \sim \mathcal{N}(\mathbf{0}, \mathbf{R}_k)
$$

где:
- $\mathbf{w}_k$ — **шум процесса (process noise)** с ковариационной матрицей $\mathbf{Q}_k \in \mathbb{R}^{n \times n}$. Отражает несовершенство физической модели: проскальзывание колёс, неучтённое трение, порывы нагрузки, ошибки дискретизации.
- $\mathbf{v}_k$ — **шум измерений (measurement noise)** с ковариационной матрицей $\mathbf{R}_k \in \mathbb{R}^{p \times p}$. Отражает дисперсию (квадрат стандартного отклонения $\sigma^2$) показаний датчиков.

Фильтр Калмана поддерживает два объекта:
1. Оценку вектора состояния $\hat{\mathbf{x}}$ (математическое ожидание гауссовского распределения).
2. **Ковариационную матрицу ошибки оценки** $\mathbf{P} = \mathbb{E}[(\mathbf{x} - \hat{\mathbf{x}})(\mathbf{x} - \hat{\mathbf{x}})^T] \in \mathbb{R}^{n \times n}$, которая численно показывает, насколько фильтр **не уверен** в своей текущей оценке.

### Двухфазный цикл фильтра Калмана (Predict / Update)

```mermaid
flowchart LR
    INIT["Инициализация<br/>x_hat_0, P_0"] --> PRED["Шаг 1: PREDICT (Прогноз)<br/>x_hat_k|k-1 = A_d x_hat + B_d u<br/>P_k|k-1 = A_d P A_d^T + Q"]
    PRED --> CHECK{"Пришли новые<br/>данные y_k?"}
    CHECK -->|"Нет"| PRED
    CHECK -->|"Да"| GAIN["Вычисление усиления Калмана<br/>S = C P C^T + R<br/>K_k = P C^T S^-1"]
    GAIN --> UPD["Шаг 2: UPDATE (Коррекция)<br/>x_hat = x_hat + K_k (y - C x_hat)<br/>P = (I - K_k C) P"]
    UPD --> PRED
```

#### Фаза 1: Прогноз (Predict / Time Update)

Используя модель динамики и известное управление $\mathbf{u}_{k-1}$, переносим состояние и неопределённость на один шаг вперёд (обозначение $k|k-1$ означает «на момент $k$ по данным до $k-1$»):

$$
\hat{\mathbf{x}}_{k|k-1} = \mathbf{A}_d \hat{\mathbf{x}}_{k-1|k-1} + \mathbf{B}_d \mathbf{u}_{k-1}
$$

$$
\mathbf{P}_{k|k-1} = \mathbf{A}_d \mathbf{P}_{k-1|k-1} \mathbf{A}_d^T + \mathbf{Q}_d
$$

Обратите внимание: на шаге прогноза неопределённость $\mathbf{P}$ всегда **растёт** за счёт прибавления $\mathbf{Q}_d$. Если датчики долго молчат, «эллипсоид неопределённости» раздувается.

#### Фаза 2: Коррекция (Update / Measurement Update)

Когда приходит новое измерение $\mathbf{y}_k$:

1. Вычисляем невязку (innovation) и её ковариацию $\mathbf{S}_k$:

$$
\tilde{\mathbf{y}}_k = \mathbf{y}_k - \mathbf{C} \hat{\mathbf{x}}_{k|k-1}
$$

$$
\mathbf{S}_k = \mathbf{C} \mathbf{P}_{k|k-1} \mathbf{C}^T + \mathbf{R}_d
$$

2. Вычисляем **оптимальное усиление Калмана (Kalman Gain)** $\mathbf{K}_k$:

$$
\mathbf{K}_k = \mathbf{P}_{k|k-1} \mathbf{C}^T \mathbf{S}_k^{-1}
$$

3. Обновляем оценку состояния и ковариацию ошибки:

$$
\hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + \mathbf{K}_k \tilde{\mathbf{y}}_k
$$

$$
\mathbf{P}_{k|k} = \left( \mathbf{I} - \mathbf{K}_k \mathbf{C} \right) \mathbf{P}_{k|k-1} \left( \mathbf{I} - \mathbf{K}_k \mathbf{C} \right)^T + \mathbf{K}_k \mathbf{R}_d \mathbf{K}_k^T
$$

> **Инженерная тонкость (Joseph Form):** в учебниках часто пишут короткую формулу $\mathbf{P}_{k|k} = (\mathbf{I} - \mathbf{K}_k \mathbf{C})\mathbf{P}_{k|k-1}$. В арифметике с плавающей точкой (`double`/`float`) вычитание матриц может нарушить симметрию и положительную определённость $\mathbf{P}$, и фильтр «взорвётся» (NaN). **Форма Джозефа** (приведённая выше) гарантирует, что $\mathbf{P}$ всегда остаётся симметричной и положительно полуопределённой.

### Интуитивный смысл усиления Калмана $\mathbf{K}_k$

Для одномерного случая ($C = 1$) формула упрощается до:

$$
K_k = \frac{P_{k|k-1}}{P_{k|k-1} + R}
$$

- Если датчик **очень точный** ($R \to 0$), то $K_k \to 1$: фильтр полностью доверяет новому измерению и отбрасывает прогноз модели.
- Если датчик **очень шумный** ($R \to \infty$), то $K_k \to 0$: фильтр игнорирует шумное измерение и полагается на физическую модель.
- Если модель **ненадёжна** ($Q$ велико $\implies P$ растёт), то $K_k$ автоматически увеличивается, заставляя фильтр сильнее слушать датчики.

### Стационарный фильтр Калмана (Steady-State KF)

Для LTI-системы с постоянными $\mathbf{A}_d, \mathbf{C}, \mathbf{Q}_d, \mathbf{R}_d$ матрица $\mathbf{P}_k$ быстро сходится к стационарному значению $\mathbf{P}_\infty$, которое находится из того же уравнения Риккати (DARE), что и LQR! В таком режиме матрица $\mathbf{K}_\infty$ вычисляется **один раз при старте робота** (именно так работает `edu.wpi.first.math.estimator.KalmanFilter` в WPILib), что снижает нагрузку на процессор RoboRIO почти до нуля.

---

## 11.3. Настройка ковариационных матриц Q и R

В реальной робототехнике 90% успеха фильтра Калмана зависит от грамотного задания $\mathbf{Q}$ и $\mathbf{R}$.

| Матрица | Как определить физически | Единицы измерения | Практические значения в FRC / FTC |
| :--- | :--- | :--- | :--- |
| **$\mathbf{R}$ (датчики)** | Снимите 500–1000 отсчётов на неподвижном роботе и посчитайте выборочную дисперсию $\sigma^2$ | $[y_i]^2$ (м², рад²) | Энкодер: $\sigma \approx 0.001\text{--}0.005\text{ м}$<br/>IMU (угол): $\sigma \approx 0.005\text{ рад}$<br/>AprilTag (близко): $\sigma \approx 0.05\text{ м}$<br/>AprilTag (далеко, >4 м): $\sigma \approx 0.5\text{--}1.5\text{ м}$ |
| **$\mathbf{Q}$ (модель)** | Оценка «разброса» физической модели на одном шаге $\Delta t$ (тюнинг-параметр) | $[x_i]^2$ | Лифт: $\sigma_h = 0.05\text{ м}, \; \sigma_v = 0.5\text{ м/с}$<br/>Одометрия привода: $\sigma_x = 0.05\text{ м}, \; \sigma_y = 0.05\text{ м}, \; \sigma_\theta = 0.02\text{ рад}$ |

### Динамическое масштабирование $\mathbf{R}$ для камер (AprilTags)

Точность оценки позы по камере (PnP — *Perspective-n-Point*) резко падает с увеличением расстояния $d$ до тега (примерно пропорционально $d^2$) и улучшается, когда в кадре одновременно видны 2 и более тега (Multi-Tag). Поэтому в FRC/FTC **никогда** не используют константную матрицу $\mathbf{R}_{\text{vision}}$!

Стандартная эмпирическая формула для стандартного отклонения камеры (используется топовыми командами FRC):

$$
\sigma_{xy}(d, N_{\text{tags}}) = \sigma_{xy,0} \cdot \frac{d^2}{N_{\text{tags}}}, \qquad
\sigma_{\theta}(d, N_{\text{tags}}) = \begin{cases} \sigma_{\theta,0} \cdot \frac{d^2}{N_{\text{tags}}}, & \text{если } N_{\text{tags}} \ge 2 \\ \infty \; (\text{например, } 999999), & \text{если } N_{\text{tags}} = 1 \end{cases}
$$

Почему для одного тега ставят $\sigma_\theta \to \infty$? Потому что из-за неоднозначности перспективы (*pose ambiguity*) один AprilTag часто даёт ложный разворот угла на $10^\circ\text{--}30^\circ$, тогда как гироскоп (Pigeon 2 / NavX / BNO085) держит угол с точностью лучше $0.5^\circ$. Задавая $\sigma_\theta = 10^6$, мы запрещаем камере портить курс гироскопа, но разрешаем ей корректировать координаты $(x, y)$.

---

## 11.4. Нелинейные фильтры: EKF и UKF

Обычный фильтр Калмана работает только с линейными уравнениями. Но кинематика мобильного робота на поле **нелинейна** из-за тригонометрии поворота:

$$
\mathbf{x}_k = f(\mathbf{x}_{k-1}, \mathbf{u}_{k-1}) = \begin{bmatrix} x_{k-1} + v \cos(\theta_{k-1})\Delta t \\ y_{k-1} + v \sin(\theta_{k-1})\Delta t \\ \theta_{k-1} + \omega \Delta t \end{bmatrix}
$$

Да и измерение расстояния/пеленга до маяка $h(\mathbf{x}) = [\sqrt{(x_m - x)^2 + (y_m - y)^2}, \; \operatorname{atan2}(y_m - y, x_m - x) - \theta]^T$ глубоко нелинейно. Если пропустить гауссовское распределение через нелинейную функцию, оно перестанет быть гауссовским. Существуют два главных способа решить эту проблему: **EKF** и **UKF**.

### Расширенный фильтр Калмана (EKF — Extended Kalman Filter)

**Идея EKF:** на каждом шаге линеаризовать нелинейные функции $f(\mathbf{x}, \mathbf{u})$ и $h(\mathbf{x})$ вокруг текущей оценки $\hat{\mathbf{x}}$ с помощью ряда Тейлора первого порядка — вычислив **матрицы Якоби (якобианы)**:

$$
\mathbf{F}_k = \left. \frac{\partial f(\mathbf{x}, \mathbf{u})}{\partial \mathbf{x}} \right|_{\hat{\mathbf{x}}_{k-1|k-1}, \mathbf{u}_{k-1}}, \qquad
\mathbf{H}_k = \left. \frac{\partial h(\mathbf{x})}{\partial \mathbf{x}} \right|_{\hat{\mathbf{x}}_{k|k-1}}
$$

Уравнения EKF почти идентичны линейному KF, но для переноса среднего используются **оригинальные нелинейные** функции $f$ и $h$, а для переноса ковариации — **якобианы** $\mathbf{F}_k$ и $\mathbf{H}_k$:

1. **Predict:**
   $$
   \hat{\mathbf{x}}_{k|k-1} = f(\hat{\mathbf{x}}_{k-1|k-1}, \mathbf{u}_{k-1})
   $$
   $$
   \mathbf{P}_{k|k-1} = \mathbf{F}_k \mathbf{P}_{k-1|k-1} \mathbf{F}_k^T + \mathbf{Q}_k
   $$
2. **Update:**
   $$
   \mathbf{S}_k = \mathbf{H}_k \mathbf{P}_{k|k-1} \mathbf{H}_k^T + \mathbf{R}_k
   $$
   $$
   \mathbf{K}_k = \mathbf{P}_{k|k-1} \mathbf{H}_k^T \mathbf{S}_k^{-1}
   $$
   $$
   \hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + \mathbf{K}_k \left( \mathbf{y}_k - h(\hat{\mathbf{x}}_{k|k-1}) \right)
   $$
   $$
   \mathbf{P}_{k|k} = (\mathbf{I} - \mathbf{K}_k \mathbf{H}_k) \mathbf{P}_{k|k-1}
   $$

**Пример вычисления якобиана $\mathbf{F}_k$ для дифференциального привода:**
Дифференцируя $f(x, y, \theta) = [x + v\Delta t \cos\theta, \; y + v\Delta t \sin\theta, \; \theta + \omega\Delta t]^T$ по $(x, y, \theta)$:

$$
\mathbf{F}_k = \begin{bmatrix}
1 & 0 & -v \Delta t \sin\hat{\theta} \\
0 & 1 & \phantom{-}v \Delta t \cos\hat{\theta} \\
0 & 0 & 1
\end{bmatrix}
$$

Посмотрите на последний столбец! Он точно описывает физику: если робот едет вперёд со скоростью $v$, то ошибка в угле $\theta$ автоматически порождает растущую поперечную ошибку в координатах $(x, y)$!

### Сигма-точечный фильтр Калмана (UKF — Unscented Kalman Filter)

Главный недостаток EKF: при сильной нелинейности или больших ошибках оценки линейная аппроксимация (касательная плоскость) грубо искажает ковариацию, а вывод аналитических якобианов для сложных моделей (например, Swerve с учётом проскальзывания) трудоёмок и чреват ошибками.

**Идея UKF (Джулиер и Ульман, 1997):** *«Проще аппроксимировать вероятностное распределение, чем аппроксимировать произвольную нелинейную функцию».*

Вместо вычисления производных UKF использует **Unscented Transform (UT)**:
1. Вокруг текущего среднего $\hat{\mathbf{x}}$ и ковариации $\mathbf{P}$ детерминированно выбирается $2n + 1$ **сигма-точек** $\boldsymbol{\chi}_i$ (где $n$ — размерность состояния):

$$
\boldsymbol{\chi}_0 = \hat{\mathbf{x}}, \qquad
\boldsymbol{\chi}_i = \hat{\mathbf{x}} + \left(\sqrt{(n + \lambda)\mathbf{P}}\right)_i, \qquad
\boldsymbol{\chi}_{n+i} = \hat{\mathbf{x}} - \left(\sqrt{(n + \lambda)\mathbf{P}}\right)_i
$$

где $\sqrt{\mathbf{P}}$ — нижняя треугольная матрица разложения Холецкого ($\mathbf{L}\mathbf{L}^T = \mathbf{P}$), а $\lambda = \alpha^2(n + \kappa) - n$ — параметр масштабирования.
2. **Каждая** сигма-точка прогоняется через **точную нелинейную** функцию $\boldsymbol{\mathcal{Y}}_i = f(\boldsymbol{\chi}_i, \mathbf{u})$ (никаких якобианов!).
3. Новое среднее и новая ковариация восстанавливаются как взвешенное среднее и взвешенная ковариация преобразованных точек:

$$
\hat{\mathbf{x}}^- = \sum_{i=0}^{2n} W_i^{(m)} \boldsymbol{\mathcal{Y}}_i, \qquad
\mathbf{P}^- = \sum_{i=0}^{2n} W_i^{(c)} (\boldsymbol{\mathcal{Y}}_i - \hat{\mathbf{x}}^-)(\boldsymbol{\mathcal{Y}}_i - \hat{\mathbf{x}}^-)^T + \mathbf{Q}
$$

### Сравнительная таблица: KF vs EKF vs UKF

| Характеристика | Линейный KF | EKF | UKF |
| :--- | :--- | :--- | :--- |
| **Тип моделей** | Только линейные | Слабо и умеренно нелинейные | Сильно нелинейные |
| **Нужны ли якобианы?** | Нет | Да (аналитические или численные) | **Нет** (black-box функции) |
| **Точность аппроксимации** | Точный (оптимален в МНК) | 1-й порядок ряда Тейлора | До 2-го/3-го порядка (для гауссианы) |
| **Вычислительная сложность** | $O(n^3)$ (или $O(n^2)$ стационарный) | $O(n^3)$ | $O(n^3)$ (разложение Холецкого + $2n+1$ вызовов $f$) |
| **Применение в FRC/FTC** | Лифт, маховик, турель, рука | Локализация Swerve / DiffDrive (`PoseEstimator`) | Сложные 3D-позы, слияние с нелинейным зрением (`UnscentedKalmanFilter` в WPILib) |

---

## 11.5. Практическое слияние энкодеров, IMU и камер (AprilTags) в FRC/FTC

В современном матче FRC/FTC задача локализации формулируется так:
- **Шаг Predict (50–250 Гц):** интегрируем одометрию колёс (энкодеры модулей Swerve или левый/правый энкодеры) совместно с углом от IMU (гироскопа). Это даёт сверхгладкую, быструю и локально точную оценку, но она неизбежно **накапливает дрейф** при столкновениях с другими роботами и пробуксовке.
- **Шаг Update (15–30 Гц, асинхронно):** когда камера (Limelight 3/4, PhotonVision на Orange Pi) детектирует AprilTag, она выдаёт глобальную позу $(x_{\text{vis}}, y_{\text{vis}}, \theta_{\text{vis}})$ с **меткой времени (timestamp)** снимка.

### Проверка выбросов (Outlier Rejection / Mahalanobis Gating)

Прежде чем скармливать измерение камеры фильтру Калмана, необходимо убедиться, что это не ложное срабатывание (отражение света, перевёрнутый тег, робот за пределами поля). Классический статистический критерий — **расстояние Махаланобиса** ($d_M^2$, квадрат нормализованной невязки):

$$
d_M^2 = \tilde{\mathbf{y}}_k^T \mathbf{S}_k^{-1} \tilde{\mathbf{y}}_k
$$

Если $d_M^2$ превышает порог распределения $\chi^2$ (например, для 2 степеней свободы $(x, y)$ порог $99\%$ равен $9.21$), измерение отбрасывается как выброс! В дополнение к этому в FRC всегда проверяют:
1. Поза находится внутри границ поля ($0 \le x \le 16.54\text{ м}$, $0 \le y \le 8.21\text{ м}$).
2. Координата $z$ (высота робота над полом, которую возвращает 3D-PnP) близка к нулю ($|z| < 0.3\text{ м}$).
3. Угловая скорость робота $\omega$ по гироскопу не слишком велика ($|\omega| < 2\pi\text{ рад/с}$ — при быстром вращении возникает *rolling shutter / motion blur*).

> **Критическая деталь:** при обновлении угла $\theta$ невязку $\tilde{\theta} = \theta_{\text{meas}} - \hat{\theta}$ **обязательно** нужно сворачивать в диапазон $(-\pi, \pi]$ (angle wrapping)! Иначе при переходе через $\pm 180^\circ$ фильтр увидит ошибку в $360^\circ$ и начнёт «крутить» оценку позы в обратную сторону.

---

## 11.6. Примеры кода: Python (EKF локализации), Java (WPILib) и C++

### Python (NumPy): полный EKF для слияния одометрии (энкодеры + IMU) и камеры (AprilTag)

```python
import numpy as np

def wrap_angle(angle):
    """Сворачивает угол в диапазон (-pi, pi]."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi

class RobotPoseEKF:
    def __init__(self, x0, P0):
        self.x = np.array(x0, dtype=float).reshape(3, 1)  # [x, y, theta]^T
        self.P = np.array(P0, dtype=float)                # 3x3 ковариация

    def predict(self, v, omega, dt, Q):
        """Шаг прогноза по линейной скорости энкодеров (v) и угловой скорости IMU (omega)."""
        theta = self.x[2, 0]

        # Нелинейная модель движения (средняя точка / RK2 точнее, но для простоты Эйлер)
        dx = v * np.cos(theta) * dt
        dy = v * np.sin(theta) * dt
        dtheta = omega * dt

        self.x[0, 0] += dx
        self.x[1, 0] += dy
        self.x[2, 0] = wrap_angle(theta + dtheta)

        # Якобиан F = df/dx
        F = np.array([
            [1.0, 0.0, -v * np.sin(theta) * dt],
            [0.0, 1.0,  v * np.cos(theta) * dt],
            [0.0, 0.0,  1.0]
        ])

        self.P = F @ self.P @ F.T + Q

    def update_vision(self, z_vision, R_vision, max_mahalanobis_sq=9.21):
        """Шаг коррекции по глобальной позе (x, y, theta) от AprilTag."""
        H = np.eye(3)  # Камера измеряет [x, y, theta] напрямую
        z = np.array(z_vision, dtype=float).reshape(3, 1)

        # Невязка (инновация) со сворачиванием угла!
        y = z - H @ self.x
        y[2, 0] = wrap_angle(y[2, 0])

        # Ковариация невязки S
        S = H @ self.P @ H.T + R_vision
        S_inv = np.linalg.inv(S)

        # Проверка выбросов по Махаланобису (по x, y)
        d_maha_sq = float((y[:2].T @ np.linalg.inv(S[:2, :2]) @ y[:2])[0, 0])
        if d_maha_sq > max_mahalanobis_sq:
            return False  # Выброс отклонён!

        # Усиление Калмана K
        K = self.P @ H.T @ S_inv

        # Обновление состояния
        self.x = self.x + K @ y
        self.x[2, 0] = wrap_angle(self.x[2, 0])

        # Форма Джозефа для численной устойчивости P
        I_KH = np.eye(3) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R_vision @ K.T
        return True

# Тестовый прогон: робот едет по кругу, одометрия чуть завышает скорость на 5%
ekf = RobotPoseEKF([0.0, 0.0, 0.0], np.diag([0.1, 0.1, 0.05]))
Q = np.diag([0.01**2, 0.01**2, 0.005**2])
dt = 0.02

true_x, true_y, true_th = 0.0, 0.0, 0.0
np.random.seed(42)

for step in range(1, 201):
    # Истинное движение
    v_true, w_true = 1.5, 0.4
    true_x += v_true * np.cos(true_th) * dt
    true_y += v_true * np.sin(true_th) * dt
    true_th = wrap_angle(true_th + w_true * dt)

    # Одометрия с систематической ошибкой +5% (например, износ колёс)
    ekf.predict(v_true * 1.05, w_true, dt, Q)

    # Камера присылает AprilTag каждые 10 тактов (5 Гц) с шумом 5 см
    if step % 10 == 0:
        z_cam = [
            true_x + np.random.normal(0, 0.05),
            true_y + np.random.normal(0, 0.05),
            wrap_angle(true_th + np.random.normal(0, 0.03))
        ]
        # Динамическая R (доверяем x, y, слабо доверяем углу камеры)
        R_cam = np.diag([0.05**2, 0.05**2, 1.0**2])
        ekf.update_vision(z_cam, R_cam)

pos_err = np.hypot(ekf.x[0, 0] - true_x, ekf.x[1, 0] - true_y)
print(f"Финальная ошибка EKF: {pos_err*100:.2f} см (без камеры была бы >30 см)")
```

### Java (WPILib): `SwerveDrivePoseEstimator` и `KalmanFilter` для механизма

В WPILib реализованы оба инструмента:
1. `KalmanFilter` + `LinearSystemLoop` — объединяют LQR, Plant Inversion Feedforward и стационарный фильтр Калмана в один готовый класс для лифта, руки и маховика.
2. `SwerveDrivePoseEstimator` (и `DifferentialDrivePoseEstimator`) — готовый EKF для слияния одометрии, IMU и AprilTags с автоматической компенсацией задержки камеры.

```java
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

public class RobotLocalization {
    private final SwerveDrivePoseEstimator m_poseEstimator;

    public RobotLocalization(
        SwerveDriveKinematics kinematics,
        Rotation2d gyroAngle,
        SwerveModulePosition[] modulePositions,
        Pose2d initialPose
    ) {
        m_poseEstimator = new SwerveDrivePoseEstimator(
            kinematics,
            gyroAngle,
            modulePositions,
            initialPose,
            VecBuilder.fill(0.05, 0.05, Math.toRadians(2.0)), // Станд. отклонения модели (Q)
            VecBuilder.fill(0.5, 0.5, Math.toRadians(30.0))   // Базовые откл. камеры (R)
        );
    }

    // Вызывается в каждом цикле (50 Гц или 250 Гц в отдельном потоке OdometryThread)
    public void updateOdometry(Rotation2d gyroAngle, SwerveModulePosition[] positions) {
        m_poseEstimator.update(gyroAngle, positions);
    }

    // Вызывается асинхронно при получении кадра от PhotonVision / Limelight
    public void addVisionMeasurement(
        Pose2d visionPose,
        double timestampSeconds,
        double avgTagDistMeters,
        int tagCount,
        double gyroRateRadPerSec
    ) {
        // 1. Защита от выбросов (motion blur и выход за границы поля)
        if (tagCount == 0 || Math.abs(gyroRateRadPerSec) > 2.0 * Math.PI) {
            return;
        }
        if (visionPose.getX() < 0.0 || visionPose.getX() > 16.54
            || visionPose.getY() < 0.0 || visionPose.getY() > 8.21) {
            return;
        }

        // 2. Динамический расчёт R (стандартных отклонений камеры)
        double xyStdDev = 0.05 * (avgTagDistMeters * avgTagDistMeters) / tagCount;
        double thetaStdDev = (tagCount >= 2)
            ? Math.toRadians(5.0) * (avgTagDistMeters * avgTagDistMeters) / tagCount
            : 999999.0; // При одном теге не трогаем курс гироскопа

        m_poseEstimator.addVisionMeasurement(
            visionPose,
            timestampSeconds,
            VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev)
        );
    }

    public Pose2d getEstimatedPose() {
        return m_poseEstimator.getEstimatedPosition();
    }
}
```

### C++ (WPILib `frc::LinearSystemLoop` — полный цикл LQR + KF для маховика)

```cpp
#include <frc/estimator/KalmanFilter.h>
#include <frc/controller/LinearQuadraticRegulator.h>
#include <frc/system/LinearSystemLoop.h>
#include <frc/system/plant/LinearSystemId.h>

auto flywheelPlant = frc::LinearSystemId::FlywheelSystem(
    frc::DCMotor::NEO(2), 0.005_kg_sq_m, 1.0);

// Наблюдатель: шум модели 3.0 рад/с, шум энкодера 0.05 рад/с
frc::KalmanFilter<1, 1, 1> observer{
    flywheelPlant, {3.0}, {0.05}, 20_ms};

// Регулятор LQR: допуск скорости 8.0 рад/с, макс. напряжение 12 В
frc::LinearQuadraticRegulator<1, 1> controller{
    flywheelPlant, {8.0}, {12.0}, 20_ms};

// Объединение в единый контур (LQR + Plant Inversion FF + Kalman Filter)
frc::LinearSystemLoop<1, 1, 1> loop{
    flywheelPlant, controller, observer, 12_V, 20_ms};

// В цикле Periodic():
// loop.SetNextR(Eigen::Vector<double, 1>{300.0}); // Цель: 300 рад/с
// loop.Correct(Eigen::Vector<double, 1>{encoderVelocityRadPerSec});
// loop.Predict(20_ms);
// double motorVoltage = loop.U(0);
```

---

## 11.7. Типичные ошибки при разработке наблюдателей и фильтров Калмана

1. **Забытое сворачивание угла (Angle Wrapping) в EKF/UKF.**
   Если $\theta$ переходит из $+179^\circ$ в $-179^\circ$, линейная разность $z_\theta - \hat{\theta}$ равна $-358^\circ$ вместо $+2^\circ$. Фильтр «разворачивает» позу робота с огромным рывком. Всегда нормализуйте угловые невязки в $(-\pi, \pi]$.
2. **Доверие углу от одного AprilTag.**
   Одиночный тег на дистанции более 2.5 м страдает от двусмысленности проекции. Всегда задавайте огромную дисперсию $\sigma_\theta$ при `tagCount == 1` и опирайтесь на IMU.
3. **Использование нулевой матрицы $\mathbf{Q}$ (или слишком малой $\mathbf{Q}$).**
   Если $\mathbf{Q} \approx \mathbf{0}$, со временем $\mathbf{P} \to \mathbf{0}$ и усиление Калмана $\mathbf{K}_k \to \mathbf{0}$. Фильтр становится «упрямым» (*filter smugness / divergence*): он полностью перестаёт реагировать на реальные измерения камеры и энкодеров.
4. **Перепутанные стандартные отклонения $\sigma$ и дисперсии $\sigma^2$.**
   В математических формулах и `NumPy` матрицы $\mathbf{Q}$ и $\mathbf{R}$ содержат **дисперсии** ($\sigma^2$). В WPILib конструкторы `KalmanFilter` и `SwerveDrivePoseEstimator` принимают **стандартные отклонения** ($\sigma$) и возводят их в квадрат внутри!
5. **Слияние устаревшего кадра камеры без учёта его задержки (timestamp).**
   Если робот едет со скоростью $4\text{ м/с}$, а кадр камеры обработался за $80\text{ мс}$, то измерение камеры показывает место, где робот был **$32\text{ см}$ назад**! Применение такого измерения к текущей позе оттягивает оценку назад. Как это исправить — ключевая тема Главы 12.

---

## 11.8. Практические задачи

1. **Наблюдатель Люенбергера для лифта.** Для дискретной модели лифта ($k_V = 3.2$, $k_A = 0.25$, $\Delta t = 0.02\text{ с}$, $\mathbf{C} = [1, 0]$) найдите матрицу $\mathbf{L} = [L_1, L_2]^T$ такую, чтобы оба собственных значения матрицы $(\mathbf{A}_d - \mathbf{L}\mathbf{C})$ были равны $\mu_{1,2} = 0.7$. Проверьте в Python, за сколько шагов ошибка оценки скорости уменьшится в 10 раз.

2. **Тюнинг соотношения Q/R на зашумлённом маховике.** В Python смоделируйте маховик ($\omega_{\text{true}} = 300\text{ рад/с}$), к показаниям энкодера которого добавлен гауссовский шум $\sigma_v = 15\text{ рад/с}$. Сравните работу стационарного фильтра Калмана при $\sigma_q = 0.5, 5.0, 50.0\text{ рад/с}$ в момент резкого падения скорости на $40\text{ рад/с}$ (выстрел мячом). Найдите оптимальный компромисс между подавлением шума и скоростью реакции.

3. **Форма Джозефа vs простая форма.** Постройте численный пример (можно с искусственно плохо обусловленной матрицей $\mathbf{P}_0 = \operatorname{diag}(10^8, 10^{-8})$ и точным датчиком $R = 10^{-6}$), в котором простая формула $\mathbf{P} = (\mathbf{I} - \mathbf{K}\mathbf{C})\mathbf{P}$ теряет положительную определённость (получает отрицательное собственное значение), а форма Джозефа остаётся корректной.

4. **Якобиан для датчика расстояния и пеленга.** Робот с состоянием $\mathbf{x} = [x, y, \theta]^T$ измеряет расстояние $r$ и относительный угол $\phi$ до неподвижного маяка в точке $(x_m, y_m)$:
   $$
   h(\mathbf{x}) = \begin{bmatrix} \sqrt{(x_m - x)^2 + (y_m - y)^2} \\ \operatorname{atan2}(y_m - y, x_m - x) - \theta \end{bmatrix}
   $$
   Выведите аналитически матрицу Якоби $\mathbf{H} = \frac{\partial h}{\partial \mathbf{x}}$ размером $2 \times 3$.

5. **Оценщик возмущения (Disturbance Observer) для лифта.** Расширьте модель лифта третьим состоянием — неизвестной ошибкой напряжения $u_{\text{err}}$ (моделирующей изменение массы груза, $\dot{u}_{\text{err}} = 0$): $\mathbf{x}_{\text{aug}} = [h, \dot{h}, u_{\text{err}}]^T$. Реализуйте фильтр Калмана в Python, который при внезапном добавлении груза массой $+3\text{ кг}$ оценивает $\hat{u}_{\text{err}}$ и компенсирует его в законе управления, сводя установившуюся ошибку высоты к нулю.
