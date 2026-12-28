# Control Engineering Handbook for Competitive Robotics (WRO · FLL · VEX · FTC · FRC)

> Фундаментальное практическое и математическое руководство по теории управления, алгоритмам локализации, планированию траекторий и архитектуре ПО для спортивной робототехники (**WRO**, **FLL**, **VEX V5**, **FTC**, **FRC**).

## Структура книги (7 частей · 27 глав)

### Часть I — Фундамент и математика управления
1. [Глава 1. Введение в Control Engineering и физическое моделирование](chapters/01-intro-and-modeling.md)
2. [Глава 2. Математический аппарат: Лаплас, устойчивость и дискретизация](chapters/02-math-laplace-and-discrete.md)
3. [Глава 3. Датчики и актуаторы (WRO / FTC / FRC)](chapters/03-sensors-and-actuators.md)
4. [Глава 4. Цифровая обработка и фильтрация сигналов](chapters/04-signal-filtering.md)

### Часть II — Классическое управление: PID и Feedforward
5. [Глава 5. Глубокая теория и практика PID-регулятора](chapters/05-pid-theory-and-practice.md)
6. [Глава 6. Feedforward-управление и системная идентификация (SysId)](chapters/06-feedforward-and-sysid.md)
7. [Глава 7. Практический справочник по настройке PID](chapters/07-pid-tuning-cookbook.md)
8. [Глава 8. Нелинейное и каскадное управление](chapters/08-nonlinear-and-cascade.md)

### Часть III — Современная теория управления: State-Space и LQR
9. [Глава 9. Пространство состояний (State-Space)](chapters/09-state-space-modeling.md)
10. [Глава 10. Размещение полюсов и LQR](chapters/10-lqr-and-pole-placement.md)
11. [Глава 11. Наблюдатели состояний и фильтр Калмана (KF / EKF / UKF)](chapters/11-observers-and-kalman.md)
12. [Глава 12. Model Predictive Control (MPC) и компенсация задержек](chapters/12-mpc-and-latency.md)

### Часть IV — Кинематика, одометрия и планирование траекторий
13. [Глава 13. Кинематика и динамика мобильных шасси (Tank / Mecanum / Swerve / Omni)](chapters/13-drivetrain-kinematics.md)
14. [Глава 14. Одометрия и локализация на поле (Dead-Wheel, Swerve, AprilTags)](chapters/14-odometry-and-localization.md)
15. [Глава 15. Профилирование движения (Trapezoidal & S-Curve Motion Profiling)](chapters/15-motion-profiling.md)
16. [Глава 16. Алгоритмы следования по траектории (Pure Pursuit, Ramsete, Holonomic, Splines)](chapters/16-path-following-algorithms.md)

### Часть V — Специализация по лигам: WRO, FTC и FRC
17. [Глава 17. Мастерство управления в WRO (LEGO SPIKE / EV3 / PyBricks)](chapters/17-wro-control-mastery.md)
18. [Глава 18. Мастерство управления в FTC (Java, FTC SDK, Road Runner, Pedro Pathing)](chapters/18-ftc-control-mastery.md)
19. [Глава 19. Мастерство управления в FRC (WPILib, Phoenix 6, PathPlanner, Choreo)](chapters/19-frc-control-mastery.md)
20. [Глава 20. Управление боевыми механизмами (2-DOF Arm, Elevators, Shoot-on-the-Move)](chapters/20-mechanisms-and-arm-kinematics.md)

### Часть VI — Симуляция, архитектура ПО и боевая эксплуатация
21. [Глава 21. Симуляция и тестирование систем управления](chapters/21-simulation-and-testing.md)
22. [Глава 22. Телеметрия, логирование и постматчевый разбор полётов](chapters/22-telemetry-and-logging.md)
23. [Глава 23. Архитектура ПО робота: FSM, Command-Based и отказоустойчивость](chapters/23-software-architecture-fsm.md)
24. [Глава 24. Боевой справочник на соревнования и энциклопедия отказов](chapters/24-competition-playbook.md)

### Часть VII — Расширение по лигам (VEX V5, FLL) и продвинутые контроллеры
25. [Глава 25. Мастерство управления в VEX V5 (PROS C++, VEXcode, LemLib)](chapters/25-vex-v5-control-mastery.md)
26. [Глава 26. Мастерство управления в FLL (FIRST LEGO League — SPIKE Prime / PyBricks)](chapters/26-fll-control-mastery.md)
27. [Глава 27. Продвинутые контроллеры: Lead-Lag, SMC, ADRC/DOB, MRAC и Fuzzy Logic](chapters/27-advanced-controllers-zoo.md)

---

## Дорожные карты чтения

| Лига | Рекомендуемый маршрут |
| :--- | :--- |
| **FLL (SPIKE / PyBricks)** | Главы 1 → 3 → 4 → 5 → 7 → 13 → 15 → **26** → 22 → 24 |
| **WRO (SPIKE / EV3)** | Главы 1 → 3 → 4 → 5 → 7 → 13 → 15 → **17** → 22 → 24 |
| **VEX V5 (PROS C++ / LemLib)** | Главы 1 → 3 → 4 → 5 → 6 → 7 → 8 → 13 → 14 → 15 → 16 → **25** → 27 → 24 |
| **FTC (Java / SDK)** | Главы 1 → 3 → 4 → 5 → 6 → 7 → 13 → 14 → 15 → 16 → **18** → 20 → 22 → 23 → 24 |
| **FRC (WPILib / C++ / Java)** | Все 27 глав полностью (особый упор на 6, 9–12, 13–16, **19**, 20, 21–24, **27**) |

---

## Сборка единого файла книги

```bash
node scripts/build_book.js
```

После сборки в корне создаётся единый файл `CONTROL_ENGINEERING_HANDBOOK.md` со всеми 27 главами.
