# Автономний політ БПЛА у Gazebo + ArduPilot SITL + ROS 2 (курсовий проєкт, варіант 13)

Квадрокоптер Iris автономно пролітає світ `maze`: зліт, маршрут із п'яти контрольних точок
(R13), планування A* на карті SLAM з LiDAR, слідування шляхом, перебудова шляху навколо нової
перешкоди, автоматична посадка, аварійна посадка при відмовах.

Репозиторій: https://github.com/vipperio/uav_coursework

| Варіант 13 | Значення (усе в `src/uav_mission/config/`) |
|---|---|
| Маршрут R13 (Δx; Δy), м | (4,6; 0,8) → (7,0; −0,4) → (8,2; −1,1) → (6,4; 0,5) → (4,6; 1,4) |
| Алгоритм B | A*, діагональна (octile) евристика, 8 сусідів, вага 1,0, вартість діагоналі √2, без зрізання кутів |
| Безпечний відступ | 0,7 м |
| Гранична швидкість | 0,6 м/с |
| Допустима помилка (досліджуваний параметр) | 0,20 м базова; досліджено 0,10 / 0,20 / 0,40 м |
| Згладжування | до збіжності (базове) |

## 1. Вимоги до системи

- Windows 11 з WSL2 і WSLg (графічні вікна Linux) або нативна Ubuntu 22.04;
  ≥ 16 ГБ ОЗП, ≥ 30 ГБ вільного місця (ROS 2, Gazebo, ArduPilot і їх складання);
- Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic, ArduPilot SITL (ArduCopter) з DDS,
  робочий простір `ardupilot_gz` (типово `~/ardu_ws`, інший шлях — змінна `ARDU_WS`),
  Cartographer ROS;
- Python 3.10, pytest, pytest-cov, flake8, matplotlib, PyYAML, tmux.

## 2. Встановлення середовища

### 2.1 WSL2 (Windows 11)

У PowerShell від адміністратора:

```powershell
wsl --install -d Ubuntu-22.04
wsl --update                 # WSLg для вікон Gazebo / RViz
```

Після перезавантаження відкрити Ubuntu 22.04, створити користувача. Далі всі команди — у
терміналі Ubuntu. На нативній Ubuntu 22.04 цей крок пропускається.

### 2.2 ROS 2 Humble, Gazebo Harmonic, ArduPilot SITL

```bash
git clone https://github.com/vipperio/uav_coursework.git ~/uav_coursework
cd ~/uav_coursework
./scripts/install_environment.sh      # ідемпотентний; журнал у ~/uav_install.log
```

Скрипт встановлює ROS 2 Humble (apt), Gazebo Harmonic (`gz-harmonic`, репозиторій OSRF),
Micro-XRCE-DDS-Gen, залежності ArduPilot, вихідні коди `ardupilot_gz` (`ros2_gz.repos`:
ArduPilot, ardupilot_gazebo, ardupilot_ros, ardupilot_sitl), Cartographer, pytest-cov і
matplotlib, і складає робочий простір до `ardupilot_gz_bringup`. Встановлення триває
1–2 години (складання ArduPilot).

### 2.3 Особливості WSL2

- **Рендеринг.** Сервер симуляції завжди рендерить LiDAR на процесорі
  (`LIBGL_ALWAYS_SOFTWARE=1`). Вікно Gazebo відкриває `scripts/gui_window.sh`: перевіряє
  драйвер GPU (`glxinfo`, 4 с `glxgears`; пакет `mesa-utils`), бере GPU, якщо він працює, інакше
  процесор; якщо вікно на GPU впало, воно відкривається знову на процесорі. `--gui-software` —
  одразу процесор. Що вибрано, видно в журналі вікна (`Gazebo window rendering: ...`).
  На AMD Radeon (D3D12, OpenGL 4.2, драйвер Windows 27.20.11044.7) перевірка не проходить:
  сервер з `gpu_lidar`, вікно (ogre2 і ogre) і `glxgears` падають за кілька секунд з
  Mesa 23.2.1 і 25.0.7. Mesa 25 без `GALLIUM_DRIVER=d3d12` мовчки бере llvmpipe (процесор),
  тому вікно без `LIBGL_ALWAYS_SOFTWARE` відкривається, але не на GPU.
- **Шляхи моделей.** `iris_maze.launch.py` передає robot_state_publisher модель з URI
  `package://ardupilot_gazebo/models/...`; без `$ARDU_WS/install/<pkg>/share` у `SDF_PATH` і
  `GZ_SIM_RESOURCE_PATH` дрон не з'являється. Це виправляє `scripts/sim_env.sh`.
- **Швидкість.** Симуляція працює повільніше реального часу (RTF 0,4–0,7), тому всі
  тайм-аути рахуються у часі симуляції (`/clock`).

## 3. Складання

```bash
cd ~/uav_coursework
source scripts/sim_env.sh             # ROS 2 + ardu_ws + шляхи моделей
colcon build --symlink-install        # пакет src/uav_mission -> build/, install/, log/
source install/setup.bash
```

`run_mission.sh` складає пакет сам перед кожним запуском, тому окреме складання потрібне лише
для ручної роботи з вузлами.

## 4. Запуск сценаріїв

Одна команда на запуск (NFR-1): складає пакет, запускає Gazebo + ArduPilot SITL (у сесії tmux
`sim`), чекає готовності, запускає `mission.launch.py` (Cartographer і вузли місії) зі
сценарієм `config/scenarios/<СЦЕНАРІЙ>.yaml`. Запуск закінчується, коли журнал записано;
`--stop-at-end` після цього зупиняє симуляцію.

```bash
./scripts/run_mission.sh t1_readiness --stop-at-end         # Т1: перевірка готовності, без польоту
./scripts/run_mission.sh t2_route --stop-at-end             # Т2: повний маршрут R13
./scripts/run_mission.sh t3_static_obstacle --stop-at-end   # Т3: статична перешкода
./scripts/run_mission.sh t4_dynamic_obstacle --stop-at-end  # Т4: перешкода під час польоту
./scripts/run_mission.sh t5_tolerance_010 --stop-at-end     # Т5: допуск 0,10 м (також _020, _040)
./scripts/run_mission.sh e1_no_path --stop-at-end           # аварійний: немає шляху
./scripts/run_mission.sh e2_lidar_loss --stop-at-end        # аварійний: втрата LiDAR
./scripts/run_mission.sh e3_odometry_loss --stop-at-end     # аварійний: втрата одометрії
./scripts/run_mission.sh e4_critical_distance --stop-at-end # аварійний: перешкода ближче критичної відстані
```

Ключі `run_mission.sh`:

| Ключ | Призначення |
|---|---|
| `--gui` | вікно Gazebo: на GPU, якщо драйвер працює, інакше на процесорі |
| `--gui-software` | вікно Gazebo на процесорі, без спроби GPU; поєднується з `--gui-panels` і `--gui-demo` |
| `--gui-panels` | те саме, що `--gui`, з панелями Component Inspector і Entity Tree; розмір під ліву частину екрана 1920 × 1080 (`GUI_WIDTH`, `GUI_HEIGHT`) |
| `--gui-demo` | полегшене вікно Gazebo для відео: 1280 × 720, мінімум панелей, світ без неба і тіней |
| `--light-world` | світ без неба і тіней (без вікна або з будь-яким вікном) |
| `--gui-engine=E` | рушій рендерингу вікна: `ogre2` (типово) або `ogre` |
| `--camera VIEW` | камера вікна Gazebo після старту: `top`, `overview`, `leg1`, `follow` (`scripts/demo_camera.sh`) |
| `--demo-view` | вузол `demo_visualizer` і RViz з `config/demo.rviz` |
| `--windows L` | розкласти вікна на екрані Windows: `side`, `gazebo`, `rviz` (`scripts/demo_windows.sh`) |
| `--obstacle X Y` | координати перешкоди сценарію (світова система Gazebo) замість типових |
| `--leg N` | перешкода на ділянці N (від точки N−1 до N): з'являється, поки дрон зависає в точці N−1 (N = 1 — через 1 с після початку ділянки) |
| `--stop-at-end` | зупинити симуляцію після запису журналу |
| `--timeout S` | обмеження тривалості всього запуску, с реального часу |
| `--output-root DIR` | записати журнал в інший каталог (демонстрації) |

| Сценарій | Що відбувається | Критерій |
|---|---|---|
| `t1_readiness` | запуск, перевірка тем, сервісів, вузлів, TF, prearm | стан `completed` без польоту |
| `t2_route` | повний маршрут R13 | усі точки в межах допуску, посадка |
| `t3_static_obstacle` | ящик 0,6 × 0,6 м на прямій старт → P1, до зльоту | обхід спланований, усі точки, посадка |
| `t4_dynamic_obstacle` | ящик 0,5 × 0,5 м на запланованому шляху ділянки 1, через 1 с після її початку (типово (6,2; 1,2)) | зупинка, перешкода на карті, перебудова, місія продовжена |
| `t5_tolerance_010/020/040` | Т2 з допуском 0,10 / 0,20 / 0,40 м | дані для порівняння |
| `e1_no_path` | єдиний прохід зі стартової кімнати закрито до зльоту | аварійна посадка після `timeouts.replan`, без команд після посадки |
| `e2_lidar_loss` | скан зникає через 2 с після початку ділянки 2 | аварійна посадка |
| `e3_odometry_loss` | одометрія зникає через 2 с після початку ділянки 2 | аварійна посадка |
| `e4_critical_distance` | ящик 0,3 м на захід від дрона, що зависає в P1, поверхня за 0,40 м від центру (не на діагоналі, де гвинти) | жодного руху до перешкоди, спершу вихід із зони відступу |

Кожен запуск пише `experiments/<сценарій>/<час старту>/`:
- `metrics.json` — показники таблиці 7, результат, параметри, перешкоди і коли вони з'явились
  на карті;
- `telemetry.csv` — 5 Гц: поза, висота, одометрія, команда швидкості, найближче значення
  LiDAR, поточна ціль;
- `events.jsonl` — стани, виклики сервісів, плани, події безпеки, слідування і сценарію;
- `paths.json` — усі опубліковані шляхи;
- `map.pgm` + `map.yaml` — фінальна карта SLAM (формат map_server).

Зведення і рисунки (з JSON запусків, не вручну):

```bash
python3 scripts/build_report.py      # experiments/summary/*.csv, summary.json, графіки Т5
python3 scripts/plot_run.py experiments/t4_dynamic_obstacle/<запуск>  # карта, шлях, трек
```

## 5. Демонстрація з вікном Gazebo і перешкода з довільними координатами

### Демо-режим для відео (одна команда)

```bash
./scripts/demo_t4.sh 6.2 1.2                 # Т4 з ящиком у (X; Y); також --leg N
./scripts/demo_t4.sh 6.2 1.2 --gui-software  # вікно Gazebo на процесорі, без перевірки GPU
./scripts/demo_t4.sh 6.2 1.2 --no-gazebo     # лише RViz
python3 scripts/show_run.py <каталог запуску> # показники і події (каталог друкує demo_t4.sh)
python3 scripts/plot_run.py <каталог запуску> --out <каталог запуску>/map.png
./scripts/stop_mission.sh
```

`demo_t4.sh` запускає Т4 з вікном Gazebo (панелі Component Inspector і Entity Tree праворуч;
камера сама летить за дроном ззаду і зверху, інший вигляд — `--camera top|overview|leg1`,
`scripts/demo_camera.sh`), вузол `demo_visualizer` і RViz з
`config/demo.rviz` (карта SLAM, зона відступу, поточний, перший і перебудовані шляхи, точки з
колом допуску, ящик, трек, точки LiDAR) і розкладає вікна на екрані Windows (`scripts/demo_windows.sh`).
Якщо RViz завис, `scripts/rviz_window.sh` за 6 с відкриває його знову.
Журнал пишеться в `~/.ros/uav_coursework/demo_runs/`, а не в `experiments/`, тож таблиці не
змінюються. Симуляція лишається після посадки, щоб кінцевий кадр був на екрані.

Типовий вигляд `demo_t4.sh 6.2 1.2` (слідкуюча камера, бічні панелі, RViz поруч; Mesa 25.0.7,
вікно на процесорі; один політ): RTF 0,32, політ від зльоту до посадки 156 с, Gazebo
2,2 кадра/с, RViz 15 кадрів/с; від команди до зльоту 56 с.

Порівняння варіантів (програмний рендеринг, Mesa 23.2.1, нерухома камера `top`, вікно без бічних
панелей; один політ Т4 на варіант, ділянка від зльоту до посадки; RTF = час симуляції /
реальний час). Виміряно іншого дня, тож з числами вище напряму не порівнюється:

| Варіант | RTF | Реальний час польоту, с | CPU вікна Gazebo / RViz, % |
|---|---|---|---|
| без вікон | 0,28 | 181 | — |
| вікно Gazebo (`--gui-software`), на передньому плані | 0,22; 0,22 | 233; 232 | 136; 130 |
| полегшене вікно (`--light`, `gazebo_gui_demo.config`) | 0,18; 0,20 | 277; 255 | 118; 127 |
| полегшене вікно, рушій `ogre` | 0,17 | 304 | 201 |
| лише RViz (`--no-gazebo`) | 0,21 | 245 | — / 16 |
| Gazebo (`--light`) + RViz поруч | 0,19 | 270 | 88 / 24 |

Вікно, закрите іншими вікнами, WSLg не рендерить (RTF як без вікон). Вікно Gazebo оновлюється
≈ 3 кадри/с, RViz — 15 кадрів/с; полегшена конфігурація не пришвидшила симуляцію, тому
типовою є стандартна (`--light` лишено як опцію). Для відео найплавніше зображення дає RViz:
у ньому видно оновлення карти і перебудову шляху.

```bash
./scripts/run_mission.sh t4_dynamic_obstacle --gui-software --obstacle X Y
```

Перешкода з'явиться в (X; Y) через 1 с після початку першої ділянки; з `--leg N` — поки дрон
зависає в точці N−1 перед ділянкою N, наприклад `--obstacle 0.4 1.95 --leg 3`. Інший спосіб — будь-коли
під час польоту (наприклад, сценарій `t2_route`), з другого терміналу:

```bash
./scripts/spawn_obstacle.sh X Y 0.5 0.5 4.0 box1     # X Y [SIZE_X SIZE_Y HEIGHT NAME]
./scripts/spawn_obstacle.sh --remove box1             # прибрати
```

X, Y — світові координати Gazebo: старт (8,4; 1,8), ділянка 1 іде на захід до P1 (3,8; 1,0)
через прохід x = 5, −1 < y < 2. Цілі у світових координатах: P1 (3,8; 1,0), P2 (1,4; 2,2),
P3 (0,2; 2,9), P4 (2,0; 1,3), P5 (3,8; 0,4). Обмеження:
- ящик за 0,7–0,8 м від контрольної точки: точку досягнуто з найближчої вільної клітини
  (зсув до `planner.goal_search_radius` = 0,1 м, подія `goal_moved`);
- ящик ближче 0,7 м до точки (точка в зоні відступу): після
  `replanning.skip_blocked_waypoint_after` = 2 с спроб точку пропущено (подія
  `waypoint_skipped`), місія продовжується до наступної точки і завершується посадкою зі
  `success = false` і списком `skipped_waypoints` у `metrics.json`; вузол `obstacle_placer`
  попереджає про такі ящики заздалегідь. Якщо ж до вільної точки немає проходу (E1) —
  аварійна посадка через `timeouts.replan`;
- ящик, що з'являється ближче ~0,4 м до дрона в русі, може зачепити гвинти раніше за
  будь-яку реакцію: від появи в Gazebo до появи в скані минає ~0,3 с, а гальмування з
  0,6 м/с — ~0,35 м. Відступ 0,7 м гарантовано, якщо ящик з'являється далі ~1,35 м перед
  дроном у русі (у запуску з `--obstacle 6.6 1.3` ящик за 1,32 м дав мінімум 0,67 м, без
  зіткнення). Ящик прямо на дроні відкладається, доки дрон не відлетить (`body_clearance`).

Якщо вікно Gazebo не відкривається — див. `~/.ros/uav_coursework/gz_gui_<час>.log`; без вікна місія
виконується так само (`run_mission.sh` без `--gui-software`), а хід видно з журналу і
`plot_run.py`.

## 6. Зупинка

```bash
./scripts/stop_mission.sh     # вузли місії, SLAM і симуляція
./scripts/stop_sim.sh         # лише симуляція
```

## 7. Тести

```bash
./scripts/run_tests.sh
```

Одна команда: flake8 (рядок 99) і pytest з покриттям гілок. Скрипт друкує два показники
покриття:
- **`uav_mission.core` — 100 %** (обов'язково, інакше скрипт завершується з помилкою). У
  `core/` уся логіка без ROS: планування, карта, слідування, автомат станів місії, безпека,
  метрики, журнал, сценарії. Тести — чистий Python, без симулятора.
- **увесь пакет `uav_mission` — 99 %** (3118 операторів, 30 не виконано; 349 тестів). Решта — модулі
  `uav_mission/nodes/`, яким потрібен ROS 2: тонкі обгортки вузлів (підписки, публікації,
  таймери, клієнти сервісів, TF). Вони перевіряються тестами `test/nodes/`, які створюють
  справжні вузли rclpy в окремому домені DDS (`ROS_DOMAIN_ID=87`) і обмінюються з ними
  повідомленнями (пропускаються, якщо ROS 2 не встановлено), і повними запусками сценаріїв у
  симуляторі. Непокриті рядки — гілки завершення роботи вузла і обробки винятків rclpy.

## 8. Архітектура

| Вузол | Роль | Логіка в `core/` |
|---|---|---|
| Cartographer (`launch/slam.launch.py`, `config/cartographer.lua`) | 2D SLAM: `/scan` + `/odometry` → `/map`, TF `map → odom` | — |
| `mission_manager` | готовність, GUIDED, арм, зліт, контрольні точки, перебудова, посадка, аварійна посадка | `mission_controller`, `service_retry`, `mission_state_machine`, `watchdog` |
| `planner` | A* на карті SLAM із накладеним свіжим сканом, перевірка поточного шляху | `planning_pipeline`, `planners/`, `traversability`, `path_smoothing`, `path_validation` |
| `path_follower` | єдиний видавець `/ap/v1/cmd_vel`: слідування «морквиною» зі сповільненням, нуль у станах утримання, зупинка перед перешкодою | `follower_logic`, `path_following` |
| `safety_monitor` | свіжість одометрії, скану, карти, TF, стану ArduPilot; критична відстань | `safety_logic` |
| `mission_logger` | журнал, телеметрія, звіт таблиці 7, шляхи, фінальна карта | `mission_logbook`, `mission_metrics`, `map_export` |
| `obstacle_placer` | створює перешкоди сценарію в Gazebo за тригером | `scenario_obstacles`, `scenario_triggers` |
| `sensor_relay` | ретранслює теми датчиків місії і обриває їх за тригером (сценарії втрати даних) | `sensor_dropout`, `scenario_triggers` |
| `demo_visualizer` | лише демонстрація (`scripts/demo_t4.sh`): шари RViz — зона відступу, перший і перебудовані шляхи, точки з колом допуску, перешкода, трек; на місію не впливає | `demo_view` |

Теми (назви — параметри `topics.*`): `/mission/state` (std_msgs/String, latched),
`/mission/goal` (geometry_msgs/PoseStamped), `/planner/path` (nav_msgs/Path),
`/planner/reports`, `/mission/events`, `/safety/events`, `/safety/status`,
`/path_follower/events`, `/scenario/events` (std_msgs/String з JSON,
`core/mission_messages.py`). ArduPilot: `/ap/v1/status`, `/ap/v1/cmd_vel`, сервіси
`/ap/v1/prearm_check`, `/ap/v1/mode_switch`, `/ap/v1/arm_motors`,
`/ap/v1/experimental/takeoff`.

Стани місії: `waiting_for_system → prearm_check → setting_guided → arming → taking_off →
planning → following_path → holding_at_waypoint → (planning … | landing) →
waiting_for_landing → completed`; `waiting_for_replan` після заблокованого шляху, перешкоди
або невдалого плану; з кожного польотного стану — `failsafe_landing → failed`, з наземних —
`failed`.

Безпечний відступ у польоті: перешкоди розширюються на `safety_margin` (0,7 м) плюс
`tracking_error_allowance` (0,1 м) для планування; «морквина» не проходить кут, доки дрон не
підійде до нього на `corner_switch_distance`, і швидкість знижується перед кутами. Поточний
шлях перевіряється з самим відступом. Слідування зупиняється, коли відбиття ближче
`stop_distance_ahead` у вузькому секторі напрямку руху і лежить у коридорі шляху попереду
(`path_corridor_half_width` = відступ; обхід, що проходить повз ящик на 0,8 м, не зупиняє
дрона), або ближче `near_stop_distance`
(= відступ) у широкому секторі. Якщо дрон опинився в зоні відступу (перешкода з'явилась
поруч), новий шлях починається з виходу з неї (`planner.start_search_radius`). Контрольна
точка в зоні планування, але поза відступом, досягається з найближчої вільної клітини
(`planner.goal_search_radius`); точка в зоні відступу пропускається
(`replanning.skip_blocked_waypoint_after`). Втрата висоти
нижче `flight.min_flight_height` у польоті (зіткнення) — аварійна посадка.

### Системи координат (виміряно в симуляторі)

- Дерево TF: `map → odom` (Cartographer) `→ base_link` (поза з Gazebo)
  `→ base_scan, imu_link, rotor_*` (robot_state_publisher).
- `/odometry` (кадр `odom`) — світова система Gazebo; на старті (8,40; 1,80).
- `map` починається там, де стоїть дрон при старті Cartographer, осі паралельні світовим.
  Планування — у `map`; x0, y0 формул (3), (4) — положення `map → base_link` при армі.
- `map` плоска, тому висота береться з `odom → base_link`.
- ArduPilot читає `/ap/v1/cmd_vel` з `frame_id: map` як свою систему ENU, осі якої
  збігаються з `odom`; слідування повертає швидкість із `map` SLAM в осі `odom`.
- У режимі GUIDED ArduPilot тримає останню швидкість кілька секунд, тому слідування публікує
  явний нуль у кожному стані утримання і при завершенні.

### Конфігурація SLAM

`config/cartographer.lua` взято з `ardupilot_ros/ardupilot_cartographer` зі змінами:
публікується лише `map → odom` (`provide_odom_frame = false`, `published_frame = "odom"`),
бо `odom → base_link` уже публікує Gazebo; діапазон LiDAR 0,08–10 м; менші підкарти і
сильніша ймовірність попадання, щоб нова перешкода у вже нанесеному вільному просторі ставала
зайнятою за ~1–5 с. Планувальник додатково наносить свіжий скан на карту.

## 9. Параметри конфігурації

Усі параметри — ROS 2 parameters у `src/uav_mission/config/mission.yaml`; файл сценарію і
файл перевизначень (`--obstacle`) накладаються поверх нього. Числа варіанта в коді відсутні.

| Розділ | Основні параметри |
|---|---|
| `route` | `offsets_x`, `offsets_y` — зміщення R13 від положення при армі |
| `planner` | `algorithm` (`astar` / `weighted_astar` / `dijkstra`), `neighborhood` (4 / 8), `heuristic` (`manhattan` / `diagonal` / `euclidean` / `none`), `heuristic_weight`, `start_search_radius`, `goal_search_radius` 0,1 |
| `map` | `safety_margin` 0,7, `tracking_error_allowance` 0,1, `occupied_threshold`, `allow_unknown_cells`, `unknown_cell_cost_factor`, `scan_overlay_*` |
| `smoothing` | `mode` (`disabled` / `single_pass` / `until_converged`), `max_iterations` |
| `path_following` | `max_speed` 0,6, `min_speed`, `approach_gain`, `lookahead_distance`, `corner_angle_threshold`, `corner_switch_distance` |
| `waypoint` | `acceptance_tolerance` 0,20, `settle_time`, `hold_time` |
| `obstacle_detection` | `critical_distance` 0,5, `stop_distance_ahead` 1,15, `path_corridor_half_width` 0,7, `heading_sector_half_angle`, `near_stop_distance`, `near_sector_half_angle`, `goal_clearance` |
| `flight` | `takeoff_altitude` 2,0, `altitude_hold_gain`, `max_vertical_speed`, `min_flight_height`, режими GUIDED / LAND |
| `timeouts` | `system_ready`, `takeoff`, `leg`, `mission`, `replan` 15, `landing` (с часу симуляції) |
| `service_calls`, `replanning`, `data_freshness`, `rates`, `metrics`, `logging`, `frames`, `topics`, `services`, `readiness` | повтори викликів, період перевірки шляху, пропуск заблокованої точки через 5 с, максимальний вік даних, частоти, пороги метрик, каталог журналів, кадри, назви тем і сервісів, обов'язкові вузли |
| `obstacles` (сценарії) | паралельні списки `names`, `x`, `y`, `size_x`, `size_y`, `height`, `trigger` (`start` / `following` / `holding`), `trigger_leg`, `trigger_delay`, `relative_to_drone` |
| `sensor_dropout` (сценарії) | `names`, `input_topics`, `output_topics`, `message_types`, тригер, `duration` (0 — назавжди) |

Новий сценарій — новий YAML-файл у `config/scenarios/` (NFR-9). Точка старту дрона і тип
LiDAR — `config/simulation.yaml`; початкова точка (8,4; 1,8) обрана так, щоб усі цілі R13
лежали у вільному просторі не ближче 1,0 м до стін (`scripts/check_start_pose.py`).

## 10. Структура репозиторію

```
scripts/
  install_environment.sh   встановлення середовища
  run_mission.sh           один запуск сценарію
  stop_mission.sh          зупинка всього
  start_sim.sh, stop_sim.sh, wait_for_sim.sh, sim_env.sh   керування симуляцією
  spawn_obstacle.sh        створити / прибрати ящик у світі під час роботи
  run_tests.sh             flake8 + тести з покриттям (одна команда)
  build_report.py          зведені CSV / summary.json і графіки Т5 з журналів запусків
  plot_run.py              рисунок запуску: карта SLAM, зона відступу, плани, трек, перешкоди
  gazebo_snapshots.py      знімки вікна Gazebo в обрані моменти місії
  summarize_runs.py        таблиця запусків з відстанню треку до стін
  check_start_pose.py      перевірка маршруту відносно стін для точки старту
  demo_t4.sh               демонстрація Т4 однією командою (розділ 5)
  demo_camera.sh           камера вікна Gazebo: overview / top / follow / leg1
  gui_window.sh            вікно Gazebo: GPU, якщо драйвер працює, інакше процесор
  rviz_window.sh           RViz демо-режиму, перезапуск при зависанні
  demo_windows.sh          розкладка вікон Gazebo і RViz на екрані Windows (WSLg)
  show_run.py              показники і ключові події одного запуску
src/uav_mission/
  config/                  mission.yaml, scenarios/*.yaml, simulation.yaml, cartographer.lua,
                           gazebo_gui.config (вікно 1600 × 1000), gazebo_gui_demo.config
                           (полегшене вікно), gazebo_gui_panels.config (бічні панелі), demo.rviz, no_overrides.yaml
  launch/                  mission.launch.py (SLAM + вузли), slam.launch.py
  uav_mission/core/        логіка без ROS (100 % покриття)
  uav_mission/nodes/       вузли ROS 2 (тонкі обгортки) і node_support
  test/core/, test/nodes/  тести pytest
experiments/               журнали запусків (каталог на запуск), summary/ (CSV, JSON),
                           figures/ (графіки, рисунки карт, знімки Gazebo)
                           leg_obstacles/ (перешкода на ділянках 2–5, таблиця 3.8 записки;
                           build_report.py їх не враховує)
```

Модулі `uav_mission/core`:

| Модуль | Відповідальність |
|---|---|
| `grid_map` | OccupancyGrid → сітка, формули (5), (6), класи клітин, накладання скану |
| `traversability` | розширення перешкод, вартість невідомих клітин, сітка планування |
| `planners/` | спільний інтерфейс `PathPlanner`, A* / Weighted A* / Dijkstra, сусідства, евристики, фабрика і реєстр |
| `planning_pipeline` | карта + скан → розширена сітка → планувальник → згладжування → шлях + звіт; перевірка поточного шляху |
| `path_geometry` | лінії supercover, довжина шляху, лічильники переходів і поворотів |
| `path_smoothing` | вилучення колінеарних точок і згладжування скороченням |
| `path_validation` | перевірка решти шляху на оновленій карті |
| `path_following` | «морквина», профіль швидкості, обробка кутів |
| `follower_logic` | режим слідування за станом місії, зупинка перед перешкодою, поворот систем, утримання висоти |
| `mission_route` | зміщення → цілі за (3), (4), похибка (8), прибуття з допуском |
| `mission_controller` | логіка менеджера місії: обробники станів, повтори, тайм-аути, аварійна посадка |
| `service_retry`, `watchdog`, `safety_logic`, `lidar_analysis`, `mission_state_machine` | повтори викликів, свіжість даних і таймери етапів, події безпеки, обробка скану, стани і переходи |
| `mission_metrics`, `mission_logbook`, `mission_messages`, `map_export` | показники таблиці 7, журнал запуску, JSON повідомлень, карта ↔ PGM |
| `mission_config` | типізована перевірена конфігурація з параметрів ROS 2 |
| `scenario_triggers`, `scenario_obstacles`, `sensor_dropout` | тригери, перешкоди і втрата даних сценаріїв |
| `frames` | 2D-перетворення, пози з повідомлень, кут ↔ кватерніон |
| `demo_view` | дані для RViz у демонстрації: шар зони відступу, історія шляхів з ознакою перебудови, трек |

## 11. Джерела і запозичені фрагменти

- ArduPilot `ardupilot_gz` — світ `maze`, модель Iris з LiDAR, запуск SITL + Gazebo
  (`iris_maze.launch.py`), використовуються без змін: <https://github.com/ArduPilot/ardupilot_gz>
- ArduPilot `ardupilot_ros` / `ardupilot_cartographer` — основа `config/cartographer.lua` і
  `launch/slam.launch.py` (змінені параметри перелічені в розділі 8):
  <https://github.com/ArduPilot/ardupilot_ros>
- ArduPilot, системи координат команди швидкості DDS:
  `libraries/AP_DDS/AP_DDS_ExternalControl.cpp`, <https://github.com/ArduPilot/ardupilot>
- `config/gazebo_gui.config` — типовий `gui.config` Gazebo Sim 8 (gz-sim8) зі зміненим
  розміром вікна і двома вилученими панелями; `config/gazebo_gui_demo.config` — той самий
  файл з меншим вікном, мінімумом панелей і стандартними плагінами CameraTracking,
  WorldStats, CameraFps.
- Обхід клітин відрізка (supercover): A. Patel, «Line drawing on a grid», Red Blob Games,
  <https://www.redblobgames.com/grids/line-drawing/>.
- Діагональна (octile) евристика: A. Patel, «Heuristics», Amit's A* pages,
  <http://theory.stanford.edu/~amitp/GameProgramming/Heuristics.html>.
- P. Hart, N. Nilsson, B. Raphael, «A Formal Basis for the Heuristic Determination of
  Minimum Cost Paths», IEEE Trans. SSC, 1968 (алгоритм A*).
- Методичні вказівки до курсового проєкту (формули (3)–(8), таблиці 5, 7, 9–11).

Решта коду (`src/uav_mission`, `scripts/`) написана для цього проєкту.
