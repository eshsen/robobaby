# drive

Узел собирает команду движения дифференциального `robocar`: линейную скорость пропускает с ограничением, угловую скорость считает PID по угловой ошибке и публикует `geometry_msgs/msg/TwistStamped` в `/cmd_vel`.

Скопируйте этот каталог в репозиторий, например в `src/drive`.

## Сборка и запуск

```bash
colcon build --symlink-install --packages-select drive
source install/setup.bash
ros2 launch drive drive.launch.py
```

В симуляторе `my_robot` включите время Gazebo:

```bash
ros2 launch drive drive.launch.py use_sim_time:=true
```

Другой YAML:

```bash
ros2 launch drive drive.launch.py params_file:=/path/to/drive.yaml
```

На роботе и в симуляторе декабря команда — `TwistStamped` с `header.frame_id: base_link`. Нулевой `TwistStamped` или пауза дольше 0,3 с переводит Pixhawk в `Hold`; повторный старт требует `Guided` и нового разрешения.

## Входы и выход

| Направление | Топик по умолчанию | Тип |
| --- | --- | --- |
| Вход | `/delta/linear_speed` | `std_msgs/msg/Float32` |
| Вход | `/delta/angular_error` | `std_msgs/msg/Float32` |
| Выход | `/cmd_vel` | `geometry_msgs/msg/TwistStamped` |

Имя топика линейной скорости на курсе и в репозитории не задано. По умолчанию стоит `/delta/linear_speed`; смените параметр `linear_speed_topic`, если у команды другое имя.

Линейная скорость проходит в `twist.linear.x` и ограничивается `±max_linear_speed`. PID держит уставку 0, измерение — угловая ошибка. При положительном `kp` положительная ошибка даёт отрицательную `twist.angular.z`. Если знак детектора обратный, поставьте отрицательный `kp`. Выход ограничивается `±max_angular_speed`.

Если скорость или угловая ошибка ещё не приходили, устарели дольше `input_timeout` или не являются конечным числом, узел публикует нулевой `TwistStamped`.

## Что настраивать на роботе

Файл: `config/drive.yaml`. На живом узле числа можно менять без пересборки:

```bash
ros2 param set /drive_node kp 0.8
ros2 param set /drive_node max_linear_speed 0.10
```

| Параметр | Зачем трогать |
| --- | --- |
| `max_linear_speed` | Потолок линейной скорости, м/с. Сейчас консервативная заглушка 0.10: максимум на страницах курса, в руководстве и в репозитории не указан. |
| `max_angular_speed` | Потолок угловой скорости, рад/с. Сейчас консервативная заглушка 0.30: максимум не указан. |
| `max_angular_error` | Необязательное ограничение модуля ошибки. `0.0` выключает его. |
| `kp`, `ki`, `kd` | PID угловой ошибки. Начните с `kp`, затем `kd`, `ki` оставляйте 0, пока нет постоянного увода. |
| `linear_speed_topic`, `angular_error_topic`, `cmd_vel_topic` | Имена топиков. |
| `control_rate` | Частота публикации команды, Гц. По умолчанию 10. |
| `input_timeout` | Возраст входа, после которого команда становится нулевой. По умолчанию 0.25 с. |

Предел 1,2 м/с со страницы интерфейсов относится к учебной Ackermann-цепочке ПР07–ПР10 и для этого узла не используется.
