# Запуск в подготовленной WSL-среде

Репозиторий: `U:\STU\BC\OOP\autonomous-cleaner`.
В Ubuntu он доступен как `/mnt/u/STU/BC/OOP/autonomous-cleaner`.
Сборка выполняется отдельно, в `/opt/autonomous_cleaner_ws`, чтобы `build`, `install` и `log` не появлялись на диске U:.

Команды ниже задают ExecutionPolicy только для запускаемого процесса PowerShell. Системная политика выполнения сценариев не изменяется.

## Сборка

Открыть PowerShell в папке репозитория и выполнить:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\build.ps1
```

Эквивалентная полная команда:

```powershell
wsl -d Ubuntu-22.04 -u root -- bash -lc 'source /opt/ros/humble/setup.bash && mkdir -p /opt/autonomous_cleaner_ws && cd /opt/autonomous_cleaner_ws && colcon build --base-paths /mnt/u/STU/BC/OOP/autonomous-cleaner/src --parallel-workers 2'
```

## Запуск

Из папки репозитория:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\start.ps1 seed:=42
```

Эквивалентная полная команда:

```powershell
wsl -d Ubuntu-22.04 -u root -- bash -lc 'source /opt/ros/humble/setup.bash && source /opt/autonomous_cleaner_ws/install/setup.bash && ros2 launch cleaner_bringup demo.launch.py seed:=42'
```

В RViz выбрать **2D Goal Pose**, нажать на свободное место и протянуть мышь в направлении желаемой ориентации робота.

Или в другом окне PowerShell задать точную короткую цель:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\set-goal.ps1 -X 2.5 -Y 5.3 -Yaw 0.0
```

Координаты — в метрах, угол — в радианах. Помощник выводит состояние действия и результат; Ctrl+C запрашивает отмену цели.

## Ручное управление

В отдельном интерактивном PowerShell или Windows Terminal выполнить:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\teleop.ps1
```

Помощник сам выбирает ручной режим. Удерживать W/S для движения и A/D для поворота; русская раскладка тоже поддерживается. Пробел — нулевая команда скорости, X — фиксированный режим STOP, M — ручной режим, U — автоматический режим. После U надо отправить новую цель. Нажатия должны идти в окно управления, а не в RViz.

Чтобы завершить запуск, нажать Ctrl+C в терминале запуска или выполнить `powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\stop.ps1`. Для повторяемой расстановки оставить seed 42.

## Проверки

Доменная логика без запущенных ROS-узлов:

```powershell
wsl -d Ubuntu-22.04 -u root -- bash -lc 'cd /mnt/u/STU/BC/OOP/autonomous-cleaner && PYTHONPATH=src/cleaner_app python3 -m pytest -q tests src/cleaner_app/test -m "not ros"'
```

Интеграция после сборки:

```powershell
wsl -d Ubuntu-22.04 -u root -- bash -lc 'source /opt/ros/humble/setup.bash && source /opt/autonomous_cleaner_ws/install/setup.bash && cd /mnt/u/STU/BC/OOP/autonomous-cleaner && RUN_ROS_TESTS=1 python3 -m pytest -q tests -m ros'
```

Интеграционный тест сам создаёт и останавливает запуск без RViz в отдельном ROS-домене.

## Уборка

Робот сам собирает 10 предметов, возит их на станцию партиями 4, 4 и 2 и останавливается:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\start.ps1 autostart_mission:=true seed:=42
```

Если демо уже запущено, миссию начинает `mission.ps1 -Command start`; есть также `pause`, `resume` и `stop`. После ручного управления или STOP робот сам не продолжает, нужна команда `resume`. Подробнее: [mission.md](mission.md).
