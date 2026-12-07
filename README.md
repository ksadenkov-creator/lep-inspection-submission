# Обследование ЛЭП в Gazebo

1. Установите [образ Clover 2](https://clover2.klever-doc.tech/ru/Simulator/Installation.html) и запустите его в VMware или UTM. Все команды ниже выполняются в Ubuntu внутри образа.

2. Скачайте проект:

   ```bash
   git clone https://github.com/ksadenkov-creator/lep-inspection-submission.git
   cd lep-inspection
   ```

3. В каждом новом терминале откройте папку `lep-inspection` и подключите ROS и Clover 2:

   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/clover2-dev/install/setup.bash
   ```

4. Создайте случайный мир и запустите симулятор:

   ```bash
   python3 scripts/generate_world.py
   bash scripts/setup_sim.sh
   ```

   Эталонные данные сохраняются в `data/ground_truth.json`.

5. После загрузки симулятора запустите по одной команде в трёх отдельных терминалах:

   ```bash
   python3 -m mission.vision --ros-args -p use_sim_time:=true
   ```

   ```bash
   python3 -m mission.flight --ros-args -p use_sim_time:=true
   ```

   ```bash
   python3 web/server.py
   ```

6. Откройте в браузере Ubuntu [веб-панель](http://127.0.0.1:8080). Перед нажатием «Старт» проверьте, что в `ros2 topic echo /mavros/state` поступает `connected: true`.

7. Результаты обследования можно посмотреть в панели или в терминале:

   ```bash
   ros2 topic echo /insulators std_msgs/msg/String --qos-durability transient_local
   ```
