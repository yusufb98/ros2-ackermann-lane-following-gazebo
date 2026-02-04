# automated_car docs

Bu klasör, projedeki tüm modüllerin ve ROS arayüzlerinin (topic/service/action) dokümantasyonunu içerir.

## İçerik
- `modules/`: Node'lar ve modüller (amaç, sorumluluklar, parametreler, I/O)
- `topics/`: Kullanılan topic'ler (mesaj tipleri, yayınlayan/abone olan node'lar)
- `validation/`: Pratik doğrulama checklist'leri (özellikle sim)

Demo launch'lar:
- `launch/control_stack.launch.py`
- `launch/demo_waypoint.launch.py`
- `launch/demo_lidar.launch.py`
- `launch/demo_lane.launch.py`
- `launch/monitor.launch.py` (RViz + status)

Gazebo:
- `automated_car_gz/launch/bringup.launch.py` (sim + bridge)
- `automated_car_gz/launch/sim_control_stack.launch.py` (sim + control_stack)
- `automated_car_gz/launch/demo_waypoint_sim.launch.py` (sim + waypoint demo)
- `automated_car_gz/launch/demo_lidar_sim.launch.py` (sim + lidar demo)
- `automated_car_gz/launch/demo_lane_sim.launch.py` (sim + lane demo)

Yeni modüller (MVP):
- `mode_manager`
- `safety_gate`
- `waypoint_loader`
- `waypoint_follower`
- `lidar_avoidance`
- `lane_follower`
- `lane_obstacle_switcher`

Başlangıç topic'leri:
- `/automated_car/chatter`
- `/cmd_vel`
- `/ackermann_cmd_in`
- `/controller/waypoint_cmd`
- `/controller/lidar_cmd`
- `/controller/lane_cmd`
- `/lane/desired_lane`
- `/ackermann_cmd_raw`
- `/ackermann_cmd`
- `/e_stop`

Sensör / state:
- `/waypoints`
- `/scan`
- `/camera/image_raw`
- `/odom`
- `/map`

Sözleşme:
- Control contract: `topics/ackermann_cmd_contract.md`
 - Map: `topics/map.md`

## Sistem bağımlılıkları (ROS)
- Ackermann mesajları için: `sudo apt-get install ros-humble-ackermann-msgs`

## Güncelleme kuralı
Her anlamlı kod değişikliğinde ilgili dokümanı güncelle.
