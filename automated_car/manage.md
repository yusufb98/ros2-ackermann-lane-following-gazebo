After every change you make, you must document all significant updates in the corresponding file under the /docs directory.

For example, there should be an endpoints folder where all endpoints are listed and clearly described, including what each one does.

For every written module, there must be documentation explaining its purpose, responsibilities, and how it fits into the system.

Thanks to these rules, the project will always have up-to-date documentation describing what has been implemented, which systems are used, and what each system is responsible for.

Always respond in Turkish in the chat.
Write all code and code comments in English.
Avoid unnecessary or redundant comments.

---

## Changelog (project-local)

- 2026-01-27: GitHub Release Preparation:
  - Profesyonel README.md: badges, feature table, architecture diagram, quick start guide
  - CONTRIBUTING.md eklendi: code style, commit conventions, PR process
  - .gitignore eklendi: build artifacts, IDE files, temp files
  - assets/ klasörü ve placeholder oluşturuldu
  - `lane_obstacle_switcher` parametreleri iyileştirildi: 
    - `obstacle_distance: 5.0→2.5`, `switch_hold_sec: 5.0→8.0`, `cooldown_sec: 3.0→10.0`
    - Bu, çok sık şerit değiştirme (oscillation) problemini çözdü
  - `lane_follower` recovery davranışı eklendi:
    - `_last_peak_side` tracking: son görülen peak yönü kaydediliyor
    - `hold_recovery` modu: 15+ frame hold sonrası, son peak yönünün tersine dönüş
    - Araç pistten çıkınca geri dönebiliyor
  - Dokümantasyon güncellendi: `lane_follower.md` ve `lane_obstacle_switcher.md`

- 2026-01-27: Lane demo tuning ve engel eklenmesi:
  - Kamera aşağı bakış açısı artırıldı (0.35→0.55 rad) ki şerit çizgileri ROI'de daha iyi görünsün.
  - `lane_follower` parametreleri sim için optimize edildi: düşük hız (0.5 m/s), daha yumuşak direksiyon (`steer_alpha=0.25`), daha geniş ROI (`roi_y_start=0.50`), beklenen şerit genişliği ayarlandı (180px).
  - `track_2lane.sdf` world'e sağ şeritte (x=12, y=-0.35) kırmızı test engeli eklendi → araç bu engeli LiDAR ile algılayıp sol şeride geçmeli.

- 2026-01-27: `lane_follower` stabilite/robustluk çalışması (yalpalama ve yanlış merkez seçimi):
	- HSV maske saturasyonunda (ROI neredeyse tamamen beyaz) top-hat tabanlı segmentasyon fallback'i eklendi (`use_tophat_fallback`, `mask_saturation_frac`, `tophat_*`).
	- Çoklu peak durumunda 3 çizgiye clustering ve daha iyi triplet seçimi eklendi; debug log'a `seg=` ve `mode=` alanları kondu.
	- Peak'ler görüntünün tek tarafında kümelendiğinde (1/2 peak ve ayrıca 3+ peak / triplet tek-taraf) artık yeni merkez “tahmin” edilmiyor; son güvenilir `lane_center` tutuluyor (hold davranışı). Bu kapsamda `3peaks_fallback` benzeri tahmin yolu kaldırıldı.
	- `peaks_span_center_min_frac` ile merkez-span sanity eşiği eklendi/iyileştirildi.
	- `lane_width` güncellemesi yalnızca güvenilir 2/3-çizgi tespitlerinde yapılacak şekilde sınırlandı (hold modlarında width güncellenmiyor).
	- Hold-path crash düzeltmesi: tek-taraf triplet reddedilip son `lane_center` tutulduğunda bazı değişkenler tanımsız kalıp node'un çökmesine neden oluyordu (UnboundLocalError); hold durumunda triplet tabanlı hesaplar atlanacak şekilde düzeltildi.
	- Dokümantasyon güncellendi: `docs/modules/lane_follower.md` (yeni sanity/hold ve width gating davranışı).
- 2026-01-26: `docs/` dokümantasyon iskeleti eklendi (modules/topics) ve mevcut `simple_publisher` için ilk dokümanlar yazıldı.
- 2026-01-26: `cmd_vel_to_ackermann` ve `mode_manager` node'ları eklendi; `ackermann_msgs`/`geometry_msgs` bağımlılıkları tanımlandı; ilgili `docs/modules` ve `docs/topics` dokümanları eklendi.
- 2026-01-26: `control_stack.launch.py` için `docs/launch` dokümanı ve `/ackermann_cmd_in` topic dokümanı eklendi.
- 2026-01-26: `mode_manager` runtime param update sonucu için `SetParametersResult` düzeltildi (param set ederken runtime hata riskini kaldırır).
- 2026-01-26: `mode_manager` ve `cmd_vel_to_ackermann` için shutdown yolu sert kill/interrupt durumlarına karşı daha dayanıklı hale getirildi.
- 2026-01-26: `docs/README.md` içine `ackermann_msgs` için sistem bağımlılığı notu eklendi.
- 2026-01-26: Control topic/contract sabitlendi: `/ackermann_cmd_raw` (pre-safety), `/ackermann_cmd` (safety output) ve controller topic'leri için docs eklendi.
- 2026-01-26: `safety_gate`, `waypoint_loader`, `waypoint_follower`, `lidar_avoidance` node'ları eklendi; demo launch'lar (`demo_waypoint`, `demo_lidar`, `demo_lane`) ve `control_stack` safety_gate ile güncellendi.
- 2026-01-26: Ignition Gazebo 6 scaffold paketleri eklendi: `automated_car_description` (URDF/Xacro) ve `automated_car_gz` (world/launch). `mode_manager` mux davranışı timer tabanlı yapıldı ve lidar override parametreleri eklendi.
- 2026-01-26: Gazebo Sim 6 için Ackermann steering system plugin ile hareket eden SDF model eklendi; `ros_gz_bridge` köprüsü ve `/ackermann_cmd` -> Twist dönüştürücü (`ackermann_to_twist`) ile `automated_car_gz/bringup.launch.py` gerçek sim bringup haline getirildi.
- 2026-01-26: Gazebo modeline LiDAR + kamera sensör scaffold'ı eklendi; `bringup.launch.py` içine `/scan` ve `/camera/*` için opsiyonel bridge + ROS remap'leri eklendi.
- 2026-01-26: `control_stack.launch.py` launch arg'ları eklendi (mode/wheelbase/limitler); Gazebo içinde tek komutla çalıştırmak için `automated_car_gz/sim_control_stack.launch.py` ve sim doğrulama checklist'i (`docs/validation/gazebo_sim.md`) eklendi.
- 2026-01-26: Gazebo bringup'a `wheelbase_m` ve `max_yaw_rate_rad_s` launch arg'ları eklendi; ayrıca sim içinde tek komutla controller demo çalıştırmak için `automated_car_gz/demo_*_sim.launch.py` launch'ları eklendi ve validation dokümanı güncellendi.
- 2026-01-26: `ackermann_to_twist` shutdown yolu, launch/signal sırasında `rclpy.shutdown()` iki kez çağrıldığında crash etmeyecek şekilde dayanıklı hale getirildi.
- 2026-01-26: Gazebo `empty.sdf` world'e Sensors system plugin eklendi; böylece `gpu_lidar` ve kamera sensörleri publish edebiliyor.
- 2026-01-26: Gazebo validation dokümanındaki sensor doğrulama komutları (`ros2 topic echo`) Humble CLI uyumlu olacak şekilde güncellendi.
- 2026-01-26: Gazebo modelinde LiDAR/kamera konumları iyileştirildi (LiDAR self-hit azaltma) ve kamera aşağı bakacak şekilde tilt edildi; `empty.sdf` world içine basit lane çizgileri eklendi.
- 2026-01-26: `lidar_avoidance` içine `min_valid_range` filtresi eklendi (çok yakın / self-hit ölçümleri ignore ederek sim demo'da ilerlemeyi kolaylaştırır).
- 2026-01-26: `demo_lidar.launch.py` içindeki LiDAR demo parametreleri (front_sector/min_valid_range) Gazebo sim modelinde daha stabil olacak şekilde ayarlandı.
- 2026-01-26: Sim/demo süreçleri force-kill sonrası oluşan stale publisher sorununa karşı `scripts/kill_automated_car_demo_processes.sh` eklendi; `docs/validation/gazebo_sim.md` içine troubleshooting notu eklendi.
- 2026-01-26: Demo'ları `timeout`/terminal kapanması gibi durumlarda daha temiz kapatmak için `scripts/run_with_automated_car_cleanup.sh` wrapper script'i eklendi.
