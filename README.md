# Project_Individu-

Sistem navigasi kursi roda listrik di Fakultas Teknik UGM menggunakan ROS 2, LiDAR MID360, IMU, GLIM, dan Nav2.

- `src/ev_autonomy` dan `src/ev_costmap_layers` menangani lokalisasi, perencanaan jalur, dan penghindaran objek.
- `src/canbus_cmd_vel`, `src/gps_m100_reader`, dan `firmware` menangani komunikasi perangkat.
- `web/navigasi`, `web/launcher`, dan `scripts/dashboard_navigasi.py` menyediakan antarmuka Jetson.
- `jalankan_uji_lokalisasi.sh` menjalankan navigasi. `all_launch_lidar_imu.sh` menjalankan pemetaan.

Repositori berisi kode utama dan konfigurasi aplikasi. Pengoperasian di Jetson memerlukan ROS 2 Humble, Nav2, driver Livox, GLIM, lidar_localization_ros2, dan paket peta lokal yang sesuai. Aset denah web hanya digunakan untuk tampilan.
