# Scripts Dizini

Bu dizin, proje için yardımcı script'leri içerir.

## 📁 Dosyalar

### Kurulum ve Yapılandırma

- **`install_terrain_camera_deps.sh`** - GeoTIFF terrain ve kamera bağımlılıklarını kurar
  ```bash
  ./scripts/install_terrain_camera_deps.sh
  ```

### Terrain İşlemleri

- **`generate_terrain.py`** - Heightmap terrain oluşturur
  ```bash
  python3 scripts/generate_terrain.py
  ```
  
  Oluşturur:
  - `ankara_terrain.png` - 16-bit grayscale heightmap
  - `ankara_terrain_preview.png` - 8-bit preview
  - `ankara_terrain.txt` - Metadata

### Kamera İşlemleri

- **`camera_viewer.py`** - OpenCV ile kamera görüntüleyici
  ```bash
  python3 scripts/camera_viewer.py
  # veya
  ros2 run camera_streaming camera_viewer
  ```
  
  Klavye kontrolleri:
  - `Q` - Çıkış
  - `S` - Snapshot al

### Demo ve Test

- **`demo_terrain_camera.sh`** - GeoTIFF ve kamera özelliklerini gösteren interaktif demo
  ```bash
  ./scripts/demo_terrain_camera.sh
  ```

### Model İşlemleri

- **`spawn_model.py`** - Gazebo'ya model spawn eder
  ```bash
  python3 scripts/spawn_model.py \
    --model-file worlds/models/fixed_wing_uav.sdf \
    --model-name my_uav \
    --world runway_world \
    --pose "0 0 1 0 0 0"
  ```

- **`verify_model.py`** - Model dosyasını doğrular
  ```bash
  python3 scripts/verify_model.py worlds/models/fixed_wing_uav.sdf
  ```

## 🚀 Hızlı Kullanım

### Yeni Başlayanlar İçin

1. Bağımlılıkları kur:
   ```bash
   ./scripts/install_terrain_camera_deps.sh
   ```

2. Demo'yu çalıştır:
   ```bash
   ./scripts/demo_terrain_camera.sh
   ```

### İleri Seviye Kullanım

1. Özel terrain oluştur:
   ```bash
   # generate_terrain.py dosyasını düzenle
   # Sonra çalıştır
   python3 scripts/generate_terrain.py
   ```

2. Kamera viewer'ı özelleştir:
   ```bash
   # Farklı topic ile başlat
   ros2 run camera_streaming camera_viewer --ros-args \
     -p camera_topic:=/custom/camera/topic
   ```

## 📝 Notlar

- Script'ler workspace root'undan çalıştırılmalıdır
- Bazı script'ler ROS2 environment gerektirir (source install/setup.bash)
- Log dosyaları `~/.ros/log/` dizininde saklanır

## 🐛 Sorun Giderme

Script çalışmıyorsa:

1. Çalıştırma izni kontrol et:
   ```bash
   chmod +x scripts/*.sh
   chmod +x scripts/*.py
   ```

2. Python bağımlılıkları:
   ```bash
   pip3 install numpy Pillow opencv-python rasterio
   ```

3. ROS2 environment:
   ```bash
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ```

## 📚 Daha Fazla Bilgi

- Ana dokümantasyon: `../README.md`
- Terrain kılavuzu: `../TERRAIN_CAMERA_GUIDE.md`
- Hızlı başlangıç: `../TERRAIN_CAMERA_QUICKSTART.md`
