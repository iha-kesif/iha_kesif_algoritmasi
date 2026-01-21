#!/bin/bash
# Demonstration script for GeoTIFF terrain and camera features
# Shows complete workflow from installation to running

set -e

echo "=================================================="
echo "GeoTIFF Terrain ve Kamera Demo"
echo "=================================================="
echo ""

# Color codes
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

# Function to print colored messages
print_info() {
    echo -e "${BLUE}[INFO]${NC} $1"
}

print_success() {
    echo -e "${GREEN}[✓]${NC} $1"
}

print_warning() {
    echo -e "${YELLOW}[!]${NC} $1"
}

print_error() {
    echo -e "${RED}[✗]${NC} $1"
}

# Get workspace directory
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS_DIR"

print_info "Workspace: $WS_DIR"
echo ""

# Step 1: Check dependencies
print_info "Adım 1/5: Bağımlılıkları kontrol ediliyor..."

# Check ROS2
if command -v ros2 &> /dev/null; then
    print_success "ROS2 kurulu"
else
    print_error "ROS2 bulunamadı! Lütfen ROS2 Humble kurun."
    exit 1
fi

# Check Gazebo
if command -v gz &> /dev/null; then
    print_success "Gazebo kurulu"
else
    print_error "Gazebo bulunamadı! Lütfen Gazebo Harmonic kurun."
    exit 1
fi

# Check GDAL
if command -v gdal-config &> /dev/null; then
    print_success "GDAL kurulu"
else
    print_warning "GDAL bulunamadı. install_terrain_camera_deps.sh çalıştırın."
fi

# Check OpenCV
if python3 -c "import cv2" 2>/dev/null; then
    print_success "OpenCV kurulu"
else
    print_warning "OpenCV bulunamadı. install_terrain_camera_deps.sh çalıştırın."
fi

echo ""

# Step 2: Check terrain files
print_info "Adım 2/5: Terrain dosyaları kontrol ediliyor..."

TERRAIN_OK=true
if [ -f "worlds/terrain/ankara_terrain.png" ]; then
    print_success "Terrain heightmap mevcut (worlds/terrain/)"
else
    TERRAIN_OK=false
fi

if [ -f "worlds/models/terrain/ankara_terrain.png" ]; then
    print_success "Terrain model heightmap mevcut (worlds/models/terrain/)"
else
    TERRAIN_OK=false
fi

if [ "$TERRAIN_OK" = false ]; then
    print_warning "Terrain heightmap bulunamadı. Oluşturuluyor..."
    python3 scripts/generate_terrain.py
    print_success "Terrain heightmap oluşturuldu"
else
    # Show terrain info
    if [ -f "worlds/terrain/ankara_terrain.txt" ]; then
        print_info "Terrain bilgileri:"
        cat "worlds/terrain/ankara_terrain.txt" | grep -E "(size|elevation|origin)" | sed 's/^/  /'
    fi
fi

echo ""

# Step 3: Build camera_streaming package
print_info "Adım 3/5: ROS2 paketleri kontrol ediliyor..."

if [ -d "install/camera_streaming" ]; then
    print_success "camera_streaming paketi derlenmiş"
else
    print_warning "camera_streaming paketi derlenmemiş. Derleniyor..."
    colcon build --packages-select camera_streaming
    print_success "Derleme tamamlandı"
fi

# Source the workspace
if [ -f "install/setup.bash" ]; then
    source install/setup.bash
    print_success "Workspace source edildi"
fi

echo ""

# Step 4: Show available launch files
print_info "Adım 4/5: Mevcut launch dosyaları:"
echo ""
echo "  1. sitl_simulation.launch.py      - Basit pist simülasyonu"
echo "  2. terrain_simulation.launch.py   - GeoTIFF terrain simülasyonu (YENİ!)"
echo "  3. full_mission.launch.py         - Tam misyon paketi"
echo ""

# Step 5: Provide usage examples
print_info "Adım 5/5: Kullanım örnekleri:"
echo ""

echo -e "${GREEN}Örnek 1: GeoTIFF Terrain Simülasyonu${NC}"
echo "  ros2 launch terrain_simulation.launch.py"
echo ""

echo -e "${GREEN}Örnek 2: Kamera Viewer'ı Kapalı${NC}"
echo "  ros2 launch terrain_simulation.launch.py enable_camera_viewer:=false"
echo ""

echo -e "${GREEN}Örnek 3: Manuel Kamera Viewer${NC}"
echo "  # Terminal 1:"
echo "  ros2 launch terrain_simulation.launch.py enable_camera_viewer:=false"
echo "  # Terminal 2:"
echo "  python3 scripts/camera_viewer.py"
echo ""

echo -e "${GREEN}Örnek 4: Sadece Terrain Görüntüleme${NC}"
echo "  gz sim -r worlds/terrain_world.sdf"
echo ""

echo -e "${GREEN}Örnek 5: Kamera Topic'lerini İzleme${NC}"
echo "  ros2 topic list | grep camera"
echo "  ros2 topic hz /uav/camera/image"
echo ""

# Interactive menu
echo "=================================================="
echo ""
read -p "Simülasyonu başlatmak ister misiniz? (e/h) " -n 1 -r
echo ""

if [[ $REPLY =~ ^[Ee]$ ]]; then
    echo ""
    print_info "Hangi simülasyonu başlatmak istiyorsunuz?"
    echo ""
    echo "  1) Terrain simülasyonu (GeoTIFF + Kamera)"
    echo "  2) Terrain simülasyonu (Kamera viewer kapalı)"
    echo "  3) Basit pist simülasyonu"
    echo "  4) Sadece terrain görüntüleme (Gazebo)"
    echo "  5) İptal"
    echo ""
    read -p "Seçim (1-5): " choice
    echo ""
    
    case $choice in
        1)
            print_info "Terrain simülasyonu başlatılıyor (GeoTIFF + Kamera)..."
            print_warning "OpenCV penceresi açılacak. Kapatmak için 'Q' tuşuna basın."
            echo ""
            ros2 launch terrain_simulation.launch.py
            ;;
        2)
            print_info "Terrain simülasyonu başlatılıyor (Kamera viewer kapalı)..."
            echo ""
            ros2 launch terrain_simulation.launch.py enable_camera_viewer:=false
            ;;
        3)
            print_info "Basit pist simülasyonu başlatılıyor..."
            echo ""
            ros2 launch sitl_simulation.launch.py
            ;;
        4)
            print_info "Sadece terrain görüntüleme (Gazebo)..."
            echo ""
            gz sim -r worlds/terrain_world.sdf
            ;;
        5)
            print_info "İptal edildi"
            ;;
        *)
            print_error "Geçersiz seçim"
            ;;
    esac
else
    echo ""
    print_info "Demo tamamlandı!"
    echo ""
    print_info "Daha fazla bilgi için:"
    echo "  • README.md - Genel proje dokümantasyonu"
    echo "  • TERRAIN_CAMERA_GUIDE.md - Detaylı kılavuz"
    echo "  • TERRAIN_CAMERA_QUICKSTART.md - Hızlı başlangıç"
    echo ""
fi

print_success "Demo scripti tamamlandı!"
