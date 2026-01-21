#!/bin/bash
# Installation script for GeoTIFF terrain and camera dependencies

set -e

echo "================================================"
echo "GeoTIFF Terrain ve Kamera Bağımlılıkları Kurulumu"
echo "================================================"

# Color codes for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Check if running as root
if [ "$EUID" -eq 0 ]; then 
    echo -e "${RED}Bu scripti root olarak çalıştırmayın!${NC}"
    exit 1
fi

echo -e "${GREEN}1. Sistem paketleri güncelleniyor...${NC}"
sudo apt-get update

echo -e "${GREEN}2. GDAL ve GeoTIFF kütüphaneleri kuruluyor...${NC}"
sudo apt-get install -y \
    gdal-bin \
    libgdal-dev \
    python3-gdal \
    geotiff-bin \
    libgeotiff-dev

echo -e "${GREEN}3. OpenCV ve görüntü işleme kütüphaneleri kuruluyor...${NC}"
sudo apt-get install -y \
    python3-opencv \
    libopencv-dev \
    python3-pip

# Install Python packages
echo -e "${GREEN}4. Python paketleri kuruluyor...${NC}"
pip3 install --user opencv-python opencv-contrib-python numpy rasterio

# Install ROS2 image transport packages
echo -e "${GREEN}5. ROS2 görüntü iletim paketleri kuruluyor...${NC}"
sudo apt-get install -y \
    ros-${ROS_DISTRO:-humble}-cv-bridge \
    ros-${ROS_DISTRO:-humble}-image-transport \
    ros-${ROS_DISTRO:-humble}-image-transport-plugins \
    ros-${ROS_DISTRO:-humble}-compressed-image-transport \
    ros-${ROS_DISTRO:-humble}-camera-info-manager

# Install Gazebo heightmap dependencies
echo -e "${GREEN}6. Gazebo heightmap bağımlılıkları kuruluyor...${NC}"
sudo apt-get install -y \
    imagemagick \
    graphicsmagick-imagemagick-compat

echo ""
echo -e "${GREEN}================================================${NC}"
echo -e "${GREEN}Kurulum tamamlandı!${NC}"
echo -e "${GREEN}================================================${NC}"
echo ""
echo "Kullanım:"
echo "  1. GeoTIFF dosyasını worlds/terrain/ dizinine koyun"
echo "  2. terrain_world.sdf dosyasını kullanarak simülasyonu başlatın"
echo "  3. Kamera görüntülerini OpenCV ile görüntülemek için:"
echo "     python3 scripts/camera_viewer.py"
echo ""
