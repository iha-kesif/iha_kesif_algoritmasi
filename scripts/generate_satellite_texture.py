#!/usr/bin/env python3
"""
Satellite Terrain Texture Generator

Bu script, Gazebo simülasyonu için gerçek uydu görüntüsü veya
prosedürel terrain texture'ları oluşturur. Script üç mod destekler:

1. Uydu modu: Girilen koordinatlardan gerçek uydu görüntüsü indirir
   (Google Maps, Bing Maps, ESRI veya OpenStreetMap)

2. Prosedürel mod: Prosedürel olarak gerçekçi bir uydu görüntüsü benzeri 
   texture oluşturur (çim, yol, toprak desenleri)

3. Manuel mod: Kullanıcı belirtilen bir resmi texture olarak kullanır

Kullanım:
    python3 generate_satellite_texture.py --lat 39.925 --lon 32.866           # Ankara'nın uydu görüntüsü
    python3 generate_satellite_texture.py --lat 41.015 --lon 28.979 --zoom 18 # İstanbul detaylı
    python3 generate_satellite_texture.py --lat 39.925 --lon 32.866 --provider bing  # Bing Maps kullan
    python3 generate_satellite_texture.py                                      # Prosedürel texture oluştur
    python3 generate_satellite_texture.py --input image.png                    # Mevcut resmi kullan
"""

import argparse
import os
import sys
import math
import io
from pathlib import Path
from urllib.request import urlopen, Request
from urllib.error import URLError, HTTPError

try:
    import numpy as np
    from PIL import Image, ImageDraw, ImageFilter
    HAS_DEPS = True
except ImportError:
    HAS_DEPS = False


# ============================================================================
# Uydu Görüntüsü İndirme Fonksiyonları
# ============================================================================

def lat_lon_to_tile(lat, lon, zoom):
    """
    Enlem/boylam koordinatlarını tile x,y koordinatlarına çevirir.
    
    Args:
        lat: Enlem (derece)
        lon: Boylam (derece)
        zoom: Zoom seviyesi (0-19)
        
    Returns:
        (tile_x, tile_y, pixel_x, pixel_y): Tile ve piksel koordinatları
    """
    n = 2 ** zoom
    tile_x = int((lon + 180) / 360 * n)
    lat_rad = math.radians(lat)
    tile_y = int((1 - math.asinh(math.tan(lat_rad)) / math.pi) / 2 * n)
    
    # Tile içindeki piksel konumu
    pixel_x = int(((lon + 180) / 360 * n - tile_x) * 256)
    pixel_y = int(((1 - math.asinh(math.tan(lat_rad)) / math.pi) / 2 * n - tile_y) * 256)
    
    return tile_x, tile_y, pixel_x, pixel_y


def tile_to_lat_lon(tile_x, tile_y, zoom):
    """
    Tile koordinatlarını enlem/boylam'a çevirir.
    """
    n = 2 ** zoom
    lon = tile_x / n * 360 - 180
    lat_rad = math.atan(math.sinh(math.pi * (1 - 2 * tile_y / n)))
    lat = math.degrees(lat_rad)
    return lat, lon


def download_tile(url, headers=None):
    """
    Tek bir tile indirir.
    
    Args:
        url: Tile URL'i
        headers: HTTP headers (opsiyonel)
        
    Returns:
        PIL.Image veya None
    """
    if headers is None:
        headers = {
            'User-Agent': 'Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/91.0.4472.124 Safari/537.36'
        }
    
    try:
        req = Request(url, headers=headers)
        with urlopen(req, timeout=30) as response:
            data = response.read()
            return Image.open(io.BytesIO(data))
    except (URLError, HTTPError) as e:
        print(f"  Uyarı: Tile indirilemedi - {e}")
        return None
    except Exception as e:
        print(f"  Hata: {e}")
        return None


def get_tile_url(provider, x, y, zoom, api_key=None):
    """
    Sağlayıcıya göre tile URL'i oluşturur.
    
    Args:
        provider: Harita sağlayıcısı ('google', 'bing', 'esri', 'osm')
        x, y: Tile koordinatları
        zoom: Zoom seviyesi
        api_key: API anahtarı (Google/Bing için gerekli olabilir)
        
    Returns:
        URL string
    """
    providers = {
        # ESRI World Imagery - Ücretsiz, API key gerektirmez
        'esri': f"https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{zoom}/{y}/{x}",
        
        # Google Maps Satellite - Rate limit var ama çalışır
        'google': f"https://mt1.google.com/vt/lyrs=s&x={x}&y={y}&z={zoom}",
        
        # Bing Maps Aerial
        'bing': f"https://ecn.t0.tiles.virtualearth.net/tiles/a{_tile_to_quadkey(x, y, zoom)}.jpeg?g=1",
        
        # OpenStreetMap - Uydu değil ama alternatif
        'osm': f"https://tile.openstreetmap.org/{zoom}/{x}/{y}.png",
        
        # Mapbox Satellite (API key gerektirir)
        'mapbox': f"https://api.mapbox.com/v4/mapbox.satellite/{zoom}/{x}/{y}.png?access_token={api_key}" if api_key else None,
    }
    
    return providers.get(provider, providers['esri'])


def _tile_to_quadkey(x, y, zoom):
    """Bing Maps için quadkey oluşturur."""
    quadkey = ""
    for i in range(zoom, 0, -1):
        digit = 0
        mask = 1 << (i - 1)
        if (x & mask) != 0:
            digit += 1
        if (y & mask) != 0:
            digit += 2
        quadkey += str(digit)
    return quadkey


def download_satellite_image(lat, lon, zoom=17, size=2048, provider='esri', api_key=None, output_path=None):
    """
    Belirtilen koordinattan uydu görüntüsü indirir.
    
    Args:
        lat: Enlem (derece)
        lon: Boylam (derece)
        zoom: Zoom seviyesi (0-19, varsayılan 17)
        size: Çıkış görüntü boyutu (piksel, varsayılan 2048)
        provider: Harita sağlayıcısı ('esri', 'google', 'bing', 'osm')
        api_key: API anahtarı (bazı sağlayıcılar için gerekli)
        output_path: Çıkış dosya yolu
        
    Returns:
        PIL.Image: İndirilen ve birleştirilmiş görüntü
    """
    if not HAS_DEPS:
        print("Hata: numpy ve PIL kütüphaneleri gerekli")
        print("Kurulum: pip install numpy pillow")
        return None
    
    print(f"Uydu görüntüsü indiriliyor...")
    print(f"  Koordinat: {lat}, {lon}")
    print(f"  Zoom: {zoom}")
    print(f"  Sağlayıcı: {provider}")
    print(f"  Boyut: {size}x{size}")
    
    # Merkez tile'ı bul
    center_x, center_y, pixel_x, pixel_y = lat_lon_to_tile(lat, lon, zoom)
    
    # Kaç tile gerektiğini hesapla (256 piksel per tile)
    tiles_needed = math.ceil(size / 256) + 2  # Ekstra margin için +2
    half_tiles = tiles_needed // 2
    
    print(f"  {tiles_needed}x{tiles_needed} tile indiriliyor...")
    
    # Büyük görüntü oluştur
    full_width = tiles_needed * 256
    full_height = tiles_needed * 256
    full_image = Image.new('RGB', (full_width, full_height), (100, 100, 100))
    
    # Tile'ları indir ve birleştir
    success_count = 0
    total_tiles = tiles_needed * tiles_needed
    
    for dy in range(-half_tiles, half_tiles + 1):
        for dx in range(-half_tiles, half_tiles + 1):
            tile_x = center_x + dx
            tile_y = center_y + dy
            
            # URL oluştur
            url = get_tile_url(provider, tile_x, tile_y, zoom, api_key)
            if url is None:
                print(f"  Hata: {provider} için API key gerekli")
                continue
            
            # Tile indir
            tile = download_tile(url)
            
            if tile:
                # Tile'ı doğru konuma yapıştır
                paste_x = (dx + half_tiles) * 256
                paste_y = (dy + half_tiles) * 256
                full_image.paste(tile, (paste_x, paste_y))
                success_count += 1
            
            # İlerleme göster
            progress = (success_count / total_tiles) * 100
            print(f"\r  İlerleme: {success_count}/{total_tiles} tile ({progress:.0f}%)", end='', flush=True)
    
    print()  # Yeni satır
    
    if success_count == 0:
        print("Hata: Hiçbir tile indirilemedi!")
        return None
    
    print(f"  {success_count}/{total_tiles} tile başarıyla indirildi")
    
    # Merkezi kırp (istenen boyuta)
    center_crop_x = (full_width - size) // 2
    center_crop_y = (full_height - size) // 2
    
    # Offset düzeltmesi (merkez piksele göre)
    offset_x = pixel_x - 128  # 128 = tile merkezi
    offset_y = pixel_y - 128
    
    crop_box = (
        center_crop_x + offset_x,
        center_crop_y + offset_y,
        center_crop_x + offset_x + size,
        center_crop_y + offset_y + size
    )
    
    result = full_image.crop(crop_box)
    
    # Kaydet
    if output_path:
        result.save(output_path, quality=95)
        print(f"  Görüntü kaydedildi: {output_path}")
    
    return result


def calculate_ground_resolution(lat, zoom):
    """
    Belirli bir zoom seviyesi ve enlemde metre/piksel hesaplar.
    
    Args:
        lat: Enlem (derece)
        zoom: Zoom seviyesi
        
    Returns:
        float: Metre/piksel
    """
    # Dünya çevresi (ekvator) = 40075016.686 metre
    earth_circumference = 40075016.686
    meters_per_pixel = earth_circumference * math.cos(math.radians(lat)) / (256 * (2 ** zoom))
    return meters_per_pixel


def suggest_zoom_for_area(lat, area_size_meters):
    """
    Belirli bir alan boyutu için uygun zoom seviyesini önerir.
    
    Args:
        lat: Enlem
        area_size_meters: İstenen alan boyutu (metre)
        
    Returns:
        int: Önerilen zoom seviyesi
    """
    for zoom in range(19, 0, -1):
        resolution = calculate_ground_resolution(lat, zoom)
        coverage = resolution * 2048  # 2048 piksel varsayımı
        if coverage >= area_size_meters:
            return zoom
    return 15  # Varsayılan


def generate_procedural_satellite_texture(width=2048, height=2048, output_path=None, seed=None):
    """
    Prosedürel olarak uydu görüntüsü benzeri texture oluşturur.
    Çim alanları, yollar ve değişken arazi desenleri içerir.
    
    Args:
        width: Texture genişliği (piksel)
        height: Texture yüksekliği (piksel)
        output_path: Çıkış dosya yolu
        seed: Rastgelelik için seed değeri (varsayılan: 42)
        
    Returns:
        PIL.Image: Oluşturulan texture
    """
    if not HAS_DEPS:
        print("Hata: numpy ve PIL kütüphaneleri gerekli")
        print("Kurulum: pip install numpy pillow")
        return None
    
    print(f"Prosedürel uydu texture'u oluşturuluyor ({width}x{height})...")
    
    # Temel çim/arazi renkleri (RGB)
    grass_colors = [
        (86, 125, 70),    # Koyu yeşil
        (107, 142, 35),   # Zeytin yeşili  
        (124, 152, 91),   # Açık çim
        (139, 137, 112),  # Kurumuş çim
        (95, 130, 75),    # Orta yeşil
    ]
    
    # Toprak/yol renkleri
    dirt_colors = [
        (139, 119, 101),  # Toprak
        (160, 140, 120),  # Açık toprak
        (120, 100, 85),   # Koyu toprak
    ]
    
    # Yol/asfalt renkleri
    road_colors = [
        (80, 80, 85),     # Asfalt
        (100, 100, 105),  # Açık asfalt
        (70, 70, 75),     # Koyu asfalt
    ]
    
    # Numpy ile temel texture oluştur
    np.random.seed(seed if seed is not None else 42)
    
    # Temel çim dokusu - Perlin noise benzeri
    texture = np.zeros((height, width, 3), dtype=np.uint8)
    
    # Çoklu frekanslarda gürültü ekle (daha gerçekçi görünüm için)
    for scale in [1, 2, 4, 8, 16]:
        noise = np.random.rand(height // scale, width // scale, 3)
        noise_resized = np.array(Image.fromarray((noise * 255).astype(np.uint8)).resize((width, height), Image.BILINEAR))
        texture = texture.astype(np.float32) + noise_resized.astype(np.float32) / (scale * 2)
    
    texture = np.clip(texture, 0, 255).astype(np.uint8)
    
    # Temel çim rengini uygula
    base_color = np.array(grass_colors[2])
    for i in range(3):
        texture[:, :, i] = np.clip(
            texture[:, :, i].astype(np.float32) * 0.3 + base_color[i] * 0.7, 
            0, 255
        ).astype(np.uint8)
    
    # Rastgele çim parçaları ekle (farklı renk bölgeleri)
    for _ in range(50):
        cx, cy = np.random.randint(0, width), np.random.randint(0, height)
        radius = np.random.randint(50, 200)
        color = grass_colors[np.random.randint(0, len(grass_colors))]
        
        y_indices, x_indices = np.ogrid[:height, :width]
        dist = np.sqrt((x_indices - cx)**2 + (y_indices - cy)**2)
        mask = dist < radius
        
        blend_factor = 1 - (dist[mask] / radius)
        for i in range(3):
            texture[:, :, i][mask] = np.clip(
                texture[:, :, i][mask] * (1 - blend_factor * 0.5) + color[i] * blend_factor * 0.5,
                0, 255
            ).astype(np.uint8)
    
    # Toprak/kum bölgeleri ekle
    for _ in range(20):
        cx, cy = np.random.randint(0, width), np.random.randint(0, height)
        radius = np.random.randint(30, 100)
        color = dirt_colors[np.random.randint(0, len(dirt_colors))]
        
        y_indices, x_indices = np.ogrid[:height, :width]
        dist = np.sqrt((x_indices - cx)**2 + (y_indices - cy)**2)
        mask = dist < radius
        
        blend_factor = 1 - (dist[mask] / radius)
        for i in range(3):
            texture[:, :, i][mask] = np.clip(
                texture[:, :, i][mask] * (1 - blend_factor * 0.7) + color[i] * blend_factor * 0.7,
                0, 255
            ).astype(np.uint8)
    
    # PIL Image'e dönüştür
    img = Image.fromarray(texture)
    draw = ImageDraw.Draw(img)
    
    # Ana yollar çiz
    road_color = road_colors[0]
    road_width = 25
    
    # Yatay ana yol
    draw.rectangle([0, height//2 - road_width//2, width, height//2 + road_width//2], fill=road_color)
    
    # Dikey ana yol
    draw.rectangle([width//2 - road_width//2, 0, width//2 + road_width//2, height], fill=road_color)
    
    # Çapraz yol
    for i in range(-road_width//2, road_width//2 + 1):
        draw.line([(0, i), (width, height + i)], fill=road_color, width=1)
    
    # Yol kenar çizgileri (beyaz)
    line_color = (255, 255, 200)
    draw.line([0, height//2 - road_width//2, width, height//2 - road_width//2], fill=line_color, width=2)
    draw.line([0, height//2 + road_width//2, width, height//2 + road_width//2], fill=line_color, width=2)
    draw.line([width//2 - road_width//2, 0, width//2 - road_width//2, height], fill=line_color, width=2)
    draw.line([width//2 + road_width//2, 0, width//2 + road_width//2, height], fill=line_color, width=2)
    
    # Küçük patikalar/ara yollar
    for _ in range(10):
        x1, y1 = np.random.randint(0, width), np.random.randint(0, height)
        x2, y2 = np.random.randint(0, width), np.random.randint(0, height)
        path_color = dirt_colors[1]
        draw.line([(x1, y1), (x2, y2)], fill=path_color, width=8)
    
    # Hafif blur uygula (daha doğal görünüm)
    img = img.filter(ImageFilter.GaussianBlur(radius=1))
    
    # Kaydet
    if output_path:
        img.save(output_path, quality=95)
        print(f"Texture kaydedildi: {output_path}")
    
    return img


def copy_existing_image(input_path, output_path, target_size=(2048, 2048)):
    """
    Mevcut bir resmi texture olarak kopyalar ve yeniden boyutlandırır.
    
    Args:
        input_path: Kaynak resim dosyası
        output_path: Hedef dosya yolu
        target_size: Hedef boyut (width, height)
    """
    if not HAS_DEPS:
        print("Hata: PIL kütüphanesi gerekli")
        print("Kurulum: pip install pillow")
        return False
        
    try:
        img = Image.open(input_path)
        img = img.convert('RGB')
        img = img.resize(target_size, Image.LANCZOS)
        img.save(output_path, quality=95)
        print(f"Resim kopyalandı ve yeniden boyutlandırıldı: {output_path}")
        return True
    except Exception as e:
        print(f"Hata: {e}")
        return False


def main():
    parser = argparse.ArgumentParser(
        description='Gazebo simülasyonu için gerçek uydu görüntüsü veya prosedürel terrain texture oluşturur',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Örnekler:
  %(prog)s --lat 39.925 --lon 32.866                    # Ankara'nın uydu görüntüsü
  %(prog)s --lat 41.015 --lon 28.979 --zoom 18          # İstanbul detaylı
  %(prog)s --lat 39.925 --lon 32.866 --provider google  # Google Maps kullan
  %(prog)s --lat 39.925 --lon 32.866 --show             # İndirip göster
  %(prog)s                                               # Prosedürel texture oluştur
  %(prog)s --input my_satellite.png                      # Mevcut resmi texture olarak kullan
  %(prog)s --size 4096                                   # 4096x4096 boyutunda texture oluştur

Sağlayıcılar:
  esri   - ESRI World Imagery (varsayılan, ücretsiz, yüksek kalite)
  google - Google Maps Satellite
  bing   - Bing Maps Aerial
  osm    - OpenStreetMap (uydu değil, harita)
        """
    )
    
    # Koordinat parametreleri
    parser.add_argument(
        '--lat',
        type=float,
        help='Enlem koordinatı (örn: 39.925 Ankara için)'
    )
    
    parser.add_argument(
        '--lon',
        type=float,
        help='Boylam koordinatı (örn: 32.866 Ankara için)'
    )
    
    parser.add_argument(
        '--zoom', '-z',
        type=int,
        default=17,
        help='Zoom seviyesi (0-19, varsayılan: 17). Yüksek = daha detaylı'
    )
    
    parser.add_argument(
        '--provider', '-p',
        type=str,
        default='esri',
        choices=['esri', 'google', 'bing', 'osm'],
        help='Harita sağlayıcısı (varsayılan: esri)'
    )
    
    parser.add_argument(
        '--api-key',
        type=str,
        default=None,
        help='API anahtarı (mapbox için gerekli)'
    )
    
    parser.add_argument(
        '--show',
        action='store_true',
        help='İndirilen görüntüyü göster'
    )
    
    parser.add_argument(
        '--input', '-i',
        type=str,
        help='Mevcut resim dosyası (opsiyonel)'
    )
    
    parser.add_argument(
        '--output', '-o',
        type=str,
        default=None,
        help='Çıkış dosya yolu (varsayılan: worlds/models/satellite_ground/materials/textures/satellite_terrain.png)'
    )
    
    parser.add_argument(
        '--size', '-s',
        type=int,
        default=2048,
        help='Texture boyutu (kare, varsayılan: 2048)'
    )
    
    parser.add_argument(
        '--seed',
        type=int,
        default=None,
        help='Rastgelelik için seed değeri (prosedürel mod için)'
    )
    
    parser.add_argument(
        '--info',
        action='store_true',
        help='Koordinat için zoom bilgisi göster'
    )
    
    args = parser.parse_args()
    
    # Çıkış yolu
    script_dir = Path(__file__).parent.absolute()
    ws_dir = script_dir.parent
    
    if args.output:
        output_path = Path(args.output)
    else:
        output_path = ws_dir / 'worlds' / 'models' / 'satellite_ground' / 'materials' / 'textures' / 'satellite_terrain.png'
    
    # Dizin oluştur
    output_path.parent.mkdir(parents=True, exist_ok=True)
    
    # Mod seçimi
    if args.lat is not None and args.lon is not None:
        # ============ UYDU GÖRÜNTÜSÜ MODU ============
        print("=" * 50)
        print("🛰️  UYDU GÖRÜNTÜSÜ İNDİRİCİ")
        print("=" * 50)
        
        # Bilgi göster
        if args.info:
            print(f"\nKoordinat: {args.lat}, {args.lon}")
            print("\nZoom seviyeleri ve kapsam:")
            for z in range(14, 20):
                res = calculate_ground_resolution(args.lat, z)
                coverage = res * args.size
                print(f"  Zoom {z}: {res:.2f} m/piksel, ~{coverage:.0f}m x {coverage:.0f}m alan")
            print(f"\nÖnerilen zoom (500m alan için): {suggest_zoom_for_area(args.lat, 500)}")
            return 0
        
        # Görüntüyü indir
        img = download_satellite_image(
            lat=args.lat,
            lon=args.lon,
            zoom=args.zoom,
            size=args.size,
            provider=args.provider,
            api_key=args.api_key,
            output_path=str(output_path)
        )
        
        if img is None:
            print("\n❌ Uydu görüntüsü indirilemedi!")
            return 1
        
        # Çözünürlük bilgisi
        resolution = calculate_ground_resolution(args.lat, args.zoom)
        coverage = resolution * args.size
        
        print(f"\n✓ Uydu görüntüsü indirildi!")
        print(f"  Koordinat: {args.lat}, {args.lon}")
        print(f"  Çözünürlük: {resolution:.2f} metre/piksel")
        print(f"  Kapsam: ~{coverage:.0f}m x {coverage:.0f}m")
        print(f"  Dosya: {output_path}")
        
        # Görüntüyü göster
        if args.show:
            print("\n📷 Görüntü gösteriliyor...")
            try:
                img.show()
            except Exception as e:
                print(f"  Uyarı: Görüntü gösterilemedi - {e}")
                print("  Alternatif: eog, feh veya xdg-open ile açabilirsiniz")
        
    elif args.input:
        # ============ MEVCUT RESİM MODU ============
        if not Path(args.input).exists():
            print(f"Hata: Dosya bulunamadı: {args.input}")
            return 1
        success = copy_existing_image(args.input, str(output_path), (args.size, args.size))
        if not success:
            return 1
        print(f"\n✓ Resim kopyalandı: {output_path}")
        
    else:
        # ============ PROSEDÜREL TEXTURE MODU ============
        print("=" * 50)
        print("🎨 PROSEDÜREL TEXTURE OLUŞTURUCU")
        print("=" * 50)
        print("\nNot: Gerçek uydu görüntüsü için --lat ve --lon parametreleri kullanın")
        print("Örnek: python3 generate_satellite_texture.py --lat 39.925 --lon 32.866\n")
        
        img = generate_procedural_satellite_texture(args.size, args.size, str(output_path), seed=args.seed)
        if img is None:
            return 1
        
        if args.show:
            try:
                img.show()
            except Exception as e:
                print(f"  Uyarı: Görüntü gösterilemedi - {e}")
    
    print("\n" + "=" * 50)
    print("Kullanmak için iris_runway.sdf dosyasına satellite_ground modelini ekleyin:")
    print("  <include>")
    print("    <uri>model://satellite_ground</uri>")
    print("    <pose>0 0 0 0 0 0</pose>")
    print("  </include>")
    print("=" * 50)
    
    return 0


if __name__ == '__main__':
    sys.exit(main())
