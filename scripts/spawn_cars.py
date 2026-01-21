#!/usr/bin/env python3
"""
Random Car Spawner for Gazebo Sim with Textured License Plates

Bu script, araba modellerini Gazebo simülasyonuna rastgele konumlarda spawn eder
ve her araca PNG texture'lı Türkiye plakası ekler.

Gereksinimler:
    - Gazebo Sim (gz-sim) kurulu olmalı
    - Araba modelleri worlds/models dizininde bulunmalı
    - Pillow kütüphanesi (plaka oluşturmak için)
    
Kullanım:
    python3 spawn_cars.py                           # 5 araba spawn et
    python3 spawn_cars.py --count 10                # 10 araba spawn et
    python3 spawn_cars.py --world ytu_world         # Belirli dünyaya spawn et
    python3 spawn_cars.py --area 100                # 100x100 metrelik alanda
    
Plaka Formatı:
    Türkiye standart plaka formatı: XX YY ZZZZ
    - XX: İl kodu (01-81)
    - YY: 1-3 harf
    - ZZZZ: 1-4 rakam
"""

import argparse
import math
import os
import sys
import random
import string
import subprocess
import time
import tempfile
import shutil
from pathlib import Path
from typing import List, Optional, Tuple, Dict


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """Convert roll, pitch, yaw (radians) to quaternion (w, x, y, z)."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return w, x, y, z

# Plaka oluşturucu modülünü import et
script_dir = Path(__file__).parent
sys.path.insert(0, str(script_dir))

try:
    from generate_plates import create_plate_image, generate_random_plate
    PLATES_AVAILABLE = True
except ImportError:
    PLATES_AVAILABLE = False
    print("⚠ generate_plates.py bulunamadı, basit plakalar kullanılacak")


# Türkiye il kodları (01-81)
TURKEY_CITY_CODES = list(range(1, 82))

# Çalışma dizini
WORKSPACE_DIR = Path(__file__).parent.parent
PLATES_DIR = WORKSPACE_DIR / "plates"
MODELS_DIR = WORKSPACE_DIR / "worlds" / "models"

# Her araç modeli için plaka pozisyonları
# Plaka pozisyonları: arabanın local koordinatlarında
# front_y: ön tampon Y konumu, rear_y: arka tampon Y konumu
# z: plaka yüksekliği

CAR_PLATE_POSITIONS = {
    'car_volvo': {'front_x': -0.55, 'front_y': 2.02, 'rear_x': -0.45, 'rear_y': -3.38, 'front_z': 0.42, 'rear_z': 0.58, 'z_offset': 0.0},
    'car_lexus': {'front_y': 2.35, 'rear_y': -2.25, 'front_z': 0.40, 'rear_z': 0.60, 'z_offset': 0.0},
    'car_opel': {'front_y': 2.45, 'rear_y': -2.20, 'front_z': -0.10, 'rear_z': 0.00, 'z_offset': 1},
    'car_beetle': {'front_y': 1.95, 'rear_y': -1.88, 'front_z': 0.42, 'rear_z': 0.52, 'z_offset': 0.0},
    'car_golf': {'front_y': 2.05, 'rear_y': -1.98, 'front_z': 0.42, 'rear_z': 0.58, 'z_offset': 0.0},
    'car_polo': {'front_y': 2.00, 'rear_y': -1.92, 'front_z': 0.40, 'rear_z': 0.55, 'z_offset': 0.0},

    # my_car: front plate slightly more forward
    'my_car': {'front_y': 2.00, 'rear_y': -2.20, 'front_z': 0.40, 'rear_z': 0.65, 'z_offset': 0.0},
}

DEFAULT_PLATE_POSITION = {'front_y': 2.05, 'rear_y': -1.98, 'front_z': 0.42, 'rear_z': 0.56}


def get_plate_position(model_name: str) -> Dict:
    """Araç modeli için plaka pozisyonlarını döndürür."""
    return CAR_PLATE_POSITIONS.get(model_name, DEFAULT_PLATE_POSITION)


def generate_turkish_plate() -> str:
    """Rastgele Türkiye plakası oluşturur."""
    if PLATES_AVAILABLE:
        return generate_random_plate()
    
    city_code = random.choice(TURKEY_CITY_CODES)
    city_str = f"{city_code:02d}"
    valid_letters = "ABCDEFGHJKLMNPRSTUVYZ"
    letter_count = random.randint(1, 3)
    letters = ''.join(random.choice(valid_letters) for _ in range(letter_count))
    digit_count = random.randint(2, 4)
    digits = ''.join(str(random.randint(0, 9)) for _ in range(digit_count))
    return f"{city_str} {letters} {digits}"


class IncrementalPlateGenerator:
    """Arttırımlı plaka oluşturucu sınıfı.
    
    Plakalar şu formatta oluşturulur: XX YYY ZZZZ
    - XX: İl kodu (başlangıç değerinden artar)
    - YYY: Sabit harf grubu
    - ZZZZ: Sabit numara
    
    Örnek: 34 ABC 2323, 35 ABC 2323, 36 ABC 2323, ...
    """
    
    def __init__(self, start_city: int = 34, letters: str = "ABC", digits: str = "2323"):
        """
        Args:
            start_city: Başlangıç il kodu (varsayılan: 34 İstanbul)
            letters: Sabit harf grubu (varsayılan: ABC)
            digits: Sabit numara (varsayılan: 2323)
        """
        self.current_city = start_city
        self.letters = letters.upper()
        self.digits = digits
        self.max_city = 81  # Türkiye'de 81 il var
    
    def generate(self) -> str:
        """Bir sonraki arttırımlı plakayı oluşturur."""
        city_str = f"{self.current_city:02d}"
        plate = f"{city_str} {self.letters} {self.digits}"
        
        # Bir sonraki il koduna geç
        self.current_city += 1
        if self.current_city > self.max_city:
            self.current_city = 1  # 81'den sonra 01'e dön
        
        return plate
    
    def reset(self, start_city: int = None):
        """Sayacı sıfırlar."""
        if start_city is not None:
            self.current_city = start_city
        else:
            self.current_city = 34


def ensure_plate_texture(plate_number: str) -> str:
    """
    Plaka numarası için PNG texture oluşturur ve yolunu döndürür.
    """
    PLATES_DIR.mkdir(parents=True, exist_ok=True)
    
    # Dosya adı
    safe_name = plate_number.replace(' ', '_')
    filename = f"plate_{safe_name}.png"
    filepath = PLATES_DIR / filename
    
    # Eğer yoksa oluştur
    if not filepath.exists():
        if PLATES_AVAILABLE:
            create_plate_image(plate_number, str(filepath))
        else:
            # Fallback: basit beyaz resim
            try:
                from PIL import Image, ImageDraw
                img = Image.new('RGB', (520, 110), (255, 255, 255))
                draw = ImageDraw.Draw(img)
                draw.text((50, 30), plate_number, fill=(0, 0, 0))
                img.save(str(filepath))
            except:
                pass
    
    return str(filepath.absolute())


def generate_plate_sdf(plate_number: str, position: str, plate_pos: Dict, plate_texture_path: str) -> str:
    """
    Plaka için texture'lı SDF visual elementi oluşturur.
    
    Args:
        plate_number: Plaka numarası
        position: 'front' veya 'rear'
        plate_pos: Plaka pozisyon bilgileri
        plate_texture_path: PNG texture dosya yolu
    """
    # Türkiye plaka boyutları (metre cinsinden)
    plate_width = 0.58   # 580mm (X ekseni)
    plate_height = 0.11  # 110mm (Z ekseni)
    plate_depth = 0.003  # 3mm kalınlık (Y ekseni)
    
    # Pozisyon - plaka Y ekseninde konumlandırılır
    # Box: X=genişlik, Y=derinlik, Z=yükseklik
    # Texture varsayılan olarak +Y yüzüne (ön yüz) uygulanır
    if position == 'front':
        x_pos = plate_pos.get('front_x', 0.0)
        y_pos = plate_pos.get('front_y', 0.0)
        z_pos = plate_pos.get('front_z', 0.5)
        # Ön plaka +Y yönüne bakıyor, rotasyon yok
        rot_x, rot_y, rot_z = 0, 0, 0
    else:  # rear
        x_pos = plate_pos.get('rear_x', 0.0)
        y_pos = plate_pos.get('rear_y', -4.0)
        z_pos = plate_pos.get('rear_z', 0.5)
        # Arka plaka -Y yönüne bakıyor, Z etrafında 180 derece döndür
        rot_x, rot_y, rot_z = 0, 0, 3.14159
    
    # Box size: X=genişlik, Y=derinlik (ince), Z=yükseklik
    # Texture +Y ve -Y yüzeylerine uygulanır
    sdf = f'''
    <!-- {position.upper()} Plaka - {plate_number} -->
    <link name="{position}_plate">
      <pose>{x_pos} {y_pos} {z_pos} {rot_x} {rot_y} {rot_z}</pose>
      
      <visual name="{position}_plate_visual">
        <geometry>
          <box>
            <size>{plate_width} {plate_depth} {plate_height}</size>
          </box>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0.3 0.3 0.3 1</specular>
          <pbr>
            <metal>
              <albedo_map>{plate_texture_path}</albedo_map>
            </metal>
          </pbr>
        </material>
      </visual>
      
      <collision name="{position}_plate_collision">
        <geometry>
          <box>
            <size>{plate_width} {plate_depth} {plate_height}</size>
          </box>
        </geometry>
      </collision>
    </link>'''
    
    return sdf


def get_available_car_models(models_path: str) -> List[str]:
    """Mevcut araba modellerini listeler."""
    models_dir = Path(models_path)
    
    if not models_dir.exists():
        print(f"⚠ Uyarı: Model dizini bulunamadı: {models_path}")
        return []
    
    models = []
    for item in models_dir.iterdir():
        if item.is_dir() and (item.name.startswith('my_car') or item.name.startswith('car_lexus') or item.name.startswith('car_beetle')): 
            model_sdf = item / 'model.sdf'
            if model_sdf.exists():
                models.append(item.name)
    
    return sorted(models)


def generate_random_positions(
    count: int,
    center: Tuple[float, float],
    radius: float
) -> List[Tuple[float, float, float]]:
    """Rastgele pozisyonlar oluşturur (merkez çap içinde).
    
    Args:
        count: Araba sayısı
        center: Alan merkezi (x, y)
        radius: Merkez çevresinde daire çapı (metre)
    
    Returns:
        [(x, y, yaw_deg), ...] listesi
    """
    positions = []
    
    for _ in range(count):
        # Daire içinde rastgele nokta (polar koordinatlar)
        angle = random.uniform(0, 2 * math.pi)
        r = random.uniform(0, radius)
        x = center[0] + r * math.cos(angle)
        y = center[1] + r * math.sin(angle)
        
        # Tamamen rastgele heading
        yaw = random.uniform(0, 360)
        
        positions.append((x, y, yaw))
    
    return positions


def spawn_model(
    world_name: str,
    model_name: str,
    model_uri: str,
    position: Tuple[float, float, float],
    instance_name: str,
    plate_number: Optional[str] = None,
    roll_deg: float = 0.0,
    pitch_deg: float = 0.0,
    plate_position_override: Optional[Dict] = None,
    random_tilt: bool = False,
    random_height: bool = False
) -> Tuple[bool, str]:
    """
    Gazebo'ya model spawn eder.
    
    Args:
        random_tilt: True ise arabaya küçük rastgele eğim ekler (gerçekçilik için)
        random_height: True ise arabayı rastgele yükseklikte spawn eder
    """
    x, y, yaw = position
    # Plaka pozisyonlarından Z offset'i al
    plate_pos_data = plate_position_override or get_plate_position(model_name)
    z = plate_pos_data.get('z_offset', 0.0)
    
    # Rastgele yükseklik ekle (tepeler, çukurlar simülasyonu)
    if random_height:
        z += random.uniform(-0.3, 0.3)
    
    # Rastgele eğim ekle (gerçekçilik için)
    if random_tilt:
        roll_deg += random.uniform(-3, 3)
        pitch_deg += random.uniform(-3, 3)
    
    yaw_rad = math.radians(yaw)
    roll_rad = math.radians(roll_deg)
    pitch_rad = math.radians(pitch_deg)
    qw, qx, qy, qz = euler_to_quaternion(roll_rad, pitch_rad, yaw_rad)
    
    if plate_number is None:
        plate_number = generate_turkish_plate()
    
    # Plaka texture'ını oluştur
    plate_texture_path = ensure_plate_texture(plate_number)
    
    # Plaka pozisyonlarını al
    plate_pos = plate_position_override or get_plate_position(model_name)
    
    # Ön ve arka plaka SDF'lerini oluştur
    front_plate_sdf = generate_plate_sdf(plate_number, 'front', plate_pos, plate_texture_path)
    rear_plate_sdf = generate_plate_sdf(plate_number, 'rear', plate_pos, plate_texture_path)
    
    sdf_content = f'''<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="{instance_name}">
    <static>true</static>
    
    <include>
      <uri>{model_uri}</uri>
      <name>body</name>
      <pose>0 0 0 0 0 0</pose>
    </include>
    
    {front_plate_sdf}
    
    {rear_plate_sdf}
    
  </model>
</sdf>
'''
    
    with tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False) as f:
        temp_sdf = f.name
        f.write(sdf_content)
    
    try:
        service_name = f"/world/{world_name}/create"
        
        request_msg = (
            f'sdf_filename: "{temp_sdf}" name: "{instance_name}" '
            f'pose: {{position: {{x: {x} y: {y} z: {z}}} '
            f'orientation: {{w: {qw} x: {qx} y: {qy} z: {qz}}}}}'
        )
        
        result = subprocess.run(
            [
                'gz', 'service',
                '-s', service_name,
                '--reqtype', 'gz.msgs.EntityFactory',
                '--reptype', 'gz.msgs.Boolean',
                '--timeout', '5000',
                '--req', request_msg
            ],
            capture_output=True,
            text=True,
            timeout=10
        )
        
        if result.returncode == 0 and 'data: true' in result.stdout.lower():
            return True, plate_number
        else:
            print(f"  ✗ Spawn başarısız: {result.stderr}")
            return False, plate_number
            
    except subprocess.TimeoutExpired:
        print(f"  ✗ Zaman aşımı")
        return False, plate_number
    except Exception as e:
        print(f"  ✗ Hata: {e}")
        return False, plate_number
    finally:
        time.sleep(0.5)
        try:
            os.unlink(temp_sdf)
        except OSError:
            pass


def main():
    parser = argparse.ArgumentParser(
        description='Gazebo simülasyonuna rastgele araba modelleri spawn eder',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='''
Örnekler:
  spawn_cars.py --count 5 --center 0 0 --radius 50           # 50m çapında 5 araba
  spawn_cars.py --count 10 --center 100 50 --radius 100      # (100,50) merkezi, 100m çapında 10 araba
  spawn_cars.py --world ytu_world --count 8 --center 0 0 --radius 80
  spawn_cars.py --list                                         # Mevcut modelleri listele
'''
    )
    
    parser.add_argument('--world', '-w', type=str, default='ytu_world',
                        help='Gazebo dünya adı (varsayılan: ytu_world)')
    parser.add_argument('--count', '-c', type=int, default=5,
                        help='Spawn edilecek araba sayısı (varsayılan: 5)')
    parser.add_argument('--center', type=float, nargs=2, default=[0, 0],
                        metavar=('X', 'Y'), help='Spawn merkezi (varsayılan: 0 0)')
    parser.add_argument('--radius', '-r', type=float, default=50.0,
                        help='Merkez çevresinde spawn çapı metre cinsinden (varsayılan: 50)')
    parser.add_argument('--models-path', '-m', type=str, 
                        default=str(MODELS_DIR),
                        help='Araba modelleri dizini')
    parser.add_argument('--timeout', type=int, default=30,
                        help='Gazebo servis bekleme süresi (varsayılan: 30s)')
    parser.add_argument('--list', '-l', action='store_true',
                        help='Mevcut araba modellerini listele ve çık')
    parser.add_argument('--seed', type=int, default=None,
                        help='Rastgelelik için seed değeri')
    
    # Arttırımlı plaka argümanları
    parser.add_argument('--incremental-plates', action='store_true',
                        help='Plakaları arttırımlı olarak oluştur (34 ABC 2323, 35 ABC 2323, ...)')
    parser.add_argument('--plate-start-city', type=int, default=34,
                        help='Arttırımlı plakalar için başlangıç il kodu (varsayılan: 34)')
    parser.add_argument('--plate-letters', type=str, default='ABC',
                        help='Arttırımlı plakalar için sabit harf grubu (varsayılan: ABC)')
    parser.add_argument('--plate-digits', type=str, default='2323',
                        help='Arttırımlı plakalar için sabit numara (varsayılan: 2323)')
    
    args = parser.parse_args()
    
    # Seed ayarla
    if args.seed is not None:
        random.seed(args.seed)
    
    # Mevcut modelleri al
    models = get_available_car_models(args.models_path)
    
    if not models:
        print("❌ Hiç araba modeli bulunamadı!")
        print(f"   Kontrol edilen dizin: {args.models_path}")
        return 1
    
    if args.list:
        print(f"\n🚗 Mevcut araba modelleri ({len(models)} adet):\n")
        for model in models:
            print(f"   • {model}")
        return 0
    
    print(f"\n🚗 Rastgele Araba Spawn Edici")
    print(f"   Dünya: {args.world}")
    print(f"   Araba sayısı: {args.count}")
    print(f"   Merkez: ({args.center[0]}, {args.center[1]})")
    print(f"   Çap: {args.radius}m")
    print(f"   Mevcut modeller: {len(models)}")
    if args.seed is not None:
        print(f"   Seed: {args.seed}")
    
    # Pozisyonları oluştur
    print(f"\n📍 Rastgele pozisyonlar oluşturuluyor...")
    positions = generate_random_positions(
        count=args.count,
        center=tuple(args.center),
        radius=args.radius
    )
    
    print(f"   {len(positions)} pozisyon hazırlandı\n")
    
    # Arabaları spawn et
    print(f"🚀 Arabalar spawn ediliyor...\n")
    
    # Arttırımlı plaka oluşturucu
    incremental_generator = None
    if args.incremental_plates:
        incremental_generator = IncrementalPlateGenerator(
            start_city=args.plate_start_city,
            letters=args.plate_letters,
            digits=args.plate_digits
        )
        print(f"   📋 Arttırımlı plaka modu aktif: {args.plate_start_city:02d} {args.plate_letters} {args.plate_digits} başlangıç\n")
    
    spawned = []
    timestamp = int(time.time())

    for i, pos in enumerate(positions):
        model_name = random.choice(models)
        instance_name = f"car_{i}_{model_name}"
        model_uri = f"model://{model_name}"
        
        # Plaka numarasını belirle
        if incremental_generator:
            plate_number = incremental_generator.generate()
        else:
            plate_number = None  # spawn_model içinde rastgele oluşturulacak
        
        print(f"  [{i+1}/{len(positions)}] {model_name:20} → ({pos[0]:7.1f}, {pos[1]:7.1f}), yaw={pos[2]:6.1f}°", end=" ")
        
        success, plate = spawn_model(
            world_name=args.world,
            model_name=model_name,
            model_uri=model_uri,
            position=pos,
            instance_name=instance_name,
            plate_number=plate_number,
            roll_deg=0.0,
            pitch_deg=0.0,
            plate_position_override=None,
            random_tilt=False,
            random_height=False
        )
        
        if success:
            print(f"✓ {plate}")
            spawned.append({
                'name': instance_name,
                'model': model_name,
                'plate': plate,
                'position': pos
            })
        else:
            print(f"✗")
    
    # Özet
    print(f"\n{'='*60}")
    print(f"✓ Tamamlandı: {len(spawned)}/{len(positions)} araba spawn edildi")
    
    if spawned:
        print(f"\n📋 Spawn Edilen Arabaların Plaka Listesi:")
        for car in spawned:
            print(f"   {car['plate']:15} | {car['model']:20} | ({car['position'][0]:7.1f}, {car['position'][1]:7.1f})")
    
    return 0


if __name__ == '__main__':
    sys.exit(main())
