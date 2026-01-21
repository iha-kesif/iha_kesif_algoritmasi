#!/usr/bin/env python3
"""
Türkiye Plaka PNG Oluşturucu

Bu script gerçekçi Türkiye plaka görselleri oluşturur.
Plakalar 520x110 piksel boyutunda, beyaz arka planlı, 
mavi TR bandı ve siyah karakterlerle oluşturulur.

Kullanım:
    python3 generate_plates.py                      # 10 rastgele plaka
    python3 generate_plates.py --count 50           # 50 plaka oluştur
    python3 generate_plates.py --plate "34 ABC 1234" # Belirli plaka
    python3 generate_plates.py --output ./plates    # Çıktı klasörü

Gereksinimler:
    pip install Pillow
"""

import argparse
import os
import random
import string
from pathlib import Path
from typing import Optional, Tuple

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    print("❌ Pillow kütüphanesi gerekli!")
    print("   Kurulum: pip install Pillow")
    exit(1)


# Türkiye plaka boyutları (mm -> piksel, 10x ölçek)
PLATE_WIDTH = 520  # 520mm
PLATE_HEIGHT = 110  # 110mm

# Renkler
WHITE = (255, 255, 255)
BLACK = (20, 20, 25)
BLUE = (0, 51, 153)  # TR mavi renk
YELLOW = (255, 204, 0)  # Yıldızlar için

# Türkiye il kodları
TURKEY_CITY_CODES = list(range(1, 82))


def generate_random_plate() -> str:
    """Rastgele Türkiye plakası oluşturur."""
    city_code = random.choice(TURKEY_CITY_CODES)
    city_str = str(city_code).zfill(2)
    
    # Harf sayısı (1-3)
    letter_count = random.randint(1, 3)
    # Türkiye plakalarında kullanılmayan harfler: I, O, Q
    valid_letters = [c for c in string.ascii_uppercase if c not in 'IOQ']
    letters = ''.join(random.choices(valid_letters, k=letter_count))
    
    # Rakam sayısı (2-4, harflere göre değişir)
    if letter_count == 1:
        digit_count = random.randint(3, 4)
    elif letter_count == 2:
        digit_count = random.randint(2, 4)
    else:
        digit_count = random.randint(2, 4)
    
    digits = ''.join(str(random.randint(0, 9)) for _ in range(digit_count))
    
    return f"{city_str} {letters} {digits}"


def get_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    """Plaka fontu yükler."""
    # Sistem fontları - FE-Schrift benzeri kalın sans-serif font ara
    font_paths = [
        # Debian/Ubuntu
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
        "/usr/share/fonts/truetype/freefont/FreeSansBold.ttf",
        "/usr/share/fonts/truetype/ubuntu/Ubuntu-B.ttf",
        # Arch
        "/usr/share/fonts/TTF/DejaVuSans-Bold.ttf",
        # macOS
        "/System/Library/Fonts/Helvetica.ttc",
        "/Library/Fonts/Arial Bold.ttf",
    ]
    
    for font_path in font_paths:
        if os.path.exists(font_path):
            try:
                return ImageFont.truetype(font_path, size)
            except:
                continue
    
    # Fallback - varsayılan font
    print("⚠ Sistem fontu bulunamadı, varsayılan font kullanılıyor")
    return ImageFont.load_default()


def create_plate_image(plate_number: str, output_path: Optional[str] = None) -> Image.Image:
    """
    Türkiye plaka görseli oluşturur.
    
    Args:
        plate_number: Plaka numarası (örn: "34 ABC 1234")
        output_path: Kayıt yolu (opsiyonel)
    
    Returns:
        PIL Image nesnesi
    """
    # Yüksek çözünürlük için 2x ölçek
    scale = 2
    width = PLATE_WIDTH * scale
    height = PLATE_HEIGHT * scale
    
    # Beyaz arka plan oluştur
    img = Image.new('RGB', (width, height), WHITE)
    draw = ImageDraw.Draw(img)
    
    # Plaka çerçevesi (siyah kenar)
    border_width = 4 * scale
    draw.rectangle(
        [(0, 0), (width - 1, height - 1)],
        outline=BLACK,
        width=border_width
    )
    
    # Mavi TR bandı (sol taraf)
    blue_band_width = 40 * scale
    blue_band_margin = border_width
    draw.rectangle(
        [(blue_band_margin, blue_band_margin), 
         (blue_band_margin + blue_band_width, height - border_width - 1)],
        fill=BLUE
    )
    
    # EU yıldızları (12 yıldız daire şeklinde)
    star_center_x = blue_band_margin + blue_band_width // 2
    star_center_y = 28 * scale
    star_radius = 12 * scale
    star_size = 3 * scale
    
    for i in range(12):
        import math
        angle = math.radians(i * 30 - 90)  # 30 derece arayla
        x = star_center_x + int(star_radius * math.cos(angle))
        y = star_center_y + int(star_radius * math.sin(angle))
        # Basit yıldız (küçük daire)
        draw.ellipse(
            [(x - star_size//2, y - star_size//2), 
             (x + star_size//2, y + star_size//2)],
            fill=YELLOW
        )
    
    # TR yazısı (mavi bantta altta)
    tr_font = get_font(24 * scale, bold=True)
    tr_text = "TR"
    tr_bbox = draw.textbbox((0, 0), tr_text, font=tr_font)
    tr_width = tr_bbox[2] - tr_bbox[0]
    tr_x = star_center_x - tr_width // 2
    tr_y = height - 35 * scale
    draw.text((tr_x, tr_y), tr_text, fill=WHITE, font=tr_font)
    
    # Plaka numarasını parçala
    parts = plate_number.split(' ')
    city_code = parts[0] if len(parts) > 0 else "34"
    letters = parts[1] if len(parts) > 1 else "ABC"
    numbers = parts[2] if len(parts) > 2 else "1234"
    
    # Fontlar
    main_font = get_font(72 * scale, bold=True)
    
    # Karakterleri yerleştir
    # Başlangıç pozisyonu (mavi bandın sağından)
    start_x = blue_band_margin + blue_band_width + 15 * scale
    char_y = (height - 72 * scale) // 2 - 5 * scale
    
    current_x = start_x
    
    # İl kodu
    for char in city_code:
        draw.text((current_x, char_y), char, fill=BLACK, font=main_font)
        char_bbox = draw.textbbox((current_x, char_y), char, font=main_font)
        current_x = char_bbox[2] + 8 * scale
    
    # Boşluk
    current_x += 20 * scale
    
    # Harfler
    for char in letters:
        draw.text((current_x, char_y), char, fill=BLACK, font=main_font)
        char_bbox = draw.textbbox((current_x, char_y), char, font=main_font)
        current_x = char_bbox[2] + 8 * scale
    
    # Boşluk
    current_x += 20 * scale
    
    # Rakamlar
    for char in numbers:
        draw.text((current_x, char_y), char, fill=BLACK, font=main_font)
        char_bbox = draw.textbbox((current_x, char_y), char, font=main_font)
        current_x = char_bbox[2] + 6 * scale
    
    # Normal boyuta küçült (anti-aliasing için)
    img = img.resize((PLATE_WIDTH, PLATE_HEIGHT), Image.Resampling.LANCZOS)
    
    # Kaydet
    if output_path:
        img.save(output_path, 'PNG', quality=95)
        print(f"  ✓ {plate_number} -> {output_path}")
    
    return img


def generate_plates(count: int, output_dir: str, specific_plates: list = None) -> list:
    """
    Birden fazla plaka görseli oluşturur.
    
    Args:
        count: Oluşturulacak plaka sayısı
        output_dir: Çıktı klasörü
        specific_plates: Belirli plakalar listesi (opsiyonel)
    
    Returns:
        Oluşturulan plaka bilgileri listesi
    """
    output_path = Path(output_dir)
    output_path.mkdir(parents=True, exist_ok=True)
    
    plates = []
    
    if specific_plates:
        plate_numbers = specific_plates
    else:
        plate_numbers = [generate_random_plate() for _ in range(count)]
    
    print(f"\n🎨 {len(plate_numbers)} plaka oluşturuluyor...")
    print(f"   Çıktı: {output_path.absolute()}\n")
    
    for i, plate_number in enumerate(plate_numbers):
        # Dosya adı için plaka numarasını düzenle
        safe_name = plate_number.replace(' ', '_')
        filename = f"plate_{safe_name}.png"
        filepath = output_path / filename
        
        create_plate_image(plate_number, str(filepath))
        
        plates.append({
            'number': plate_number,
            'filename': filename,
            'path': str(filepath)
        })
    
    print(f"\n✓ {len(plates)} plaka başarıyla oluşturuldu!")
    return plates


def main():
    parser = argparse.ArgumentParser(
        description='Türkiye plaka PNG görselleri oluşturur'
    )
    parser.add_argument(
        '--count', '-c', type=int, default=10,
        help='Oluşturulacak plaka sayısı (varsayılan: 10)'
    )
    parser.add_argument(
        '--output', '-o', type=str, 
        default='./plates',
        help='Çıktı klasörü (varsayılan: ./plates)'
    )
    parser.add_argument(
        '--plate', '-p', type=str, action='append',
        help='Belirli plaka numarası (birden fazla kullanılabilir)'
    )
    parser.add_argument(
        '--preview', action='store_true',
        help='Oluşturulan plakaları göster'
    )
    
    args = parser.parse_args()
    
    print("🚗 Türkiye Plaka Oluşturucu")
    print("=" * 40)
    
    plates = generate_plates(
        count=args.count,
        output_dir=args.output,
        specific_plates=args.plate
    )
    
    if args.preview and plates:
        print("\n📷 Önizleme...")
        img = Image.open(plates[0]['path'])
        img.show()


if __name__ == '__main__':
    main()
