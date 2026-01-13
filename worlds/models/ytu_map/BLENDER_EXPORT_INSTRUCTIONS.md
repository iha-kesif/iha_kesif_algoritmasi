# Blender'dan Texture'lü OBJ Export Etme

## Problem
Mevcut OBJ dosyasında UV texture coordinate'ler eksik. Bu yüzden Gazebo texture'ü gösteremiyor.

## Çözüm Adımları

### 1. Blender'da Modeli Aç
- Modelinizi Blender'da açın

### 2. UV Unwrap Kontrol
- Edit Mode'a geçin (Tab tuşu)
- Tüm mesh'i seçin (A tuşu)
- UV Editor'ü açın
- Eğer UV map yoksa veya bozuksa:
  - U tuşuna basın
  - "Smart UV Project" veya "Unwrap" seçin

### 3. Texture Materyal Kontrolü
- Shading workspace'e geçin
- Material'de Image Texture node olduğundan emin olun
- EXPORT_GOOGLE_SAT_WM.png texture'ünün yüklü olduğunu kontrol edin

### 4. OBJ Export Ayarları
File > Export > Wavefront (.obj)

**ÖNEMLİ EXPORT AYARLARI:**
```
☑ Selection Only (sadece terrain objeniz seçiliyse)
☑ Include UVs               <-- ÇOK ÖNEMLİ!
☑ Write Materials           <-- ÇOK ÖNEMLİ!
☑ Triangulate Faces
☑ Write Normals
☑ Objects as OBJ Objects
☐ Material Groups (kapalı)
☐ Keep Vertex Order

Path Mode: Copy (veya Relative)
```

### 5. Export Sonrası
- ytu_2.obj
- ytu_2.mtl
- EXPORT_GOOGLE_SAT_WM.png

Bu 3 dosya meshes/ klasöründe olmalı.

### 6. MTL Dosyasını Kontrol
ytu_2.mtl içinde şu satır olmalı:
```
map_Kd EXPORT_GOOGLE_SAT_WM.png
```

### 7. OBJ Dosyasını Kontrol
Terminal'de kontrol:
```bash
# UV coordinate sayısı vertex sayısına yakın olmalı
grep -c "^vt " ytu_2.obj
grep -c "^v " ytu_2.obj

# Face'ler şu formatta olmalı: f v1/vt1/vn1 v2/vt2/vn2 v3/vt3/vn3
# ÖRN: f 1/1/1 2/2/1 3/3/1
# YANLIŞ: f 5//2 6//2 7//2  (texture coordinate yok!)
head -20 ytu_2.obj | grep "^f "
```

## Alternatif: COLLADA (DAE) Format
Gazebo için OBJ yerine DAE kullanmak daha güvenilir:

1. Blender'da: File > Export > Collada (.dae)
2. Export ayarları:
   - ☑ Apply Modifiers
   - ☑ Include UVs
   - ☑ Include Material Textures
3. model.sdf'de:
   ```xml
   <uri>model://ytu_map/meshes/ytu_2.dae</uri>
   ```

## Test
Export sonrası Gazebo'da test:
```bash
gz sim ~/Documents/dogu/ardupilot_sim/ws_discovery/worlds/ytu_test.sdf
```
