# Robot Kol

Masaya **gelişigüzel** konmuş delikli bir plakayı kamerayla bulan, deliklerini
tespit edip sınıflandıran ve kolu sırayla her deliğin üstüne indiren sistem.

Amaç robot kol yapmak değil; robot kol araç. Asıl amaç, sanayide pahalı
mekanik donanımı (fikstür, konumlama sistemleri, hassas kol) **yazılımla
ikame eden** bir yetenek geliştirmek.

> **Bu dosya bir özettir. Projenin tek referans noktası [docs/PROJE.md](docs/PROJE.md).**
> Şartname, mimari, ölçüm sonuçları, karar defteri ve yol haritası orada.

## Nerede duruyoruz

Simülasyon iskeleti, kalibrasyon hattı, öğretme modu ve operatör ekranı
bitti (PROJE.md §10, Faz 1-7). Sistem bakıyor, anlıyor, karar veriyor, hareket ediyor ve ne
yaptığını **gösteriyor** — hepsi simülasyonda. Yeni bir parça tipi artık YAML
elle düzenlenerek değil, **ölçülerek** tanıtılıyor.

| Ölçü | Değer | Not |
|---|---|---|
| Uç indiğinde sapma (100 tur / 300 iniş) | **0.375 mm** ort., 0.611 mm en kötü | Bütçe 3.0 mm — %20.4'ü |
| → görüntü bileşeni | 0.021 mm ort., 0.057 mm en kötü | Bütçenin %1.9'u |
| → **kol bileşeni** | **0.359 mm** ort., 0.598 mm en kötü | Baskın bileşen |
| Çevrim süresi | **6.81 s** / delik | Doğrusal hız doğruluk için düşürüldü |
| Takılma, yanlış delik | **0**, **0** | |
| Tespit sapması (100 tur / 600 delik) | **0.047 mm** ort., 0.210 mm en kötü | Kaçırılan 0, kimlik %100 |
| Kamera kalibrasyonu katkısı | 0.530 mm | Bütçenin %18'i |
| Yeni parça tanıtma (sistem payı) | **7.0 s** | Hedef 10 dk; kalanı operatörün kumpası |
| Erişim (omuz → flanş) | **0.376 m** | Girdi değil, görev zarfından türetildi |
| Test | **251 yeşil** (~48 s) | |

Sayılar 2026-09-05'te **küçük makineyle** (kendi kolumuz + 0.50 ölçekli
plaka) yeniden ölçüldü. Sapmayı artık kol domine ediyor, görüntü değil —
eski KUKA iiwa'da tersiydi. Ayrıntısı PROJE.md §3'te; şartname §5'te.

**Bu sayılar simülasyondan.** Boşluk, esneme ve sürtünme modellenmiyor;
gerçek kolda büyüyecekler. Alt sınırdır, üst sınır değil — ayrıntısı
PROJE.md §3'te.

## Kurulum

Python **3.9** gerekir (§14: pybullet 3.14 ile derlenmiyor).

```bash
python3.9 -m venv .venv
CFLAGS="-Dfdopen=fdopen" CXXFLAGS="-Dfdopen=fdopen" .venv/bin/pip install -r requirements.txt
```

`CFLAGS` yalnız macOS içindir: pybullet hazır wheel bulamayıp kaynaktan
derleniyor ve gömülü eski zlib modern SDK ile çakışıyor. Linux'ta hazır
wheel var, bayrak gerekmez.

Bu depodaki komutlar **daima `.venv/bin/` üzerinden** koşulur; çıplak
`python3` başka bir yorumlayıcı olabilir.

## Koşturma

```bash
.venv/bin/pytest tests/ -q               # 251 test, ~48 s
.venv/bin/python app/senaryo.py --tur 20 # uçtan uca: tara, git, dokun, ölç
.venv/bin/python app/ekran.py --gui      # operatör ekranı (§2 madde 7)
.venv/bin/python app/demo.py --gui       # pencerede canlı izle
```

Ölçüm ve kalibrasyon araçları:

| Araç | Ne ölçer |
|---|---|
| `app/olcum.py` | Dedektör sapması (tespit regresyonu) |
| `app/senaryo.py` | Uçtan uca sapma — §3'ün birincil ölçütü |
| `app/kinematik_olcum.py` | FK/IK geri hesaplama hatası (§8 adım 2) |
| `app/kalibrasyon_ic.py` | Kameranın iç parametreleri (§9) |
| `app/kalibrasyon_elgoz.py` | Uç ↔ kamera dönüşümü (§9) |
| `app/ogretme.py` | Yeni parça tipini tanıtır — delik konumlarını ölçer (§2 madde 8) |
| `app/ekran.py` | Operatör ekranı — bulunan/işlenen/atlanan + sebebi, sapma, süre (§2 madde 7) |

Operatör ekranı solda kameranın gördüğü kareyi ve üstüne çizilmiş tespitleri,
sağda sayıları gösterir. **Yalnız gerçek hücrede de elde edilebilen sayıları**
gösterir: ekrandaki sapma komutlanan hedef ile ucun vardığı yer arasındaki
farktır. Gerçeğe karşı ölçülen toplam sapma `sim/sahne.py`'den gelir ve gerçek
hücrede karşılığı yoktur — o ölçüm aracının işidir.

```bash
.venv/bin/python app/ekran.py --tur 5                      # pencerede izle
.venv/bin/python app/ekran.py --tur 1 --kaydet ekran.png   # başsız, PNG'ye yaz
```

Öğretme modu **ölçülen ile beyan edileni** ayırır: operatör plaka ölçüsünü,
delik çapını ve her deliğin tipini kumpasla/ürün bilgisinden bildirir, sistem
delik konumlarını ölçer. Kamera bir deliğin pim mi vida mı olduğunu göremez.

```bash
.venv/bin/python app/ogretme.py --ad plaka_v2 \
    --boy 0.24 0.16 0.006 --cap 0.012 --derinlik 0.004 --tip delik_0=pim --olc
.venv/bin/python app/senaryo.py --tur 20 --parca parts/plaka_v2.yaml
```

## Klasörler

```
docs/         PROJE.md — tek referans belge
config/       robot.yaml, cell.yaml, parts/, senaryo/, calib/
driver/       sürücü arayüzleri (RobotDriver, Camera) — donanım bağımsızlık sınırı
sim/          simülasyon sürücüsü, sanal kamera, sahne
kinematics/   çerçeve dönüşümleri, el-göz çözücüsü
vision/       dedektör, model eşleştirici, projeksiyon
yetenek/      tara, git, dokun, hedef seçimi
app/          uygulama ve ölçüm araçları
tests/        otomatik testler
```

`sim/` ve `driver/` **aynı arayüzü** uygular; üst katmanlar hangisinin bağlı
olduğunu bilmez. Somut sürücü yalnız `common/fabrika.py` içinde seçilir ve
seçimi `config/cell.yaml` içindeki `surucu.tip` yapar.

## Çalışma kuralları

- `main` her zaman çalışır durumda; her iş kendi dalında, PR ile birleşir
- Kodda sabit sayı yok — hepsi `config/` altındaki YAML dosyalarında
- Parça tarifi ikiye ayrılır: `parca.*` parçanın fiziksel gerçeği (operatör
  kumpasla ölçer), `simulasyon.*` yalnız sahne çizimi. Görüntü katmanı
  ikincisine bakmaz — gerçek hücrede karşılığı yoktur
- `print` yerine yapılandırılmış log
- Birimler istisnasız **metre ve radyan**; her koordinat hangi çerçevede
  olduğunu değişken adında taşır (ör. `parca_pozu_kamerada`)
- Türkçe açıklama, İngilizce kod

Ayrıntısı [docs/PROJE.md](docs/PROJE.md) §12'de.

## Kalibrasyon dosyaları

`config/calib/` altındaki dosyalar **depoya girmez**. Tarif dosyaları
tasarımdır ve her makinede aynıdır; kalibrasyon ise o kameranın, o merceğin,
o montajın ölçülmüş hâlidir. Birinin kalibrasyonu başkasının deposuna
sızarsa sessizce yanlış ölçüm üretir.
