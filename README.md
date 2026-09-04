# Robot Kol

Masaya **gelişigüzel** konmuş delikli bir plakayı kamerayla bulan, deliklerini
tespit edip sınıflandıran ve kolu sırayla her deliğin üstüne indiren sistem.

Amaç robot kol yapmak değil; robot kol araç. Asıl amaç, sanayide pahalı
mekanik donanımı (fikstür, konumlama sistemleri, hassas kol) **yazılımla
ikame eden** bir yetenek geliştirmek.

> **Bu dosya bir özettir. Projenin tek referans noktası [docs/PROJE.md](docs/PROJE.md).**
> Şartname, mimari, ölçüm sonuçları, karar defteri ve yol haritası orada.

## Nerede duruyoruz

Faz 1 (simülasyon iskeleti) ve kalibrasyon hattı bitti. Sistem bakıyor,
anlıyor, karar veriyor ve hareket ediyor — hepsi simülasyonda.

| Ölçü | Değer | Not |
|---|---|---|
| Uç indiğinde sapma (100 tur / 300 iniş) | **0.059 mm** ort., 0.163 mm en kötü | Bütçe 3.0 mm |
| Çevrim süresi | **2.05 s** / delik | |
| Takılma, yanlış delik | **0**, **0** | |
| Kamera kalibrasyonu katkısı | 0.778 mm | Bütçenin %26'sı |
| Test | **195 yeşil** (~50 s) | |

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
.venv/bin/pytest tests/ -q               # 195 test, ~50 s
.venv/bin/python app/senaryo.py --tur 20 # uçtan uca: tara, git, dokun, ölç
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
