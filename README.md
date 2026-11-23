# Robot Kol

Masaya **gelişigüzel** konmuş delikli bir plakayı kamerayla bulan, deliklerini
tespit edip sınıflandıran ve kolu sırayla her deliğin üstüne indiren sistem.

Amaç robot kol yapmak değil; robot kol araç. Asıl amaç, sanayide pahalı
mekanik donanımı (fikstür, konumlama sistemleri, hassas kol) **yazılımla
ikame eden** bir yetenek geliştirmek.

> **Bu dosya bir özettir. Projenin tek referans noktası [docs/PROJE.md](docs/PROJE.md).**
> Şartname, mimari, ölçüm sonuçları, karar defteri ve yol haritası orada.

## Nerede duruyoruz

Simülasyon iskeleti, kalibrasyon hattı, öğretme modu, operatör ekranı, kendi
URDF'imiz ve çarpışma koruması bitti (PROJE.md §10, **Faz 1-10**). Sistem
bakıyor, anlıyor, karar veriyor, hareket ediyor, çarpmadan önce duruyor ve ne
yaptığını **gösteriyor** — hepsi simülasyonda. Yeni bir parça tipi artık YAML
elle düzenlenerek değil, **ölçülerek** tanıtılıyor.

| Ölçü | Değer | Not |
|---|---|---|
| Uç indiğinde sapma (100 tur / 300 iniş) | **0.0498 mm** ort., 0.5722 mm en kötü | Bütçe 3.0 mm — ort. %1.7, en kötü %19.1 |
| → görüntü bileşeni | 0.0185 mm ort., 0.0493 mm en kötü | |
| → kol bileşeni | 0.0319 mm ort., **0.5553 mm** en kötü | En kötü durumu bu belirliyor |
| Çevrim süresi | **6.69 s** / delik | Regresyon sınırı 7.5 s, CI'da korunuyor (§3) |
| Takılma, yanlış delik | **0**, **0** | |
| Tespit sapması (100 tur / 600 delik) | **0.047 mm** ort., 0.210 mm en kötü | Kaçırılan 0, kimlik %100 |
| Kimlik — yönelim önceli kaldırılınca | %100 → **%44**, sapma 0.020 → **37.6 mm** | Ham tespit AYNI kalıyor; hata sapma ölçüsünde görünmüyor (§3) |
| Kamera kalibrasyonu katkısı | 0.778 mm | Bütçenin %26'sı |
| Yeni parça tanıtma (sistem payı) | **7.3 s** | Hedef 10 dk; uçtan uca ölçüm açık (§3) |
| Erişim (omuz → flanş) | **0.376 m** | Girdi değil, görev zarfından türetildi |
| Çarpışma koruması | 1000 hareket, **0 reddedilen** | Görev yolunda en dar boşluk 4.762 mm |
| Test | **422 yeşil** (~70 s) | |

Sayılar 2026-09-06'da, Faz 10'un bulduğu bir **modelleme hatası düzeltildikten
sonra** ölçüldü: robot cıvatalandığı masaya sürekli 1 mm gömülü duruyordu ve o
kalıcı temas, çözücünün artığını flanştaki yükle ölçekliyordu (PROJE.md §3).
Düzeltilince YATAY ortalama sapma 7 kat iyileşti — ama **dikey bastırma
iyileşmedi**: uç plakaya hâlâ en derin 3.571 mm bastırıyor ve sebebi J2'nin
torkunun bitmesi. Yazılımla kapatılacak bir şey değil; bağlayıcı karar Faz
12/13'te motor seçimi (§5).

**2026-09-07'de o karar FİYATLANDI** (Faz 12 adım 0): (a) motorlar §5'in kendi
kuralına göre geriye alınınca J2 marjı 0.888'den **1.086-1.582**'ye çıkıyor —
satın alınacak hiçbir şey olmadan; (b) redüksiyon 12:1'e çıkarılınca bastırma
2.935 → **0.505 mm**, çevrim bedeli yalnız **+%2.9**; 16:1'de 0.122 mm, +%11.
24:1'e kadar tarama hatası sıfır. Ayarlar DEĞİŞTİRİLMEDİ: oran seçimi CAD'de
paketleme çıkınca kesinleşir (§5, §14).

**"Sapmayı kol domine ediyor" sonucu bu düzeltmeyle ÇÜRÜDÜ:** ortalamada kol
bileşeni görüntüyle aynı mertebeye indi (0.032 vs 0.019 mm). En kötü durum ise
iyileşmedi (0.598 → 0.555 mm) ve ortalamadan 17 kat büyük olması **açık bir
sorudur** (§13). Ayrıntısı PROJE.md §3'te; şartname §5'te.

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
.venv/bin/pytest tests/ -q               # 548 test, ~65 s
.venv/bin/python app/senaryo.py --tur 20 # uçtan uca: tara, git, dokun, ölç
.venv/bin/python app/panel.py --tur 5    # operatör paneli (§2 madde 7)
                                         # --gui simülasyon penceresini de açar
.venv/bin/python app/operator_arayuz.py  # operatör ekranı: Denetim · Parça tanıt · Olaylar
.venv/bin/python app/ogretme_arayuz.py   # yeni parça tanıt (§2 madde 8)
                                         # panelden de açılır: durdur (d), sonra (t)
.venv/bin/python app/demo.py             # pencerede canlı izle
```

Ölçüm ve kalibrasyon araçları:

| Araç | Ne ölçer |
|---|---|
| `app/olcum.py` | Dedektör sapması (tespit regresyonu); `--parca`, `--yaw-onceli-yok` |
| `app/senaryo.py` | Uçtan uca sapma — §3'ün birincil ölçütü |
| `app/kinematik_olcum.py` | FK/IK geri hesaplama hatası (§8 adım 2) |
| `app/carpisma_olcum.py` | Çarpışma boşlukları ve dikey bastırma profili (Faz 10) |
| `app/tork_olcum.py` | J2 **statik** yerçekimi torku — §5'in yük satırı |
| `app/tork_dinamik_olcum.py` | J2 **doyumu** ve aşma; `--pay` (tork tek başına) ya da `--oran` (redüksiyon: tork **ve** hız birlikte) süpürülerek — §5'in tahrik satırı |
| `app/tasarim_turet.py` | Uzuv boyları ve erişim — görev zarfından türetir |
| `app/dayaniklilik_olcum.py` | Dedektörün sentetik bozunum altında kopma noktaları (§3) |
| `app/kalibrasyon_ic.py` | Kameranın iç parametreleri (§9) |
| `app/kalibrasyon_elgoz.py` | Uç ↔ kamera dönüşümü (§9) |
| `app/ogretme.py` | Yeni parça tipini tanıtır — delik konumlarını ölçer (§2 madde 8) |
| `app/kalibrasyon_kontrol.py` | Seans başı kalibrasyon kontrolü — işaretin kayması (§9) |

## Operatör ekranı (Qt, tek pencere)

```bash
.venv/bin/python app/operator_arayuz.py
```

Tek pencere, altta üç sekme: **Denetim** (parçaya bak, GEÇTİ / KALDI / TEKRAR
BAK), **Parça tanıt** (yeni plaka tipini beyan et, ölç, kaydet) ve **Olaylar**.
Kol ve kamerayı aynı anda yalnız bir sekme tutar: sekme değişince eskisi
bağlantıyı bırakır, yenisi kurar. Denetim ya da ölçüm sürerken öteki sekme
kilitlidir. Denetim sekmesinin alt şeridindeki "Parça tarifi" seçicisi
`config/parts/` altındaki tarifleri listeler; yeni kaydedilen tarif seçili
gelir. Görünüm geçicidir, tasarım ayrıca yenilenecek.

## Bir seans: tek komut

**Operatörün çalıştırdığı tek şey `app/panel.py`'dir.** Yukarıdaki araçlar
mühendis araçlarıdır ve seans başında koşulmazlar.

```bash
.venv/bin/python app/panel.py --tur 5                      # normal seans
.venv/bin/python app/panel.py --tur 1 --kaydet ekran.png   # başsız, PNG'ye yaz
.venv/bin/python app/panel.py --tur 5 --kontrolsuz         # kalibrasyon kontrolünü atla
```

Panel açılışta **seans başı kalibrasyon kontrolünü** koşar (§9): kayıtlı
pozlara gider, sabit işaretin kaymasını ölçer, eşiği aşarsa seans HAZIR'a
geçmez. Kontrolün referansı `app/kalibrasyon_elgoz.py --yaz` ile aynı gün
yazılır; referans yoksa panel "geçti" demez.

Tuşlar `config/cell.yaml` → `operator.tuslar`:

| Tuş | Ne yapar |
|---|---|
| boşluk | **duraklat** — kol durur; devam edilince koruma yeniden koşar ve hareket yeniden komutlanır |
| `d` | **durdur** — hareket başarısız sayılır, alet güvenli yüksekliğe çekilir |
| `c` | devam et |
| `q` / esc | çık |

Müdahale gerektiren bir hatada (IK çözümsüz, tepsi boş, çarpışma riski…)
panel **operatöre sorar**: `yeniden_dene · atla · turu_bitir · durdur`.
Hangi sebebin hangi sınıfa girdiği tarifte yazar
(`config/senaryo/*.yaml` → `senaryo.hata_siniflari`), kodda değil.

**Ekrandaki görüntü CANLI DEĞİL** — taramada çekilen karedir ve tur boyunca
değişmez. PyBullet'in köşesindeki kamera önizlemesi de aynı sebeple donuktur.
Kamerada arıza yok, simülasyonun rasterleştiricisi yavaş (ölçüldü: 640×480'de
**565 ms/kare**, bir fizik adımı 0.107 ms — yani bir kare 5269 adıma bedel).
Ayrıntı ve çözünürlük tablosu PROJE.md §8 "Sanal kamera yavaş".

**Kolun hareketini canlı izlemek için `--gui` verin** — PyBullet'in 3B
penceresi gerçek zamanlı açılır ve ölçüldüğü kadarıyla turun %85'i akar.
Operatör panelinin durum satırları da saniyede 20 kez tazelenir (0.66 ms);
donuk olan yalnız kamera karesidir. Gerçek hücrede bu sınır yoktur: USB kamera
30 fps verir.

Ekran solda kameranın gördüğü kareyi ve üstüne çizilmiş tespitleri, sağda
sayıları gösterir; en üstte **seans ve sürücü durumu** ayrı satırlarda durur
(ikisi ayrı: seans DURDURULDU iken sürücü HAZIR'dır — kol komut kabul eder
ama operatör istemiyor). **Yalnız gerçek hücrede de elde edilebilen sayılar**
gösterilir: ekrandaki sapma komutlanan hedef ile ucun vardığı yer arasındaki
farktır. Gerçeğe karşı ölçülen toplam sapma `sim/sahne.py`'den gelir ve gerçek
hücrede karşılığı yoktur — o ölçüm aracının işidir.

### Öğretme — bugün komut satırı, ekrandan yapılması Faz 17

§2 madde 8 *"operatör yeni bir plaka tipini 10 dakika içinde tanıtabilir"*
diyor ve bu sözün yarısı tutulmadı: araç var ama **12 bayraklı bir komut
satırı** ve `app/panel.py` onu çağırmıyor. Ekrandan yapılması ayrı bir faz
(PROJE.md §10, "Faz 17 neden ayrı bir faz"); metin girişi gerektirdiği için
sunum katmanının cv2'den çıkmasını da o faz getirecek.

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
yetenek/      tara, git, dokun, hedef seçimi, öğretme
arayuz/       öğretme penceresi (Qt YALNIZ burada)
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
- Birimler **metre ve radyan**; her koordinat hangi çerçevede olduğunu
  değişken adında taşır (ör. `parca_pozu_kamerada`). Tek istisna operatörün
  gördüğü **ekran**: öğretme arayüzü milimetre ve derece ister, çünkü
  operatör kumpasa bakıyor ve kumpas 12.0 mm yazıyor. Çevrim tek yerde
  yapılır (`arayuz/form.py`) ve o sınırın ötesinde yine metre/radyandır
- Türkçe açıklama, İngilizce kod

Ayrıntısı [docs/PROJE.md](docs/PROJE.md) §12'de.

## Kalibrasyon dosyaları

`config/calib/` altındaki dosyalar **depoya girmez**. Tarif dosyaları
tasarımdır ve her makinede aynıdır; kalibrasyon ise o kameranın, o merceğin,
o montajın ölçülmüş hâlidir. Birinin kalibrasyonu başkasının deposuna
sızarsa sessizce yanlış ölçüm üretir.
