# Mekanik ve Elektronik Yapım Belgesi

Faz 12-13'ün çalışma belgesi. PROJE.md §5 **ne** istediğini söylüyor; bu belge
**neyi neyden, hangi ölçüde** yapacağımızı söylüyor.

**BİRİM NOTU.** Bu belge atölye belgesidir, ölçüler **mm** ve **derece**.
Ayar dosyaları (docs/CODING_RULES.md kuralı) metre ve radyanda kalır; her yerde parantez
içinde config karşılığı verilir.

**HER SAYI ETİKETLİ.** Projenin kuralı: ölçülmüş sayı ile tahmin aynı
tabloda eşit görünmez.

| Etiket | Anlamı |
|---|---|
| **(Ö)** | Ölçülmüş — depoda kaydı ve aracı var |
| **(H)** | Burada hesaplandı — formülü yazılı, kontrol edilebilir |
| **(V)** | Veri sayfasından okunacak — **henüz bilinmiyor** |
| **(T)** | Tahmin / PASS-1 varsayımı — ölçülmedi, ölçülecek |

---

## 1. Kolun ölçüleri

Hepsi `config/kol_tasarimi.yaml`'dan. Elle yazılmadı, `app/tasarim_turet.py`
türetti **(Ö)**.

| Ne | mm | config |
|---|---|---|
| Taban yüzeyi → J2 ekseni (kaide) | **150** | `kol.uzuvlar.kaide_m` |
| J2 → J3 (üst kol) | **153** | `kol.uzuvlar.ust_kol_m` |
| J3 → J4 (ön kol) | **153** | `kol.uzuvlar.on_kol_m` |
| J4 → flanş yüzü (bilek) | **70** | `kol.uzuvlar.bilek_m` |
| Flanş → TCP (vidalama ucu) | **60** | `config/tools/vidalama_ucu.yaml` |
| **Toplam uzanma (omuzdan)** | **376** | türetildi |

Kesitler (basılmış gövde varsayımı, `tasarim.govde`):

| Parça | Kesit mm | config |
|---|---|---|
| Kaide / omuz gövdesi | ⌀120 (yarıçap 60) | `kaide_yaricapi_m: 0.060` |
| Üst kol | 50 × 40 | `ust_kol_kesiti_m` |
| Ön kol | 44 × 36 | `on_kol_kesiti_m` |
| Bilek tüpü | ⌀56 (yarıçap 28) | `bilek_yaricapi_m: 0.028` |

Eklem limitleri, fiilen kullanılabilir aralık (`konum_pay_orani: 0.98` sonrası) **(Ö)**:

| Eklem | Tip | Aralık (derece) |
|---|---|---|
| J1 | yaw (dikey eksen) | ±55.5 |
| J2 | pitch (omuz) | −33.1 … +101.4 |
| J3 | pitch (dirsek) | +31.0 … +156.6 |
| J4 | pitch (bilek) | −29.0 … +105.5 |
| J5 | roll (alet) | ±150.0 |

---

## 2. Kütle bütçesi ve J2 torku

Bütün mekanik kararların bağlı olduğu tek tablo. Kütleler `tasarim.govde`'den,
basılmış parçalar için **etkin yoğunluk 420 kg/m³ (T)**.

| Parça | Kütle kg | J2'ye uzaklık mm | J2 torku Nm **(H)** |
|---|---|---|---|
| Üst kol (basılmış) | 0.129 | 76.5 | 0.097 |
| J3 motoru | 0.280 | 153 | 0.420 |
| Ön kol (basılmış) | 0.102 | 229.5 | 0.230 |
| Bilek tüpü | 0.072 | 341 | 0.241 |
| J4 + J5 motorları | 0.200 | 306 | 0.600 |
| Kamera braketi | 0.080 **(T)** | ~376 | 0.295 |
| Alet (vidalama ucu) | 0.090 | ~376 | 0.332 |
| | | **toplam** | **2.215** |

**Bu hesap depodaki ölçümü üretiyor** ve belgenin güvenilirlik sınaması budur:
`app/tork_olcum.py` 273 duruşta erişilebilir en kötü torku **2.2534 Nm (Ö)**
buluyor; elle kaldıraç hesabı 2.215 Nm diyor. Fark %1.7 — model tutuyor.

Tavan ve marj **(Ö)**, `kuvvet_pay_orani: 0.80` ile:

| Redüksiyon | J2 tavanı Nm | En kötü tork Nm | Marj |
|---|---|---|---|
| **8:1 (bugünkü varsayım)** | 2.00 | 2.2534 | **0.888 — TAVANIN ÜSTÜNDE** |
| 8:1, J3 motoru omuza alınmış | 2.00 | 1.8409 | 1.086 |
| **12:1, J3 motoru omuza alınmış** | **3.04** | 1.8409 | **1.65** |
| 16:1, J3 motoru omuza alınmış | 4.00 | 1.8409 | 2.17 |

Buradaki tek karar **12:1**. Gerekçesi §9'da; kısaca: 8:1'de uç plakaya
2.935 mm bastırıyor (bütçe 2.0 mm), 12:1'de 0.505 mm ve bedeli çevrim
süresinde +%2.9 **(Ö)**.

---

## 3. Yapı kararı: metal çekirdek, basılmış kabuk

PROJE.md §5: *"Yük akışındaki her eleman metal: miller, rulmanlar, kayışlar.
Plastik yalnızca bağlantı braketi."* Bugünkü model (her şey basılmış kutu
profil) bunu ihlal ediyor. Karar:

> **Yük yolu = alüminyum düz levha + çelik mil. Plastik = kapak, ara parça,
> kablo kanalı, kayış muhafazası. Plastik hiçbir yükü taşımaz.**

### Metal NEREYE konur — ve nereye konmaz

| Yer | Metal? | Gerekçe (sayıyla) |
|---|---|---|
| **Omuz (J2) yan levhaları** | **EVET, 4 mm Al** | Rulman yuvası + 149 N kayış kuvveti + motor ısısı burada. İki levha ≈ 0.15 kg ve kütlesi J2 ekseninin üstünde → J2 torkuna katkısı **0.029 Nm (H)**, yani bedava |
| **Kaide / J1 levhaları** | **EVET, 4-5 mm Al** | J1 ekseninin altında, J2 torkuna katkısı **sıfır** |
| Miller, rulmanlar, kasnaklar, kayışlar | EVET | §5 şartı |
| **Üst kol / ön kol boyunca levha** | **HAYIR** | Kazancı yok, bedeli var — aşağıda |
| Bilek tüpü | HAYIR | Yük küçük, paketleme sıkışık |

**Uzuvların içine metal koymak neden reddedildi.** İki sayı:

1. **Kazanç yok.** Basılmış 50×40 kutu kesitin eğilme rijitliği
   EI ≈ 350 N·m² **(H)** (E = 2 GPa **(V)**, 3 mm duvar). Ucunda 4 N yükle
   153 mm'lik konsolun çökmesi **0.013 mm (H)**. Toplam hata bütçesi 3.0 mm.
   *(PROJE.md §10 kesit eğilmesi için 0.17 mm diyor; iki sayı farklı yük
   varsayımından geliyor ve Faz 12 adım 1'de uzlaştırılmalı. Hangisi
   olursa olsun bütçenin %6'sının altında.)*
2. **Bedeli var.** İki uzvu da 3 mm levhayla kaplamak +0.275 Nm **(H)** J2
   torku demek. 8:1'de bu marjı 1.086'dan **0.94'e** düşürür — tavanın altına
   iner. 12:1'de taşınabilir ama hiçbir şey satın almıyor.

**Sonuç:** metal, kaldıracı olmayan yere konur. Omuz ve kaide metal; kollar
basılmış kalır.

### Isıl genleşme kuralı — plastik iki ucundan sıkılmaz

Alüminyum 23 µm/m/K, ABS ~90 µm/m/K **(V)**. 153 mm parçada 40 °C ısınmada:

| Malzeme | Uzama **(H)** |
|---|---|
| Alüminyum | 0.14 mm |
| ABS | 0.55 mm |
| **fark** | **0.41 mm** |

0.41 mm, J2'ye ayrılan 0.5 mm'lik hata payının tamamı kadardır. Plastik
parça metale **iki ucundan sıkı cıvatalanmaz**: tek noktadan sabitlenir,
ikinci delik boşluklu (slot) olur.

---

## 4. Baskı planı — ne neyden, hangi ayarla

Yazıcı: **Creality K1C** — 220 × 220 × 250 mm, kapalı gövde, 300 °C,
sertleştirilmiş nozzle.

### Hacim kontrolü

153 mm eksen aralığı, uçlardaki rulman yuvası ve kasnak payıyla fiziksel
parçada ~200-210 mm. Tabla köşegeni **311 mm (H)** → **yatık olarak tek
parça çıkıyor**. Parça bölünmüyor, yani her ek arayüzün boşluk bütçesinden
yiyeceği pay doğmuyor (PROJE.md §14, "AR4 tabanı alınmıyor" gerekçesi).

### Malzeme seçimi

Belirleyici olan **kırılma değil sürünme (creep)**: J2 duruşu *sürekli*
tutuyor, motor sürekli tutma torku veriyor ve kabul ölçütü 30 dk sonunda
**motor ≤ 60 °C (Ö)**. PETG'nin cam geçişi ~80 °C **(V)** — 60 °C'de sürekli
gerilme altında akar.

| Parça | Malzeme | Neden |
|---|---|---|
| Omuz modülü kapakları, motor yuvası çevresi | **ASA veya ABS-CF** | Tg ~105 °C **(V)**; 60 °C'de payı var |
| Üst kol, ön kol | **ASA** | Uzun süreli yük taşır (kendi ağırlığı) |
| Bilek tüpü, flanş | ASA | Alet ve kamera braketi burada |
| Kamera braketi | PETG | Yük yok, ısı yok, basması kolay |
| Kapak, kablo kanalı, kayış muhafazası, jig | PETG veya PLA | Taşıyıcı değil |
| **Redüktör dişlisi, sikloidal/harmonik** | **BASILMAZ** | PROJE.md §5: plastikte boşluk yapar, aşınır |

K1C'nin kapalı gövdesi ASA/ABS için yeterli; **aktif ısıtmalı hazne yok**,
o yüzden tabla 100 °C + brim + kapak kapalı. PA-CF (karbon naylon) daha
rijit ama nem çekiyor ve K1C'de kurutucu yok — **şimdilik listede değil**.

### Baskı ayarları (yapısal parçalar)

| Ayar | Değer | Neden |
|---|---|---|
| Nozzle | **0.6 mm sertleştirilmiş** | Katman aderansı duvardan gelir; 0.4 ile aynı duvarı basmak 1.5 kat uzun sürer |
| Duvar | **≥ 3 mm** (0.6 nozzle ile 5 hat) | Rijitlik duvarda, dolguda değil |
| Dolgu | %25-30, gyroid | Burulmaya dolgu da katkı yapar |
| Katman | 0.25-0.3 mm | Kalın katman = iyi kaynak |
| Üst/alt | 5 kat | Cıvata başının oturduğu yüzey |
| Hız | **≤ 120 mm/s** | K1C 600 mm/s yapabilir; burada amaç hız değil kaynak |

### Baskı YÖNÜ bir yapı kararıdır, dilimleyici ayarı değil

Basılmış parça katmanlar arasında zayıftır. Kural:

- **Uzun uzuvlar YATIK basılır.** Katman düzlemleri uzuv eksenini içerir →
  eğilme katmanları düzlem içinde zorlar, ayırmaz.
- **Dikey (Z) basılmış uzuv yasaktır.** Katman düzlemleri eksene dik olur ve
  eğilme gerilmesi katmanları doğrudan ayırmaya çalışır.
- **Rulman yuvası ve cıvata delikleri katmana dik yüklenmeyecek şekilde
  yönlendirilir** — ya da o yüzey metal levhaya gelir (tercih edilen).

### Plastikte bağlantı

| Ne | Nasıl |
|---|---|
| Cıvata yuvası | **M3/M4 pirinç ısı-geçme somun (heat-set insert)** — plastiğe diş açılmaz |
| Yük taşıyan bağlantı | Yok. Yük metalden metale gider |
| Metal-plastik arayüz | Tek nokta sabit + boşluklu ikinci delik (§3 ısıl kural) |

---

## 5. Metal parça listesi

### Levhalar (lazer/su jeti kesim, 2D — en ucuz metal parça)

| Parça | Malzeme | Adet | Not |
|---|---|---|---|
| Omuz (J2) yan levhası | Al 6061, **4 mm** | 2 | Rulman yuvası + kayış gergi + motor yuvası |
| Kaide / J1 levhası | Al 6061, **5 mm** | 2 | Alt ve üst rulman taşıyıcı |
| Dirsek (J3) yan levhası | Al 6061, **3 mm** | 2 | Yükü düşük, levha ince |
| Ara germe pulu / gergi plakası | Al, 3 mm | 4-6 | Kayış gerginliği ayarı |

2D kontur + delik olduğu için torna-freze gerekmiyor. Fusion'dan DXF çıkar,
kesim servisine gider.

### Miller ve rulmanlar

Burulma rijitliği **bağlayıcı kısıt** ve çap seçimini o belirliyor.
Mil burulma rijitliği k = G·J/L, G = 79 GPa, J = πd⁴/32 **(H)**:

| Çap | 80 mm boyda k (Nm/rad) | 40 mm boyda k |
|---|---|---|
| 8 mm | **397** | 795 |
| 10 mm | **970** | 1940 |
| 12 mm | **2010** | 4020 |
| 15 mm | **4908** | 9816 |
| **20 mm** | **15516** | 31032 |

Kabul ölçütü **≥ 1700 Nm/rad (Ö)** ve bu *toplam* zincir içindir — mil,
kayış, kasnak bağlantısı ve rulman ön yükü **seri** bağlıdır
(1/k_toplam = Σ1/kᵢ). Yani mil tek başına 1700 vermesi **yetmez**, çok
üstünde olmalı.

Çap, **standart rulman iç çapına** göre seçilir — 16 mm gibi bir mil için
metrik rulman yoktur (iç çaplar 15 / 17 / 20).

| Eklem | Mil | Rulman | Ölçü mm | k (80 mm boyda) **(H)** |
|---|---|---|---|---|
| J1 | **mil yok, ⌀40 göbek** | 6808-2RS × 2 | 40×52×7 | büyük çap = rijit |
| **J2** | **20 mm** | 6904-2RS × 2 | 20×37×9 | **15516 Nm/rad** |
| J3 | 15 mm | 6902-2RS × 2 | 15×28×7 | 4908 Nm/rad |
| J4 | 10 mm | 6800-2RS × 2 | 10×19×5 | 970 Nm/rad |
| J5 | 8 mm | 688-2RS × 2 | 8×16×5 | 397 Nm/rad |
| Avara kasnak | 5 mm | 695-2RS × 2-4 | 5×13×4 | paralelkenar iptali (§9) |

**J1'de mil yoktur, göbek vardır** ve bu bilinçli: J1'in esas yükü burulma
değil **devrilme momenti**. Toplam dönen kütle ~2.0 kg, yatay ağırlık merkezi
~150 mm → 2.94 Nm **(H)**. **40 mm aralıklı iki 6808** ile her birine 73 N
radyal yük düşer — o rulman için önemsiz. Belirleyici olan rulman kapasitesi
değil **aralık**: aralık yarıya inerse kuvvet iki katına çıkar.

**J2'de 20 mm, mukavemet için değil rijitlik için.** Mukavemet zaten fazlasıyla
var: 8 mm çelik mil 3.04 Nm'de 30 MPa görüyor, akma ~400 MPa **(H)**, yani
13 kat marj. Bağlayıcı olan §9'un rijitlik bütçesi.

### Kasnak ve kayış — 12:1, iki kademe

Tek kademe kayışla ~6:1 üstü zorlaşıyor **(Ö)**, o yüzden iki kademe.
12:1 = **3:1 × 4:1**. GT2 (2 mm hatve) bölüm çapı = diş×2/π **(H)**:

| Kademe | Kasnak | Bölüm çapı mm | Merkez mesafesi **(H)** | Kayış | **Kayış kuvveti (H)** |
|---|---|---|---|---|---|
| 1 (motor → ara mil) | 20T → 60T | 12.73 → 38.20 | 58.6 mm | GT2 **6 mm**, 200 mm kapalı (100T) | **49 N** |
| 2 (ara mil → J2) | 20T → 80T | 12.73 → 50.93 | 67.3 mm | GT2 **9 mm**, 240 mm kapalı (120T) | **149 N** |

**İkinci kademede 6 mm GT2 bitiyor.** 149 N, 6 mm kesit için sürekli çalışma
gerilmesinin üstünde — kesin sınır Gates tablosundan okunacak **(V)** — ama
mertebe açık. İkinci kademe **9 mm GT2** ya da **HTD-3M 9/15 mm**.

İki kademenin toplam ekseni **126 mm (H)**; omuz modülünün uzunluk bütçesi
budur ve CAD'in asıl paketleme problemi.

**Kasnak milde set vidasıyla tutulmaz.** Set vidası mile oturana kadar
kaybedilen hareket doğrudan 0.076°'lik boşluk bütçesinden çıkar.
**Sıkıştırmalı göbek (clamping hub) veya kama.**

### Bağlantı elemanları

| Ne | Ölçü |
|---|---|
| Cıvata | M3 ve M4 imbus, çeşitli boy |
| Pirinç ısı-geçme somun | M3, M4 |
| Mil bileziği (shaft collar) | 8 / 10 / 15 / 20 mm |
| Sıkıştırmalı göbek | kasnak çapına göre |

---

## 6. Yerçekimi dengeleyici — artık seçenek değil

PROJE.md §5 iki şeyi birden söylüyor ve aradaki çelişki belgede yazılı değil:

1. *"Donanımsal acil stop: motor gücünü yazılımdan bağımsız keser"*
2. J2'nin yerçekimi torku 1.84-2.25 Nm **(Ö)**

Step motorun gücü kesilince tutma torku **sıfırdır**. Yani bugünkü
şartnamede **acil stop = kolun plakanın üstüne çökmesi**. Dengeleyici, ısıl
bir iyileştirme değil **acil stopun ön koşulu**.

Tip seçimi sayıyla kendini seçiyor **(H)** (2.25 Nm'yi dengelemek için):

| Çözüm | Gereken büyüklük | Bedeli |
|---|---|---|
| Karşı ağırlık, J2'den 80 mm geride | **2.87 kg** | Kolun tamamından ağır; J1 rulmanına ve atalete biniyor |
| Karşı ağırlık, 150 mm geride | 1.53 kg | Hâlâ paketlenemez |
| **Gaz yayı / çekme yayı, 30 mm kolda** | **75 N** | ~0.1 kg. Gaz yayının kuvveti sabit, tork cos(θ) ile değişir |

**Seçim: çekme yayı, sıfır-serbest-boy geometrisiyle.** Yay, J2 ekseninden
geçen bir hatta bağlanırsa momenti neredeyse tam cos(θ) ile değişir, yani
yerçekimini bütün açılarda izler. Gaz yayı daha basit ama sabit kuvvetli;
cos(θ) uyumu için kam gerekir.

**Yan kazancı ölçülü:** dengeleyici sürekli tutma akımını düşürür → motor
sıcaklığı düşer → 60 °C ölçütü kolaylaşır → plastiğin sürünme riski düşer.
PROJE.md §13 bunu zaten böyle yazıyor.

---

## 7. Elektronik

PROJE.md §5'in bağlayıcı şartları (değişmez), üstüne parça sınıfı:

### Motor ve sürücü

| Ne | Seçim | Gerekçe |
|---|---|---|
| Motor | NEMA17, tutma torku ~0.45 Nm, 24 V | Model 0.314 Nm **(T)** ile koşuyor (deratelenmiş değer) |
| **J2 sürücüsü** | **TMC5160** | Bağlayıcı olan tepe değil **sürekli tutma akımı**: 8:1'de anma torkunun %60-70'i, 12:1'de ~%40 **(Ö)** |
| J1, J3-J5 sürücüsü | TMC2209 (UART) | Yük düşük |
| Mikroadım | 1/16 veya 1/32 | Çözünürlük için değil, titreşim için |

**Çözünürlük kontrolü (H):** tam adım 1.8°, 12:1'de çıkışta 0.15° →
376 mm kaldıraçta **0.98 mm**. 3.0 mm bütçenin üçte biri. Mikroadım bunu
böler ama yük altında gerçek konumu **çıkış enkoderi** söyler.

### Enkoder — çözünürlük değil DOĞRULUK sorun

§5: *"Her eklemin **çıkışında** mutlak konum geri beslemesi."*

Sınıf: manyetik mutlak enkoder + diametral mıknatıs (AS5047P / AS5048A /
MT6701 sınıfı), eklem çıkış miline oturur.

| | Açı | 376 mm'de **(H)** | 0.50 mm'lik J2 payına göre |
|---|---|---|---|
| 14 bit çözünürlük | 0.022° | 0.14 mm | **rahat geçiyor** |
| Kalibre edilmemiş doğruluk | 0.2-0.5° **(V)** | 1.3-3.3 mm | **payın 3-7 katı — BÜTÇEYİ PATLATIYOR** |

**Eşik testi şu:** kabul ölçütü boşluk ≤ **0.076° (Ö)**. Veri sayfasındaki
kalibre edilmemiş hata bundan büyükse — ki büyük olacak — **eksen başına
düzeltme tablosu zorunlu**. O hata büyük ölçüde tekrarlanabilir (mıknatıs
eksen kaçıklığı + doğrusal olmama), yani kalibre edilebilir.

**Bunun plana etkisi:** enkoder kalibrasyonu Faz 16'ya **ayrı bir iş olarak**
girmeli, kabul eşiği "düzeltme sonrası artık hata ≤ 0.076°". Bugün planda yok.

### Kontrol kartı

| Ne | Seçim | Gerekçe |
|---|---|---|
| MCU | STM32G4 veya F4 (Nucleo ile başla) | §5: adım üretimi **timer + DMA**, yazılım döngüsüyle değil |
| Enkoder hattı | **SPI, 1 MHz, kısa ekranlı kablo — önce bunu dene** | §5 uzun mesafede **I2C'yi** yasaklıyor, SPI'yi değil. Mesafe ~400 mm, sınırda |
| Tutmazsa | Eklem başına küçük MCU + **CAN** | Ölçmeden CAN'a geçmek, ölçülmemiş bir maliyeti peşin ödemek olur |
| Bilgisayar ↔ kart | USB CDC | 5 eklem × 8 bayt + başlık ≈ **6.4 kB/s (H)** @ 100 Hz. Bant genişliği sorun değil, **jitter** sorun |

### Güç ve güvenlik

| Ne | Seçim | Gerekçe |
|---|---|---|
| Motor hattı | **24 V, ~200 W** | 24 V yüksek hızda torku korur |
| Lojik hattı | 5 V, ayrı regülatör | §5: hatlar ayrı, **tek noktada ortak toprak** |
| Acil stop | Röle/kontaktör, **yalnız motor hattını** keser | Lojik ayakta kalır → **mutlak enkoder konumu kaybolmaz**, stoptan sonra homing gerekmez |
| Fren | Dengeleyici yay (§6) | Aksi hâlde acil stopta kol düşer |
| Limit anahtarı | Eksen başına 1, normalde kapalı | Mutlak enkoder varken referans için değil, **sınır** için |
| Kablolama | Hareketli hatlar konnektörlü, zincir içinde | §5: servislenebilir olacak |

---

## 8. Kabul ölçütleri ve ölçüm düzeneği

Faz 12 adım 1'in dört ölçütü **(Ö)**, artı önerdiğim beşinci:

| # | Ölçüt | Açı/sayı | **TCP'de (H)** | Nasıl ölçülür |
|---|---|---|---|---|
| 1 | Burulma rijitliği ≥ 1700 Nm/rad | — | **0.41 mm** | Kol yatayken uca **0.5 kg** as (=1.844 Nm), komparatörle çökmeyi oku |
| 2 | Boşluk ≤ 0.076° | 1.33 mrad | **0.50 mm** | §9 protokolü: aynı poza iki yönden 30 kez gel, fark |
| 3 | Motor ≤ 60 °C, 30 dk tutmada | — | — | IR termometre veya termokupl, gövdeye |
| 4 | Kesit eğilmesi | hesaplanan 0.17 mm / 0.013 mm **(H)** | — | Aynı 0.5 kg yükle, uzvun ortasından |
| **5** | **Sürünme (creep)** — ÖNERİLEN, planda yok | — | — | **3. ölçümün aynı koşusunda**: komparatörü t=0 ve t=30 dk'da oku. Bedava |

**5 neden gerekiyor:** diğer dördü **anlık** ölçüm. Yük altında 30 dakikada
0.1 mm kayan bir modül dördünü de geçer ve gerçekte işe yaramaz. Isıl test
zaten 30 dakika koşuyor; tek maliyeti komparatörü orada bırakmak.

### Alet listesi

| Alet | Ne için |
|---|---|
| Komparatör 0.01 mm + manyetik ayak | Ölçüt 1, 2, 4, 5. **0.01 mm, 0.50 mm'lik boşluğu %2 çözünürlükle ölçüyor (H)** |
| Kalibre ağırlık 0.5 kg | Ölçüt 1 ve 4 (1.844 Nm üretir) |
| Kumpas 0.01 mm | Baskı toleransı, TCP ofseti |
| IR termometre veya termokupl | Ölçüt 3 |
| **Mantık analizörü** | PROJE.md §6: *"Faz 13 — atlamayın"*. Adım sinyali jitter'ı |
| Ayarlı tork anahtarı (küçük) | Kayış gerginliği tekrarlanabilir olsun |

---

## 9. Gerekçeler — isteyen okur

### Neden 12:1

`app/tork_dinamik_olcum.py --oran`, 20 tur / 60 iniş **(Ö)**:

| Oran | J2 tavanı | Fiili hız | Aşma en derin | Bastırma bütçesine göre (2.0 mm) | Tur süresi |
|---|---|---|---|---|---|
| 8:1 | 2.00 Nm | 1.80 rad/s | **2.935 mm** | **%147 — AŞIYOR** | 22.25 s |
| **12:1** | 3.04 | 1.56 | **0.505 mm** | **%25** | 22.89 s (**+%2.9**) |
| 16:1 | 4.00 | 1.17 | 0.122 mm | %6 | 24.75 s (+%11) |
| 20:1 | 5.04 | 0.93 | ~0 | ~%0 | 26.70 s (+%20) |

24:1'e kadar hiçbir oranda tarama hatası yok; korkulan hız bedeli
**başarısızlık olarak gelmedi, çevrim süresi olarak geldi**. 12:1 neredeyse
bedava. 16:1'e çıkmak kasnak değişimidir, parça değişimi değil — kapı açık
bırakılır.

### Rijitlik bir BÜTÇE, tek sayı değil

1700 Nm/rad **toplam** zincir için. Terimler seri: mil + kayış + kasnak
bağlantısı + rulman ön yükü + levha. Dört terim eşit paylaşsa her biri
4 × 1700 = **6800 Nm/rad** olmalı **(H)** — ve bu, 16 mm mil ile 80 mm
boyda rahatça karşılanıyor (20 mm mil → 15516), kayışta ise ⌀50.93 kasnakta
**~10500 N/mm** eksenel yay sabiti ister **(H)**. Bu zor.

20 mm J2 mili bu bütçeyi tek başına **fazlasıyla** karşılıyor (15516 vs 6800),
yani zincirin pahalı terimi mil değil **kayış**.

**Bu yüzden şu ölçüm Faz 12'den önce koşulmalı:** 1700, J2'nin **tam
torkunda** 0.5 mm çökme kabulünden geliyor. Ama yerçekimi torkunun büyük
kısmı **tekrarlanabilir** — kalibrasyonla alınır. Hata yapan şey, çalışma
hacmi içinde torkun **değişen** kısmıdır. `app/tork_olcum.py` 273 duruşu
zaten tarıyor; torkun en büyüğü değil **aralığı** raporlanırsa gereken
rijitlik ciddi şekilde düşebilir.

**Ölçülene kadar 1700'e göre tasarlanır.** Bu bir gevşetme izni değil,
koşulacak bir ölçüm. Simülasyonda kazanıp gerçekte kaybetmemek için
(PROJE.md §14 kuralı) sayı önce ölçülür, sonra harcanır.

### J3 motorunu omuza almanın bedeli

J3'ü J2 çerçevesinden kayışla sürmek iki ekseni **eşler** (paralelkenar
etkisi: J2 dönünce J3 de döner) **(Ö)**. İki çözüm:

1. **Avara kasnakla mekanik olarak sıfırla** — malzeme listesinde 695-2RS
   bu iş için.
2. Eklem eşlemesinde doğrusal bir terimle karşıla — terim doğrusal olduğu
   için **kapalı form IK bundan etkilenmez** (`kinematics/analitik.py`),
   karşılığı Faz 14'ün MCU eşlemesine yazılır.

---

## 10. Açık kalan kararlar

| # | Soru | Kim/ne karar verir |
|---|---|---|
| 1 | Etkin yoğunluk gerçekten 420 kg/m³ mü **(T)** | **Test kuponu bas + tart.** §2'nin bütün tablosu buna asılı |
| 2 | ASA mı ABS-CF mi | Kupon basımı: hangisi K1C'de çarpılmadan çıkıyor |
| 3 | 2. kademe kayış: 9 mm GT2 mi HTD-3M mi | Gates tablosundan 149 N sınırı **(V)** |
| 4 | Enkoder parçası ve kalibre edilmemiş hatası | Veri sayfası **(V)**, sonra düzeltme tablosu ölçümü |
| 5 | Enkoder hattı SPI mi CAN mı | SPI'yi kur, mantık analizörüyle **ölç** |
| 6 | Dengeleyici: çekme yayı geometrisi | CAD; yay bağlantısı omuz gövdesinin içinden geçiyor, sonradan eklenemez |
| 7 | 12:1 mi 16:1 mi | 12:1'le başla; kasnak değişimiyle yükseltilebilir |

---

## 11. Sıra

1. **Kupon ölçümleri — para harcanmadan, CAD'den önce.** Etkin yoğunluk
   (tart), katman yönüne göre eğilme, 30 dk yük altında sürünme. Çıkan
   sayılar `config/kol_tasarimi.yaml`'a yazılır ve §3 regresyonu yeniden
   koşulur. **420 kayarsa marj tablosu da kayar.**
2. **Omuz (J2) modülü CAD'i** — 12:1 iki kademe, metal yan levha, dengeleyici
   yay bağlantısı dahil. Çıktısı: DXF (kesim servisine) + STL (yazıcıya).
3. **Tek eksen test standı** — J2 modülü + motor + sürücü + enkoder. Beş
   kabul ölçütü burada ölçülür. Sonuçlar PROJE.md §9'un boşluk tablosuna.
4. **Kart tasarımı** — pinout'u bilinen bir mekanizmaya göre çizmek,
   tahmine göre çizmekten ucuz. §5'in teslim şartı: çalışan kart, pinout,
   protokol belgesi.
