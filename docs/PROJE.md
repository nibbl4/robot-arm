# Robot Kol Projesi — El Kitabı

> Bu dosya projenin tek referans noktasıdır. Depoda `docs/PROJE.md` olarak durur.
> Bir karar değiştiğinde önce burası güncellenir, sonra kod yazılır.
> Projeyi devralan biri — ya da altı ay sonra bu kişinin kendisi — bu dosyayı
> baştan sona okuyup çalışmaya başlayabilmelidir.

| | |
|---|---|
| **Başlangıç** | 2026-08-17 (karar defterindeki ilk kayıt) |
| **Yürüten** | Tek kişi — takvim ve roller buna göre (§10, §11) |
| **Kalan süre** | 6-9 ay; yarısından fazlası ölçülmemiş donanım tahmini (§10) |
| **Depo** | https://github.com/nibbl4/robot-kol (özel) |
| **Son güncelleme** | 2026-09-05 |

---

## 1. Neden bu projeyi yapıyoruz

Amacımız robot kol yapmak değil. Robot kol araç.

**Asıl amaç:** Sanayide pahalı mekanik donanımı — fikstür, konumlama sistemleri, hassas kol, ayrı ölçme istasyonu — yazılımla ikame eden bir yetenek geliştirmek ve bunu tekrar tekrar satılabilir bir yazılım çekirdeğine dönüştürmek.

Müşteriye söyleyeceğimiz cümle:

> **"Aynı işi daha ucuz donanımla yapıyoruz, farkı yazılım kapatıyor."**

Bu tezin somut karşılıkları:

| Klasik çözüm | Bizim çözümümüz |
|---|---|
| Her parça için özel fikstür | Kamera ile konum tespiti |
| Kuvvet-tork sensörü | Motor akımı + yaylı uç |
| Pahalı, yüksek hassasiyetli kol | Ucuz kol + görsel geri besleme |
| Ayrı ölçme istasyonu | Hücre içinde kontrol |
| Ürün değişince entegratör çağırmak | Ustabaşının 10 dakikada tanıtması |

Bu proje bu tezin ispatıdır.

### Projeden çıkacak üç şey

1. **Yetkinlik** — gerçek bir robotik sistemi uçtan uca kurmuş olmak: kinematik, kalibrasyon, görüntü işleme, gerçek zamanlı gömülü, entegrasyon. Bu projede hepsi tek kişide birikiyor (§11).
2. **Yeniden kullanılabilir yazılım çekirdeği** — donanımdan bağımsız, ayar dosyasıyla yeni işe uyarlanabilir.
3. **İspat** — çalışan bir hücre, ölçülmüş sayılar, video. Müşteriye, hibeye, yatırımcıya gösterilecek şey.

---

## 2. Ne yapıyoruz — bitmiş ürün tanımı

Üzerinde delikler bulunan bir plaka masaya **gelişigüzel** konur. Elle. Yamuk, kaydırılmış, her seferinde farklı yerde.

Sistem şunu yapar:

1. Plakanın konumunu ve açısını kamera ile bulur
2. Üzerindeki delikleri tespit eder
3. Her deliği sınıflandırır: boş / dolu / hatalı
4. Boş delikleri sıraya dizer
5. Kol sırayla her deliğin üstüne gider, iner, temas eder, kalkar
6. Her inişte merkezden sapmayı ölçüp kaydeder
7. Ekranda gösterir: bulunan delik sayısı, işlenen, atlanan ve sebebi, ortalama sapma, çevrim süresi
8. Operatör yeni bir plaka tipini 10 dakika içinde tanıtabilir

**Vida fiilen sıkılmaz.** Sıkma dışındaki her şey gerçektir.

### Neden vida sıkmıyoruz

Sattığımız yetenek sıkma değil. Tornavida, tork kontrolü, vida besleyici — bunlar çözülmüş, satın alınabilir şeyler. Kimsenin çözemediği kısım **fikstürsüz, her seferinde farklı duran parçada deliği bulup üstüne hatasız gitmek**. Demomuz bunu gösteriyor. Ayrıca sıkma olmadığı için demo sonsuz tekrarlanabilir: sarf malzeme yok, parça bozulmuyor, fuarda sekiz saat döner.

### Kapsam

**Kapsam içi:** 5 eksenli, 3D baskı gövdeli kol. Görüntü işleme ile parça ve delik tespiti, kalibrasyon, hareket kontrolü, operatör arayüzü, simülasyon ortamı.

**Kapsam dışı:** Gerçek vida sıkma ve tork kontrolü, vida besleme, yapıştırıcı uygulama, CE sertifikasyonu, seri üretim.

**Sonraki fazlara bırakılanlar:** Tornavida ucu, bilek ekseni ilavesi, farklı uç elemanlar, gerçek müşteri hücresine aktarım.

> **Kapsam kuralı:** Bu listenin dışında hiçbir şey yapılmaz. "Şunu da ekleyelim" bu tür projelerin katilidir. Yeni fikir çıkarsa Bölüm 14'teki fikir defterine yazılır, bu faza alınmaz.

---

## 3. Başarı ölçütleri

### Birincil ölçüt

**Uç indiğinde delik merkezinden sapma** — 100 denemenin ortalaması ve en kötü değeri, milimetre cinsinden, ölçülmüş veriyle.

Bu sayıyı gözle "tuttu galiba" diye değil, ölçerek üretiyoruz. "Simülasyonda mükemmel çalışıyor" cümlesi kimseye bir şey söylemez; "100 denemede ortalama 0.6 mm, en kötü 1.4 mm" cümlesi her şeyi söyler.

#### Ölçülen: tespit sapması (simülasyon)

Nihai ölçüt uç indiğinde oluşan sapmadır ve iki bileşenden gelir: **tespit
hatası** ile **kol doğruluğu**. Bugün ölçülen yalnız birincisidir; ikincisi
gerçek kol gelince Faz 16'da eklenecek. Hata bütçesi: 12 mm delik ve ~6 mm pim
toplam 3.0 mm radyal boşluk bırakır, bu boşluk iki bileşen arasında paylaşılır.

| Tarih | Koşul | Ortalama | Medyan | En kötü | Kaçırılan | Yanlış sınıf. |
|---|---|---|---|---|---|---|
| 2026-08-22 | Uçta kamera, 3 tarama pozu, 100 tur / 600 delik | **0.082 mm** | 0.069 mm | **0.393 mm** | 0 | 0 |
| 2026-08-22 | Aynı koşu, **modele oturtulmuş** delik konumu | **0.039 mm** | — | **0.121 mm** | 0 | 0 |
| 2026-09-05 | Kamera flanşın **yanına** taşındı, 100 tur / 600 delik | **0.080 mm** | 0.069 mm | **0.384 mm** | 0 | 0 |
| 2026-09-05 | Aynı koşu, **modele oturtulmuş** delik konumu | **0.038 mm** | — | **0.108 mm** | 0 | 0 |

İkinci satır model eşleştirmesinin kazancıdır: delik konumu tek tespitin
gürültüsünden değil, bütün deliklerden en küçük karelerle çözülen parça
pozundan türetilir. Rastgele hata ~√n azalır (6 delik → 2.4 kat; ölçülen
2.1 kat ortalamada, 3.2 kat en kötüde).

#### Ölçülen: UÇ İNDİĞİNDE SAPMA — birincil ölçüt

Kol artık hedeflere fiilen gidiyor (`app/senaryo.py`). §3'ün birincil ölçütü
ilk kez uçtan uca ölçüldü: **100 tur, 300 iniş, sıfır başarısızlık.**

| Tarih | Ölçü | Ortalama | Medyan | En kötü |
|---|---|---|---|---|
| 2026-08-23 | **Toplam sapma (uç ↔ gerçek delik)** | **0.059 mm** | 0.058 mm | **0.163 mm** |
| 2026-08-23 | → hedef bileşeni (görüntü) | 0.034 mm | — | 0.102 mm |
| 2026-08-23 | → kol bileşeni (kinematik + kontrol) | 0.073 mm | — | 0.093 mm |

Bileşenlere ayırmak şart: sapma büyüdüğünde nereye bakılacağı ancak böyle
bilinir. Toplamın bileşenlerden küçük çıkması tuhaf değil — iki hata farklı
yönlerde ve kısmen birbirini götürüyor.

**Hata bütçesinin kullanımı:** 12 mm delik ve ~6 mm pim 3.0 mm radyal boşluk
bırakıyor. En kötü durumda bunun **%5.4'ü** kullanılıyor.

> **UYARI — bu sayılar simülasyondandır.** Boşluk, esneme, sürtünme ve ısıl
> kayma modellenmiyor (§8), yani basılmış kolun tam olarak zayıf olduğu her
> şey. Kol bileşeni gerçek donanımda büyüyecek; bütçedeki %95 pay tam da
> onun için duruyor. Buradaki değer bir üst sınır değil, **alt sınırdır**.

#### Ölçülen: kimlik ve hedef doğruluğu

Asıl kazanç sapmada değil **kimlikte**. Aynı koşuda:

| Ölçüt | Değer |
|---|---|
| Kimlik atama doğruluğu | **%100** (600/600) |
| Geçersiz oturtma / belirsizlik | 0 / 0 |
| Eksik delik ve sahte tespit | 0 / 0 |
| Üretilen hedef | 300 (100 tur × 3) |
| **Hedef hatası** (pim ya da dolu deliğe gidilmesi) | **0** |

Hedef sayısının 6 değil 3 olması doğrudur: 6 delikten biri pim deliği
(hedef değil), ikisi dolu. Bu ayrımı dedektör yapamaz — pim ile vida deliği
optik olarak aynıdır; ayrımı yapan parça tarifidir.

`oturt()` süresi 0.72 ms; dedektörün 5.96 ms'sinin yanında ölçülemeyecek
kadar küçük.

Koşumu: `python app/olcum.py`. Plaka her turda ayar dosyasındaki aralıktan
seçilen rastgele bir poza konur (fikstür yok). Ölçek 0.78-1.01 mm/piksel,
yani sapma piksel altı doğrulukta.

~~Aynı koşuda plakanın kendi konum sapması **3.0 mm** çıkıyor. Bu bir hata
değil, beklenen bir yanlılık: plaka 6 mm kalın olduğu için eğik bakışta yan
duvarı da siluete giriyor ve kontur dışarı kayıyor.~~

**Düzeltme (2026-08-22, ölçüldü):** Yukarıdaki açıklama YANLIŞTI. O 3.0 mm'nin
tamamı z ekseninden geliyordu ve bir **karşılaştırma hatasıydı**: dedektör
plaka pozunu delik ağzının bulunduğu ÜST YÜZEYDE raporlar, gerçek değer ise
parça MERKEZİDİR — arada tam yarım kalınlık (3.0 mm) vardır. Ölçüm 3B mesafe
aldığı için bu farkı "sapma" sanıyordu.

Bileşenlere ayrılınca (15 yerleşim):

| Bileşen | Değer |
|---|---|
| 3B mesafe | 3.000 mm |
| → dikey (z) bileşen | 3.000 mm — yarım kalınlık, ölçüm hatası değil |
| → **yatay (x-y) bileşen** | **0.008 mm** |
| Plaka açı hatası | 0.005° ortalama, 0.058° en kötü |

Yani kontur yanlılığı yok denecek kadar küçük. Ölçüm kodu artık yatay
bileşeni raporluyor (`app/olcum.py`), 100 turda **0.011 mm**.

Bunun bir sonucu var: konturdan türetilen delik konumları da ölçüldü ve
**0.009 mm ortalama / 0.165 mm en kötü** çıktı — doğrudan tespitten (0.078 /
0.297) daha iyi. Yani "delik konumları konturdan türetilmez" kararının
ÖLÇÜM gerekçesi geçersizdir; karar §14'te yeni gerekçesiyle güncellendi.

#### Ölçülen: FK/IK geri hesaplama hatası (§8 adım 2)

Yukarıdaki "kol bileşeni" sayısı, çözücünün **kendisi** ne kadar iyi
sorusunu cevaplamaz: yalnız hücrenin küçük bir bölgesinde, kolun hedefe zaten
yakın olduğu anlarda ölçülür. §8 adım 2 bunu ayrı sorar ve `app/kinematik_olcum.py`
ölçer: eklem limitleri içinde rastgele bir duruş üretilir, o duruşun TCP pozu
ileri kinematikle hesaplanır (**hedefin erişilebilir olduğu böylece kesindir**),
ters kinematik o pozu çözer, çözüm geri hesaplanıp hedefle karşılaştırılır.

Sonuç tek bir sayı değildir — çözücünün nereden başladığına bağlıdır:

| Tarih | Tohumlama | Çözümsüz | Konum ort. | Konum p95 | Konum en kötü | Duruş sıçraması ort. |
|---|---|---|---|---|---|---|
| 2026-09-04 | **uzak** (kol başlangıç duruşunda) | **%47.5** | 0.173 mm | 0.672 mm | **1.280 mm** | 3.01 rad |
| 2026-09-04 | **yakın** (kol hedefin yakınında) | **%9.0** | 0.189 mm | 0.730 mm | 0.982 mm | 0.034 rad |

1000 tur, tohum 20260904, PyBullet çözücüsü. Hedef duruşun kendisiyle
tohumlama ölçülmez: o, cevabı çözücüye söylemektir.

**Üç bulgu, üçü de gerçek kola geçmeden önce ele alınmalı:**

1. **Erişilebilir olduğu KESİN olan pozların yarısı çözülemiyor.** Bu bir
   erişim sınırı değil — hedef bir duruştan üretildi, yani mutlaka bir çözümü
   var. Çözücü soğuk başlangıçta pes ediyor. Çalışan sistemde bu görünmüyor
   çünkü `poz_git` daima kolun o anki duruşundan tohumlanır ve hedefler
   masanın üstündeki küçük bir bölgede; ama kol uzak bir poza ilk kez
   gönderildiğinde ikide bir başarısız olur.
2. **Tohum, sapmadan çok başarıyı belirliyor.** Konum sapması iki ilkede
   neredeyse aynı (0.17 / 0.19 mm); değişen şey çözümün bulunup bulunmadığı
   (%47.5 / %9.0). Yani "IK ne kadar hassas" değil, "IK çözebiliyor mu"
   sorusu kritik olan.
3. **Uç ofseti sapmayı gizlice büyütüyor.** Sürücünün IK kabul kontrolü
   **flanşa** bakar (`ik.kabul_mesafesi_m` 1 mm, `ik.kabul_acisi_rad` 20 mrad);
   oysa önemli olan **ucun** sapmasıdır. Flanştaki açı hatası ofset boyunca
   kaldıraçla ucun konumuna yansır. En kötü tur ölçüldü: flanş 0.83 mm ve
   7.50 mrad iken **ucun sapması 1.28 mm**. Yapısal tavan
   `1 mm + 0.06 m × 0.020 rad = 2.2 mm`'dir — yani sürücü, kendi kontrolü
   "1 mm'nin altında" derken ucu 2.2 mm sapmış bir çözümü kabul edebilir.
   Bu, 3.0 mm'lik bütçenin %73'üdür ve şu an hiçbir yerde görünmüyor.

**Bu sayılar PyBullet çözücüsünün kendi tutarlılığıdır.** Gerçek koldaki
kinematik hata buradan çıkmaz; o, kalibre edilmiş uzuv uzunluklarıyla Faz
7'de ölçülür (§9). Buradaki sayı alt sınırdır, üst sınır değil.

#### Ölçülen: mercek distorsiyonunun bütçeye etkisi

Simülasyonda distorsiyon sıfırdır, gerçek mercekte olmayacak. Düzeltme
yapılmazsa kare köşesindeki kayma (640×480, 55° dikey):

| k1 | Kayma | 0.83 mm/px'te | 0.38 mm/px'te |
|---|---|---|---|
| −0.02 (çok iyi mercek) | 6 px | 5.0 mm | 2.3 mm |
| −0.10 (tipik USB kamera) | 30 px | 25.0 mm | 11.4 mm |
| −0.20 | 60 px | 50.0 mm | 22.9 mm |

**Bütçe 3.0 mm.** En iyi mercekte bile distorsiyon tek başına bütçeyi yer.
Düzeltme 2026-09-04'te `vision/projeksiyon.py`'ye eklendi; katsayılar
sıfırken ideal pinhole ile bit düzeyinde aynı sonucu verdiği için simülasyon
sayıları değişmedi (doğrulandı).

**Mercek seçimi bir hassasiyet kararıdır.** Geniş açılı ucuz bir lens,
kalibrasyonla düzeltilse bile kenarlarda daha az piksel/mm bırakır.

#### Kalibrasyonun bütçeye katkısı (simülasyon)

| Kaynak | Katkı |
|---|---|
| El-göz kalibrasyonu (ideal iç parametrelerle) | 0.547 mm |
| İç parametre kalibrasyonunun eklediği | +0.231 mm |
| **Toplam kamera kalibrasyonu** | **0.778 mm** |

3.0 mm bütçenin **%26'sı**. İkisinin de kökü aynı: köşe bulmanın 0.374
pikselik gürültü tabanı. Bu taban simülasyonun oluşturucusundan geliyor
(iç parametreler gerçeğe sabitlenip ölçüldü, çözünürlük 4 katına çıkarılınca
değişmedi); gerçek kamerada yerini optik ve aydınlatma alacak. İyileştirme
gerekirse **poz çeşitliliğinden** gelir, daha iyi iç parametreden değil.

#### Ölçülen: öğretme modunun doğruluğu (§2 madde 8)

Operatör kumpasla ölçtüğünü beyan eder, sistem delik **konumlarını** ölçer.
Simülasyonda gerçek konumlar bilindiği için doğruluk onlara karşı ölçüldü
(3 tarama pozu × 4 kare = 12 tur, 6 delik):

| Ölçü | Değer |
|---|---|
| Öğretilen konumun gerçeğe sapması | **0.072 mm** ort · 0.193 mm en kötü |
| Turlar arası saçılma (azami) | 0.115 mm |
| Elenen küme (hayalet leke) | 0 |
| Ölçülen çapın kumpas beyanından farkı | 1.222 mm — **sistematik** |

(2026-09-05, kamera flanşın yanına taşındıktan sonra yeniden öğretildi. Önceki
montajın sayıları: 0.070 mm ort · 0.185 en kötü, saçılma 0.084 mm, çap farkı
1.299 mm. Optik düzen korunduğu için sonuçlar aynı mertebede kaldı.)

Uçtan uca etkisi, aynı sahnede iki tarifle ölçüldü:

| Tarif | Tur | Toplam sapma | Hedef bileşeni | Kol bileşeni |
|---|---|---|---|---|
| Elle yazılmış | 20 | 0.056 mm ort · 0.114 en kötü | 0.037 mm | 0.071 mm |
| **Öğretilmiş** | 20 | 0.089 mm ort · 0.164 en kötü | 0.049 mm | 0.071 mm |
| **Öğretilmiş** | **100** | **0.093 mm** ort · **0.199** en kötü | 0.043 mm | 0.073 mm |

100 tur / 300 inişte takılma, yanlış delik ve eşleşmeyen iniş **sıfır**.

Öğretme bütçeye **0.043 mm** ekliyor — 3.0 mm bütçenin %1.4'ü. Kol bileşeni
iki tarifte de birebir aynı çıkıyor, yani fark tamamen görüntü tarafında;
beklenen davranış, çünkü kol değişmedi.

Test şu yüzden anlamlı: **sahne gerçek plakayı koyar, sistem onu öğretilmiş
tarifle bulmaya çalışır.** İkisi ayrı dosyadır (`--parca` bayrağı); aynı
dosya olsaydı sistem kendi kendini doğrulamış olurdu.

**Çap ölçümü sistematik olarak şişik** ve bu ayrıca not edilmeli: 12.0 mm'lik
delik 13.3 mm ölçülüyor (%11). Sebep leke alanının kenardaki gölgeyi de
içermesi. Tarife bu sayı GİRMEZ — oraya operatörün kumpas değeri yazılır;
ölçülen çap yalnızca "masada yanlış parça mı var" çapraz kontrolüdür ve
eşiği bu yanlılığın üstüne konur.

#### Ölçülen: oturtma artığı bir KALİTE değil TUTARLILIK ölçüsüdür

Operatör ekranı (§2 madde 7) oturtma artığını gösteriyor. Aynı sahne iki
tarifle koşuldu; her tarif için 20 tur, artık turların ortalaması:

| Tarif | Oturtma artığı (20 tur ort.) | Gerçeğe sapma |
|---|---|---|
| Elle yazılmış | 0.081 mm | 0.056 mm (20 tur) |
| Öğretilmiş | 0.084 mm | **0.093 mm** (100 tur) |

İki tarifin artığı **ayırt edilemez** (%4 fark, tur içi en kötü değerler
0.116 ve 0.124 mm), ama gerçeğe uzaklıkları **1.7 kat** ayrılıyor. Gösterge
aradaki farkı görmüyor.

Sonuç: **düşük artık "doğru" demek değildir.** Artığın cevapladığı soru
"bu parça bu model mi" — yanlış parça geldiğinde ya da bir delik kaydığında
artık büyür. Doğruluğu ölçen şey gerçeğe karşı ölçümdür ve o yalnız
simülasyonda ya da ölçüm düzeneğiyle elde edilir.

> **DÜZELTME (2026-09-05).** Bu bölüm önce şu tabloya dayanıyordu: elle
> yazılmış 0.103 mm, öğretilmiş 0.024 mm — "öğretilmiş tarif dört kat daha
> iyi oturuyor" deniyordu. O iki sayı **tek turdan** alınmıştı. Yirmi tura
> çıkarılınca fark yok oldu (0.081 / 0.084). Kontrol koşusu yapıldı: aynı
> betik ESKİ kamera montajıyla da 0.082 / 0.081 veriyor, yani farkın
> kaybolması kamerayı taşımaktan değil, ortalama almaktan geliyor.
>
> Bölümün sonucu değişmedi, dayanağı değişti — ve yeni dayanak daha güçlü:
> önce "artık iyi ama doğruluk kötü" deniyordu, şimdi ölçülen şey artığın
> 1.7 katlık bir doğruluk farkına **hiç tepki vermediği**. Kayda geçmesinin
> sebebi: tek turluk bir ölçümden çıkarılan sonuç, sayıyla desteklenmiş
> görünse bile gürültü olabilir.

### İkincil ölçütler

| Ölçüt | Hedef | Ölçülen (2026-09-05, simülasyon) |
|---|---|---|
| Tekrarlanabilirlik | (doldurun) | **ölçülemiyor** — aşağıya bakınız |
| Çevrim süresi (delik başına) | (doldurun) | **2.40 s** (tur: 11.5 s, 3 delik + tarama) |
| Ardışık deneme (durmadan) | 100 | **100 tur / 300 iniş, 0 takılma** |
| Yeni parça tanıtma süresi | 10 dk | **7.0 s** — sistemin payı (`app/ogretme.py`) |

> **DÜZELTME (2026-09-05).** Bu tabloda "Tekrarlanabilirlik (aynı poza 30
> gidiş dağılımı) — σ = 0.0057 mm" yazıyordu. O sayı tekrarlanabilirlik
> DEĞİLDİR. `--sabit-parca` ile koşulan senaryo tümüyle belirlenimcidir:
> 2 turluk koşu ile 30 turluk koşu **aynı sayıları** veriyor (0.0496 / 0.0741
> / 0.0187 ve 0.0495 / 0.0741 / 0.0188). Kolun tarama pozuna 30 gidişinde
> kamera pozu saçılması ölçüldü, **0.0001 mm** çıktı — turdan tura oynama yok.
> `sapma_std_mm` aslında ÜÇ DELİĞİN sapmaları arasındaki yayılımdır, yani
> deliğe bağlı sistematik farkı ölçer.
>
> Simülasyonda gerçek tekrarlanabilirlik tanım gereği sıfırdır: rastgelelik
> yalnız parça yerleşiminden gelir, o da sabitlenmiştir. Bu satır ancak
> GERÇEK KOLDA doldurulabilir; simülasyonda doldurmaya çalışmak, ölçtüğünü
> sandığın şeyle ölçtüğün şeyin ayrıştığı tam bir örnektir.

Yeni parça tanıtma süresindeki 7.0 s **yalnızca sistemin payıdır**: kolun üç
tarama pozuna gidip 12 kare alması. Asıl darboğaz operatörün plakayı kumpasla
ölçmesi ve delik tiplerini beyan etmesidir; 10 dakikalık bütçenin neredeyse
tamamı oradadır. Sayı "bitti" demek için değil, sistemin bütçeden ne kadar
yediğini bilmek için ölçüldü.

Tekrarlanabilirlik ölçümünde parça sabit tutulur, yani fikstürsüzlük kapatılır
ve yalnız kol ölçülür. Doğruluk ile tekrarlanabilirlik farklı şeylerdir (§15):
**kamera doğruluğu düzeltir, tekrarlanabilirliği düzeltemez.** Simülasyonda
boşluk modellenmediği için bu σ gerçekçi değildir — gerçek koldaki değeri
Faz 16'da komparatörle ölçülecek ve asıl sayı o olacaktır.

### Mimari ölçütü

> Aynı uygulama kodu, yalnızca ayar dosyası değişerek hem simülasyonda hem gerçek kolda çalışıyor mu?

Bu "farklı müşteri" testinin provasıdır. Geçiyorsa iskelet sağlamdır.

### Başarısızlık tanımı

Kol güzel çalışıyor ama ikinci uygulama için kodun baştan yazılması gerekiyor. Bu durumda ortada bir şirket değil, bir hobi vardır.

---

## 4. Mimari

### Katmanlar

```
            Operatör arayüzü
                   ↓
     Uygulama mantığı (senaryo tarifleri)
                   ↓
  Yetenek katmanı (git, al, bırak, kontrol_et, tara)
                   ↓
         Kinematik ve planlama
                   ↓
 ───── donanım bağımsızlık sınırı ─────
                   ↓
             Sürücü arayüzü
              ↓          ↓
        Simülasyon    Gerçek donanım
                      (MCU → motor, enkoder)
```

**Sınırın üstündeki hiçbir katman, altta hangi donanımın bağlı olduğunu bilmez.** Projenin ticari değeri bu çizgide duruyor.

### Arayüzler

| Arayüz | Sorumluluk | Uygulamaları |
|---|---|---|
| `RobotDriver` | Poza git, durum bildir, dur | Simülasyon / basılmış kol / satın alınmış kol |
| `Camera` | Kare ver, iç parametre ver | Sanal / USB / endüstriyel |
| `Tool` | Tut, bırak, durum bildir | Vakum / parmak / tornavida |
| `Detector` | Görüntüden nesne listesi üret | Klasik OpenCV / şablon / öğrenme tabanlı |
| `Kinematics` | FK, IK, limit kontrolü | Analitik / sayısal |

**Kural:** Arayüz, altındakinin kelime dağarcığını yukarı sızdırmaz.
`RobotDriver` "eklem 3'ün adım sayısı" demez, "uç şu pozda" der.
`Detector` piksel döndürmez, kalibre edilmiş dünya koordinatı döndürür.

### Yetenek katmanı

Uygulama kodu doğrudan robota komut vermez. Yetenekleri çağırır:

`git(poz)` · `al(nesne)` · `birak(poz)` · `kontrol_et(nesne)` · `tara(bolge)` · `hizala(hedef)`

Her yetenek kendi hata yönetimini barındırır: `al()` tutamadıysa tekrar dener, iki kez olmadıysa hata döner.

Müşteri senaryosu, bu yeteneklerin dizilimidir — bir tarif dosyası, kod değil. İkinci müşteride yazacağımız şey yeni bir tarif ve belki yeni bir dedektör olur. Çekirdek değişmez.

### Yapılandırma

**Kodda hiçbir sabit sayı bulunmaz.**

| Dosya | İçerik | Değişim sıklığı |
|---|---|---|
| `config/robot.yaml` | Uzuv uzunlukları, limitler, çevrim oranları | Nadir |
| `config/cell.yaml` | Kamera yeri, tepsi yeri, çalışma alanı, tarama pozları | Her kurulumda |
| `config/vision.yaml` | Algılama eşikleri, dedektör seçimi, ölçüm hedefleri | Ayarlanırken |
| `config/parts/*.yaml` | Parça tanımları, toleranslar | Sık |
| `config/calib/*.yaml` | Kalibrasyon çıktıları, zaman damgalı | Her kalibrasyonda |

### Koordinat çerçeveleri

Tanımlı çerçeveler: `dunya`, `robot_tabani`, `uc`, `kamera`, `tepsi`, `parca`.

- Dönüşümler tek merkezi yerde tutulur
- Her koordinat hangi çerçevede olduğunu **değişken adında** taşır: `parca_pozu_kamerada`
- Birimler istisnasız **metre ve radyan**

Bu üç kural, projelerin sessizce battığı yerdir. Ciddiye alın.

### Durum makinesi

```
KAPALI → KALIBRASYON → HAZIR → CALISIYOR → HATA → ACIL_STOP
```

Her geçiş loglanır. Her durum hangi komutları kabul ettiğini bilir.

### Hata sınıfları

| Sınıf | Örnek | Tepki |
|---|---|---|
| Kurtarılabilir | Parça tutulamadı, tespit edilemedi | Tekrar dene, sonra atla |
| Müdahale gerektiren | Tepsi boş, IK çözüm yok | Operatöre sor |
| Ölümcül | Haberleşme koptu, limit aşıldı | Dur ve kilitlen |

Sanayi yazılımında kodun yarısı hata yönetimidir. Sonradan eklenecek bir şey değildir.

### Kaçınılacak kalıplar

- Uygulama kodunda sabit koordinat — `git(0.3, 0.2, 0.1)` yazdığınız an ikinci müşteride kodu forklamışsınız demektir
- Görüntü kodunun robotu tanıması — dedektör "sonra kol şuraya gitsin" bilgisi içermez
- Robot kodunun parçayı tanıması — sürücü hangi ürünü işlediğini bilmez
- Müşteri başına kopyalanan depo — `musteri2/` klasörü açıyorsanız mimari çökmüştür
- Küresel değişkenler ve tek büyük dosya

---

## 5. Donanım

### Mekanik

- Hazır açık kaynak model, **PETG veya ABS** ile basılır (PLA değil — motor ısısı bozar)
- Yük akışındaki her eleman **metal**: miller, rulmanlar, kayışlar
- Plastik yalnızca bağlantı braketi
- Motorlar mümkün olduğunca tabana yakın, **kayış redüksiyonla** sürülür
- J2 ekseninde **yerçekimi dengeleyici** (karşı ağırlık veya gaz yayı)

Basılmış redüktörlere (sikloidal, harmonik) girilmez — plastikte boşluk yapar, aşınır, ayları yer.

### Elektronik şartnamesi

Parça seçimi Faz 13'te yapılır. Bağlayıcı kısıtlar:

- Her eklemin **çıkışında** mutlak konum geri beslemesi
- Ana bilgisayar ↔ kontrol kartı arasında en az **100 Hz** durum yayını
- **Donanımsal acil stop**: motor gücünü yazılımdan bağımsız keser
- Motor ve lojik güç hatları ayrı, tek noktada ortak toprak
- Hareketli kablolar konnektörlü ve servislenebilir
- Uzun mesafede I2C kullanılmaz (CAN veya RS485)

**Teslim edilecek:** çalışan kart, pinout, protokol belgesi.

### Kontrol bölüşümü

| Katman | Dil | İş | Zaman rejimi |
|---|---|---|---|
| MCU | C | Adım üretimi, eklem interpolasyonu, enkoder, limit, güvenlik | Sert gerçek zaman |
| Bilgisayar | Python | Kinematik, görüntü işleme, uygulama, arayüz | Yumuşak gerçek zaman |

**Hareket sırasında bilgisayar döngünün içinde değildir.** Bilgisayar hedefi gönderir, MCU hareketi kendi deterministik döngüsünde yürütür, bittiğinde haber verir. Endüstriyel robotlar da böyle çalışır.

MCU'da adım üretimi **timer + DMA** ile yapılır, yazılım döngüsüyle değil — jitter doğrudan hassasiyete yansır.

---

## 6. Araçlar

### Şimdi kurulacaklar

| Alan | Araç | Kurulum |
|---|---|---|
| Simülasyon | PyBullet | `pip install pybullet` |
| Sayısal işlem | NumPy | `pip install numpy` |
| Görüntü işleme | OpenCV | `pip install opencv-python` |
| Kod yazma | VS Code + Python eklentisi | — |
| Sürüm kontrolü | Git + GitHub | — |
| İş takibi | GitHub Issues + Projects | — |

### Fazlar ilerledikçe eklenecekler

| Alan | Araç | Ne zaman |
|---|---|---|
| CAD | Fusion | Faz 12 |
| Dilimleme | OrcaSlicer / PrusaSlicer | Faz 12 |
| Mesh sadeleştirme | Blender / MeshLab | Faz 8 (URDF) |
| Firmware | C, STM32CubeIDE veya PlatformIO | Faz 14 |
| Sinyal hata ayıklama | Mantık analizörü | Faz 13 (atlamayın) |
| Otomatik test | GitHub Actions | ☑ kuruldu (Faz 4) |
| Arayüz | cv2 penceresi (§14); FastAPI gerekirse | Faz 11 |

### Değerlendirilecekler (şimdi değil)

| Araç | Ne zaman anlamlı |
|---|---|
| MuJoCo | Temas fiziği gerçekçiliği gerekince |
| ROS 2 Jazzy + Gazebo | Sensör simülasyonu ve kayıt/replay gerekince |
| Docker | CI ve **müşteriye teslim** aşamasında |
| NVIDIA Isaac Sim | Sentetik görüntü verisi gerekirse |

### Ortam

- `venv` + sabitlenmiş `requirements.txt`
- Geliştirme ortamı ve CI aynı Python sürümünde
- **En az bir makine Ubuntu 24.04** — ilerde robot bilgisayarı o olacak

Kurulum:

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/pytest            # testler, pencere açmaz
.venv/bin/python app/demo.py
```

**macOS notu:** PyPI'da macOS için hazır PyBullet paketi yoktur, kaynaktan
derlenir (~5 dk). PyBullet'in içindeki eski zlib, güncel macOS SDK'sıyla
çakışır (`fdopen` makrosu `stdio.h`'i bozar); derleme şu şekilde yapılır:

```bash
CFLAGS="-Dfdopen=fdopen" CXXFLAGS="-Dfdopen=fdopen" .venv/bin/pip install -r requirements.txt
```

Python 3.14 ile PyBullet 3.2.7 derlenmiyor; **Python 3.9–3.12** kullanın.

Docker'a şimdilik girilmez: simülatör pencere açıyor, konteynerden GUI çıkarmak X11/GPU derdi demek. Sıfırdan başlayan proje iki haftasını robota değil Docker'a harcar.

---

## 7. Depo yapısı

```
robot-kol/
  docs/          şartname, protokol, arayüz belgeleri, bu dosya
  urdf/          robot tarifi ve STL dosyaları
  sim/           simülasyon sürücüsü
  driver/        sürücü arayüzleri (RobotDriver, Camera) ve gerçek donanım sürücüsü
  common/        ayar okuma, log, sürücü fabrikası
  kinematics/    FK, IK, kalibrasyon
  vision/        görüntü işleme
  yetenek/       yetenek katmanı (tara, git, dokun, hedef seçimi)
  app/           uygulama mantığı, senaryolar
  config/senaryo/  senaryo tarifleri (kod değil, yeteneklerin dizilimi)
  config/        robot.yaml, cell.yaml, parts/, calib/
  firmware/      STM32 kodu
  tests/         otomatik testler
  requirements.txt
```

`sim/` ve `driver/` **aynı arayüzü** uygular. Projenin geri kalanı hangisinin bağlı olduğunu bilmez.

Somut uygulama yalnızca `common/fabrika.py` içinde seçilir; hangi sürücünün
kurulacağını `config/cell.yaml` içindeki `surucu.tip` söyler. Üst katmanlar
`sim.pybullet_driver` gibi bir adı hiçbir yerde import etmez.

---

## 8. Simülasyon planı

| # | Adım | Kabul testi | Durum |
|---|---|---|---|
| 1 | URDF yüklenir | Her eklem doğru eksende, limitler mantıklı | ☑ (geçici: kuka_iiwa) |
| 2 | FK/IK doğrulaması | 1000 rastgele pozda geri hesaplama hatası kabul edilebilir | ☑ (ölçüldü: konum ort. 0.17 mm; **çözümsüz %47.5 uzak / %9.0 yakın tohum** — §3) |
| 3 | Kinematik simülasyon sürücüsü | Uygulama kodu uçtan uca çalışıyor | ☑ |
| 4 | Fizik ve çalışma alanı | Hücre yerleşimi kararı verildi, çarpışma çalışıyor | ☐ |
| 5 | Sanal kamera | Görüntü işleme donanım gelmeden geliştirilebiliyor | ☑ (sabit + uçta) |
| 5b | Model eşleştirme ve hedef listesi | Kimlik %100, hedef hatası 0 | ☑ |
| 6 | Uçtan uca senaryo | 100 ardışık denemede takılma yok | ☑ (100 tur / 300 iniş, 0 takılma) |
| 7 | Regresyon test seti | Her değişiklikte otomatik koşuyor | ☑ (GitHub Actions; 237 test) |
| 8 | Donanım-döngüde test | Firmware uç senaryolarda güvenli davranıyor | ☐ |

### Simülasyonun sınırı

Boşluk, esneme, sürtünme ve ısıl kayma **modellenmez** — yani basılmış kolumuzun tam olarak zayıf olduğu her şey.

**Hassasiyet iddiaları simülasyondan değil, ölçüm düzeneğinden üretilir.**

Gerçek koldan ölçülen parametreler (kalibre uzuv uzunlukları, gerçek hızlanma limitleri, sürtünme) düzenli olarak modele geri yazılır. Bu döngü kurulmazsa simülasyon zamanla süslü bir animasyona dönüşür.

---

## 9. Ölçüm ve kalibrasyon

### Ölçüm düzeneği — ilk günden kurulur

Komparatör sabitlenir, tanımlı bir poza **aynı yönden 30 kez** gidilir, dağılım kaydedilir. Sonra farklı yönlerden gelinerek aynı test tekrarlanır; aradaki fark **boşluktur**.

Her mekanik değişiklikten sonra tekrarlanır. Sonuçlar aşağıdaki tabloya yazılır.

| Tarih | Değişiklik | Tekrarlanabilirlik | Boşluk | Not |
|---|---|---|---|---|
| | | | | |

Ayrıca **her seans başında 60 saniyelik kalibrasyon kontrol rutini** çalıştırılır: sabit işaretlere git, sapmayı ekrana yaz. Sapma büyümüşse mekanik oynamıştır — yazılımda hata aranmaz.

### Kalibrasyon — üç ayrı iş, sırayla

1. **Eklem sıfırlama** — enkoder ofsetlerinin belirlenmesi
2. **Kinematik parametre kimliklendirme** — basılmış parçanın *gerçek* uzuv uzunluklarının geri hesaplanması (CAD'deki değerler tutmaz; bu adım genelde atlanır ve hassasiyet orada kaybedilir)
3. **El-göz kalibrasyonu** — kamera ile robot koordinat sisteminin birleştirilmesi

Üçünü karıştırmayın. Karıştıran ekipler aylarını kaybediyor.

#### 3. iş yazıldı ve simülasyonda sınandı (2026-09-04)

Kamera tarafındaki iki kalibrasyon **kod olarak hazır ve doğruluğu
ispatlanmış** durumda. İspat gerçek kamerayı beklemedi: simülasyonda doğru
cevap biliniyor, kalibrasyonun bulduğu değer onunla karşılaştırıldı.

| Araç | Ne çözüyor | Ölçülen doğruluk (simülasyon) |
|---|---|---|
| `app/kalibrasyon_ic.py` | fx, fy, cx, cy, distorsiyon | fx %0.052 · fy %0.120 · cx 0.98 px · cy 0.60 px |
| `app/kalibrasyon_elgoz.py` | uç ↔ kamera dönüşümü | konum 0.547 mm · açı 0.914 mrad |

Çıktılar `config/calib/` altına yazılır ve **depoya girmez**: bunlar tasarım
değil, o kameranın/o montajın ölçülmüş hâlidir. Biri diğerinin deposuna
sızarsa sessizce yanlış ölçüm üretir.

**Gerçek kolda yordam:**

1. Basılı satranç tahtası masaya konur; kare kenarı kumpasla doğrulanır
   (yazıcılar %1-2 ölçek hatası yapar ve bu doğrudan mesafe hatasına döner)
2. `app/kalibrasyon_ic.py --yaz` — kol tahtayı 24 poz ve eğimden görür
3. `app/kalibrasyon_elgoz.py --yaz` — aynı tarama, uç ↔ kamera çözülür
4. Kamera söküp takılırsa, uç eleman değişirse ya da braket oynarsa 2-3
   tekrarlanır. Lens ya da çözünürlük değişirse 2 mutlaka tekrarlanır.

**Güven ölçütü gerçek kolda farklıdır.** Orada karşılaştırılacak bir doğru
yoktur; iki sayıya bakılır: iç parametrelerde yeniden izdüşüm artık hatası,
el-gözde verinin farklı yarılarından çıkan çözümlerin saçılması. Saçılma
büyükse çözüm veriye değil gürültüye oturmuştur ve sebebi genelde poz
çeşitliliğinin azlığıdır.

---

## 10. Fazlar ve ilerleme

**Bu projeyi bir kişi yürütüyor.** Paralel faz yoktur; her iş bir öncekinin bitmesini bekler. Takvim de ekip takvimi değildir: iki fazın süresi toplanır, örtüşmez.

Sıra bilinçli olarak **önce yazılım, en sonda mekanik**. Üç gerekçe:

1. **Bekleyen kimse yok.** "URDF kritik yolu açar, elektronik ve firmware onu bekliyor" bir ekip argümanıdır. Tek kişide URDF'i bekleyen bir iş yoktur, yalnız sıradaki iş vardır.
2. **Para ve zaman harcaması, yazılım kendini ispat edene kadar ertelenir.** §3'teki bütün sayılar hazır bir kol modeliyle, sıfır donanım masrafıyla ölçüldü. Yazılım simülasyonda tıkansaydı basılmış parçalar ve lehimlenmiş kart çöp olurdu.
3. **Mekanik değişince her ölçüm yeniden koşulur** (§9). Değişme ihtimali en yüksek katmanı en sona koymak, tekrarlanan ölçüm sayısını düşürür.

Bedeli açık ve peşinen kabul ediliyor: simülasyonun modellemediği her şey — boşluk, esneme, sürtünme, ısıl kayma (§8) — **tek seferde ve en sonda** karşımıza çıkacak. Bugünkü 0.093 mm'lik uçtan uca sapmanın gerçek kolda ne olacağını bu belge bilmiyor ve bilmediğini yazıyor.

### Yapılan iş

| # | Faz | Kanıt | Durum |
|---|---|---|---|
| 1 | Simülasyon iskeleti, sürücü arayüzü, FK/IK | §8 adım 1-3; FK/IK konum hatası ort. 0.17 mm | ☑ |
| 2 | Görüntü işleme, model oturtma, kimlik | §8 adım 5/5b; 600 delikte yanlış tespit 0 | ☑ |
| 3 | Yetenek katmanı ve uçtan uca senaryo | §8 adım 6; 100 tur / 300 iniş, 0 takılma | ☑ |
| 4 | Sürüm kontrolü, GitHub, CI | §8 adım 7; 237 test, CI yeşil | ☑ |
| 5 | Kalibrasyon araçları (iç parametre + el-göz) | §9; 0.443 mm · 0.637 mrad | ☑ |
| 6 | Öğretme modu | Öğretme doğruluğu 0.072 mm ort. (§3) | ☑ |
| 7 | Operatör ekranı | §2 madde 7; §14 (2026-09-04) | ☑ |

Bu yedi faz **2026-08-17 ile 2026-09-05 arasında**, yaklaşık üç haftada bitti. Bu bir ölçümdür ama **kalan fazlara taşınmaz**: hepsi klavyeden çıkan, aynı dakikada test edilebilen iştir. Kart lehimlemek, parça basmak ve mekanik ayar aynı hızda gitmez — kargo, baskı süresi ve yeniden yapım yazılımda yoktur.

### Kalan iş, sırayla

| # | Faz | Süre | Dayanağı | Durum |
|---|---|---|---|---|
| 8 | Şartname + kendi URDF'imiz | 1-2 hafta | Yazılım işi; ölçülen hıza yakın | ☐ |
| 9 | Flanş/TCP düzeltmesi, §3 ölçümlerinin yeniden koşulması | 1 hafta | Faz 8 ile birlikte — ikisi de yeniden ölçüm gerektiriyor | ☐ |
| 10 | Hücre yerleşimi ve çarpışma (§8 adım 4) | 1-2 hafta | Kaide yüksekliği kararı burada verilir (§14, 2026-08-23) | ☐ |
| 11 | **Operatör arayüzü / kontrol paneli** | 2-3 hafta | Yazılım işi; ölçülen hıza yakın. Kapsamı aşağıda | ☐ |
| 12 | Mekanik: hazır model seçimi, baskı, montaj | 4-6 hafta | **Tahmin** | ☐ |
| 13 | Elektronik: kart, kablolama, güç, acil stop zinciri | 6-8 hafta | **Tahmin.** Kart dönüşü + revizyon; en belirsiz kalem | ☐ |
| 14 | MCU firmware ve haberleşme protokolü | 5-6 hafta | **Tahmin.** Faz 13 kartı olmadan sınanamaz | ☐ |
| 15 | Gerçek sürücü (`driver/`) + donanım-döngüde test (§8 adım 8) | 3-4 hafta | Sürücü arayüzü hazır (§4); iş uyum ve hata yönetimi | ☐ |
| 16 | Gerçek kolda kalibrasyon ve tekrarlanabilirlik ölçümü (§9) | 2-3 hafta | Araçlar hazır (Faz 5); ölçülecek olan mekaniğin kendisi | ☐ |
| 17 | Demo, video, teslim paketi | 2-3 hafta | Ekran yazıldı (Faz 7), kalan çekim ve paketleme | ☐ |

**Toplam kalan: 27-38 hafta — yaklaşık 6-9 ay.** Örtüşme yok, hepsi seri.

Bu toplamın dürüst okunuşu şudur: **Faz 12-14 (mekanik + elektronik + firmware) 15-20 hafta ile toplamın yarısından fazlası ve hiçbirinin süresi ölçülmedi.** O üç sayı eski ekip tablosundan devralındı; o tablo da ölçüme değil tahmine dayanıyordu. Tek kişide iki karşıt etki var — öğrenme yükü süreyi uzatır, koordinasyon yokluğu kısaltır — ve net etkisi ölçülmedi. İlk gerçek sayı çıktığında bu tablo güncellenir.

İkinci varsayım: bu toplam **tam zamanlı çalışma** varsayıyor. Haftada kaç saat ayrıldığı bu belgede yazmıyor; §12'deki saat kaydı tutuldukça gerçek çarpan oradan çıkacak.

Kısılmayacak iki kalem değişmedi: **entegrasyon** (Faz 15) ve **kalibrasyon** (Faz 16). Ekipte risk "herkes kendi parçasını bitirdi sanır, birleştirince iki hafta gider" biçimindeydi. Tek kişide biçim değişiyor, risk değişmiyor: simülasyonda çalışan yazılımın gerçek donanımla ilk buluşması aynı iki haftayı yer.

### Faz 11 neden ayrı bir faz

**Bugün bir ekran var, arayüz yok.** `app/ekran.py` yalnız okunur: tek girdi
yolu çıkış tuşu, geri kalan her şey çevrim başlamadan verilen komut satırı
bayrağı. Bu, demo cilası eksikliği değil; belgenin dört ayrı yerde söz verip
karşılığını yazmadığı iş:

| Belge ne diyor | Bugün kodda |
|---|---|
| §4 katman şeması — en üstte "Operatör arayüzü" | Yalnız okunur pencere; durum satırı bile yok |
| §4 durum makinesi, altı durum | `driver/base.py`'de **var**; operatör ne görüyor ne değiştirebiliyor |
| §4 hata sınıfı "Müdahale gerektiren → operatöre sor" | Soracak yer yok; o sınıf fiilen "atla ve devam et" |
| §9 "her seans başında 60 saniyelik kalibrasyon kontrol rutini" | Yazılmadı |

Buna §14'ün (2026-08-23) kendi şartı ekleniyor: "tarif yazacak kişinin
programcı olmaması gerekiyor." Bugün bir seans altı ayrı Python betiği
koşmayı gerektiriyor.

**Kapsam** — teknoloji tartışması değil, bu dört boşluğun kapanması: durdur ve
devam et · durum makinesini göster · müdahale sınıfı hatada operatöre sor ·
seans başı kalibrasyon kontrolü · tek giriş noktası. Sunum katmanı `cv2`
kalır (§14, 2026-09-04); ekran **verisi** zaten `yetenek/ozet.py`'de sunumdan
ayrı durduğu için FastAPI günü gelirse yalnız yeni bir sunum yazılır.

**Yeri neden burada.** Arayüz §4'ün donanım bağımsızlık çizgisinin üstündedir;
Faz 8'deki URDF değişikliği onu bozmaz, yani sıralama ona bir bedel
ödetmiyor. Faz 8-10'dan sonra gelmesinin sebebi, bugün panelde gösterilecek
her sayının yapmayacağımız bir KUKA iiwa'ya ait olması. Faz 15'ten (gerçek
sürücü) **önce** bitmesi ise pazarlık konusu değil: yazılımsal `dur()`
sürücüde var ama operatörün basacağı bir tuş yok, ve gerçek kol takıldığı gün
durdurulamayan bir çevrim penceresi güvenlik sorunudur. Donanımsal acil
stop'un yerine geçmez (§5, §13), onun yanında durur.

### Eski numaralandırma

Faz 0-8'lik eski sıralama (Faz 2 elektronik, Faz 5 görüntü işleme, Faz 8 arayüz) kaldırıldı. Paralel çalışan beş kişiye göre dizilmişti ve fiilen yapılan iş sırası ona uymadı: görüntü işleme bitti, elektroniğe hiç başlanmadı. Belgenin başka yerlerindeki ileriye dönük "Faz N" atıfları yeni tabloya göre güncellendi. §14 karar defterindeki atıflar **kayıt oldukları için** dokunulmadan bırakıldı; oradaki numaralar eski şemayı gösterir.

### Faz 0'ın yedi belgesi

| # | Belge | Nerede | Durum |
|---|---|---|---|
| 1 | Şartname (erişim, yük, hassasiyet, çevrim) | — | ☐ Faz 8 |
| 2 | URDF (eklem eksenleri, uzuvlar, limitler) | `urdf/` boş; bugünkü sayılar kuka_iiwa'dan | ☐ Faz 8 |
| 3 | Sürücü arayüzü | §4 "Arayüzler" + `driver/` | ☑ |
| 4 | Haberleşme protokolü | — | ☐ Faz 14 |
| 5 | Koordinat sistemleri ve birimler | §4 "Koordinat çerçeveleri" | ☑ |
| 6 | Ayar dosyası formatı | §4 "Yapılandırma" + `config/` | ☑ |
| 7 | Log formatı | `common/log.py` başlığında tanımlı, belgede yok | ◐ |

**Faz 0 planlandığı gibi olmadı ve olmaması doğruydu.** "Kod yazmadan önce yedi belgeyi çıkar" kuralı, beş kişinin birbirinin arayüzünü beklediği bir ekipte anlamlıdır: orada belge, insanlar arası sözleşmedir. Tek kişide sözleşmenin karşı tarafı yok; arayüzler yazılırken belgelendi (§4) ve testle sabitlendi. Kalan üç belge (1, 2, 4) **donanım kararı gerektirdiği için** açık — belge disiplini gevşediği için değil.

### Sıradaki iş

- [x] Şartnamedeki üç sayı belirlendi: plaka 240×160, delik çapı ve kabul edilebilir sapma (bütçe 3.0 mm, §3)
- [ ] Şartname yazılır: erişim, yük, hassasiyet, çevrim süresi — bugünkü ölçümler **hedef değil, başlangıç noktası** olarak girer
- [ ] `urdf/` doldurulur, hazır açık kaynak model seçilir (§5, Faz 8)
- [ ] Flanş/TCP düzeltmesi (`sim/pybullet_driver.py`, `_cozum_hatasi`; yapısal tavan 2.2 mm)
- [ ] Yeni URDF ile bütün §3 ölçümleri yeniden koşulur, tablolar güncellenir
- [ ] PR #1 birleştirilir ya da kapatılır

---

## 11. Roller ve tek kişi gerçekliği

Rol tablosu kaldırıldı — dağıtılacak kimse yok. Yerine aynı altı alanın **ne kadarının bittiği** duruyor, çünkü tek kişide rol listesi bir görev dağılımı değil, bir öğrenme sırasıdır.

| Alan | Bu projedeki karşılığı | Durum |
|---|---|---|
| Kinematik | FK/IK, kalibrasyon, ölçüm araçları | Yazıldı ve ölçüldü (Faz 1, 5) |
| Görüntü işleme | Tespit, model oturtma, el-göz kalibrasyonu | Yazıldı ve ölçüldü (Faz 2, 5) |
| Entegrasyon | Arayüz uyumu, testler, CI | Sürüyor — 237 test (Faz 4) |
| Uygulama / operatör arayüzü | Kontrol paneli, durum, müdahale, seans rutini | Yarım — ekran var, arayüz yok (Faz 11) |
| Mekanik | Hazır model, baskı, montaj, URDF | Başlanmadı (Faz 8, 12) |
| Elektronik | Kart, kablolama, güç, güvenlik zinciri | Başlanmadı (Faz 13) |
| Gömülü | MCU firmware, hareket kontrolü, protokol | Başlanmadı (Faz 14) |

Sıra tesadüf değil, §10'daki sıranın kendisi: bitenler donanım bağımsızlık çizgisinin üstünde ve altında yazılım tarafı, başlanmamışlar donanım tarafı. Arasında duran tek satır operatör arayüzü — §4'ün şemasında var, kodda yarım.

**Öğrenme yükü dağıtılamaz.** Eski metin "her kişi bir aracı derinlemesine öğrenir ve ekibe aktarır" diyordu. Tek kişide karşılığı: aynı anda tek alan öğrenilir, öğrenilen şey **belgeye ve teste** aktarılır. Karar defteri (§14) ve regresyon testleri, ekipteki bilgi aktarımının yerine geçen şeydir — üç ay sonra kendi kararını hatırlamayan kişi, ekipteki yeni üyeden farksızdır.

### Tek kişide kaybolan üç şey ve yerine konan

| Ekipte olan | Tek kişide kaybolan | Yerine konan |
|---|---|---|
| PR'a ikinci bir çift göz bakar | Hatayı yakalayan bağımsız akıl | CI + regresyon testleri; temiz klonda koşma şartı (§14, 2026-09-04) |
| "Bende çalışıyor"u üçüncü bir makine çürütür | Ortam körlüğü | CI Ubuntu'da koşar. Yerelde geçmek kanıt sayılmaz — kamera donması tam olarak böyle yakalandı |
| Haftalık toplantı ilerlemeyi dışarıdan sorar | Kendini denetleyememe | Her fazın sonunda §3 ölçümleri yeniden koşulur; sayı düştüyse tartışma biter |

**Bu telafiler eşdeğer değil.** CI bir hatayı yakalar, bir yorum yanlışını yakalamaz. Bugüne kadar §3'teki iki sayı yanlış yorumlandı ve ancak kontrol koşusu yapılınca çürüdü. Ekipte bunu birinin sorması daha muhtemeldi. Karşı önlem kurala çevrildi: **karşılaştırma yaparken kontrol koşusu koş** (§12).

**Bus factor 1.** Bu proje tek kişi durursa durur; bunun sigortası yok, yalnız hasar azaltması var: `main` her zaman çalışır, her karar defterde gerekçesiyle durur, her sayı yeniden üretilebilir. Altı ay sonra projeye dönen kişi de, projeyi devralan biri de aynı yerden başlar.

---

## 12. Çalışma kuralları

### Kod

- Tek depo, `main` dalı her zaman çalışır durumda
- Her iş kendi dalında, PR ile birleşir. Gözden geçirecek ikinci kişi yok; yerine **CI yeşil olmadan birleştirilmez** (§11)
- `print` kullanılmaz — yapılandırılmış log yazılır (zaman damgası, çevrim no, olay tipi, veri)
- Kodda sabit sayı yok, hepsi ayar dosyasında
- Yeni bir arayüz uygulaması eklerken mevcut arayüz **değiştirilmez**

### Haftalık gözden geçirme

Toplantının tek kişideki karşılığı. Haftada bir, 30 dakika, sabit gün — ve **yazılı**, çünkü kendi kendine konuşulan şey kayda geçmez:

- Geçen hafta ne bitti, bu hafta ne var, nerede takılındı
- §10 durum sütunu güncellenir
- Takılan iş üç günden fazla sürüyorsa yaklaşım değiştirilir: aynı yolda dördüncü gün, ekipte kimsenin sormadığı soru demektir

### Kayıt

- Her fazın sonunda **video** çekilir (telefon yeter)
- Her ölçüm tabloya yazılır
- **Her fazda kaç saat harcandığı kaydedilir** — ikinci teklifin fiyatlandırma temeli bu olacak; ayrıca §10'daki tam zamanlı varsayımının gerçek çarpanı buradan çıkar
- **Karşılaştırma yaparken kontrol koşusu koşulur.** Tek koşudan çıkan fark, sayıyla desteklenmiş görünse de gürültü olabilir — §3'te iki kez oldu

### Tanım: bir iş ne zaman "bitti" sayılır

1. Kabul testi geçti
2. Ayar dosyaları güncellendi
3. Belgesi yazıldı
4. Depoya girdi ve `main`'de çalışıyor
5. Temiz bir klonda ve CI'da koştu — "bende çalışıyor" bitti sayılmaz

---

## 13. Riskler

| Risk | Önlem | Ne zaman canlı |
|---|---|---|
| Yerçekimi sarkması | J2 dengeleyici, motorlar tabanda | Faz 12 |
| Isıl deformasyon | PETG/ABS, metal temaslı motor braketi, akım sınırı | Faz 12 |
| Boşluk birikmesi | Kayış redüksiyon, çıkış enkoderi ile ölçüm | Faz 12, 16 |
| Kablo yorulması | Zincir/spiral, servis döngüsü, konnektör | Faz 13 |
| Kapsam kayması | Şartname dışına çıkılmaz | Sürekli |
| Entegrasyon süresi | Takvimde ayrı faz olarak korunur, kısılmaz | Faz 15 |
| Simülasyon-gerçek boşluğu | Parametreler gerçek ölçümden modele geri yazılır. Seri sırada bu boşluk tek seferde ve en sonda açılır (§10) | Faz 15-16 |
| Tek kişi durursa proje durur (bus factor 1) | Sigortası yok, hasar azaltması var: `main` her zaman çalışır, kararlar defterde gerekçeli, ölçümler yeniden üretilebilir (§11) | Sürekli |
| Donanım fazlarının süresi ölçülmedi | Tahmin olarak işaretlendi; ilk gerçek sayıda §10 tablosu güncellenir | Faz 12-14 |
| Operatör müdahale edemiyor | Faz 11 kontrol paneli; gerçek sürücüden (Faz 15) önce bitmesi şart | Faz 11 |

### Güvenlik — pazarlık konusu değil

- **Donanımsal acil stop** zorunlu, yazılımdan bağımsız
- Test sırasında çalışma alanında kimse bulunmaz
- Motor akım sınırı ayarlanır
- İnsan koruması için ucuz/sertifikasız çözüm aranmaz

Bir kaza olduğunda sertifikasız çözüm şirketi bitirir.

---

## 14. Karar defteri

Verilen kararlar ve gerekçeleri. Bir karar değişirse eskisi silinmez, üstü çizilir ve altına yenisi yazılır — üç ay sonra "biz bunu neden böyle yapmıştık" sorusunun cevabı burada durur.

| Tarih | Karar | Gerekçe | Alternatif neden seçilmedi |
|---|---|---|---|
| | 5 eksen, 6 değil | Uygulama için yeterli, kalibrasyon yükü düşük | 6. eksen sonra eklenebilir |
| | Kayış redüksiyon | Düşük boşluk, ucuz, motoru tabana taşıyor | Basılmış redüktör plastikte aşınır |
| | Python (üst katman) | Hızlı iterasyon; süre kolun hareketinde geçiyor | C++ kazancı ölçülemeyecek kadar küçük |
| | PyBullet, ROS 2 değil | Sıfırdan başlayan ekip için hızlı başlangıç | ROS 2 Faz 3'te değerlendirilir |
| | Docker yok | Simülatör GUI açıyor, kurulum yükü ağır | CI ve teslimde kullanılacak |
| | Vida sıkılmıyor | Sattığımız yetenek konum bulma; demo sonsuz tekrarlanabilir | Sıkma sonraki fazda |
| 2026-08-17 | Python 3.9 (geliştirme ortamı) | pybullet 3.2.7 macOS'ta hazır wheel bulamayıp kaynaktan derleniyor; 3.14 C-API'siyle derlenmiyor. Derleme `CFLAGS="-Dfdopen=fdopen"` ister | 3.14 denendi, derleme başarısız. Robot bilgisayarı Ubuntu 24.04 olunca sürüm yeniden değerlendirilecek |
| 2026-08-17 | `common/` paketi | Ayar okuma, log ve sürücü fabrikası hem sim'in hem app'in altında; app/ içine konsa katman yönü tersine dönerdi | Her modülün kendi YAML'ını okuması tekrar ve dağınık log kurulumu demekti |
| 2026-08-17 | Kamera dış parametreleri arayüzde | Dedektör dünya koordinatı döndürecekse kamera pozunu bilmek zorunda; ikinci uygulama yazılmadan arayüze konur (§12) | Sonradan eklemek mevcut arayüzü değiştirmek olurdu |
| 2026-09-04 | Depo git altına alındı | 169 test, beş kişilik ekip ve 8-9 aylık takvim sürüm kontrolsüz yürüyordu; §8 adım 7'nin (CI) önkoşulu | Uzak depoya push ayrı karar olarak bırakıldı |
| 2026-09-04 | FK/IK arayüze açıldı (`ileri_kinematik`, `ters_kinematik`, `eklem_limitleri_rad`) | §8 adım 2 bir kabul testidir ve gerçek kolda da koşmalıdır. Ölçüm aracı sim'in özel metotlarına uzansaydı test donanıma taşınmazdı (§4 mimari ölçütü) | Aracın `_ters_kinematik`'i doğrudan çağırması hızlıydı ama tek kullanımlık olurdu; sim tarafında yeni matematik yazılmadı, var olan açıldı |
| 2026-09-04 | Saf IK sorgusu sürücü durumunu bozmaz ve HATA logu basmaz | `_ters_kinematik` çözümsüzlükte durumu HATA yapıyordu; 1000 turluk tarama ilk çözümsüz pozdan sonra bozuk sürücüyle devam ederdi ve yüzlerce sahte hata satırı gerçek arızaları gürültüde boğardı. Sorgunun tanısı istisnanın içinde | Hareket denemesinde davranış aynen korundu (`hareket_denemesi=True`); sorguda kol yerinden oynamadığı için "arıza" demek yanlıştı |
| 2026-09-04 | Depo GitHub'da **özel** açıldı | §1 projeden çıkacak şeyi "müşteriye, hibeye, yatırımcıya gösterilecek şey" diye tanımlıyor; PROJE.md fiilen strateji belgesi (satış tezi, takvim, riskler). Ticari niyet varken tezi baştan yayınlamak gereksiz | Genel açmak portfolyo değeri verirdi ama açılmışı geri almak mümkün değil — kopyalanır, önbelleğe girer. Sonra açmak her zaman serbest |
| 2026-09-04 | Commit e-postası push'tan ÖNCE noreply'a çevrildi | Altı commit'te gerçek adres vardı ve geçmişe kalıcı giriyordu. Push'tan sonra düzeltmek bütün commit hash'lerini değiştirir; ekip klonladıysa herkesin geçmişi ayrışır. Kimse klonlamadan yapmak bedava | `filter-branch` kullanımdan kaldırılmış sayılıyor ama 6 commit için git ile geliyor ve tarihleri koruyor; `--reset-author` tarihleri de ezerdi |
| 2026-09-04 | Lisans dosyası konulmadı | Lisanssız kod varsayılan olarak "bütün hakları saklı"dır ve §1'deki ticari niyetle tutarlıdır | MIT/Apache sonradan eklenebilir; verilmiş lisansı geri almak mümkün değil |
| 2026-09-04 | Distorsiyon düzeltmesi şimdi eklendi | `IcParametreler` katsayıları taşıyordu ama projeksiyon saf pinhole'du; simülasyonda katsayı sıfır olduğu için hata görünmüyordu. Gerçek mercekte en iyi ihtimalle bütçenin tamamını yer (§3) | Donanım gelince eklemek, o gün "kalibrasyon mu yanlış, mercek mi kötü, kod mu eksik" sorusunu aynı anda sormak olurdu |
| 2026-09-04 | Kalibrasyon dosyaları `config/calib/` altında ve depoya girmez | Tarif dosyaları tasarımdır ve her makinede aynıdır; kalibrasyon o kameranın, o merceğin, o montajın ölçümüdür. Karışırsa biri diğerinin deposuna sızar | `config/` içine koymak basitti ama iki farklı şeyi aynı yere yazmak demekti |
| 2026-09-04 | El-göz çözücüsü (Tsai-Lenz) elle yazıldı | OpenCV 5.0'ın Python bağlarında `cv2.calibrateHandEye` yok (sabitler duruyor, fonksiyon kaldırılmış); scipy bağımlılık değil. Sentetik veride makine hassasiyetinde doğrulandı | Sabitlenmiş opencv sürümünü düşürmek bütün projeyi etkileyen bir karardı ve §6'daki sürüm sabitleme ilkesine aykırıydı |
| 2026-09-04 | Testler kalibrasyon dosyasının VARLIĞINA bağlı olmamalı | `config/calib/` gitignore'da; dosya varken el-göz hatası 0.778 mm, yokken 0.547 mm çıkıyor. Test iç parametreyi açıkça veriyor | Üretim yolunu test etmek cazipti ama temiz bir klonda başka sonuç veren test, test değildir |
| 2026-09-04 | Kabul eşikleri ölçümden SONRA yazıldı | Eşiği önce koymak, sonra ölçüme uydurmak demektir. Eşiklerin işi "çözücü iyi mi" demek değil, bozulmayı yakalamaktır | Yapısal tavan (2.2 mm) eşik olarak kullanılabilirdi ama 1.28 mm'den 2.0 mm'ye bozulmayı yakalamazdı |
| 2026-09-05 | §10 takvimi ve §11 rolleri tek kişiye göre yeniden yazıldı | Belge beş kişilik ekip ve paralel fazlar varsayıyordu; ikisi de gerçek değil. Yanlış takvim yalnız yanlış tarih vermez, **yanlış sıra** dayatır: eski tablo elektroniği (Faz 2) görüntü işlemeden (Faz 5) önce koyuyordu çünkü ekipte o iki iş paralel yürüyecekti. Tek kişide sıra seridir ve fiilen yapılan iş de eski numaralandırmaya uymadı — görüntü işleme bitti, elektroniğe başlanmadı | Belgeyi olduğu gibi bırakıp "nasılsa herkes tek kişi olduğunu biliyor" demek en ucuz seçenekti; ama §10 takvim ve iş sırası için tek referans ve altı ay sonra ona bakılacak. Faz 0-8 numaralandırmasını korumak da denenebilirdi, ekip sıralamasını kalıcılaştırırdı |
| 2026-09-05 | Operatör arayüzü ayrı ve numaralı faz oldu (Faz 11), Faz 15'ten önce | Aynı gün yazılan §10'da arayüz hiç yoktu: Faz 7 "operatör ekranı ☑" diyordu, §6 "gerekirse" diyordu, kalanı Faz 17'ye (demo) gömülmüştü. Oysa `app/ekran.py` yalnız okunur — tek girdi yolu çıkış tuşu. Eksik olan cila değil, belgenin dört yerde söz verip yazmadığı iş: §4 arayüz katmanı, §4 durum makinesinin operatöre görünmesi, §4 "müdahale gerektiren → operatöre sor" sınıfı, §9 seans başı kalibrasyon kontrolü. Gerçek sürücüden (Faz 15) önce bitmesi güvenlik şartı: yazılımsal `dur()` sürücüde var, operatörün basacağı tuş yok | Hemen sıradaki iş yapılabilirdi (Faz 8'in önüne). Ölçüldü ve reddedildi: bugünkü tarama pozları tabandan 0.831-0.929 m erişim istiyor, yapmaya karar verdiğimiz küçük makine 0.34 m — 2.7 kat. Panelde gösterilecek her sayı yapmayacağımız bir KUKA iiwa'nın sayısı olurdu. Arayüz §4'ün donanım bağımsızlık çizgisinin üstünde olduğu için beklemenin ona bedeli yok |
| 2026-08-17 | Piksel→dünya için ışın-düzlem kesişimi | Gerçek ucuz USB kamerada derinlik yok; sim'de çalışan yöntem gerçekte de çalışmalı | Derinlik tamponu simülasyona özgü, gerçeğe taşınmaz |
| 2026-08-22 | Asal nokta ayardan, ideal merkezden değil | Render modele göre dikeyde tam bir piksel kayık ölçüldü (du=0.00, dv=-0.99; OpenGL satır düzeninin çevrilmesinde birden-kayma). Düzeltme kamerada uygulanınca tespit sapması 0.78 mm'den 0.082 mm'ye düştü | Kaymayı dedektörde telafi etmek sebebi gizler ve her yeni dedektörde tekrarlanırdı |
| 2026-08-22 | ~~Delik konumları plaka konturundan türetilmez~~ ~~Plaka 6 mm kalın; eğik bakışta yan duvarı siluete girip konturu ~3 mm dışarı itiyor (ölçüldü)~~ | **Gerekçe çürüdü:** o 3 mm z farkıydı, kontur yanlılığı 0.008 mm (§3). Konturdan türetilen delik konumu ölçüldü: 0.009 mm — doğrudan tespitten iyi | — |
| 2026-08-22 | Delik konumları **modele oturtularak** türetilir; kontur yalnız arama maskesi kalır | Kontur konum verir ama **kimlik vermez**: 240x160 dikdörtgen 180° simetriktir, "bu delik pim mi vida mı" sorusunu cevaplayamaz. Oturtma hem kimlik verir hem √n kazancı (0.078 → 0.039 mm), hem eksik deliği hem yanlış parçayı bedava yakalar | Konturu ölçüme katmak sim'de işe yarardı ama gerçek kenar tespiti (pah, yansıma, gölge, kısmi kapanma) sim'de modellenmiyor — §8'in uyardığı tuzak. Kimlik sorunu ise hiç çözülmüyordu |
| 2026-08-22 | Kimlik modelden gelir; dedektör kimlik bilmez | Pim deliği ile vida deliği optik olarak AYNIDIR; ayrım ürün bilgisidir. Görüntü koduna ürün bilgisi gömmek §4'ün yasakladığı kalıp — ikinci müşteride dedektör forklanır | Dedektöre delik tipi öğretmek her yeni parçada dedektörü yeniden ayarlamak demekti |
| 2026-08-22 | Hipotez skoru artık RMS değil, **inlier oylaması** | RMS bütün noktaları eşit dinler: tek bir sahte leke (yansıma, çapak) çözümü kendine çeker ve açıyı bozar. Oy sayısına aykırı değer katkı veremez. Testle sabitlendi (`test_sahte_leke_cozumu_bozmaz`) | İlk tasarım RMS'ti; sahte leke senaryosunda çöktüğü görülüp değiştirildi |
| 2026-08-22 | `cv2.estimateAffinePartial2D` üretimde kullanılmaz | (a) Eşleşmeyi çözmüyor — sırası eşleşmiş çift ister, bizim ana problemimiz zaten "hangi leke hangi delik". (b) 4 DOF: ölçeği serbest bırakır, 144 mm yarı köşegende %1 ölçek sapması 1.44 mm hata gizler; oysa ölçek sapması bizde *hata sinyalidir*. (c) 7 noktada 21 hipotezin tamamı sayılabiliyorken rastgele örneklemenin üstünlüğü yok. (d) Belirlenimci değil | Testte doğrulayıcı olarak DURUYOR: kendi kapalı formumuz cv2 ile aynı sonucu veriyor mu diye sınanıyor (`test_cozum_opencv_ile_ayni`) |
| 2026-08-22 | Simetri belirsizliği **yönelim önceliyle** kırılır, parçaya delik/pah açtırılmaz | Bu plakanın hem ızgarası hem konturu 180° dönme altında örtüşüyor; parça fiziksel olarak simetrikse kamera da simetrik görür, görüntüden çözümü YOK. Ama bantta besleme yönü bellidir (±0.5 rad) ve ikiz çözüm o aralığın dışında kalıp elenir | Poka-yoke deliği düşünüldü: gerçek hatta mühendis mukavemeti/kalıp maliyetini etkileyen bir delik istemez. Kontur köşeleriyle kırmak da denenmedi çünkü dikdörtgen kontur da simetrik — sıfır bilgi katardı |
| 2026-08-23 | Uç ofseti 0.02 → **0.06 m** | Kol delik ağzına İNEMİYORDU: doğrusal iniş z=0.326'da takılıp zaman aşımına düşüyordu. Sebep çarpışma değil (temas noktası 0), kolun çalışma alanı sınırı — robot tabanı zeminde, masa 30 cm yüksek, flanş ~0.346'nın altına inemiyor. Ölçüldü: 0.02 düşüyor, 0.06/0.10/0.15 çalışıyor. Fiziksel karşılığı var: gerçek uçta tornavida/pim olacak | 0.10 ve 0.15 daha rahat inişe izin veriyor ama çalışma alanını daraltıyor: 0.10'da demo pozu `delik_ustu` erişilemez oldu ve iki sürücü testi düştü. **Asıl çözüm başka:** kısıtı hücre yerleşimi yaratıyor (§8 adım 4 hâlâ açık); gerçek hücrede robot kaide üstüne monte edilir |
| 2026-08-23 | Kamera ucun 6 cm gerisine alındı, tarama pozları aynı miktarda alçaltıldı | Uç ofseti büyüyünce aynı görüş için kolun 6 cm daha uzanması gerekti ve `tarama_yan` erişilemez oldu (IK sapması 0.0012 m > 0.0010 sınırı). Kamera dünyada tam olarak eski yerinde kaldığı için görüş geometrisi, ölçek ve kenar payı değişmedi — tespit ölçümleri karşılaştırılabilir | Tarama pozlarını yalnızca alçaltmak görüş alanını değiştirir ve delikler kareden çıkabilirdi (cell.yaml'daki kenar payı notu). IK kabul mesafesini gevşetmek ölçüm kalitesini düşürürdü |
| 2026-08-23 | Yetenek katmanı ayrı paket (`yetenek/`) | §4'ün katman şemasında vardı, §7 depo yapısında yoktu. Uygulama kodu artık sürücüyü hiç görmez: "poza git, bekle, durumu yokla, hata varsa toparla" döngüsü buraya kapandı | app/ içine konsaydı katman yönü tersine dönerdi — yetenekler kinematiğin üstünde, uygulamanın altındadır |
| 2026-08-23 | Yetenekler istisna fırlatmaz, **sonuç nesnesi döner** | Bir deliğin başarısız olması sanayide olağandır, olağanüstü değil: kol atlar, sayar, devam eder. İstisna çağıranı try/except'e boğar ve "kaç delik neden atlandı" sorusunu cevapsız bırakır (§2 madde 7 bunu ekranda istiyor) | Hata davranışı yine de tarifte seçilebiliyor: `atla_devam_et` \| `durdur` |
| 2026-08-23 | Senaryo döngüsü **tarifte değil yetenekte** | Tarife döngü/koşul/değişken girdiği an YAML bir programlama diline dönüşür ve "senaryo kod değil, tariftir" (§4) iddiası çöker. Tarif "hedefleri dolaş" der; kaç hedef olduğu ve biri düşerse ne olacağı yeteneğin bilgisidir | Tarifte `for` benzeri bir yapı düşünüldü; ikinci müşteride tarif yazacak kişinin programcı olmaması gerekiyor |
| 2026-08-23 | İniş ve kalkış **doğrusal**, yaklaşma serbest | Serbest yolda uç plakanın üstünden ya da deliğin içinden geçebilir. Yaklaşma yüksekliğinde böyle bir risk yok, orada serbest yol daha hızlı | Hepsini doğrusal yapmak çevrim süresini gereksiz uzatırdı |
| 2026-08-23 | Uç yaw'ı **hesaplanır**, ayardan gelmez | Ters kinematik yerel çözücüdür; yaw kolun uzanma yönüyle hizalanmazsa bilek limite dayanır ve çözüm bulunamaz (ölçüldü, cell.yaml'daki not). demo.py her poz için elle yazıyordu; hedefler görüntüden geldiği için elle yazmak artık mümkün değil | Roll/pitch ayarda kaldı: yatay plaka varsayımı ayarda görünür dursun, eğik parçada delik ekseninden türetilecek |
| 2026-08-22 | Öncel yoksa eşleştirici **belirsizliği raporlar, tahmin etmez** | Yanlış kimlik sapma ölçüsünde GÖRÜNMEZ: kol komşu deliğe gider, tespit yine "yakın" çıkar. Sessiz yanlış, gürültülü duruştan pahalıdır | "En olası çözümü seç" denebilirdi; simetrik parçada iki çözüm tam eşit olduğu için bu yazı tura atmak olurdu |
| 2026-09-04 | Parça tarifi **`parca.*` / `simulasyon.*`** diye ikiye ayrıldı | Öğretme modu bir tarif ÜRETİR; operatörün kumpasla ölçemeyeceği bir alanı dolduramaz. Ayrımın sınavı: "gerçek hücrede bu sayıyı kim söyler?" Dedektör ayrımdan önce renk/kütle bölümüyle aynı ağaçtan okuyordu; şimdi yalnız dört fiziksel alan okuyor (boyut, çap, derinlik, çıkıntı) | Tek ağaçta bırakıp "sim alanlarını okumayın" demek yazılı olmayan bir kural olurdu; şimdi `tests/test_dedektor.py` kaynak ağacından denetliyor |
| 2026-09-04 | Çalışma yüzeyi yüksekliği parçadan **hücreye** taşındı | Aynı plaka başka yükseklikteki bir masaya konabilir — yüzey parçanın değil hücrenin bilgisidir. Sayı `cell.yaml`'daki masa kutusunun üst yüzeyiyle zaten aynıydı, yani iki yerde duruyordu | Kaçınılmaz ikilik (biri açık değer, biri masa geometrisinden türeyen) bir testle bağlandı: ayrışırlarsa hiçbir şey patlamaz, dedektör yanlış düzlemle keser ve bütün konumlar sessizce kayar |
| 2026-09-04 | Öğretilen delik adı **tipi taşımaz** (`delik_0`, `vida_0` değil) | Ad eşleştirme kimliğidir, tip ise sonradan beyan edilen ve değişebilen bir bilgi. Ad tipi taşısaydı operatör bir deliği pim diye işaretlediğinde adı da değişir, kimlik kırılırdı; üstelik tipin beyan edildiği bayrak (`--tip <ad>=<tip>`) o adı kullanıyor | Elle yazılmış tariflerdeki `vida_0_0` / `pim_0_0` kalıbı korunabilirdi ama orada tip baştan biliniyor; öğretmede bilinmiyor |
| 2026-09-04 | Ölçüm gerçek deliği **ada göre değil konuma göre** bulur | Ad eşlemesi, tarifin sahneyle aynı adları kullanmasını şart koşuyordu. Öğretilen tarifte adlar `delik_N`, sahnede `vida_0_0` — tutması BEKLENMEZ, öğretme sahnenin iç adlarını bilmez. Ad eşlemesiyle bu "hiçbir deliğe inilmedi" olarak görünüyordu: kol aslında üç deliğe de inmişti, ölçüm onları tanıyamadı | Öğretmeye sahnenin adlarını verdirmek ölçüm bilgisini karar yoluna sokardı — §4'ün yasakladığı kalıp |
| 2026-09-04 | Öğretme kümelemesinde eşik **sabit çapaya** göre uygulanır, kayan ortalamaya değil | Kayan ortalama kümenin kabul yarıçapını üyeler katıldıkça kaydırır: aynı üç ölçüm farklı sırayla gelince farklı kümelenir. Ölçüldü — 0.070/0.072/0.068 dizisinde tek delik üç kümeye bölünüyordu | Çapa gürültülü bir ilk ölçümdür ama saçılma 0.084 mm, eşik 3 mm: 37 kat marj. Önemli olan davranışın sıradan bağımsız olması. **Sınır yazılı:** saçılma eşiğin yarısını aşarsa hiçbir tek geçişli kümeleme sıradan bağımsız olamaz |
| 2026-09-04 | Operatör ekranı **OpenCV penceresi**, FastAPI değil | §6 Faz 8 için FastAPI + tarayıcı öngörüyordu. cv2 zaten kurulu ve app/demo.py pencere kalıbını taşıyor; FastAPI + uvicorn + HTML/JS + canlı görüntü akışı, tek kişilik projede hedefin kendisi değil çevresine harcanan zaman. Ekran VERİSİ sunumdan ayrı katmanda (`yetenek/ozet.py`) tutuldu, böylece FastAPI günü gelirse yalnız yeni bir sunum yazılır | Terminal tablosu en ucuzdu ama §2 madde 7 "ekranda gösterir" diyor ve canlı çevrimde ne olduğunu izlemeye elvermez |
| 2026-09-04 | Ekran **yalnız gerçek hücrede de elde edilebilen** sayıları gösterir | app/senaryo.py'nin ölçtüğü toplam sapma (uç ↔ deliğin GERÇEK merkezi) sim/sahne.py'den gelir; gerçek hücrede o sayı YOKTUR. Ekrandaki sapma komutlanan hedef ↔ varılan uç farkıdır (kol bileşeni) ve gerçek kolda eklem geri beslemesiyle de ölçülür | Toplam sapmayı göstermek simülasyonda dolu görünüp gerçek hücrede yarısı boş kalan bir ekran üretirdi. `tests/test_ekran.py` kaynak ağacından denetliyor: ozet ve cizim katmanları `sim` paketine bağımlı olamaz |
| 2026-09-04 | Çevrim `yetenek/cevrim.py`'ye çıkarıldı | Ölçüm aracı (senaryo) ile operatör ekranı AYNI çevrimi koşuyor. İkinci kez yazılsaydı biri değişip diğeri unutulduğunda ekran ile rapor sessizce ayrışırdı: operatör bir şey görür, ölçüm başka şey söyler | Ekranın senaryo.py'yi çağırması düşünüldü ama o ölçüm yapıyor ve gerçek delik konumlarına bakıyor — gerçek hücrede çalışmaz |
| 2026-09-04 | `TaramaSonucu` kareyi ve kamera pozunu taşır | Kare kararın GİRDİSİDİR: "sistem neye bakarak böyle dedi". Sapma büyüdüğünde bakılacak ilk yer orası. Poz kareyle aynı ana ait olmalı — kameraya sonradan sorulsaydı kol çoktan başka yerde olurdu ve bütün işaretler kayardı | Ekranın kareyi kendisi alması denenebilirdi ama tur bittiğinde kol başlangıç duruşuna dönmüş oluyor; o kare kararın alındığı görüntü değil |
| 2026-09-04 | Araç dosyası `app/ekran.py`, `app/operator.py` değil | Betik doğrudan çalıştırıldığında kendi klasörü `sys.path`'in başına geçiyor ve `app/operator.py` standart kütüphanenin `operator` modülünü gölgeliyor: yorumlayıcı daha `argparse` yüklenirken çöküyor (`re` → `enum` → `operator`). Ayar bölümünün adı `operator` olarak kaldı, orada çakışma yok | `python -m app.operator` ile çalışırdı ama araçlar depoda `python app/<ad>.py` biçiminde çağrılıyor ve README öyle yazıyor |
| 2026-09-05 | Kamera flanşın İÇİNDEN çıkarıldı: ofset `[0, 0, -0.06]` → `[0.10, 0, -0.06]` | Eski ofsette kamera tam flanş yüzündeydi, yani bilek gövdesinin içinde. Gerçek hücrede oraya kamera monte edilemez — metalin içinde durabilen tek şey yazılımda bir noktadır. CI'daki 20 dakikalık donma da buradan geliyordu: TinyRenderer, kamera bir uzuv mesh'inin içindeyken `getCameraImage`'da kilitleniyor. Yarıçap ölçüldü (kamera gövdesi 29x29x55 mm kutu olarak modellenip kola en yakın mesafesi tarandı): 40 mm'de -28.4 mm, 90 mm'de +16.2 mm, 100 mm'de +24.4 mm. Engel flanş değil BİLEK GÖVDESİ (link_6). Radyal yön de ölçüldü: ön kol (link_5) bilek büküldükçe braketin üstüne kapanıyor, alet çerçevesinde +x tek güvenli yön | Yakın düzlemi 0.05'ten 0.15 m'ye büyütmek denendi ve CI'da **donmayı çözmedi**; ayrıca çözseydi bile simülasyonu kandırmak olurdu, montaj hatası yerinde kalırdı |
| 2026-09-05 | Tarama pozları yeniden türetildi; kameranın DÜNYADAKİ konumu değiştirilmedi | Kamera üç eski noktasında bırakıldı, böylece ölçek (0.781/0.963/1.006 mm/px) ve görüş mesafesi aynı kaldı; tespit ölçümleri eskisiyle karşılaştırılabilir. Değişen tek şey alet yaw'ı ve bu zorunluydu: yaw 0'da TCP (0.46, 0, 0.606)'ya düşüyor ve bilek orada dik aşağı bakamıyor (yönelim sapması 0.081 rad, sınır 0.020). Sonuç eskisinden iyi: kenar payı 37-40 px'ten 45.6-59.0 px'e, yaw çeşitliliği 27 dereceden 75 dereceye çıktı | Kamerayı yükseltip pay kazanmak mümkündü (0.756 m'de 94.9 px ölçüldü) ama o ölçeği bozar ve bütün sapma ölçümlerinin dayanağını değiştirirdi |
| 2026-09-05 | Kolun kendi görüntüsüne girmesi kabul edildi, ölçülerek | Yanal ofsetle kol karenin en çok %2.5'ini kaplıyor (tarama_yan; merkez pozda %0.0). Eye-in-hand kurulumlarda olağandır ve "kol asla kareye girmesin" kısıtı gerçek hücrede de sağlanamaz. Kabul kararı ölçüme dayanıyor: 100 tur / 600 delikte **yanlış tespit 0, eşleşmeyen tespit 0, kimlik doğruluğu %100** — dedektör kolu bir kez bile parça sanmadı | Kolu kareden tümüyle çıkaran yaw'lar aranabilirdi ama bu, dedektörden robustluk beklemek yerine sahneyi dedektöre göre ayarlamak olurdu |
| 2026-09-05 | §3'teki iki ölçülmüş sayı **yanlış çıktı ve düzeltildi** | (1) "Öğretilmiş tarif görüntüye dört kat daha iyi oturuyor" (artık 0.024 vs 0.103) tek turdan alınmıştı; 20 tura çıkarılınca fark yok oldu (0.084 vs 0.081) ve eski montajla yapılan kontrol koşusu da aynı sonucu verdi (0.081 vs 0.082). (2) "Tekrarlanabilirlik σ = 0.0057 mm" tekrarlanabilirlik değil: `--sabit-parca` senaryosu belirlenimci, 2 tur ile 30 tur aynı sayıyı veriyor; o σ üç deliğin sapmaları arasındaki yayılım | Sayıları sessizce güncellemek mümkündü. Kayda geçirildi çünkü ikisi de aynı hatanın örneği: tek bir koşudan çıkarılan sonuç, sayıyla desteklenmiş görünse de gürültü olabilir |
| 2026-08-22 | Delik lekesi ağız düzlemine düşürülür | Gömülü delik varsayımıyla dip düzlemi denendi ve ölçüldü: agiz 0.78 / dip 1.07 mm. Sahnedeki delik yüzeyle hizalı, ortada kayacak derinlik yok | 'dip' seçeneği duruyor; gerçek kör delikte doğru seçim odur |

### Fikir defteri

Faza alınmayan ama kaybedilmemesi gereken fikirler:

- (buraya yazın)

---

## 15. Sözlük

| Terim | Anlamı |
|---|---|
| **URDF** | Robotun tarifi. Uzuvlar, eklemler, eksenler, limitler. XML dosyası. |
| **FK (ileri kinematik)** | Eklem açıları verildiğinde ucun nerede olduğunu hesaplama |
| **IK (ters kinematik)** | Uç şuraya gitsin denildiğinde eklem açılarını bulma |
| **El-göz kalibrasyonu** | Kamera koordinat sistemi ile robot koordinat sistemini birleştirme |
| **Tekrarlanabilirlik** | Aynı komutta aynı yere gitme tutarlılığı. Kamera bunu düzeltemez. |
| **Doğruluk** | Gidilmesi istenen yere gerçekte ne kadar yakın gidildiği. Kamera bunu düzeltir. |
| **Boşluk (backlash)** | Yön değiştirirken kaybedilen hareket. Plastik kolun ana düşmanı. |
| **HIL** | Donanım-döngüde test. Gerçek MCU, sanal motor ve enkoder. |
| **Fikstür** | Parçayı hep aynı yerde tutan özel aparat. Ortadan kaldırmaya çalıştığımız şey. |
| **OEE** | Makine verimlilik ölçüsü. Sanayide ortak dil. |

---

## 16. Projenin tek ölçütü

> **İkinci uygulamaya geçerken çekirdek koda kaç satır dokunuluyor?**

Hedef: **sıfır.**

Değişen yalnızca ayar dosyası, senaryo tarifi ve gerekiyorsa yeni bir dedektör eklentisidir.

Bu sayı sıfıra yaklaştıkça bir danışmanlık firmasından bir yazılım şirketine dönüşüyoruz.

---

*Sekiz ay içinde birçok gün "biz bunu neden yapıyorduk" diye soracaksınız. O gün okunacak metin Bölüm 1'dir.*
