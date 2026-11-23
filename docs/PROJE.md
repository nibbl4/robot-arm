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
8. Operatör yeni bir plaka tipini 10 dakika içinde tanıtabilir *(yarım: araç var — `app/ogretme.py` — ama 12 bayraklı komut satırı; ekrandan yapılması **Faz 17**)*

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
| 2026-09-05 | **Küçük makine** (kendi kolumuz + 0.50 ölçekli plaka), 100 tur / 600 delik | **0.047 mm** | 0.042 mm | **0.210 mm** | 0 | 0 |
| 2026-09-05 | Aynı koşu, **modele oturtulmuş** delik konumu | **0.020 mm** | — | **0.054 mm** | 0 | 0 |

Son iki satır **bir öngörünün sınanmasıdır**, yeni bir ölçüm değil. Küçük
makineye geçerken `config/cell.yaml` şunu yazıyordu: ölçek 0.78'den
0.54 mm/piksele iyileşiyor (1.4 kat) çünkü aynı delik örüntüsüne daha
yakından bakılıyor, *"tespit sapmasının benzer oranda düşmesi BEKLENİR ve
§3'te sınanacak — düşmezse değişen tek şey ölçek olmadığı için başka bir şey
kaymış demektir."* Ölçüldü: sapma 1.7 kat (ortalama), 1.8 kat (en kötü) düştü.
Öngörü tuttu, yani değişen gerçekten yalnız ölçekti.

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
| 2026-09-05 | **Toplam sapma — küçük makine** (100 tur / 300 iniş, 0 başarısız) | **0.375 mm** | 0.364 mm | **0.611 mm** |
| 2026-09-05 | → hedef bileşeni (görüntü) | 0.021 mm | — | 0.057 mm |
| 2026-09-05 | → kol bileşeni (kinematik + kontrol) | 0.359 mm | — | 0.598 mm |

**BİLEŞENLERİN AĞIRLIĞI TERSİNE DÖNDÜ.** 2026-08-23'te iki bileşen aynı
mertebedeydi; küçük makinede görüntü 1.6 kat iyileşirken (0.034 → 0.021 mm)
kol 4.9 kat kötüleşti (0.073 → 0.359 mm) ve sapmayı artık kol domine ediyor.
Sebep boyuttur: aynı kartezyen hareket, küçük kolda daha büyük eklem açısı
ister, yani servo takip hatası TCP'ye daha büyük büyütmeyle yansır. Bütçenin
(3.0 mm) kullanımı %5.4'ten **%20.4**'e çıktı — hâlâ rahat, ama iyileştirme
çabası artık görüntüye değil KOLA harcanmalı.

Bileşenlere ayırmak şart: sapma büyüdüğünde nereye bakılacağı ancak böyle
bilinir. Toplamın bileşenlerden küçük çıkması tuhaf değil — iki hata farklı
yönlerde ve kısmen birbirini götürüyor.

**Hata bütçesinin kullanımı:** 12 mm delik ve ~6 mm pim 3.0 mm radyal boşluk
bırakıyor. En kötü durumda bunun **%20.4'ü** kullanılıyor (küçük makine;
eski kolda %5.4 idi).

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

| Tarih | Çözücü | Tohumlama | Çözümsüz | Konum ort. | Konum en kötü | Duruş sıçraması |
|---|---|---|---|---|---|---|
| 2026-09-04 | PyBullet (sayısal, 7 eksen) | **uzak** | **%47.5** | 0.173 mm | **1.280 mm** | 3.01 rad |
| 2026-09-04 | PyBullet (sayısal, 7 eksen) | **yakın** | **%9.0** | 0.189 mm | 0.982 mm | 0.034 rad |
| 2026-09-05 | **Kapalı form (kendi kolumuz, 5 eksen)** | **uzak** | **%0.0** | 1e-5 mm | **7e-5 mm** | **0 rad** |
| 2026-09-05 | **Kapalı form (kendi kolumuz, 5 eksen)** | **yakın** | **%0.0** | 1e-5 mm | **7e-5 mm** | **0 rad** |

1000 tur, tohum 20260904. Son iki satır 4 ayrı tohumla tekrarlandı (8000
hedef) ve hepsinde aynı çıktı. Hedef duruşun kendisiyle tohumlama ölçülmez:
o, cevabı çözücüye söylemektir.

**2026-09-04'ün üç bulgusundan ikisi ÇÜRÜDÜ, biri düzeltildi:**

1. ~~Erişilebilir olduğu kesin olan pozların yarısı çözülemiyor.~~ **Çürüdü.**
   Bu bir kol kusuru değil, sayısal çözücünün kusuruymuş. Kapalı formda
   "çözücü pes etti" diye bir hâl yoktur: ya çözüm vardır ya hedef gerçekten
   erişilemezdir. 8000 hedefin 8000'i çözüldü.
2. ~~Tohum, sapmadan çok başarıyı belirliyor.~~ **Çürüdü.** Kapalı formda tohum
   çözümün varlığını hiç etkilemiyor. Duruş sıçraması da sıfır çıkıyor, yani
   soğuk tohum bile hedefi ÜRETEN duruşun kendisini buluyor. Sebebi ölçülmedi,
   türetildi: j3'ün limit aralığı `[0.5516, 2.7887]` tamamen pozitif olduğu
   için dirsek aşağı dalı hiçbir zaman limitlerin içine düşmüyor ve poz
   verilince duruş tek türlü kalıyor. **6. eksen eklenirse bu bulgu geçersiz
   olur** ve duruş seçimi açık bir karar hâline gelir.
3. **Uç ofseti sapmayı gizlice büyütüyor** — geçerliydi ve **düzeltildi**
   (2026-09-05, Faz 8). Sürücünün IK kabul kontrolü artık flanşa değil TCP'ye
   bakıyor (`sim/pybullet_driver.py`). Eski hâlinde flanş 0.83 mm / 7.50 mrad
   sapmışken ucun sapması 1.28 mm ölçülmüştü ve yapısal tavan
   `1 mm + 0.06 m × 0.020 rad = 2.2 mm` idi, yani bütçenin %73'ü.

**Bu sayılar çözücünün kendi tutarlılığıdır**, kolun doğruluğu değil. Kapalı
formda 7e-5 mm çıkması "kolumuz mikron hassasiyetinde" demek DEĞİLDİR; yalnız
"FK ile IK aynı geometriyi kullanıyor" demektir. Kolun gerçek doğruluğu
kontrolcüyle birlikte ölçülür (yukarıdaki uç sapması tablosu: 0.351 mm kol
bileşeni) ve gerçek donanımda kalibre edilmiş uzuv uzunluklarıyla Faz 7'de
yeniden ölçülür (§9).

#### Ölçülen: DOĞRUSAL YOLU İZLEME — küçük kolun yeni sınırı

Deliğe iniş ve kalkış düz çizgi olmak zorunda (§14, 2026-08-23). Kolun bu
çizgiyi ne kadar izleyebildiği ilk kez 2026-09-05'te ölçüldü ve **küçük kola
geçerken ortaya çıkan yeni bir sınır** olduğu görüldü.

0.094 m dik iniş, ara nokta adımı 2 mm, doğrudan sapma (yol ekseninden dik
uzaklık):

| Yol hızı | 0.020 | 0.030 | 0.040 | 0.050 | 0.060 | 0.070 | 0.0875 |
|---|---|---|---|---|---|---|---|
| Sapma (mm) | 1.55 | 1.55 | 1.59 | 1.58 | **3.14** | **7.81** | **15.93** |

Son sütun eski ayarın (`dogrusal_hiz_m_s: 0.25`, KUKA iiwa'dan devralınmış)
verdiği hızdır. **Diz 0.05-0.06 m/s arasındadır.**

Dizin sebebi **tork ya da kontrolcü kazancı değildir** ve bu ölçülerek elendi:
kuvvet payını %80'den %100'e çıkarmak sapmayı 15.94'ten 15.96 mm'ye taşıdı
(yani hiç); kazancı 1.0'dan 2.0/4.0'a çıkarmak sapmayı düşürmedi ve varışı
bozdu. Kalan açıklama **eklemler arası koordinasyon**: dik inişte j2 açılırken
j4 aynı oranda kapanmak zorunda, bağımsız PD kontrolcülerde j4 geride kalıyor
ve uç yarıçap yönünde içeri kayıyor. 0.0875 m/s'de ölçülen kayma 14.2 mm ve
tamamı radyal.

**Çalışma zarfının iç kenarı kötü şartlanmıştır.** Bütün delik zarfı
(x 0.117..0.247 m) tarandı; yol geri kalması:

| x (taban ekseninden) | 0.117 | 0.143 | 0.169 | 0.195 | 0.221 | 0.247 |
|---|---|---|---|---|---|---|
| Geri kalma (mm) | **11.4** | 2.5 | 2.0 | 2.0 | 2.7 | 4.0 |

Uç taban ekseninin üstüne yaklaştıkça bir mm'lik dikey iniş için gereken eklem
hareketi büyüyor. Bu bir arıza değil, kolun gerçeğidir — 20 turluk senaryo
koşusunda düşen tek dokunuş tam orada oldu (x = 0.114). Hız bu yüzden zarfın
**en kötü noktasına** göre seçildi (0.06 m/s), ortalamasına göre değil.

**Yan bulgu — varış ölçütü hızdan bağımsız olmalı.** `konum_tolerans_m` 3 mm
iken ölçülen varış sapması 0.3 mm'ydi, ama bu tolerans sayesinde değil kolun
tesadüfen hedefe dalıp orada sönümlenmesi sayesindeydi. Yavaşlatılınca kol
sürünerek yaklaşıyor, hız sükûnet eşiğinin altına **1.8 mm uzaktayken**
düşüyor ve "vardım" deniyor. Tolerans 1.5 mm'ye çekilince varış her yerde
0.23-0.62 mm'ye indi. Ölçüt gevşek bırakılırsa sonucu şans belirler.

#### Ölçülen: ÇARPIŞMA BOŞLUKLARI — görev yolu ve eklem zarfı (Faz 10)

Araç `app/carpisma_olcum.py`. Boşluklar üretim sahnesinde değil, aynı
ayarlardan kurulan ayrı bir DIRECT ikizde ölçülür; ikizin ayrışmadığı her
örnekte flanş pozu karşılaştırılarak sınanır (sınır 1e-9 m). Üretim sahnesi
kıpırdatılmaz — ölçüm aracı ölçtüğü şeyi değiştirmez.

**Görev yolu: 100 tur, 552.738 örnek (her sim adımı), 0 başarısız tur.**

| Çift | En dar boşluk |
|---|---|
| **alet ↔ parça** | **−3.124 mm** (temas — görevin kendisi, aşağıya bakınız) |
| alet ↔ masa | +2.876 mm |
| **link_1 ↔ parça** | **+22.124 mm** ← gerçek anlamda en dar |
| link_1 ↔ link_5 | +25.0 mm ← en dar kendi kendine çarpışma boşluğu |
| link_1 ↔ link_4 | +25.806 mm |
| link_1 ↔ link_3 | +26.714 mm |
| link_5 ↔ braket | +27.5 mm |
| braket ↔ parça | +30.802 mm |
| braket ↔ masa | +30.9 mm |

**Görev yolu çarpışmıyor.** Kamera braketinin +27.5 mm'lik boşluğu Faz 8'de
yalnız DÖRT DURUŞTA ölçülmüştü; artık bütün yörünge boyunca doğrulandı.

**Tek negatif sayı görevin kendisidir.** `inis_derinligi_m: 0.0`, yani
komutlanan yol plaka yüzeyinin altına hiç inmez; uç yüzeye dokunur (§2: vida
sıkılmıyor). Ölçülen −3.124 mm bu yüzden çarpışma değil **bastırma
derinliğidir** ve tamamı kolun komutunu aşmasıdır. Varış toleransının
(`konum_tolerans_m` 1.5 mm) iki katı.

**Bu sayı bugüne kadar görünmüyordu, iki ayrı sebeple:**

1. `tool0` linkinin çarpışma gövdesi yok ve tornavida ucunun `carpisma:`
   bölümü (config/tools/vidalama_ucu.yaml) hiç okunmamıştı. Uç, plakanın
   içinden serbestçe geçiyordu ve hiçbir temas hiçbir yerde görünmüyordu.
2. Birincil ölçüt yalnız YATAY: `yetenek/hareket.py` `_yatay_uzaklik_m`
   x-y ölçer. Gerekçe HEDEFİN z'sinin bilinen bir büyüklük olmasıydı; ama
   kolun VARDIĞI z'nin hatası ayrı bir şeydir ve temas kuvvetini belirleyen
   odur. Dikey bileşen (3.1 mm) yatay kol bileşeninin (0.488 mm en kötü)
   **6 katı.**

Ucu üretim sahnesinde fiziksel bir gövdeye kavuşturmak bilinçli olarak
YAPILMADI: o, bu bölümdeki bütün §3 sayılarını değiştirirdi ve temas zaten
istenen davranıştır. Bastırma derinliği bunun yerine ölçülür ve Faz 10'un
korumasında bir bütçe olarak tutulur.

#### Ölçülen: PLAKA YERLEŞİM ZARFI TASARIM KURALININ TAM SINIRINDA

100 turluk çarpışma ölçümünde en dar GERÇEK çift `link_1 <-> parça` çıktı
(+22.124 mm), yani plaka kaide sütununa yaklaşıyor. O sayı bir **tesadüftür**:
o turlarda çekilen rastgele yerleşimlerin en kötüsü. Zarfın garantisi ayrı
bir sorudur ve çekilişten bağımsız hesaplanır.

| Ölçü | Değer |
|---|---|
| Zarfın **garantili** en kötü boşluğu | **20.168 mm** |
| Tasarımın istediği pay (`govde_plaka_boslugu_m`) | 20.000 mm |
| **Pay** | **0.168 mm** (istenenin %0.8'i) |

En kötü yerleşim: x = 0.152 (zarfın tabana en yakın kenarı), yaw = +0.5 rad
(besleme yönü aralığının ucu), yani zarfın köşesi.

**Yerleşim kendi kuralını sağlıyor ama tam sınırında.** Kısıtı belirleyen
dört sayı ÜÇ AYRI DOSYADA duruyordu ve hiçbiri diğerini kontrol etmiyordu:
plaka gövde boyutu, zarfın x/y aralığı, besleme yönü yaw aralığı
(hepsi `config/parts/*.yaml`) ve kaide yarıçapı + istenen pay
(`config/kol_tasarimi.yaml`).

Herhangi biri kıpırdadığında plaka kaide sütununa girer ve **hiçbir şey
patlamaz**: simülasyonda plaka sütunun içinden geçer (çarpışma kontrolü
yok), gerçek hücrede operatör plakayı oraya fiziksel olarak koyamaz ve
sistem sebebini söyleyemez.

`tests/test_hucre_yerlesimi.py` dördünü birden bağlar. Testin kendisi de
sınandı — yedi ayrı mutasyonun yedisi de yakalanıyor: plaka 120×80 → 130×90,
zarf x_min 0.152 → 0.147, yaw ±0.5 → ±0.7 rad, kaide 60 → 62 mm, robot
tabanı z 0.30 → 0.31, masa 300 → 320 mm (yüzey güncellenmeden), masa
600×500 → 300×200 mm. Geçen bir test, koruduğunu iddia ettiği şeyi
koruduğunu kanıtlamaz; bu yüzden ayrıca ölçüldü.

**Aynı test yükseklik üçlüsünü de bağlıyor.** `calisma_yuzeyi_yuksekligi_m`,
masa kutusunun üst yüzeyi ve `robot_tabani_dunyada` z'si aynı sayı olmak
zorunda; `tests/test_dedektor.py` ilk ikisini bağlıyordu, üçüncüsü serbestti.
Ayrışırsa robot masanın içine ya da havaya monte edilmiş olur ve §3'ün bütün
sapma ölçümleri sessizce kayar.

**Masa (600×500 mm) ise bol.** Plakanın en geniş yayılımı x ≤ 0.284,
y ≤ 0.117 m; masa fazlasıyla yetiyor. Türetilseydi küçülürdü, bir kısıt
gevşetmezdi — bu yüzden türetme ertelendi ve yerine kırılabilir olan kısıt
bağlandı.

#### Ölçülen: DİKEY SAPMA — ucun plakaya bastırması (2026-09-06)

§3'ün birincil ölçütü kurulduğundan beri **yalnız yataydı**
(`yetenek/hareket.py`, `_yatay_uzaklik_m`). Gerekçesi hedefin z'sinin ölçülen
değil bilinen bir büyüklük olmasıydı — ama o gerekçe HEDEFİN z'si içindir,
kolun VARDIĞI z'nin hatası için değil. İkisi ayrı şeylerdir ve ikincisi hiç
ölçülmemişti. Aletin çarpışma gövdesi de hiçbir sahnede olmadığı için uç,
plakanın içinden serbestçe geçiyordu.

Ölçülünce (`inis_derinligi_m: 0.0`, yani komutlanan yol plaka yüzeyinin
altına HİÇ inmez — bulunan her sayı kolun komutunu aşmasıdır):

| Ölçü | Değer |
|---|---|
| Oturmuş dikey sapma (100 iniş) | **−0.113 mm ort / −0.211 mm en derin** |
| Geçici aşma (552.738 örnek) | **1.010 mm ort / 3.124 mm en derin** |
| Geri çıkış (dalıp toparlanma) | 0.893 mm ort / 2.067 mm en büyük |

Yani kol dibe dalıp geri çıkıyor; **aşma, oturmuş hatanın 15 katı.** Yatay kol
bileşeni (0.488 mm en kötü) ile karşılaştırıldığında aşma **6 katı**. Gerçek
hücrede karşılığı, ucun plakaya 2-3 mm zorla bastırmasıdır: basılmış kol
eğilir, plaka kayar ya da motor kilitlenir.

İki bağımsız ölçüm yolu birbirini doğruluyor: `app/senaryo.py` (komutlanan
hedef ↔ varılan TCP) −0.113/−0.211 mm, `app/carpisma_olcum.py` (alet gövdesi ↔
plaka kutusu) 0.117/0.231 mm.

#### Ölçülen: AŞMANIN SEBEBİ — J2'nin TORKU BİTİYOR

> **BU BÖLÜM CIVATALI TEMAS DÜZELTMESİNDEN ÖNCE ÖLÇÜLDÜ.** Süpürme
> 2026-09-06'da `app/tork_dinamik_olcum.py` ile yeniden koşuldu; ana bulgu
> (J2 doyuyor, tork bağlayıcı) AYAKTA, ama aşağıdaki üç sonuç ÇÜRÜDÜ:
> 3.5 Nm'deki "diz", 0.897 mm'lik "indirgenemez taban" ve J3'ün %74'ü.
> Kayıt olduğu için silinmedi; yenisi aşağıda, *"J2 TORKU DÜZELTMEDEN SONRA
> YENİDEN SÜPÜRÜLDÜ"* başlığında.

Sebep varsayılmadı, tek değişkenli süpürmeyle elendi (5 tur / 15 iniş):

| Değiştirilen | Aşma ortalaması | Sonuç |
|---|---|---|
| adım boyu 1 / 2 / 5 mm | 0.941 / 1.010 / 0.792 | **yay sagittası ELENDİ** |
| iniş hızı ×0.5 / ×1 / ×2 | 0.283 / 1.010 / 1.279 | hızla ölçekleniyor |
| konum kazancı 0.3 / 1.0 / 2.0 | 0.322 / 1.010 / (kol salınıyor) | kazançla ölçekleniyor |
| **tork payı 0.40 / 0.80 / 1.00** | **25.703 / 1.010 / 0.570** | **en güçlü etki** — ama 0.40 bir ölçüm DEĞİL, kolun çökmesidir (aşağıda) |

Tork bilinçli olarak yeniden sınandı: `config/robot.yaml` onu ölçerek elemişti
("2.5 / 5 / 10 / 30 Nm dördü de birebir aynı") ama o ölçüm **oturmuş hata**
içindi. Aşma için tam tersi çıktı. **Devralınan eleme, eleme sayılmaz.**

**Bağıntı mekanizmaya çevrildi — J2 doyuyor.** İniş boyunca eklem torkları
sınırlarına oranlanarak ölçüldü:

| `kuvvet_pay_orani` | J2 sınırı | J2'nin doyumda geçirdiği örnek | Aşma |
|---|---|---|---|
| **0.80 (bugün)** | 2.0 Nm | **384 / 687 (%56)** | **2.493 mm** |
| 1.00 | 2.5 Nm | 172 (%25) | 1.283 mm |
| 1.40 | 3.5 Nm | 31 (%5) | 0.897 mm |
| 2.00 | 5.0 Nm | 0 | 0.897 mm |
| 3.00 | 7.5 Nm | 0 | 0.897 mm |

Başka hiçbir eklem doymuyor (J3 en fazla %74, J4 %7, J1 ve J5 sıfır).
~~J3 %74~~ — yeniden ölçümde %0.5 çıktı.

**İki sonuç birden — İKİSİ DE SONRADAN ÇÜRÜDÜ:**

1. ~~**Aşmanın 1.596 mm'si (%64) torktandır** ve tork bağlayıcı olmaktan
   ~3.5 Nm'de çıkıyor — bugünkü iznin **1.75 katı**.~~ Tork bağlayıcı
   olmaktan hiçbir yerde çıkmıyor; eğri sürekli, diz yok.
2. ~~**Kalan 0.897 mm tork DEĞİLDİR**: sonsuz torkta bile duruyor. Kaynağı
   servo/basamak dinamiğidir ve ayrı bir iştir.~~ Böyle bir taban yok:
   7.5 Nm'de aşma 0.0002 mm. O kalıntı cıvatalı temasın kendisiymiş.

**Bu bir kontrol ayarı sorunu değil, §5'teki şartnamenin davranışa
yansımasıdır.** §5 J2 marjını aletle birlikte **1.00x** olarak kaydetmişti;
bu, kâğıt üstünde dar olmaktan ibaret değilmiş — kol kendi ağırlığını tutmaya
torkunun neredeyse tamamını harcadığı için inişi frenleyemiyor. Bedeli temas
noktasında 2.5 mm, yani 3.0 mm'lik hata bütçesinin **%83'ü**.

#### Denenip işe yaramayan iki çözüm (ikisi de ölçülerek reddedildi)

Faz 10'un planı yavaşlama profili öngörüyordu. **İkisi de ölçüldü ve
tutmadı**; kod depoda bırakılmadı.

1. **Ara nokta zamanlamasına yamuk profil.** Yolun son N mm'sinde
   zaman→mesafe eşlemesi rampaya çevrildi:
   `yavaşlama 0 / 5 / 10 / 20 mm -> aşma 2.298 / 2.351 / 2.358 / 2.358 mm`.
   Hiçbir etkisi yok. Sebebi ölçüldü: `_motor_hedefi_gonder` her ara noktada
   servoya `maxVelocity = maks_hiz x hiz_olcegi` veriyor, yani servo her
   2 mm'lik basamağa TAM HIZLA saldırıyor; ara noktanın ne zaman verildiği
   bunu değiştirmiyor. Kol daima bir ara nokta geride (ölçüldü: 1.920 mm ≈
   bir adım).
2. **Servonun hız sınırına rampa.** Yolun sonuna doğru `maxVelocity`
   küçültüldü: `5 mm -> hiçbir iniş tamamlanmadı · 10 mm -> aşma 7.057 mm,
   15 inişin 6'sı · 20 mm -> 15 inişin 3'ü`. Daha kötü. Yavaşlayan kol
   sükûnet eşiğini konum eşiğinden önce sağlıyor ve hedefe varamadan hareket
   bitiyor — `config/robot.yaml`'ın zaten kayıtlı olduğu hata.

**Ders:** "yavaşlat" bu mimaride bir çözüm değil. Kol frenleyemiyorsa sebep
komutun hızı değil, frenleyecek torkun olmamasıdır.

#### Ölçülen: SAPMANIN YARISI BİR MODELLEME HATASIYMIŞ (2026-09-06)

Faz 10 adım 1c'de kamera braketi URDF'e kütlesiyle girince **görev kırıldı**:
9 inişin 6'sı düştü, 0.10 kg'da hiçbiri tamamlanamadı. İlk açıklama tork
yetersizliğiydi ve makuldü — §5'in marjı zaten 1.00x idi. **Yanlıştı.**

Sebep, tek değişkenli kontrol koşularıyla arandı:

| Koşu | Sonuç |
|---|---|
| Braket sahnede yok | 9/9 iniş tamam |
| Braket var, **kütle 0** | 9/9 tamam — sayılar braketsizle **bit düzeyinde aynı** |
| Braket 0.08 kg | 3/9 |
| + tahrik 2.5 → 3.5 Nm | 3/9 (bastırma düzeliyor, inişler düzelmiyor) |
| + hız 3 kat yavaş | kurtarmıyor, çevrim iki katına çıkıyor |
| + kazanç 2x / 4x | kurtarmıyor (4x daha kötü) |
| + zaman aşımı 15 → 60 s | aynı 9.674 mm'de duruyor |

Düşen harekette **hiçbir eklem doymuyordu** (en yüksek %52.5). j4 hedefin
71.87 mrad gerisinde **kararlı bir dengede** duruyor ve uyguladığı 0.049 Nm,
braketin j4'e bindirdiği yerçekimi yüküne (0.055 Nm) eşit.

**Ayırt eden ölçüm masaydı.** Aynı hedef, aynı kazanç, aynı URDF:

    ham PyBullet, masa sahnede DEĞİL      ->  0.000 mm
    masa sahnede, süzgeç yok              ->  9.674 mm  (j4 71.87 mrad geride)
    link_1 <-> masa çarpışması süzüldü    ->  0.000 mm

**PyBullet URDF silindirlerine 1 mm marj koyuyor** — bu adım 0'da zaten
ölçülmüştü — ve kaide sütunu bir silindir. Yani robot, **cıvatalandığı masaya
sürekli 1 mm gömülü** duruyordu. Temasın kuvveti sıfır görünür ve
`getContactPoints` onu zararsız gösterir; ama kalıcı temas kısıtı motor
kısıtlarıyla aynı çözücüde çözülür ve çözücünün artığını büyütür. **O artık
flanştaki YÜKLE ölçeklenir**, bu yüzden braket eklenince varış toleransını
aştı.

Gerçek görülmüştü ama bağlanmamıştı: ikizin adım 0'da ölçtüğü yapısal çift
listesinde `link_1 <-> masa` ZATEN vardı ("hiçbir duruşta ayrılmıyor").

**Düzeltme fizikseldir, bir eşik ayarı değil:** cıvatalı bağlantı bir temas
çifti değildir (`sim/pybullet_driver.py`, `_civatali_temaslari_ele`).
Süzülecek uzuvlar elle yazılmaz — başlangıç duruşunda montaj kutusuna değenler
taranır ve loga yazılır.

##### §3'ün birincil ölçütü: 100 tur / 300 iniş, düzeltmeden SONRA

| Ölçü | Eski (100 tur, braketsiz) | **Yeni (100 tur, braketli + düzeltme)** |
|---|---|---|
| Uç indiğinde toplam sapma | 0.375 / 0.611 mm | **0.0498 / 0.5722 mm** |
| → görüntü bileşeni | 0.021 / 0.057 | 0.0185 / 0.0493 |
| → **kol bileşeni** | 0.359 / 0.598 | **0.0319 / 0.5553** |
| ~~Dikey en derin bastırma~~ | ~~3.124 mm~~ | ~~**0.810 mm**~~ **BU SATIR YANLIŞ: bir ORTALAMAYI bir EN DERİN ile karşılaştırıyor — aşağıdaki düzeltmeye bakınız** |
| Çevrim süresi | 6.81 s/delik | 6.69 s/delik |
| Başarısız iniş / yanlış delik | 0 / 0 | **0 / 0** |

Bütçe kullanımı (3.0 mm): ortalamada %20.4 → **%1.7**, en kötüde %20.4 → %19.1.

**"SAPMAYI KOL DOMİNE EDİYOR" SONUCU ÇÜRÜDÜ.** Ortalamada kol bileşeni
0.359 → 0.032 mm'ye indi ve görüntü bileşeniyle (0.019 mm) aynı mertebeye
geldi. Yani "iyileştirme çabası göze değil kola harcanmalı" önceliği bu
artefaktın eseriymiş. **En kötü durum ise iyileşmedi** (0.598 → 0.555 mm):
kuyruğu yapan şey cıvatalı temas değil, başka bir şey — ve o henüz
bulunmadı. Ortalama ile en kötünün 17 kat ayrışması yeni bir sorudur.

**Ders (genelleştirilebilir):** simülasyonun "zararsız" gösterdiği bir temas
zararsız olmayabilir. Kuvveti sıfır olan bir kısıt bile çözücünün artığını
büyütür ve o artık yükle ölçeklenir — yani arıza, yük değiştiği gün başka bir
şeyin suçu gibi görünür.

#### Ölçülen: J2 TORKU DÜZELTMEDEN SONRA YENİDEN SÜPÜRÜLDÜ (2026-09-06)

Yukarıdaki tork süpürmesi (`kuvvet_pay_orani` 0.40..3.00) **cıvatalı temas
düzeltmesinden ÖNCE** koşulmuştu ve sonucu §5'e bağlayıcı bir şartname satırı
olarak yazılmıştı: *"J2 için ölçülmüş alt sınır 3.5 Nm."* O satır Faz 12/13'te
motor seçecek. Düzeltme aşmayı doğrudan etkilediği için süpürme geçersiz hâle
geldi ve **yeniden koşuldu.**

Süpürmeyi yapan araç depoya girmemişti — §5'in kendi kaydettiği hatanın
tekrarı (*"ölçen araç depoya girmemişti ve yeniden ölçmek için elde
tekrarlanabilir hiçbir şey yoktu"*). Bu yüzden önce araç yazıldı:
**`app/tork_dinamik_olcum.py`**. Duruş ve uygulanan motor torku üretim
istemcisinden **adım atmadan** okunur (`getJointStates` simülasyonu
ilerletmez); tavan, sürücünün özel alanından değil URDF'in eklem `effort`
değerinden türetilir ve türetmenin doğruluğu koşu boyunca sınanır — uygulanan
tork tavanı aşarsa ölçüm durur.

**20 tur / 60 iniş, her pay için ayrı sahne:**

| `kuvvet_pay_orani` | J2 tavanı | J2 doyum oranı | Aşma ort. | **Aşma en derin** | Oturmuş en derin | İniş |
|---|---|---|---|---|---|---|
| 0.40 | 1.0 Nm | %100 | — | — | — | **0** |
| **0.80 (bugün)** | **2.0 Nm** | **%21.9** | 0.810 mm | **2.935 mm** | −0.668 mm | 60 |
| 1.00 | 2.5 Nm | %12.1 | 0.356 mm | 1.380 mm | −0.374 mm | 60 |
| 1.40 | 3.5 Nm | %4.8 | 0.082 mm | **0.411 mm** | −0.0001 mm | 60 |
| 2.00 | 5.0 Nm | %1.5 | 0.006 mm | 0.063 mm | −0.0002 mm | 60 |
| 3.00 | 7.5 Nm | %0.2 | 0.000 mm | **0.0002 mm** | −0.0002 mm | 60 |

**BAĞINTI AYAKTA — mekanizma düzeltmenin eseri değilmiş.** Tork tavanı
yükseldikçe hem doyum hem aşma tek yönlü düşüyor. Yani "J2 doyuyor, kol
frenleyemiyor" açıklaması cıvatalı temas artefaktından bağımsız olarak
geçerli.

**AMA ÜÇ SONUÇ ÇÜRÜDÜ:**

1. ~~"Tork bağlayıcı olmaktan ~3.5 Nm'de çıkıyor."~~ **Çıkmıyor.** 3.5 Nm'de
   J2 hâlâ inişin %4.8'inde doymuş ve aşma 0.411 mm. 5.0 Nm'ye çıkmak aşmayı
   6.6 kat daha düşürüyor (0.411 → 0.063). **Diz yok**; eğri sürekli.
   Sonuç: ne kadar tork alınacağı bir EŞİK sorusu değil, bir **bütçe**
   sorusudur ve §5 buna göre yeniden yazıldı.
2. ~~"Kalan 0.897 mm tork DEĞİLDİR: sonsuz torkta bile duruyor. Kaynağı
   servo/basamak dinamiğidir ve ayrı bir iştir."~~ **Böyle bir taban yok.**
   7.5 Nm'de aşma **0.0002 mm**'ye iniyor. O 0.897 mm'lik "indirgenemez
   kalıntı" cıvatalı temasın kendisiymiş — yani §10'a ayrı bir iş kalemi
   olarak yazılacak bir şey YOK.
3. ~~"J3 en fazla %74 doyuyor."~~ Bugün ölçülen **%0.5**. Doyan tek eklem
   J2'dir ve bu her koşuda yeniden yazılıyor, varsayılmıyor (0.80'de
   j1 %0.1 · **j2 %21.9** · j3 %0.5 · j4 %0 · j5 %0).

**`pay = 0.40` BİR ÖLÇÜM DEĞİL, BİR ÇÖKMEDİR.** 1.0 Nm tavanla kol kendi
ağırlığını tutamıyor (yerçekimi torku 1.9-2.3 Nm, yukarıdaki yük tablosu):
tarama pozuna gidemiyor, hedef üretilmiyor, **hiçbir iniş olmuyor**. Çöken kol
düzlemin altına geçtiği için ölçüm aracı bunu ilk sürümünde 12.46 mm'lik bir
"aşma" olarak raporladı. O sayı bir bastırma değil, kolun düşmesidir; aşma
sütununa yazılırsa torkun etkisi olduğundan büyük görünür. Araç artık iniş
tamamlanmamışsa aşma raporlamıyor (`olculemedi=hicbir_inis_tamamlanmadi`).
**§3'ün ESKİ süpürme tablosundaki `0.40 -> 25.703 mm` satırı aynı sınıftandır
ve orada böyle bir uyarı yoktur.**

#### DÜZELTME: "dikey en derin bastırma 3.124 -> 0.810 mm" bir ORTALAMAYI bir EN DERİN ile karşılaştırıyor

Yukarıdaki düzeltme-sonrası tablo *"Dikey en derin bastırma | 3.124 mm |
**0.810 mm**"* diyor ve bundan 3.9 katlık bir iyileşme okunuyor. **İki hücre
aynı büyüklük değil.** 3.124 mm, düzeltme öncesi ölçülen geçici aşmanın **en
derin** değeridir (yukarıda, "Geçici aşma (552.738 örnek) 1.010 mm ort /
3.124 mm en derin"). 0.810 ise aşmanın **ortalaması** mertebesindedir.

Eşit uzunlukta, düzeltme sonrası yeniden ölçüldü — `app/carpisma_olcum.py
--tur 100`, 300 iniş (159 temas inişi + 141 dalıp üstünde biten):

| Ölçü (100 tur / 300 iniş) | Düzeltme öncesi | **Düzeltme sonrası** |
|---|---|---|
| Geçici aşma — ortalama | 1.010 mm | **0.750 mm** |
| Geçici aşma — **en derin** | 3.124 mm | **3.571 mm** |
| Oturmuş bastırma — ortalama | 0.117 mm | **0.271 mm** |
| Oturmuş bastırma — **en derin** | 0.231 mm | **1.252 mm** |

**BASTIRMA İYİLEŞMEDİ.** Eşdeğer sayılarla bakıldığında en derin aşma %14
ARTTI (3.124 → 3.571) ve oturmuş bastırmanın en derini 5.4 kat kötüleşti
(0.231 → 1.252). İyileşen tek şey aşmanın ortalamasıdır (1.35 kat).

Bu, düzeltmenin işe yaramadığı anlamına gelmez — §3'ün birincil ölçütü olan
YATAY sapma gerçekten 7 kat iyileşti ve o tablo ayakta. Anlamı şudur:
**düzeltme yatay sapmayı iyileştirdi, dikey bastırmayı iyileştirmedi**, ve
bastırmanın sebebi (J2'nin doyması) hâlâ orada duruyor. Karşılaştırma
düzeltilmeseydi §5'in tork satırı gereksiz yere gevşetilebilirdi.

> **Ders — bu belgede ikinci kez:** bir tabloda yan yana duran iki sayı, aynı
> ADI taşıdığı için aynı ŞEY olmuyor. Birincisi tek turdan alınmış ortalamaydı
> (2026-09-05, öğretme artığı); bu ikincisi ortalama ile en kötünün
> karışmasıdır. İkisinde de sayı doğruydu, karşılaştırma yanlıştı.

#### Ölçülen: TAŞINABİLİR ÇARPIŞMA MODELİ (Faz 10 adım 2)

`kinematics/carpisma.py` PyBullet'siz çalışır — koruma gerçek kolda da aynı
cevabı vermek zorunda (§4). Gövdeler kapsül, engeller yönlenmiş kutudur ve
model **bilinçli olarak karamsardır**: kutu kesitli uzuvlar çevrel yarıçapla
sarılır (link_2 +7.0, link_3 +6.4 mm), kapsül-kutu mesafesinden örnekleme
payı düşülür. O pay bir tahmin değil **kanıtlanmış alt sınırdır**: mesafe
fonksiyonu doğru parçası boyunca 1-Lipschitz'tir.

Doğrulama `app/carpisma_olcum.py --modeli-dogrula` ile, ikizin gerçeğine karşı
(500 rastgele duruş, 4454 çift karşılaştırması):

| Ölçüt | Sonuç |
|---|---|
| **Yanlış-temiz** (model temiz der, PyBullet çarpışma der) | **0** |
| Karar bandında (±5 mm) en iyimser fark | **−0.012 mm** — model hep altta |
| Derin girmede en iyimser fark | +21.3 mm (zararsız: ikisi de çarpışma der) |
| Ortalama karamsarlık | 12.6 mm |

Derin girmedeki fark GERÇEKTİR ve beklenir: nokta-kutu ölçüsü "en yakın yüze
uzaklık", PyBullet'inki temas normali boyunca ayırma mesafesidir. Tek bir
sayıya bakılsaydı model "iyimser" sanılırdı; **bölge ayrımı bu yüzden ölçüm
aracına yazıldı.**

Model yapısal çiftleri zincirden TÜRETİR (uç noktası paylaşımı) ve türetilen
küme, PyBullet'in 200 duruş tarayarak ÖLÇTÜĞÜ yedi çiftlik kümeyle **birebir
aynı** çıkıyor — `link_1 <-> masa` dahil.

**Alet düz uçlu silindir olarak modellendi, kapsül değil** ve bu da ölçülerek
öğrenildi: kapsülün küresel ucu TCP'nin 8 mm altına sarkıyor, uç plakaya
değdiğinde model "alet masanın 1 mm içinde" diyordu (plaka 6 mm kalın) ve
koruma HER inişi reddediyordu. Sarkma gerçek değil, gövdenin yanlış
modellenmesiydi.

#### Ölçülen: KORUMA (Faz 10 adım 3)

Koruma komut verilmeden önce yolu tarar; riskliyse kol hiç kıpırdamaz ve sebep
`carpisma_riski` olur. Çiftler ikiye ayrılır çünkü **temas görevin kendisidir**:
hiç değmemesi gerekenler (uzuv↔mobilya, uzuv↔uzuv, braket↔her şey, alet↔masa)
ve alet↔parça. İkincisi taramadan ÇIKARILMAZ — plaka **delikli** modellenir ve
muafiyet yalnız hedef deliğin ağzıdır.

Muafiyet silindiri **oturtulmuş deliğin** üstüne kuruludur, komutlanan hedefin
değil. Fark kritiktir: hedefe göre kurulsaydı silindir hedefle birlikte kayar
ve kontrol hiçbir şey yakalamazdı.

**Pay ölçülerek seçildi.** Önce pay sıfıra konup 20 tur koşuldu ve modelin
görev yolunda gördüğü en dar boşluk kaydedildi: **5.000 mm** (`alet ↔ masa`;
plaka 6 mm kalın, örnekleme payı 1 mm — yani yapısal bir sayı). Pay bunun
berisine, **2 mm**'ye kondu.

| Ölçü | 100 tur |
|---|---|
| Denetlenen hareket | 1000 |
| **Reddedilen hareket** | **0** |
| Görev yolunda gözlenen en dar boşluk | 4.762 mm (`alet ↔ masa`) |
| Korumanın çevrim süresine etkisi | 6.69 s/delik (öncesi 6.69) |

Maliyeti ayrıca ölçüldü: delik başına **61 ms** (serbest hareket 5.3 ms,
doğrusal hareket başına IK 4.0 + tarama 23.9 ms), yani çevrimin **binde 9'u**.

**Bastırma bütçesi ayrı bir kuraldır** çünkü bastırma hareket sırasında oluşur
ve yol taramasıyla önceden görülemez. İniş bittikten sonra ölçülen dikey sapma
bütçeyle karşılaştırılır — ek yoklama maliyeti yoktur, o sayı zaten okunuyordu.
Bütçe 2 mm; ölçülen en derin bastırma 0.810 mm (300 iniş) ve düzeltme
öncesindeki 3.124 mm'yi yakalayacak kadar dar. `tests/test_koruma.py` üç sayıyı
birbirine bağlar: komutlanan derinlik + ölçülen aşma ≤ bütçe.

**Koruma KASTEN BOZULARAK sınandı** — geçen bir test, koruduğunu iddia ettiği
şeyi koruduğunu kanıtlamaz (adım 1'in dersi):

| Senaryo | Beklenen | Sonuç |
|---|---|---|
| Hedef delik örüntüsünün dışına kaydırıldı (dolu yüzeye iniş) | reddedilmeli | ☑ `carpisma_riski` |
| Yol üstüne yapay engel kondu | görülmeli | ☑ engel çiftiyle reddedildi |
| Görev hedefine normal dokunuş | reddedilMEmeli | ☑ geçiyor |

**Neyi kapsamadığı açıkça yazılıdır:** masadaki yabancı cisim, plakanın kayması
ve motor stall'ı bu koruma tarafından ÖNLENMEZ — hareket öncesi kontrol yalnız
modellediği dünyayı bilir. Bunların sigortası akım/kuvvet ölçümüdür ve §5'in
elektroniğine aittir (Faz 13/14). Yazılımda önlendiğini iddia etmek,
simülasyonu kandırmak olurdu.

#### Ölçülen: EKLEM LİMİTLERİ BİR GÜVENLİK MEKANİZMASI DEĞİL

Sürücünün bugün hareket öncesinde yaptığı tek kontrol eklem limitidir
(`driver/base.py`, LimitIhlali). Limitlerin **içinde** 5000 rastgele duruş
tarandı:

| Ölçü | Değer |
|---|---|
| Çarpışan duruş | **2105 / 5000 (%42.1)** |
| En derin girme | **−157.7 mm** |
| En sık çiftler | alet↔masa %23.6 · braket↔masa %21.4 · link_1↔link_5 %20.5 · link_1↔alet %20.0 |

Görev yolu bugün temiz kalıyor (yukarıdaki tablo) ama **bunu sağlayan hiçbir
mekanizma yok** — yalnız hedeflerin nereye düştüğünün tesadüfü. Faz 10'un
gerekçesi budur ve artık ölçülmüş bir sayıdır.

#### Ölçüm aracının kendisinde bulunan üç şey

Üçü de "varsayılsaydı sessizce yanlış sonuç verirdi" sınıfından:

1. **PyBullet URDF silindirlerine 1 mm marj koyuyor, kutulara koymuyor.**
   Bilinen ayrıklıklara karşı sınandı: kutu 0.000 mm, silindir −1.000 mm (her
   mesafede birebir), `URDF_USE_IMPLICIT_CYLINDER` ile yine 0.000 mm.
   Kolumuzda link_1/link_4/link_5 silindir, link_2/link_3 kutudur.
   İki sonucu: `link_1 ↔ masa` −1.000 mm çıkıyordu ve bu **girme değil**
   (kaide masaya tam oturuyor); `config/kol_tasarimi.yaml`'daki braket boşluk
   tablosu 1 mm karamsar (gerçeği +27.5 mm), dosyaya düzeltme notu yazıldı.
2. **"Komşu uzuvları atla" kuralı yetmiyor.** link_4 ile link_5 aynı eklem
   merkezini paylaşır (J5 alet ekseni dönüşü, ötelemesi yok), bu yüzden komşu
   OLMAYAN `link_3 ↔ link_5` de her duruşta komşu çiftle birebir aynı sayıyı
   verir. Yapısal çiftler bu yüzden taranarak bulunur: 200 rastgele duruşta
   en geniş boşluğu hâlâ sıfırın altında kalan çift hiç ayrılmıyor demektir
   (7 çift elendi). Eşik de ölçüldü — yapısal çiftler en çok 3.2e-8 m'ye
   çıkıyor, ayrılan her çift 1e-3 m'yi aşıyor; arada beş mertebe var ve
   ortada duran çift yok. Sıfıra karşı karşılaştırma iki çifti kaçırıyordu.
3. **Ölçüm aracı ölçtüğü yörüngeyi bozuyordu.** `durum_al()` simülasyonu bir
   adım ilerletir; örnekleyici `bitti_mi()` + `durum_al()` çağırdığı için her
   yoklamada iki adım atılıyor, varış kontrolü her adımda değil her iki
   adımda bir yapılıyordu. Ölçüldü: örnek sayısı 2712 → 5401 (tam iki katı),
   sonuç −2.255 → −2.298 mm. **Artefakt gerçekti ama etkisi 0.04 mm.**
   Duruş artık üretim istemcisinden adım atmadan okunuyor.

#### Ölçülen: KALİBRASYON POZLARI — 5 eksenin yapısal sınırı

Kamera flanşın 70 mm yanına monte (montaj gerçeği, §4). Alet ekseni ve flanş,
J1'in belirlediği düşey düzlemin içinde olmak zorunda. İkisi birleşince
"kamera tahtaya baksın" ile "flanş düzlemde kalsın" **tek bir denklem** olur:

    -Cx·sin(q1) + Cy·cos(q1) = -ox·sin(q5) - oy·cos(q5)

Bilek dönüşü q5 buradan **çözülür, seçilmez**. Çözülebilmesi için
`|q1| <= asin(braket_yarıçapı / tahta_uzaklığı) = asin(0.07/0.182) = 22.6°`;
tarandı ve doğrulandı (±25° ve ±30°'de çözüm yok).

Eski araç bu kısıtı hiç bilmiyordu — kamerayı tahtanın üstündeki bir küre
parçasına dağıtıp rolü keyfi bırakıyordu. 7 eksenli KUKA iiwa'da çalışıyordu;
**kendi kolumuzda 24 pozun 24'ü de çözümsüz çıktı ve kalibrasyon sıfır kare
topladı.**

Erişilebilir bölge ayrıca **dikdörtgen değil, köşegen bir banttır**: kol
uzaklaştıkça eğilebileceği açı daralıyor (0.14 m'de -30°..+20°, 0.22 m'de
-10°..0°, 0.26 m'de yalnız 0°). Sabit bir eğim aralığıyla taranınca 24 pozun
13'ü düşüyordu. Eğim aralığı mesafeye bağlandıktan sonra 32 pozun 32'si
kullanılıyor. Sonuç (32 kare, iç parametreler gerçek):

| Ölçü | Değer | Eşik |
|---|---|---|
| fx / fy hatası | %0.071 / %0.086 | %0.5 |
| cx / cy hatası | 0.06 / 0.57 px | 3.0 px |
| Uydurulan distorsiyon (gerçekte sıfır) | 0.0104 | 0.10 |
| Yeniden izdüşüm artığı | 0.261 px | 0.6 px |
| El-göz konum / açı hatası | 0.204 mm / 1.055 mrad | 1.2 mm / 4.0 mrad |
| El-göz alt küme saçılması | 1.390 mm | 4.0 mm |

Ölçülen kamera ofseti `[0.070069, -0.000013, -0.000192]`, tasarım
`[0.07, 0, 0]` — 70 mm'lik gerçek bir yanal ofset 0.2 mm hatayla geri
bulunuyor.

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
| Çevrim süresi (delik başına) | ~~(doldurun)~~ **regresyon sınırı 7.5 s** — hedef değil, aşağıya bakınız | ~~6.81 s (tur: 23.2 s)~~ · **6.69 s** (tur: 22.33 s) — 2026-09-09'da yeniden ölçüldü |
| Ardışık deneme (durmadan) | 100 | **100 tur / 300 iniş, 0 takılma** (2026-09-09'da yeniden koşuldu: 300/300, 0 başarısız) |
| Yeni parça tanıtma süresi | 10 dk | **7.3 s** — yalnız SİSTEMİN payı; uçtan uca ölçüm HENÜZ YAPILMADI, protokolü aşağıda |

#### Çevrim süresi: hedef değil, REGRESYON SINIRI (2026-09-09)

Bu satırın hedef alanı 2026-08-17'den beri "(doldurun)" yazıyordu ve tetiği
belliydi: *hedefi ilk gerçek işin şartnamesi belirler.* Öyle bir iş hâlâ
yok, dolayısıyla **sayı uydurulmadı** — uydurulmuş bir hedef tutulduğunda da
tutulmadığında da hiçbir şey söylemez.

Onun yerine alana, uydurma bir hedefin yapamayacağı bir şey yapan bir sayı
kondu: **7.5 s/delik regresyon sınırı**
(`config/senaryo/delik_dolasma.yaml → senaryo.azami_delik_basina_sure_s`).
Görevi hedefe ulaşmak değil, **bozulmayı yakalamak**. Doğrusal hızı düşüren,
yaklaşma yüksekliğini artıran ya da yola bir adım ekleyen bir değişiklik
çevrimi uzatıyordu ve bu bugüne kadar hiçbir yerde görünmüyordu: araç sayıyı
basıyor, kimse bakmıyordu.

Sınır **ölçülerek** kondu. Bugünkü değer tur sayısına göre 6.65-6.81 s
arasında oynuyor (yerleşim farkı: 1 tur 6.79 · 10 tur 6.65 · 100 tur 6.69);
7.5 en kötü gözlemin ~%10 üstünde, yani gözlenen yayılımın (%2.4) dört katı
pay bırakıyor. Hız yarıya inse süre iki katına çıkar ve sınır bunu rahatça
yakalar.

**CI'da koşuyor ve kırmızıya döndürüyor** — bu, sınırı basılan bir sayıdan
korunan bir sayıya çeviren şey. Test tek tur koşuyor (~3 s) ve bu yeterli,
çünkü süre BELİRLENİMCİ: sürücünün zaman damgasından geliyor (adım sayısı ×
dt), duvar saatinden değil. İki ayrı koşu birebir aynı sayıyı verdi;
duvar saati olsaydı test CI yükü altında kararsız olurdu.

Test kırmızıya döndüğünde sorulacak soru "sınırı yükseltelim mi" değil:
**ne yavaşladı ve neden.**

Tekrarlanabilirlik satırı "(doldurun)" KALIYOR ve kalmalı: o ancak gerçek
kolda ölçülür (Faz 16). Simülasyonda mekanik boşluk ve esneme modellenmiyor,
dolayısıyla ölçülen şey sıfır çıkar ve sıfır bir tekrarlanabilirlik değeri
değil, ölçüm yokluğudur.

#### §3 ölçümleri yeniden koşuldu (2026-09-09)

§4'ün kurtarılabilir sınıfına "tekrar dene" eklendi ve bu, ölçüm yolunu
değiştirebilecek tek değişiklikti — planın bu işi en sona bırakma sebebi
buydu (*"deneme eklemek §3'ün ölçüm yolunu değiştirir ve sayılar geçmişle
karşılaştırılamaz hâle gelir"*). Yeniden koşuldu:

| Ölçü | Kayıtlı (2026-09-05) | **Yeniden (2026-09-09)** |
|---|---|---|
| Toplam sapma (100 tur / 300 iniş) | 0.0498 / 0.5722 mm | **0.0498 / 0.5722 mm** — aynı |
| Başarısız dokunuş · yanlış delik | 0 · 0 | **0 · 0** |
| Tespit sapması (100 tur / 600 delik) | 0.047 / 0.210 mm | **0.047 / 0.197 mm** |
| Çevrim süresi | 6.81 s/delik (tur 23.2 s) | **6.69 s/delik** (tur 22.33 s) |

**Sayılar değişmedi ve değişmemesinin sebebi ölçüldü:** bugünkü koşuda hiç
kurtarılabilir hata çıkmıyor (300 dokunuşun 300'ü başarılı), dolayısıyla
yeniden deneme yolu bir kez bile tetiklenmiyor. Özelliğin doğruluğu bu
yüzden ölçümle değil **testle** sabitlendi — sahte bir kol ilk inişte düşüp
ikincisinde tutuyor (`tests/test_panel.py`).

Çevrim süresindeki 6.81 → 6.69 farkı bu değişiklikten DEĞİL: eski sayı
2026-09-05'ten kalmıştı ve README aynı gün 6.69 yazıyordu, yani iki belge
zaten ayrışmıştı. Taze ölçüm ikisini birleştirdi.

#### `kimlik_belirsiz` ne sıklıkla kalkıyor — yönelim öncelinin bedeli (2026-09-09)

`yetenek/ozet.py` bu bayrağı baştan beri taşıyor ve docstring'i tehlikeyi
tarif ediyor: *"aynı tespitleri BAŞKA deliklere atayan rakip bir çözüm
var… operatör bunu görmezse kol her turda yanlış deliğe gider ve sapma
ölçüsünde bu HİÇ görünmez."* **Ne sıklıkla kalktığı bugüne kadar
ölçülmedi.** Ölçüldü.

Deney: aynı parça (`plaka_kucuk`, 2×3 ızgara — 180° dönme altında kendisiyle
örtüşüyor), aynı 100 tur, tek fark yönelim önceli
(`parca.yonelim_onceli.yaw_araligi_rad`). Ölçüm
`app/olcum.py --yaw-onceli-yok` ile yapıldı.

| | öncel VAR | öncel YOK |
|---|---|---|
| Ham tespit sapması | 0.047 / 0.197 mm | **0.047 / 0.197 mm** — aynı |
| Kaçırılan · yanlış tespit | 0 · 0 | **0 · 0** — aynı |
| Oturtma artığı (RMS) | 0.0486 mm | **0.0486 mm** — aynı |
| Geçersiz oturtma | 0 / 100 | 0 / 100 |
| **Belirsiz oturtma** | **0 / 100** | **100 / 100** |
| **Kimlik doğruluğu** | **%100** | **%44** |
| **Oturtulmuş sapma** | 0.0196 / 0.0693 mm | **37.58 / 80.65 mm** |
| **Üretilen hedef** | 300 | **0** |

**Bu tablonun okunacak tek satırı üstteki üçü.** Ham tespit, kaçırılan sayısı
ve oturtma artığı **bit düzeyinde aynı**. Yani modelin oturması kendi
ölçüsüne göre KUSURSUZ görünüyor (0.0486 mm) — çünkü örüntü 180° döndürülünce
de aynı iyilikte oturuyor ve artık ikisini ayırt EDEMEZ. Kimlik ise
1900 kat yanlış: 0.0196 mm yerine 37.58 mm.

Bu, `yetenek/ozet.py`'nin uyardığı durumun ta kendisi: hata **sapma
ölçüsünde görünmüyor**. Ölçüme bakarak "her şey yolunda" demek mümkün.

**Sistem güvenli tarafa düşüyor ve bu da ölçüldü:** `yetenek/hedefler.py`
belirsiz oturtmada hedef üretmiyor (*"'muhtemelen doğrudur' diye kol
göndermek, yanlış deliğe vida sıkmaktır"*), bu yüzden üretilen hedef **0**.
Kol hareket etmiyor. Yani öncelsiz simetrik parçada sistem yanlış iş yapmaz,
**hiç iş yapmaz** — doğru davranış budur ve 100 turda %100 tutarlı.

**Öğretme anında uyarı eklendi.** Öğretilen delik örüntüsü 180° dönme altında
kendisiyle örtüşüyorsa ve operatör besleme yönü beyan etmediyse, onay
ekranında kırmızı satır çıkar (`vision/ogretme.py`, `simetrik_mi`). Uyarıdır,
ret değil: operatör besleme yönünü gerçekten bilmiyor olabilir ve sistem
zaten güvenli tarafa düşüyor. Ama düzeltmenin en ucuz olduğu an burasıdır —
sonradan düzeltmek yeniden öğretmek demektir.

`app/olcum.py` artık `--parca` da alıyor ve SAHNENİN parçasını değiştiriyor
(yalnız modeli değil — ayrışsalardı dedektör yanlış ölçüde plaka arar ve
bütün tespit sessizce boşa düşerdi). Öğretilen tarif bu yoldan koşuldu:
100 tur, 0 kaçırılan, 0 belirsiz, kimlik %100, sapma 0.034 / 0.101 mm.
O sapmanın `plaka_kucuk`'ünkinden (0.047 / 0.197) daha iyi olması tarifin
iyiliğinden DEĞİL: öğretilen tarifte gezinme zarfı sıfır genişlikte
(hücre varsayılanı) ve parça her turda aynı yere konuyor.

Bir yan sonuç kayda değer: **iki delikli örüntü her zaman simetriktir**
(iki nokta kendi orta noktasına göre daima örtüşür). `asgari_tespit_sayisi`
2 olduğu için iki delikli bir parça öncelsiz öğretilirse uyarı DAİMA çıkar.
Doğrusu da budur; iki delikten yönelim çözülemez.

#### Regresyon zırhı — hangi sayı testle korunuyor (2026-09-21)

Yukarıdaki tablolar bir KAYITTIR. Ayrı bir soru şudur: bu sayılar bozulursa
kim haber verir? 2026-09-21'de denetlendi ve cevap beklenenden zayıf çıktı.

| §3 rakamı | Ölçülen | O günkü test sınırı | Pay |
|---|---|---|---|
| Ham tespit sapması (ort) | 0.047 mm | 0.30 mm | **6.4×** |
| Ham tespit sapması (en kötü) | 0.210 mm | 1.00 mm | **4.8×** |
| Oturtma artığı | 0.049 mm | **sınır yoktu** | — |
| Uç sapması | 0.375 mm | 1.00 mm | 2.7× |
| Çevrim süresi | 6.69 s | 7.5 s | 1.12× |

Okunuşu: **dedektörün doğruluğu 5-6 kat bozulabilir ve CI yeşil kalırdı.**
Üstelik §3'ün 100 turluk rakamını üreten araç (`app/olcum.py`) **hiçbir
testten geçmiyordu** — tablodaki sayının dayanağı yalnız bu belgeydi.

**Sınır daraltmanın ön koşulu belirlenimciliği ÖLÇMEKTİ**, varsaymak değil:

    aynı yerleşim, 5 tekrar      fark 3.97e-11 m  (4e-8 mm, float gürültüsü)
    ayrı SÜREÇ, aynı dizi        17 anlamlı basamağın tamamı AYNI
    üç sabit yerleşim, 2 koşu    altı ondalık basamağa kadar aynı

Yerleşim üreteci ayardan tohumlanıyor (`sim/sahne.py`, `random.Random`),
dolayısıyla dizi de tekrarlanabilir. Belirlenimcilik olmasaydı sıkı sınır
CI'ı kırılgan yapardı; ölçülmeden daraltılmazdı.

Aynı ölçüm **beklenmedik bir şey** daha gösterdi — sapma yerleşime göre
sistemli biçimde büyüyor:

| Sabit yerleşim | ham ort | ham en kötü | oturtma artığı |
|---|---|---|---|
| merkez | 0.0332 mm | 0.0423 mm | 0.0330 mm |
| yakın köşe | 0.0583 mm | 0.1356 mm | 0.0674 mm |
| uzak köşe | 0.0647 mm | **0.1772 mm** | 0.0779 mm |

Merkezden köşeye doğru 4 kat artış tesadüf değil: bütün alan eşikleri
`projeksiyon.piksel_basina_metre`'nin ürettiği **tek skalere** yaslanıyor ve
o skaler "düzlem kameraya dik" varsayıyor — fonksiyonun kendi docstring'i
*"eğik bakışta kenarlara doğru sapar"* diyor. Bu, o varsayımın bedelinin ilk
kez sayıyla göründüğü yer. **Düzeltilmedi**, çünkü önce eğimin ne kadarının
gerçek hücrede de olacağı ölçülmeli.

Sınırlar bunun üzerine kondu (`config/regresyon.yaml`) ve ölçülenin ~1.6
katında tutuldu. Kalan tek bilinmeyen **macOS ile Linux CI arasındaki fark**
idi: yerelde ölçülemez.

**ÖLÇÜLDÜ (2026-09-22) ve fark YOK.** Aynı 10 turluk koşu iki platformda:

| | macOS (TinyRenderer) | Linux CI |
|---|---|---|
| ortalama sapma | 0.048 mm | **0.048 mm** |
| en kötü sapma | 0.155 mm | **0.155 mm** |
| kimlik doğruluğu | %100 | **%100** |
| oturtulmuş ort. / en kötü | 0.0192 / 0.0409 mm | **0.0192 / 0.0409 mm** |
| oturtma artığı | 0.0501 mm | **0.0501 mm** |

Basılan her basamakta aynı, yani belirlenimcilik platformu da kapsıyor.
Ölçümü görünür kılan şey CI'a eklenen **kayıt adımı**: pytest çıktıyı
yuttuğu için test yeşil olduğunda ölçülen sapma hiçbir yerde görünmüyordu —
*"geçti"* ile *"ne kadar geçti"* farklı sorular. Artık her CI koşusu bir
ölçüm kaydı bırakıyor.

**Sınırlar buna rağmen DARALTILMADI.** Platform payı sıfır çıktı ama pay
yalnız onun için ayrılmamıştı: runner donanımı, OpenCV/PyBullet ara sürümleri
ve tur sayısının kuyruğu ne kadar örneklediği de aynı payın içinde. 1.6 kat
zaten 1.6 katlık bir bozulmayı yakalıyor; bugünkü 5-6 kattan gelen kazanç
alındı. Daha da daraltmak ancak o üç kalemin her biri ölçüldükten sonra
anlamlı olur.

**Ölçülen bir kayma da not edildi:** oturtulmuş sapmanın EN KÖTÜSÜ bu belgede
0.054 mm yazıyor (2026-09-05), bugün 0.0693 mm ölçülüyor. Ortalama tutuyor
(0.020 → 0.0196). Farkın regresyon mu yoksa kuyruk örneklemesi mi olduğu
bilinmiyor — çünkü o sayı bugüne kadar hiçbir testle korunmuyordu. Zırhın
yazılma sebebi tam olarak budur.

#### Dedektör nerede kopuyor — bozunum süpürmesi (2026-09-09)

`app/dayaniklilik_olcum.py`. Kamera ile dedektör ARASINA girip kareyi bozar
ve şiddeti artırarak kopma noktasını arar. **Üretim kodu değişmedi**; ölçülen
şey dedektörün bugünkü hâlinin dayanıklılığıdır.

Neden şimdi: bugünkü bütün eşikler PyBullet'ın gürültüsüz, gölgesiz, tek
parçalı sahnesine göre ayarlı. Gerçek kamera geldiğinde (Faz 15) hangi
sürprizin çıkacağını önceden bilmek, o gün "kalibrasyon mu yanlış, mercek mi
kötü, kod mu eksik" sorusunu aynı anda sormaktan ucuzdur.

Kopma ölçütü: kaçırılan delik > 0, yanlış tespit > 0, ya da sapmanın §3
hedefini aşması (1.0 mm ort. / 1.5 mm en kötü). Şiddet başına 3 yerleşim,
toplam koşu ~55 s.

| Bozunum | Gerçekteki karşılığı | Kopma | Ne oluyor |
|---|---|---|---|
| Parlaklık gradyanı | Tek yönlü aydınlatma | **0.4** (kenar %40 karanlık) | Delikler bulunuyor ama sapma **2.48 mm** — bütçenin %83'ü |
| Gama, karartma | Ortam ışığı azalması | **kopmadı** (4.0'a kadar) | Oransal eşikler işini yapıyor |
| Gama, aydınlatma | Ortam ışığı artışı | **0.6** | **6 deliğin 6'sı** kayboluyor |
| Parlama (specular) | Metal yüzey yansıması | **80** gri seviye | Sapma **3.58 mm** — bütçeyi AŞIYOR |
| Gauss gürültüsü | Sensör gürültüsü | **σ = 45** | **823 yanlış tespit** |
| Örtüşme | Kolun gölgesi, üstten geçen nesne | **0.1-0.2** | Görünen delikler doğru kalıyor; örtünün kenarı yanlış leke üretiyor |
| Kadraj kayması | Parça kadrajın dışına taşıyor | **kopmadı** (0.10 m'de) | Delikler kayboluyor ama görünenler 0.106 mm'de, **0 yanlış tespit** |

**Okunacak dört şey:**

1. **Aydınlatma asimetrik.** Karartma 4.0'a kadar dayanıyor, aydınlatma
   0.6'da bütün delikleri kaybettiriyor. Sebep `leke_esik_orani: 0.80`:
   aydınlatma delik/yüzey parlaklık ORANINI yukarı sıkıştırıyor ve delik
   eşiğin üstünde kalıp leke sayılmıyor. Gerçek hücrede bu, "ışığı biraz
   artırdık" demek — yani en olası müdahale.
2. **Parlaklık gradyanı en erken kopan ve en sinsi olanı.** Delik SAYISI
   doğru kalıyor, yalnız konumlar 2.48 mm kayıyor. Sayıya bakan bir operatör
   hiçbir şeyin bozulmadığını sanır. Sebebi dedektörde yazılı: yüzey
   parlaklığı maskenin tamamından **tek bir sayı** olarak alınıyor
   (75. persentil).
3. **Gürültüye karşı hiçbir savunma yok.** Dedektörde ön işleme yok
   (`GaussianBlur` / `morphologyEx` araması sıfır sonuç veriyor). σ = 30'a
   kadar dayanıyor, 45'te 823 yanlış tespit çıkıyor.
4. **Kadraj kayması artık kopmuyor ve bu PR #8'in eseri.** Parçanın yarısı
   kadraj dışındayken bile görünen delikler 0.106 mm'de ve **hiç yanlış
   tespit yok** — kenara değen konturlar reddediliyor. Kenar reddi olmasaydı
   kırpılmış lekeler milimetrelerce kaymış konumlarla bildirilirdi.

##### Yeniden ölçüm — yüzey parlaklığı uzamsal alana çevrildikten sonra (2026-09-22)

Yukarıdaki tablonun **sessiz satırı** düzeltildi: `_yuzey_parlakligi` maskenin
tamamından tek bir 75. persentil döndürüyor, hem eşiklemeyi hem boş/dolu
sınıflandırmasını besliyordu. Artık bloklara bölünüp uzamsal bir alan olarak
ölçülüyor (`dedektor.delik.parlaklik_penceresi_delik_capi_kati`).

**Düzeltilen şey bozunum değil MODEL:** "plaka her yerde aynı parlaklıkta"
varsayımı gerçek hücrede de yanlıştır; her aydınlatma bir miktar tek yönlüdür.
2026-09-09'daki "ölçüldü, düzeltilmedi" kararı bu ayrımla aşıldı — düzeltilen
bir bozunumun belirtisi değil, varsayımın kendisi.

| Bozunum | Önceki kopma | Şimdi | Okunuşu |
|---|---|---|---|
| Parlaklık gradyanı | 0.4 — **sapma 2.480 mm** | **0.7** | Sessiz kayma bitti: 0.4'te sapma **0.121 mm** (20 kat) |
| Gama, karartma | kopmadı (4.0) | kopmadı | Değişmedi |
| Gama, aydınlatma | 0.6 — **6/6 delik kayıp** | 0.6 | Kopma seviyesi aynı ama **delikler artık kaybolmuyor** (%67 → %100 bulunma); kopmayı yanlış tespit yapıyor |
| Parlama | 80 — sapma 3.58 mm | **120** | İyileşti |
| Gauss gürültüsü | 45 | **30** | **KÖTÜLEŞTİ** — aşağıda |
| Örtüşme | 0.1 | **0.2** | İyileşti |
| Kadraj kayması | kopmadı (0.10) | kopmadı | Değişmedi |

**Bozulmamış sahnede §3 BİT DÜZEYİNDE AYNI** ve bu, düzeltmenin doğru
olduğunun asıl kanıtıdır: ortalama 0.048 · en kötü 0.155 · kimlik %100 ·
oturtulmuş 0.0192 / 0.0409 mm · kaçırılan 0 · yanlış tespit 0. Sayılar
kıpırdasaydı yapılan şey düzeltme değil, eşiklerin sessizce kaydırılması
olurdu.

**Gürültü satırı kötüleşti ve bu bir bedeldir, not düşülüyor.** Blok
persentilleri gürültüyle oynuyor, dolayısıyla eşik alanı da gürültülü oluyor;
tek sayı bu açıdan daha kararlıydı. PyBullet gürültüsüz olduğu için bu satır
sentetik bir zorlamadır, ama ölçülen bir gerilemedir ve mazur gösterilmiyor.
Faz 15'te gerçek kamerayla birlikte bakılacak ilk yer burasıdır.

**Pencere genişliği TAHMİNLE seçilmedi, süpürüldü.** Delik çapının katı
olarak (piksel değil — ölçek değişince piksel anlamını kaybeder):

| kat | gradyan kopması | gürültü kopması | aydınlatma 0.6'da yanlış tespit |
|---|---|---|---|
| 2.0 | 0.4 | 20 | 15 |
| 3.0 | 0.4 | 30 | 8 |
| **4.0** | **0.7** | 30 | **4** |
| 6.0 | 0.5 | 30 | 2 |

4.0 seçildi. 6.0'ın daha kötü olması tesadüf değil: pencere büyüdükçe alan
tek sayıya yaklaşır ve gradyanı izleyemez.

**Yol boyunca bulunan ikinci şey — arama bölgesi ile parlaklık referansı
farklı şeylerdir.** Alan ilk denemede *arama maskesinden* hesaplandı ve
bozulmamış sahnede 10 turda **13 yanlış tespit** çıktı. Sebep: arama maskesi
kenardaki deliği kırpmamak için plakanın dışına bilerek taşıyor, oradaki koyu
masa kenar bloklarının persentilini aşağı çekiyor ve eskiden TEK PARÇA olup
alan süzgecine takılan masa halkası PARÇALANIP delik boyutuna iniyordu
(merkeze 63-65 mm, solidity 0.92, parlaklık oranı 0.76 — gerçek delikler
0.09 / 0.55). Referans artık genişletilmemiş plaka maskesinden alınıyor;
yanlış tespit sıfıra döndü.

**BU TABLO DÜZELTME DEĞİL KAYIT ÜRETİR.** Hangi bozunumun düzeltileceği ayrı
ve sonraki bir karardır. Ölçmeden düzeltmek, simülasyonda kazanıp gerçekte
kaybetmektir; hangi düzeltmenin gerçekten gerektiğini gerçek kamera söyleyecek
(Faz 15) ve bu tablo o gün nereye bakılacağını hazır tutuyor.

Sayılar 3 yerleşimlik örnekten geliyor; örtüşmenin kopma noktası 0.1 ile 0.2
arasında yerleşime göre oynuyor. Aranan şey kesin bir olasılık değil, kopma
noktasının MERTEBESİ.

#### Önizleme gecikmesi ve süreç sınırı (ölçüldü 2026-09-23, Faz 18 PR 4)

Operatör ölçümü başlatmadan kameranın gördüğünü görüyor. Ölçülen, gerçek
süreç + gerçek kol + gerçek kamera ile (macOS, offscreen Qt):

| Ne | Süre | Notu |
|---|---|---|
| İlk önizleme | **0.88 s** | süreç doğuyor: spawn + import + bağlantı dahil |
| Sonraki önizlemeler (×5) | **0.71 s** | 0.71 · 0.71 · 0.71 · 0.71 · 0.71 — sapma yok |
| Çocuk süreçte kurulum (`kurulus_s`) | **0.089 s** | kol + URDF + kamera + sahne |
| Poza gidiş + kare (`hareket_s`) | **0.63-0.68 s** | bunun ~0.565'i karenin kendisi (§8) |
| Tam ölçüm, aynı süreçte | **7.20 s** | 12 kare; §10'daki 7.2 s ile birebir |

**Uzun ömürlü sürecin kazancı 0.17 saniyedir** ve bu, o kararın gerekçesini
çürüttü: gerekçe "her önizleme ~2 s bağlantı bedeli ödemesin" idi. Varsayımın
kaynağı §14'ün (2026-09-09) "~2 saniyelik açılış bedeli" satırıydı ve o satır
**Qt/panel** sürecini ölçüyor, PyBullet bağlantısını değil. Karar korundu ama
başka gerekçelerle; ayrıntısı §14'te (2026-09-23).

**Önizleme akışının kendisi ölçülmedi, sınandı:** beyan bilerek bozuldu —
plaka boyu 120 yerine 12 mm — ve ekran 0.88 saniyede şunu yazdı:

    Plaka BULUNAMADI — bulduğum en büyük kontur 120x80 mm.
    Beyan ettiğiniz plaka boyu bununla uyuşuyor mu?

Eskiden bu, **7.2 saniyelik bir ölçümün sonunda** sebebi söylenmeyen bir
`plaka_yok` idi. Kapatılan boşluk `arayuz/form.py:17-19`'da yazılıydı:
*"0.12 yerine 12 yazılırsa ... sebebi operatöre hiç anlatılmaz."*

Karenin süreç sınırından geçme bedeli ayrıca **ölçüldü**: 640×480×3 =
921 600 bayt, turşulama + çözme **0.05 ms** (20 koşunun medyanı). Aynı karenin
RENDER EDİLMESİ 565 ms (§8), yani taşıma üretimin **%0.01'i**. Paylaşımlı
bellek ve JPEG sıkıştırma bu yüzden reddedildi: ikisi de çözdüklerinden çok
sorun getirirdi.

#### Ayrı süreçte log ve eleme sayaçları (ölçüldü 2026-09-25, Faz 18 PR 6)

**Çocuk süreç logging durumunu miras ALMIYOR.** `spawn` ile doğan süreçte
kök logger boş; taze yorumlayıcıda ölçüldü:

| Ne | Değer |
|---|---|
| Kök logger handler sayısı | **0** |
| Kök logger seviyesi | **30 (WARNING)** — `lastResort`'un seviyesi |
| INFO geçiyor mu | **hayır** |
| DEBUG geçiyor mu | **hayır** |
| WARNING geçiyor mu | evet, ama biçimsiz (zaman damgası ve kaynak adı yok) |

Yani `arayuz/olcum_sureci.kos` içinde `loglama.kur(...)` çağrılana kadar,
öğretme penceresinden koşan ölçümün bütün INFO telemetrisi sessizce
düşüyordu — üstelik operatörün fiilen kullandığı yol orası.

Kabul testi gerçek süreçle koşuldu (pencere + gerçek kol + gerçek kamera,
bir önizleme isteği). `logs/<tarih>.log` içinde iki pid **kronolojik olarak
yan yana**:

```
13:21:39 INFO pid=80156 arayuz.isci olcum_sureci_hazir kurulus_s=0.086
13:21:39 INFO pid=80158 sim.pybullet_driver poz_git konum_m=[0.112,0,0.19]
13:21:40 INFO pid=80158 vision.plaka_dedektoru delik_elemesi kontur=8 ... kabul=6
13:21:40 INFO pid=80158 yetenek.ogretme onizleme_karesi_alindi poz=tarama_merkez
13:21:40 INFO pid=80156 arayuz.isci onizleme_hazir plaka=True delik_adayi=6
```

Çocuk süreçten gelen dokuz INFO satırının tamamı, bu PR'dan önce hiç
yazılmıyordu.

**Delik eleme kapıları.** Bozulmamış sahnede, `app/olcum.py --tur 10`, kare
başına (on turda da aynı):

| Kapı | Adet |
|---|---|
| Ham kontur | 8 |
| Alan süzgeci | **2** |
| Kırpılmış leke | 0 |
| Ağırlık merkezi yok | 0 |
| Projeksiyon hatası | 0 |
| Kabul | **6** |

Sayılar hiçbir eşiğe girmiyor; §3 rakamları eklenmeden önceki hâliyle bit
düzeyinde aynı (243 satırlık ham döküm, `diff` boş).

**Test kümesinin ikiye ayrılması.** `pytest -m "not agir"`:

| Küme | Test | Süre |
|---|---|---|
| Tam takım | 577 | **64.5 s** |
| Hızlı (`not agir`) | 440 | **11.3 s** |
| Ağır (`agir`) | 137 | 53.3 s |

#### Durdurma gecikmesi (ölçüldü 2026-09-24, Faz 18 PR 5)

Öğretme ölçümü artık durdurulabiliyor. Ölçülen, gerçek süreç + gerçek kol +
gerçek kamera ile: "Durdur"a basıldıktan **sonucun gelmesine** kadar.

| Ne | Süre |
|---|---|
| Kapı yalnız hareket döngüsünde yoklanırken | **1.204 s** |
| Kare döngüsünde de yoklanınca (beş farklı an) | **0.052 · 0.219 · 0.333 · 0.465 · 0.498 s** |
| Durdurmadan sonraki ilk önizleme | **0.683 s** (`kurulus_s` 0.09 — aynı süreç) |

İlk satır bir kusurun ölçüsü: `yetenek/bekleme.py` yalnız HAREKET
beklemelerinin içinde yokluyor ve kare almak hareket değil. Poz başına dört
kare ~2.4 saniye sürüyor, yani durdurma ancak bir sonraki poz geçişinde
yakalanıyordu. Yoklama kare döngüsüne de konunca gecikme **20 kat** düştü.

Kalan gecikme bir kusur değil sınır: `getCameraImage` çağrısının ORTASINDA
kapı yoklanamıyor ve 640×480 bir kare 565 ms sürüyor (§8). Dağılım tam bunu
gösteriyor — gecikme, basıldığı andaki karenin KALANI. Üst sınır bir kare.

**Yumuşak durdurmanın asıl kazancı gecikme değil, bağlantının yaşaması.**
Eskiden tek çıkış `terminate()` idi: kol bağlantısı ölüyor, bir sonraki istek
kurulumu yeniden ödüyordu. Şimdi durdurmadan sonraki önizleme 0.683 s ve
`kurulus_s` değişmiyor — yani aynı çocuk süreç. Operatörün gerçek kalıbı
zaten bu: durdur, beyanı düzelt, yeniden dene.

#### §2 madde 8'in uçtan uca ölçüm protokolü (2026-09-09 itibarıyla AÇIK)

Tabloda duran 7.3 s **sistemin payıdır**: kol üç tarama pozuna gidip 12 kare
alıyor. Maddede söz verilen ise başka bir şey — *"programcılık bilmeyen bir
operatör 10 dakikada yeni parçayı sisteme tanıtabilmeli."* O sayı bugüne
kadar hiç ölçülmedi ve **yazılımla ölçülemez**: gerçek bir parçayı kumpasla
ölçen bir insan gerekiyor. Uydurulmuş bir sayı maddeyi kapatmaz, belgeyi
bozar.

Ölçümü yapacak kişi için hazır olan:

1. `.venv/bin/python app/panel.py --tur 5` ile seansı başlat, `d` ile durdur.
2. **Kronometreyi burada başlat.** `t` — öğretme penceresi açılır.
3. Parçayı kumpasla ölç, alanları doldur (mm ve derece — çevirme yok), **Ölç**.
4. Onay ekranında delik konumlarına ve tiplerine bak, **Kaydet**.
5. **Kronometreyi durdur.** Aynı süre loga da düşer, kronometre yalnız
   kontrol içindir:
   `ogretme_arayuz_kaydetti … arayuz_suresi_s=`

Kumpasla ölçme süresi bu sayıya DAHİLDİR ve asıl darboğaz odur; ekranın payı
scriptli koşuda 7.5 s çıkıyor.

Sayı 10 dakikanın altındaysa §2 madde 8'in *(yarım)* işareti kalkar; üstündeyse
**neyin uzun sürdüğü** yazılır — düzeltilecek yer orasıdır.

Bugün sayılabilen fark şu kadarı:

| | komut satırı | arayüz |
|---|---|---|
| yazılan | 159 karakterlik komut, 7 bayrak, 8 sayı | 9 alan |
| birim | metre ve radyan — operatör kumpastan çevirir | **milimetre ve derece** |
| terminal | şart | yok |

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

### Durum makinesi — İKİ TANE, ve ayrımı Faz 11'de ölçülerek bulundu

```
seans  (app/seans.py)    KAPALI → KALIBRASYON → HAZIR → CALISIYOR ⇄ DURDURULDU → HATA
sürücü (driver/base.py)  KAPALI → HAZIR → CALISIYOR → HATA
```

Yukarıdaki altı durumlu makine 2026-08-17'den beri belgede duruyordu ve
`driver/base.py`'deki `DurumKodu` onun karşılığı sayılıyordu. **Faz 11'de
sayıldığında altı durumun ikisinin kodun hiçbir yerinde ATANMADIĞI görüldü:**
`KALIBRASYON` ve `ACIL_STOP` yalnız tanımlandıkları satırda geçiyordu.

Ayrım düzeltme değil, doğrunun bulunmasıydı: **kalibrasyon bir sürücü durumu
değil bir seans durumudur.** Sürücü kalibre edildiğini bilmez, bilmesi de
gerekmez — donanım bağımsızlık sınırının altında öyle bir kavram yok. Sürücü
kendi dört durumunu korudu; Faz 14'te MCU firmware'inin uygulayacağı sözleşme
büyütülmedi.

Panel ikisini **ayrı satırda** gösterir. Ayrı olmaları gerekiyor: seans
`DURDURULDU` iken sürücü `HAZIR`'dır — kol komut kabul eder ama operatör
istemiyor — ve bu ayrım "kol neden kıpırdamıyor" sorusunun cevabıdır.

**`ACIL_STOP` tanımda durur ve yazılımdan ASLA atanmaz.** Acil stop
donanımsaldır (§5 elektronik şartnamesi, §13); `driver/base.py`'nin `dur()`
açıklaması da bunu söyler. Operatörün durdurma tuşu `DURDURULDU`'ya götürür.
Yazılımın oraya geçebilmesi, olmayan bir donanım korumasını varmış gibi
göstermek olurdu. Durum tanımda kalıyor çünkü gerçek hücrede acil stop zinciri
bir geri besleme hattı olacak (Faz 13) ve o gün oraya DIŞARIDAN gelinecek.

`HATA`'dan çıkış yalnız `KAPALI`'yadır: aşağıdaki tablo ölümcül hata için
"dur ve kilitlen" diyor ve bir tuşla `HAZIR`'a dönülebilseydi o söz tutulmamış
olurdu.

Her geçiş loglanır. İzinsiz geçiş istisna yükseltir, sessizce yok sayılmaz:
panel gerçekte olmayan bir durumu gösterirse operatörün gördüğü ile kolun
yaptığı ayrışır ve ekranın var oluş sebebi çöker.

### Hata sınıfları

| Sınıf | Örnek | Tepki |
|---|---|---|
| Kurtarılabilir | Parça tutulamadı, tespit edilemedi | Tekrar dene, sonra atla |
| Müdahale gerektiren | Tepsi boş, IK çözüm yok | Operatöre sor |
| Ölümcül | Haberleşme koptu, limit aşıldı | Dur ve kilitlen |

Sanayi yazılımında kodun yarısı hata yönetimidir. Sonradan eklenecek bir şey değildir.

**Bu tablo Faz 11'e kadar kodda YOKTU** (§10): bütün sebepler tek düzlemdeydi
ve hepsine `atla_devam_et` uygulanıyordu, yani "müdahale gerektiren" sınıfı
fiilen "atla ve devam et" demekti. Şimdi `yetenek/hatalar.py` sınıflandırmayı
**tariften** okur (`config/senaryo/*.yaml` → `senaryo.hata_siniflari`), koda
gömmez: hangi hatanın operatörü çağıracağı işten işe değişir. Aynı
`carpisma_riski` bir işte "atla, sonra bakarız", başka işte "kimse kola
dokunmasın, gel bak" demektir.

Müdahale sınıfında operatöre dört seçenek sunulur: `yeniden_dene · atla ·
turu_bitir · durdur`. Yeniden deneme tarifle sınırlıdır
(`azami_yeniden_deneme`, yukarıdaki "iki kez olmadıysa" cümlesinin karşılığı).
Tarifte adı geçmeyen sebep kurtarılabilir sayılır ve bir test tarifteki her
sebebin kodda gerçekten var olduğunu doğrular — yazım hatası sessizce o sınıfa
düşerdi.

~~**AÇIK KALAN BOŞLUK:** tablo kurtarılabilir sınıf için "tekrar dene, sonra
atla" diyor; kod yalnız atlıyor, tekrar denemiyor.~~ **KAPATILDI 2026-09-09**
(`senaryo.azami_otomatik_deneme`, varsayılan 1). Sayaç operatörün "yeniden
dene" hakkından AYRI tutuluyor. §3 yeniden koşuldu ve sayılar DEĞİŞMEDİ —
sebebi ölçüldü: bugünkü koşuda hiç kurtarılabilir hata çıkmıyor (300/300
başarılı), yeniden deneme yolu bir kez bile tetiklenmiyor. Doğruluğu
testle sabitlendi (sahte kol ilk inişte düşüp ikincisinde tutuyor);
simülasyon bunu ölçemez çünkü belirlenimcidir.

**ÖLÜMCÜL SINIFIN "KİLİTLEN"İ 2026-09-21'DE UYGULANDI.** Tablo 2026-08-17'den
beri "dur ve kilitlen" diyordu; kod bunun yalnız YARISINI yapıyordu.
`yetenek/dolasma.py` ölümcül sebepte hedef döngüsünü kırıyordu — doğru — ama
`yetenek/cevrim.py` yalnız `operator_durdurdu` için erken dönüyor, ölümcül
sebepte düşüp `tur_sonunda_baslangica_don` ile **kolu hareket ettiriyor** ve
turu `tamamlandi=True` diye bildiriyordu. `app/panel.py` de onu HAZIR sayıp
**bir sonraki tura giriyordu**. Yani haberleşme koptuğunda sistem koşmaya
devam ediyordu.

Artık tur ölümcül sebepte `olumcul=True` ile kesiliyor, başlangıca dönüş
YAPILMIYOR (dönüş bir harekettir ve ölümcül hata "artık bu kola komut verme"
demektir) ve panel seansı HATA'ya alıp çıkıyor — HATA'dan çıkış yalnız
KAPALI'ya olduğu için "kilitlen" sözü gerçekten tutuluyor.

**Aynı gün bulunan ikinci kusur:** durum makinesinde **HAZIR → HATA geçişi
yoktu**. Tur bittiğinde seans HAZIR'a geçiyor; sonrasında bir `SurucuHatasi`
düşerse panel HATA'ya geçmek ister ve `GecersizGecis` fırlayıp **özgün hatayı
maskeliyordu** — operatör gerçek sebep yerine durum makinesi hatası görürdü.
"Kilitlen" sözü HATA'dan ÇIKIŞIN kısıtlı olmasıyla tutulur, girişin
kısıtlanmasıyla değil.

### Kaçınılacak kalıplar

- Uygulama kodunda sabit koordinat — `git(0.3, 0.2, 0.1)` yazdığınız an ikinci müşteride kodu forklamışsınız demektir
- Görüntü kodunun robotu tanıması — dedektör "sonra kol şuraya gitsin" bilgisi içermez
- Robot kodunun parçayı tanıması — sürücü hangi ürünü işlediğini bilmez
- Müşteri başına kopyalanan depo — `musteri2/` klasörü açıyorsanız mimari çökmüştür
- Küresel değişkenler ve tek büyük dosya

---

## 5. Donanım

### Kol şartnamesi

> **Faz 8'in kapanış belgesi** (§12, Faz 0 belgesi #1). 2026-09-05'te yazıldı.
>
> **Buradaki her sayı ÖLÇÜM ya da TÜRETMEDİR, hedef değil.** §10'un kuralı:
> *"bugünkü ölçümler hedef değil, başlangıç noktası olarak girer."* Gerçek
> kol basıldığında hepsi yeniden ölçülür (Faz 16) ve bu tabloya **yeni sütun**
> eklenir; buradaki sayılar silinmez.
>
> Sayıların hepsi **simülasyondandır**. Boşluk, esneme, sürtünme ve ısıl kayma
> modellenmiyor (§8) — yani basılmış kolun tam olarak zayıf olduğu her şey.
> Hassasiyet ve çevrim satırları gerçek kolda kötüleşecek; erişim ve yük
> satırları geometrik/statik oldukları için daha az oynayacak.

| Ölçüt | Değer | Nereden geldiği |
|---|---|---|
| **Erişim** (omuz → tool0) | **0.376 m** | Türetildi, seçilmedi: görev zarfı → kamera bakış mesafesi → TCP nokta bulutu → taban yerleşimi → uzuv boyları (`app/tasarim_turet.py`) |
| Uzuvlar | kaide 0.150 · üst kol 0.153 · ön kol 0.153 · bilek 0.070 m | Aynı türetme; `tests/test_tasarim.py` sürüklenmediğini doğrular |
| Eksen sayısı | **5** (J4 pitch + J5 roll) | 6 eksen bir flanş eklentisi değil, bilek modülü değişimidir (`config/kol_tasarimi.yaml`, `kol.bilek`) |
| **Yük** — flanşta takılı alet | 0.09 kg (vidalama ucu) | `config/tools/vidalama_ucu.yaml` |
| **Yük** — azami ek yük, görev zarfında | **0.20 kg** | J2 yerçekimi torku 131 gerçek duruşta ölçüldü; 0.20 kg'da 1.885 Nm, sürücü tavanı 2.0 Nm (marj 1.06x) |
| ~~**Yük** — azami ek yük, kuramsal en kötü duruşta~~ | ~~0.09 kg~~ | ~~Kol tam yatay uzanmışken 1.996 Nm — marj 1.00x~~ **Bu satır 2026-09-06'da düzeltildi, aşağıya bakınız: o duruşa ERİŞİLEMİYOR** |
| **Yük** — kamera braketi dahil, erişilebilir en kötü duruş | **2.252 Nm** | Tavan 2.0 Nm, **marj 0.888 — TAVANIN ÜSTÜNDE**. Braket (0.08 kg) modele girince ölçüldü; aşağıdaki tabloya bakınız |
| **Yük** — motorlar §5'in kendi kuralına göre yerleştirilince | **1.8409 Nm** (yalnız j3 geride) · **1.2641 Nm** (j3+j4+j5) | Marj **1.086** ve **1.582**. Bugünkü modelin 2.2534 Nm'si, aşağıdaki "Mekanik" bölümünün YASAKLADIĞI montajın torkudur (2026-09-07, aşağıya bakınız) |
| Tahrik | 2.5 Nm / 6.0 rad/s (eklem başına) | NEMA17 + 8:1 kayış varsayımı; `limitler.kuvvet_pay_orani` 0.80 ile sürücünün izin verdiği 2.0 Nm |
| ~~**Tahrik — J2 için ÖLÇÜLMÜŞ ALT SINIR**~~ | ~~3.5 Nm~~ | ~~Altında J2 doyuyor ve kol frenleyemiyor; tork bağlayıcı olmaktan 3.5 Nm'de çıkıyor~~ **Yeniden ölçüldü ve ÇÜRÜDÜ: 3.5 Nm bir eşik değil, sürekli bir eğrinin üstünde bir nokta (aşağıya bakınız)** |
| **Tahrik — J2, ÖLÇÜLEN BAĞIMLILIK** | Tork **bütün aralıkta bağlayıcı** | 2.0 Nm'de aşma 2.935 mm, 3.5 Nm'de 0.411 mm, 5.0 Nm'de 0.063 mm, 7.5 Nm'de ~0. **Diz yok, taban yok** (§3, 2026-09-06 yeniden ölçüm). Ne kadar tork alınacağı bir eşik değil **bütçe kararıdır** — Faz 12/13 |
| **Tahrik — J2, alt sınır olarak kullanılabilecek nokta** | 3.5 Nm'de **0.411 mm** aşma | Bütçenin (3.0 mm) %13.7'si. Bugünkü 2.0 Nm'de aynı süpürmede 2.935 mm (%97.8) ve 100 turluk ayrı ölçümde **3.571 mm — bütçenin TAMAMINDAN fazla**. Sayı bir öneri değil, seçimin bedelini gösteren ölçüm |
| **Tahrik — J2, ÖLÇÜLEN ORAN/BEDEL EĞRİSİ** | 12:1 → aşma **0.505 mm**, çevrim **+%2.9** · 16:1 → **0.122 mm**, **+%11** | Aynı motor, yalnız redüksiyon. **24:1'e kadar tarama hatası 0** — korkulan hız bedeli başarısızlık olarak GELMEDİ, çevrim süresi olarak geldi (2026-09-07 oran süpürmesi, aşağıya bakınız). Bugünkü 8:1'de aşma 2.935 mm, yani 2.0 mm'lik bastırma bütçesinin %147'si |
| **Hassasiyet** — bütçe | **3.0 mm** radyal | 12 mm delik − ~6 mm pim (§3) |
| ~~**Hassasiyet** — ölçülen toplam sapma~~ | ~~0.375 mm ort / 0.611 en kötü~~ | ~~100 tur / 300 iniş~~ **Cıvatalı temas düzeltilmeden önce ölçüldü, aşağıdaki satırla değişti** |
| ~~→ kol bileşeni~~ | ~~0.359 / 0.598 mm~~ | ~~Bütçenin %19.9'u — baskın bileşen~~ **"Baskın bileşen" ÇÜRÜDÜ (§3)** |
| ~~→ görüntü bileşeni~~ | ~~0.021 / 0.057 mm~~ | ~~Bütçenin %1.9'u~~ |
| **Hassasiyet** — ölçülen toplam sapma | **0.0498 mm ort / 0.5722 en kötü** | 100 tur / 300 iniş, sıfır başarısızlık; cıvatalı temas düzeltmesinden SONRA (§3, 2026-09-06) |
| → kol bileşeni | 0.0319 / 0.5553 mm | Ortalamada artık baskın DEĞİL; **en kötü durumu yine bu belirliyor** |
| → görüntü bileşeni | 0.0185 / 0.0493 mm | |
| **Hassasiyet** — bütçe kullanımı | ort. **%1.7**, en kötü **%19.1** | 3.0 mm bütçenin; ortalama 12 kat iyileşti, en kötü durum İYİLEŞMEDİ (§13 açık soru) |
| ~~**Çevrim süresi** — delik başına~~ | ~~6.81 s~~ | ~~3 hedef + tarama~~ |
| **Çevrim süresi** — delik başına | **6.69 s** | 3 hedef + tarama; doğrusal iniş 3.0 s, kalkış 3.0 s. Korumanın payı 61 ms (binde 9) |
| **Çevrim süresi** — tur başına | **23.2 s** | Tarama + 3 delik + başlangıca dönüş |
| Kartezyen izleme sınırı | **0.05-0.06 m/s** | Üstünde düz çizgi izlenemiyor; diz ölçüldü (§3). Çevrim süresinin bağlayıcı kısıtı budur |

#### J2 TORKU KAMERA BRAKETİYLE YENİDEN ÖLÇÜLDÜ (2026-09-06, Faz 10 adım 1c)

Kamera braketi 2026-09-06'ya kadar **hiçbir sahnede yoktu**: yalnız ölçüm
ikizinde, kütlesiz bir kutu olarak yaşıyordu. Yani şartnamenin yük tablosu,
kolun fiilen taşımak zorunda olduğu bir kütleyi hesaba katmıyordu. Braket
artık URDF'in bir uzvudur (`kamera_braketi`, tool0'a cıvatalı) ve kütlesi
**0.08 kg PASS-1 varsayımıdır** (29×29×55 mm modül + basılmış braket;
Faz 12'de CAD'den ölçülecek).

Ölçüm aracı **`app/tork_olcum.py`** — §5'in yük satırı daha önce ölçülmüştü
ama ölçen araç depoya girmemişti ve yeniden ölçmek için elde tekrarlanabilir
hiçbir şey yoktu. Araç görev zarfındaki 273 gerçek duruşu tarar; braketin
katkısını PyBullet'in ters dinamiği, **aletinkini açık bir nokta kütle terimi**
verir (alet bilinçli olarak URDF'te değildir). O terim uydurulmuş değil
sınanmıştır: braketin katkısı iki bağımsız yoldan hesaplanıp karşılaştırılır,
fark **1.96e-10 Nm**.

| Braket | Görev zarfı en büyük | Erişilebilir kuramsal en kötü | Marj (tavan 2.0 Nm) |
|---|---|---|---|
| 0.00 kg | 1.622 Nm | 1.959 Nm | 1.021 |
| 0.04 kg | 1.751 Nm | 2.096 Nm | **0.954** |
| **0.08 kg (bugünkü varsayım)** | **1.879 Nm** | **2.252 Nm** | **0.888** |
| 0.12 kg | 2.007 Nm | 2.391 Nm | 0.836 |

**Karar 2026-09-06: `azami_kuvvet_nm` DEĞİŞTİRİLMEDİ** (2.5 Nm kaldı). Motor ve
redüksiyon seçimi Faz 12/13'ün işidir; bugün değiştirmek ölçümü değil
varsayımı değiştirmek olurdu. Marjın 1.00x'ten 0.888'e düştüğü buraya
yazıldı — kararın dayanağı budur.

#### MOTORUN DURDUĞU YER MODELE GİRDİ — §5 KENDİ ŞARTNAMESİNİ İHLAL EDİYORMUŞ (2026-09-07, Faz 12 adım 0a)

Yukarıdaki bütün tork sayıları, **aşağıdaki "Mekanik" bölümünün yasakladığı bir
montajın** torkuymuş. `config/kol_tasarimi.yaml` her motoru nokta kütle olarak
**kendi ekleminin merkezine** koyuyordu; §5 "Mekanik" ise şunu şart koşuyor:

> Motorlar mümkün olduğunca **tabana yakın**, **kayış redüksiyonla** sürülür

İki cümle aynı belgede duruyordu ve biri diğerini ölçüyordu. Model, inşa
etmeye karar verdiğimizden **daha kötü** bir makineyi tarif ediyor ve farkın
bedeli Faz 13'te motor parasıyla ödenecekti.

Kaldıraç × ağırlık, ayar dosyasındaki kütlelerle (kol yatay uzanmışken):

| Motor | J2'ye uzaklık | J2'ye katkısı |
|---|---|---|
| j3 (0.28 kg) | 0.153 m | 0.420 Nm |
| j4 (0.10 kg) | 0.306 m | 0.300 Nm |
| j5 (0.10 kg) | 0.306 m | 0.300 Nm |

j5, j4 ile **aynı yerdedir** — j5'in eklem başlangıcı link_4'e göre sıfırdır.
İlk hesap onu 0.376 m'ye koymuş ve katkısını 0.369 Nm sanmıştı; URDF
okununca düzeltildi.

**ÖLÇÜLDÜ** (`app/tork_olcum.py --motor-yerlesimi`, 273 görev duruşu,
en kötü duruş ızgarası 13, braket 0.08 kg, alet 0.09 kg):

| Motor yerleşimi | Görev zarfı en büyük | Erişilebilir en kötü | Marj (tavan 2.0 Nm) |
|---|---|---|---|
| **kimlik — bugünkü model** | 1.8786 Nm | **2.2534 Nm** | **0.888 — TAVANIN ÜSTÜNDE** |
| j3 → j2 | 1.5087 Nm | **1.8409 Nm** | **1.086** |
| j3, j4 → j2 | 1.2571 Nm | **1.5525 Nm** | **1.288** |
| j3, j4, j5 → j2 | 1.0056 Nm | **1.2641 Nm** | **1.582** |

**Yalnız J3'ün motorunu omuza almak marjı tavanın altına indiriyor** (0.888 →
1.086) ve bunun için satın alınacak hiçbir şey yok: motor zaten alınıyordu,
yalnız başka yere cıvatalanıyor.

Sayılar iki bağımsız yoldan tutuyor: elle kaldıraç hesabı 1.833 / 1.533 /
1.232 Nm diyor, PyBullet'in ters dinamiği 1.841 / 1.553 / 1.264 — fark
0.03 Nm'nin altında. (Tam örtüşmemesi bekleniyor: yerleşim değişince
*aranan en kötü duruşun kendisi* de kayıyor.)

**KÜTLE TAŞINIYOR, YOK EDİLMİYOR.** `tests/test_urdf.py` toplam kütlenin
korunduğunu ve j3'ün motorunun link_3'ten çıkıp link_2'ye eklendiğini
doğruluyor. Bu testin işi bir hesabı değil bir SINIRI korumak: yerleşim
kolun neyi taşıdığını değil, nerede taşıdığını değiştirmeli. Toplam kayarsa
tork "iyileşmiş" görünür ama sebebi mekanik değil muhasebe olur.

**BEDELİ VAR ve peşinen yazılıyor.** J3'ü J2 çerçevesinden kayışla sürmek iki
ekseni **eşler** (paralelkenar etkisi: J2 dönünce J3 de döner). Ya avara
kasnakla mekanik olarak sıfırlanır ya da eklem eşlemesinde doğrusal bir
terimle karşılanır. Terim doğrusal olduğu için **kapalı form IK bundan
etkilenmez** (`kinematics/analitik.py`); karşılığı Faz 14'ün MCU eklem
eşlemesine yazılır. J4/J5'i uzaktan sürmek dirsekten iki kayış geçirmek
demektir ve tabloda ayrı satır olmasının sebebi budur — kolay olan J3'tür.

**BUGÜN AYAR DEĞİŞTİRİLMEDİ.** `motor_yerlesimi` kimlikte bırakıldı ve
mekanizma ölçüm değiştirmeden eklendi: kimlik yerleşimi eski URDF'i **birebir**
üretiyor, yani §3'ün bütün sayıları karşılaştırılabilir kalıyor. Hangi
yerleşimin seçileceği CAD'de paketlemeye bakar (Faz 12 adım 1) — bugün
seçmek ölçümü değil varsayımı değiştirmek olurdu (2026-09-06 ile aynı gerekçe).

#### TAHRİK ARTIK TÜRETİLİYOR — VE §5'İN TORK TABLOSU BİR BEDELİ GİZLİYORMUŞ (2026-09-07, Faz 12 adım 0b)

`azami_kuvvet_nm` (2.5) ve `azami_hiz_rad_s` (6.0) iki **bağımsız elle yazılmış**
sayıydı. Oysa ikisi de tek bir fiziksel seçimden gelir — motor ve redüksiyon —
ve **zıt yönde** hareket ederler: aynı motordan daha çok tork almak, aynı
oranda hız kaybetmektir. Ayrı sayılar olarak birbiriyle çelişen bir çift
yazılabiliyordu ve hiçbir şey itiraz etmezdi.

**Asıl mesele muhasebe değil, ölçümün kendisi.** §5'in tork süpürmesi
(`app/tork_dinamik_olcum.py`) yalnız `kuvvet_pay_orani`'nı tarıyor, yani
*"torku artırdım, aşma ne oldu"* diye soruyor. Gerçek bir makinede tork iki
yoldan alınır:

| Yol | Hıza etkisi | Bedeli |
|---|---|---|
| Daha büyük motor | yok | para, kütle, akım, ısı |
| Daha çok redüksiyon | **aynı oranda düşer** | sıfır para |

§5'in tablosu sessizce **birinciyi** varsayıyordu. İkincinin bedeli hiç
ölçülmedi — üstelik o bedelin **bağlayıcı olabildiği ölçülmüştü**: hız
2.0 rad/s iken (`hiz_pay_orani` 0.30 ile fiilen 0.6 rad/s) kol tarama
pozlarına 15 s'lik zaman aşımı içinde yetişemiyordu.

Tahrik artık motordan ve eklem başına redüksiyondan **türetiliyor**
(`kinematics/urdf_uret._tahrik_limitleri`):

```
kuvvet(j) = yuvarla(motor_tork_nm * reduksiyon[j])
hiz(j)    = min(yuvarla(2*pi * motor_azami_tur_s / reduksiyon[j]),
                azami_hiz_siniri_rad_s)
```

Aynı NEMA17 varsayımıyla (0.314 Nm, 10 tur/s) türetilen tablo:

| Oran | URDF effort | J2 tavanı (×0.80) | URDF velocity | Fiili hız (×0.30) |
|---|---|---|---|---|
| **8:1 (bugün)** | 2.50 Nm | **2.00 Nm** | 6.00 rad/s | **1.80 rad/s** |
| 10:1 | 3.10 | 2.48 | 6.00 | 1.80 |
| 12:1 | 3.80 | 3.04 | 5.20 | 1.56 |
| 16:1 | 5.00 | **4.00** | 3.90 | **1.17** |
| 20:1 | 6.30 | **5.04** | 3.10 | **0.93** |
| 24:1 | 7.50 | 6.00 | 2.60 | 0.78 |

**Yeni motor almadan 5 Nm'ye çıkılabiliyor.** §3'ün süpürmesi 5.0 Nm tavanda
aşmayı 0.063 mm ölçmüştü (bugünkü 2.0 Nm'de 2.935 mm). Bedeli hızdır ve
**bilinen kırılma noktası 0.6 rad/s**; 20:1 bize 0.93 bırakıyor — 1.6 kat
marj. Dar ama gerçek, ve **para harcanmadan ölçülebilir**. Adım 0c'nin işi
tam olarak bu tablonun son iki sütununu birleştirmek: her oran için hem aşma
hem tarama pozu zaman aşımı ölçülecek.

**MEKANİK SINIR KAYDA GEÇİYOR:** tek kademe kayışla ~6:1'in üstü zorlaşıyor
(GT2'de 20 → 120 diş zaten ⌀76 mm kasnak). 16:1 gibi oranlar **iki kademe**
ister. Ucuz planet redüktör seçenek değil — boşluğu 0.5-1.5°, §13'ün
türettiği sınır 0.076°.

**HIZ SINIRI ÖLÇÜLMEMİŞ BİR MARJDIR ve öyle işaretlendi.** Motordan türetilen
tavan 8:1'de 7.9 rad/s, ayarda yazan 6.0 — onun %76'sı. Aradaki farkın neyi
koruduğu hiç ölçülmedi. Kaldırılmadı; gerekçe §14'ün (2026-09-06)
`kuvvet_pay_orani` kararıyla aynı: ölçülmemiş bir güvenlik marjını ölçmeden
harcamak, simülasyonda kazanıp gerçekte kaybetmektir. Adım 0c onu
fiyatlandıracak. (10:1'in üstünde sınır zaten devre dışı kalıyor — orada
bağlayıcı olan motorun kendisi.)

**BUGÜN URDF DEĞİŞMEDİ.** Türetme bugünkü dosyayı **birebir** üretiyor
(0.314 × 8 = 2.512 → yuvarlanmış 2.5 Nm; 2π×10/8 = 7.9 → 6.0'a kırpılmış) ve
§3'ün 20 turluk ölçümü birebir aynı kaldı. Oran seçmek Faz 13'ün işi.

#### ORAN SÜPÜRMESİ — MOTORU SATIN ALAN TABLO (2026-09-07, Faz 12 adım 0c)

§5'in 2026-09-06 tork tablosu `kuvvet_pay_orani` ile koşulmuştu, yani torku
hızdan bağımsız gibi fiyatlıyordu. Bu süpürme **redüksiyonu** tarıyor: aynı
motor, tork ve hız birlikte değişiyor. Araç `--oran` ile koşuldu; oran URDF'in
kendi üreticisinden geçiyor (`kinematics/urdf_uret._tahrik_limitleri`), yani
ikinci bir tahrik modeli yok.

**20 tur / 60 iniş, `kuvvet_pay_orani` 0.80 sabit, her oran için ayrı sahne:**

| Oran | J2 tavanı | URDF hızı | Fiili hız (×0.30) | J2 doyum | Aşma ort. | **Aşma en derin** | Oturmuş en derin | **Tur süresi** | Tarama hatası |
|---|---|---|---|---|---|---|---|---|---|
| **8:1 (bugün)** | 2.00 Nm | 6.0 rad/s | 1.80 | %21.95 | 0.810 mm | **2.935 mm** | −0.668 mm | **22.25 s** | 0 |
| 10:1 | 2.48 | 6.0 | 1.80 | %12.38 | 0.367 | 1.415 | −0.346 | 22.16 s | 0 |
| 12:1 | 3.04 | 5.2 | 1.56 | %5.15 | 0.130 | **0.505 mm** | −0.0002 | **22.89 s** | 0 |
| 16:1 | 4.00 | 3.9 | 1.17 | %0.91 | 0.003 | **0.122 mm** | −0.0002 | **24.75 s** | 0 |
| 20:1 | 5.04 | 3.1 | 0.93 | %0.10 | 0.000 | 0.0002 | −0.0002 | 26.70 s | 0 |
| 24:1 | 6.00 | 2.6 | 0.78 | %0.00 | 0.000 | 0.0002 | −0.0002 | 28.53 s | 0 |

**BİRİNCİ SONUÇ: KORKULAN HIZ BEDELİ BİR BAŞARISIZLIK OLARAK GELMEDİ.**
24:1'e kadar hiçbir oranda tarama hatası yok, hiçbir tur yarıda kalmadı.
Bilinen kırılma noktası 0.6 rad/s idi (fiili hız); 24:1 bize **0.78** bırakıyor —
sınıra en yakın satır bu ve o bile geçiyor. Yani "redüksiyonla tork almak
hızdan olmak demektir" doğru, ama **bu görevde hız bağlayıcı değil.**

**İKİNCİ SONUÇ: BEDEL ÇEVRİM SÜRESİ OLARAK GÖRÜNÜYOR.** 22.25 → 28.53 s
(+%28) en uçta. Ölçümün kendi iç sağlaması var: 8:1 ve 10:1'de hız sınırı
(6.0 rad/s) bağlayıcı olduğu için URDF hızı **aynı**, ve tur süresi de aynı
çıkıyor (22.25 / 22.16 s, %0.4 fark). Yani bu sütun gerçekten hızı ölçüyor,
torku değil.

Sürenin çoğu zaten motorun değil **kartezyen izleme sınırının** işi (iniş
0.021 m/s, §3); artış serbest hareketlerden geliyor — tarama pozlarına gidiş
ve başlangıca dönüş.

**ÜÇÜNCÜ SONUÇ: SEÇENEKLER ARTIK FİYATLI.**

| Oran | Aşma | Bastırma bütçesine göre (2.0 mm) | Çevrim bedeli |
|---|---|---|---|
| 8:1 (bugün) | 2.935 mm | **%147 — BÜTÇEYİ AŞIYOR** | — |
| 12:1 | 0.505 mm | %25 | **+%2.9** |
| 16:1 | 0.122 mm | %6 | +%11 |
| 20:1 | ~0 | ~%0 | +%20 |

**12:1 neredeyse bedava** ve bastırmayı bütçenin içine sokuyor. 16:1 dört kat
daha marj veriyor ve bedeli hâlâ %11. **Hiçbiri yeni motor gerektirmiyor.**

**KARAR VERİLMEDİ, AYAR DEĞİŞTİRİLMEDİ.** Oran seçimi Faz 13'ün işi ve
bugün seçmek ölçümü değil varsayımı değiştirmek olurdu. Ayrıca bu tablo
oranın **tek** boyutunu ölçüyor; seçimi etkileyen ve burada ölçülmeyen
üç şey daha var:

1. **Çıkış çözünürlüğü.** Tam adım açısı çıkışta 1.8°/oran. 8:1'de 0.225°,
   yani 0.376 m kaldıraçta **1.48 mm** — 3.0 mm'lik bütçenin yarısı. 16:1'de
   0.74 mm. Bu, torktan bağımsız ikinci bir oran gerekçesidir ve ölçülmedi.
2. **Motor akımı ve ısı.** 2.25 Nm'yi 8:1 ile tutmak motordan 0.281 Nm ister,
   NEMA17 tutma torkunun %60-70'i — sürekli. 16:1'de %30. §13'ün ısıl
   deformasyon riski doğrudan buradan besleniyor; ölçümü Faz 12 adım 1'de.
3. **Yansıyan atalet.** Yük ataleti motora 1/oran² ile yansır; yüksek oran
   dinamik denetimi kolaylaştırır.

**MEKANİK SINIR:** tek kademe kayışla ~6:1'in üstü zorlaşıyor (GT2'de
20 → 120 diş zaten ⌀76 mm kasnak). 12:1 ve üstü **iki kademe** ister.
Ucuz planet redüktör seçenek değil — boşluğu 0.5-1.5°, §13'ün türettiği
sınır 0.076°. Paketlemenin bedeli Faz 12 adım 1'in CAD'inde çıkacak ve
oran seçimi ancak o zaman kesinleşir.

**8:1 SATIRI KONTROL KOŞUSUDUR** ve §5'in 2026-09-06 tablosunu birebir
üretiyor (doyum %21.9, aşma 2.935 mm, oturmuş −0.668 mm). Yani araca eklenen
oran ekseni eski ölçümü bozmamış.

#### ARACIN VARSAYILAN IZGARASI §5'İN SAYISINI ÜRETMİYORMUŞ (2026-09-07)

Yukarıdaki ölçümler koşulurken taban 2.2432 Nm çıktı, oysa §5 **2.252** yazıyor.
Kontrol koşusu yapıldı (§12 kuralı): `HEAD`'in kodu ve `HEAD`'in ayarıyla da
2.2432 çıkıyor — yani sapma Faz 12'nin değişikliğinden değil.

Sebep: en kötü duruş bir **ızgara taramasıyla** aranıyor ve seyrek ızgara en
kötü duruşu ıskalayıp torku olduğundan KÜÇÜK raporluyor.

| `--en-kotu-izgara` | Erişilebilir en kötü | Marj |
|---|---|---|
| 9 (eski varsayılan) | 2.2432 Nm | 0.892 |
| **13 (yeni varsayılan)** | **2.2534 Nm** | **0.888** |
| 17 | 2.2512 Nm | 0.888 |
| 21 | 2.2522 Nm | 0.888 |

13'ten sonra sayı 0.002 Nm'lik bir bantta duruyor. Varsayılan 13'e çekildi.
Bu bir kalite iyileştirmesi değil: **aracı, belgenin ondan üretildiğini
söylediği sayıyla yeniden buluşturuyor.** Eski varsayılanla koşan biri 2.2432
görür, §5'e bakar ve "bir şey kaymış" derdi — oysa kayan yalnızca aramanın
çözünürlüğüydü. Bu, §5'in daha önce iki kez kaydettiği hata sınıfının üçüncü
örneğidir: *ölçen aracın kendisi ölçümün parçasıdır.*

#### §5'in "tam yatay" duruşu ERİŞİLEMEZ ÇIKTI

Eski satır kuramsal en kötüyü "kol tam yatay uzanmışken 1.996 Nm" diye
veriyordu. Tam yatay, `q3 = 0` demektir ve **j3'ün limiti 0.5516 rad'da
başlar** — kol o duruşu alamaz. O duruşta ölçülen tork 2.022 Nm (yani eski
sayı doğruydu), ama kolun gidebileceği en kötü duruş ayrı bir sorudur ve
aranarak bulunur: braketsiz **1.959 Nm**, braketli **2.252 Nm**.

Araç j1'i taramaz ve bu bir varsayım değildir: yerçekimi z eksenindedir, J2
ekseni j1 ile birlikte döner, yani tork j1'den bağımsızdır. Ölçülerek
doğrulanıyor — üç farklı j1'de fark **tam olarak 0.000 Nm**.

**Şartnamedeki tek "hedef" satırı yok ve bu bilinçli.** Müşteri şartnamesi
yazılmadan hedef koymak, ölçülen sayıyı hedef ilan etmek olurdu — o da
tanımı gereği her zaman tutar. Bağlayıcı hedefler ilk gerçek işte belirlenir;
bu tablo o pazarlığın **başlangıç noktasıdır**.

**Üç sayı bağlayıcı kısıt olarak zaten kullanılıyor:**

1. **Erişim bir çıktıdır, girdi değil.** Parça küçülünce erişim de küçüldü
   (0.614 → 0.376 m). Yeni bir parça için kol yeniden boyutlandırılır;
   `app/tasarim_turet.py --parca` tam bunun için var.
2. **Yük marjı 1.00x'tir ve bu dar.** Kol kendi aletinden başka hiçbir şey
   taşıyamaz. 6 eksenli bileğe geçilirse J2 torku 2.25 Nm'ye çıkar ve marj
   negatife düşer — o gün yerçekimi dengeleyici (aşağıda, "Mekanik")
   pazarlık konusu olmaktan çıkar.

   **O marjın bedeli 2026-09-06'da ÖLÇÜLDÜ ve kâğıt üstünde kalmadı.** J2,
   iniş süresinin %56'sında tork sınırında; kol kendi ağırlığını tutmaya
   torkunun neredeyse tamamını harcadığı için inişi frenleyemiyor ve uç
   plakaya **2.5 mm bastırıyor** — 3.0 mm'lik bütçenin %83'ü. Tork
   bağlayıcı olmaktan **3.5 Nm**'de çıkıyor (aşma 0.897 mm'de doyuyor,
   fazlası bir şey kazandırmıyor). Yani şartnamenin dar marjı yalnız
   "yük taşıyamaz" demek değil, **konum doğruluğunu doğrudan yiyor.**
   Faz 12/13'te motor ve redüksiyon seçilirken bağlayıcı sayı budur.

   Bugün `kuvvet_pay_orani` 0.80'den 1.00'e çıkarılarak 2.493 → 1.283 mm
   kazanılabilirdi ve BİLİNÇLİ OLARAK YAPILMADI: o oran motorun anma
   torkunda sürülmemesi için var (step motor anma torkuna yakın adım
   kaçırır) ve neyi koruduğu hiç ölçülmedi. Ölçülmemiş bir güvenlik marjını
   1.2 mm için harcamak, simülasyonda kazanıp gerçek kolda kaybetmektir.
3. **Çevrim süresini tahrik değil KONTROL sınırlıyor.** Doğrusal izleme dizi
   0.05-0.06 m/s ve sebebi tork değil, eklemler arası koordinasyon (§3).
   Aynı şey bastırmanın torktan gelmeyen kalanı için de geçerli: J2'ye
   sonsuz tork verilse bile **0.897 mm** duruyor ve bu, PyBullet'in
   POSITION_CONTROL'ünün basamak yanıtından geliyor — kolun fiziğinden
   değil. Bilinçli olarak KOVALANMADI: gerçek kolda o döngü MCU'da olacak
   ve dinamiği bambaşka olacak; bugün kovalamak sonra atılacak bir katman
   yazmak olurdu.
   Gerçek kolda servo döngüsü MCU'da olacak ve eklemler tek bir
   enterpolatörle sürülebilecek; iyileşme oradan gelir, daha güçlü motordan
   değil.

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
| Arayüz | cv2 penceresi — `app/panel.py` (§14). **Faz 17'de sunum katmanı değişecek**: öğretme metin girişi ister, `cv2.waitKey` onu veremez. Ekran verisi `yetenek/ozet.py`'de sunumdan ayrı olduğu için değişen yalnız sunum olur | ☑ Faz 11 · ☐ Faz 17 |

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
  app/           uygulama mantığı, operatör paneli, ölçüm ve kalibrasyon araçları
  config/senaryo/  senaryo tarifleri (kod değil, yeteneklerin dizilimi)
  config/        robot.yaml, cell.yaml, parts/, calib/
  firmware/      STM32 kodu (Faz 14'te açılacak, bugün yok)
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
| 1 | URDF yüklenir | Her eklem doğru eksende, limitler mantıklı | ☑ (**kendi kolumuz**; `config/kol_tasarimi.yaml`'dan üretiliyor, `tests/test_urdf.py` sürüklenmediğini doğrular) |
| 2 | FK/IK doğrulaması | 1000 rastgele pozda geri hesaplama hatası kabul edilebilir | ☑ (kapalı formla yeniden ölçüldü 2026-09-05: konum en kötü **7e-5 mm**, **çözümsüz %0** her iki tohumlamada — §3) |
| 3 | Kinematik simülasyon sürücüsü | Uygulama kodu uçtan uca çalışıyor | ☑ |
| 4 | Fizik ve çalışma alanı | Hücre yerleşimi kararı verildi, çarpışma çalışıyor | ☑ (**Faz 10**, 2026-09-06: yerleşim kısıtı testle bağlandı, taşınabilir çarpışma modeli PyBullet'e karşı doğrulandı — 500 duruşta yanlış-temiz 0 — ve koruma `yetenek/` katmanına kondu; 100 tur / 300 iniş, 1000 harekette 0 ret) |
| 5 | Sanal kamera | Görüntü işleme donanım gelmeden geliştirilebiliyor | ☑ (sabit + uçta) |
| 5b | Model eşleştirme ve hedef listesi | Kimlik %100, hedef hatası 0 | ☑ |
| 6 | Uçtan uca senaryo | 100 ardışık denemede takılma yok | ☑ (100 tur / 300 iniş, 0 takılma) |
| 7 | Regresyon test seti | Her değişiklikte otomatik koşuyor | ☑ (GitHub Actions; **326 test**) |
| 8 | Donanım-döngüde test | Firmware uç senaryolarda güvenli davranıyor | ☐ |

### Simülasyonun sınırı

Boşluk, esneme, sürtünme ve ısıl kayma **modellenmez** — yani basılmış kolumuzun tam olarak zayıf olduğu her şey.

**Hassasiyet iddiaları simülasyondan değil, ölçüm düzeneğinden üretilir.**

Gerçek koldan ölçülen parametreler (kalibre uzuv uzunlukları, gerçek hızlanma limitleri, sürtünme) düzenli olarak modele geri yazılır. Bu döngü kurulmazsa simülasyon zamanla süslü bir animasyona dönüşür.

#### Sanal kamera YAVAŞ — canlı görüntü yok (ölçüldü 2026-09-07)

Soru şuydu: "kol iniyor ama ne PyBullet'ta ne operatör ekranında kamera
görüntüsü hareket etmiyor, normal mi?" Cevap: **kamerada arıza yok, hız
sınırı var.**

Önce arıza olmadığı gösterildi: kol 20 mm'lik adımlarla indirildiğinde kamera
her adımda tam 20 mm indi ve kare de değişti (kareler arası ortalama fark
3.17 → 4.06 → 5.21 → 6.36; plaka yaklaştıkça büyüyor). Kol da PyBullet
penceresinde **gerçekten hareket ediyor**: bir tur boyunca ölçüldü, sürenin
**%85'i akıyor**, tek uzun donma başta 1.76 s (tarama karesi + tespit).

Donuk olan **kamera görüntüsüdür** ve sebebi tek bir sayı:

| Çözünürlük | Kare süresi | fps | Piksel başına |
|---|---|---|---|
| 640×480 (bugünkü iş kamerası) | 565 ms | 1.8 | 1.84 µs |
| 320×240 | 143 ms | 7.0 | 1.87 µs |
| 160×120 | 37 ms | 26.7 | 1.95 µs |

Bir fizik adımı 0.107 ms, yani **bir kare = 5269 fizik adımı**. Operatör
ekranı bu yüzden turda bir kez çizilir ve gösterdiği kare taramada çekilendir.

**Donanım hızlandırma kurtarmıyor.** `ER_BULLET_HARDWARE_OPENGL` ölçüldü:
GUI'de 913 ms (tiny 1160 ms), DIRECT kipinde hiç devreye girmiyor (562 vs
565 ms — GL bağlamı yok). Maliyet piksel sayısıyla **doğrusal** ve piksel
başına süre üç çözünürlükte de aynı: bu saf yazılım rasterleştirmedir.

**Canlı görüntü teknik olarak mümkün ve şimdilik YAPILMADI.** 160×120'de 37 ms
(27 fps) yeterli olurdu, ama iş kamerasının çözünürlüğünü düşürmek dedektörün
girdisini değiştirir — piksel başına düşen mm iki katına çıkar ve §3'ün bütün
tabloları yeniden koşulmak zorunda kalır. Doğru çözüm, iş kamerasına
dokunmadan yalnız gösterim için ikinci bir düşük çözünürlüklü sanal kamera
eklemektir; gerektiğinde yapılacak iş budur.

**Gerçek hücrede bu sınır YOKTUR:** USB kamera 30 fps verir ve görüntüyü
üreten şey bilgisayarın rasterleştiricisi değil, sensörün kendisidir. Yani bu
sayılar simülasyonun sınırıdır, sistemin değil.

---

## 9. Ölçüm ve kalibrasyon

### Ölçüm düzeneği — ilk günden kurulur

Komparatör sabitlenir, tanımlı bir poza **aynı yönden 30 kez** gidilir, dağılım kaydedilir. Sonra farklı yönlerden gelinerek aynı test tekrarlanır; aradaki fark **boşluktur**.

Her mekanik değişiklikten sonra tekrarlanır. Sonuçlar aşağıdaki tabloya yazılır.

| Tarih | Değişiklik | Tekrarlanabilirlik | Boşluk | Not |
|---|---|---|---|---|
| | | | | |

Ayrıca **her seans başında 60 saniyelik kalibrasyon kontrol rutini** çalıştırılır: sabit işaretlere git, sapmayı ekrana yaz. Sapma büyümüşse mekanik oynamıştır — yazılımda hata aranmaz.

#### Kontrol rutini YAZILDI ve yakaladığı ÖLÇÜLDÜ (2026-09-06, Faz 11)

`app/kalibrasyon_kontrol.py`. Kalibrasyon gününde kaydedilmiş pozlara gidilir,
her pozda sabit işaret (satranç tahtası) görülür ve zincirden işaretin **dünya
pozu** hesaplanır:

```
işaret_dünyada = taban_dünyada · flanş_tabanda · kamera_flanşta · işaret_kamerada
                   (ayar)        (koldan)       (el_goz.yaml)     (solvePnP)
```

Bugünkü sonuç, referanstaki **aynı poza** ait sonuçla karşılaştırılır. Referans
`config/calib/kontrol_referansi.yaml`'dır, kalibrasyonla **aynı gün** yazılır
(`app/kalibrasyon_elgoz.py --yaz`) ve kontrolün **kendi ölçüm zinciriyle**
üretilir. Başka bir gün alınsaydı arada gerçekleşmiş bir kayma referansın
içine girerdi; başka bir kodla üretilseydi iki yol arasındaki fark ilk seansta
"kayma" diye raporlanırdı.

**Neden kol tekrarlanabilirliği değil.** "Poza git, komutlananla varılanı
karşılaştır" çok daha ucuzdur, kamera bile gerektirmez — ama braketin
oynamasını **göremez**: kol hedefine gitmeye devam eder, yalnız kamera başka
yere bakar. Yukarıdaki cümlenin yakalamak istediği arıza tam olarak budur.

**Yakaladığı ölçüldü.** Braketin oynaması, `el_goz.yaml`'daki ölçülmüş ofset
kaydırılarak taklit edildi:

| Enjekte edilen kayma | Kontrolün ölçtüğü | Sonuç |
|---|---|---|
| 0.00 mm | 0.000 mm | geçti |
| 1.00 mm | 1.000 mm | geçti (eşiğin altında) |
| 3.00 mm | 3.000 mm | **sapma büyüdü** |
| 5.00 mm | 5.000 mm | **sapma büyüdü** |

Ölçüm doğrusal ve yansız: enjekte edilen kayma birebir geri okunuyor. Dönme
için de ölçüldü — 10 mrad → 0.570 mm, 50 mrad → 2.852 mm.

**Bu tablo olmasaydı kontrolün geçtiği söylenemezdi.** Belirlenimci sahnede
referanstan hemen sonra koşulduğunda sapma 0.000 mm çıkıyor; o sayı tek başına
kontrolün bir şey ölçtüğünü değil, yalnız çökmediğini gösterir.

**Süre ölçüldü: 6 poz, 5.86 s** — 60 saniyelik bütçenin %10'u. Poz sayısı da
ölçümle seçildi: 10 mrad dönmede altı pozun sapması 0.543-0.583 mm arasında
(yayılma %7), yani fazla poz bilgi eklemiyor. Kalan %90 gerçek kola pay —
orada duruş salınımı ve kamera pozlama süresi var, simülasyonda ikisi de yok.

**Eşik uydurulmaz:** el-göz kalibrasyonunun kendi ölçülmüş saçılmasının katıdır
ve o sayı referans dosyasında durur. **Bilinen sınırı da yazıyoruz:** kat 3.0
ve o günkü saçılma 0.707 mm ile eşik 2.12 mm çıkıyor, yani 2 mm'lik bir kayma
fark edilmeden geçer ve §3'ün 3.0 mm'lik sapma bütçesinin üçte ikisini yer.
Doğru kat **simülasyondan çıkarılamaz** — kontrolün kendi tekrarlanabilirliği
burada 0.000 mm ve gerçek hücrede olmayacak; kat, gerçek kolda kontrol arka
arkaya koşulup kendi saçılması ölçüldüğünde yeniden türetilecek (Faz 16).

**Referans yoksa kontrol GEÇMEZ.** Durum `referans_yok` olur ve seans HAZIR'a
çıkmaz. Sessizce "tamam" demek, kalibre edilmemiş bir hücreyi kalibre saymak
olurdu — `common/kalibrasyon.py`'nin doktrini bu.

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
| 4 | Sürüm kontrolü, GitHub, CI | §8 adım 7; 326 test, CI yeşil | ☑ |
| 5 | Kalibrasyon araçları (iç parametre + el-göz) | §9; 0.204 mm · 1.055 mrad (32 kare, küçük makine) | ☑ |
| 6 | Öğretme modu | Öğretme doğruluğu 0.072 mm ort. (§3) | ☑ |
| 7 | Operatör ekranı | §2 madde 7; §14 (2026-09-04). **Faz 11'de arayüze dönüştü** — o gün yalnız okunurdu | ☑ |

Bu yedi faz **2026-08-17 ile 2026-09-05 arasında**, yaklaşık üç haftada bitti. Bu bir ölçümdür ama **kalan fazlara taşınmaz**: hepsi klavyeden çıkan, aynı dakikada test edilebilen iştir. Kart lehimlemek, parça basmak ve mekanik ayar aynı hızda gitmez — kargo, baskı süresi ve yeniden yapım yazılımda yoktur.

### Kalan iş, sırayla

| # | Faz | Süre | Dayanağı | Durum |
|---|---|---|---|---|
| 8 | Şartname + kendi URDF'imiz | 1-2 hafta | **Bitti 2026-09-05.** Şartname §5'te; URDF `kol_tasarimi.yaml`'dan üretiliyor | ☑ |
| 9 | Flanş/TCP düzeltmesi, §3 ölçümlerinin yeniden koşulması | 1 hafta | **Bitti 2026-09-05, Faz 8 ile birlikte.** IK kabulü TCP'ye taşındı; kalibrasyon pozları 5 eksenin kısıtına göre yeniden türetildi; §3 tabloları yeni satırlarla güncellendi | ☑ |
| 10 | Hücre yerleşimi ve çarpışma (§8 adım 4) | 1-2 hafta | **Bitti 2026-09-06.** Kaide yüksekliği zaten Faz 8'de türetilmişti (0.150 m); bu faz onu testle bağladı, kamera braketini modele soktu ve korumayı yazdı | ☑ |
| 11 | **Operatör arayüzü / kontrol paneli** | 2-3 hafta | **Bitti 2026-09-06.** Beş maddenin beşi de kapandı; `app/panel.py` tek kapı. Kapanış aşağıda | ☑ |
| 12 | Mekanik: kendi CAD'imiz, baskı, montaj | 7-11 hafta | **Tahmin, 2026-09-07'de güncellendi.** Adım 0 (yazılım, ~1 gün) bitti. "Hazır model seçimi" ÇIKTI: AR4 sınıfı taban alınmıyor, mekanizması alınıyor — gerekçesi §14. "Önce tek eklem, sonra kol" kararı tahmini 4-6'dan büyüttü | ◐ |
| 13 | Elektronik: kart, kablolama, güç, acil stop zinciri | 6-8 hafta | **Tahmin.** Kart dönüşü + revizyon; en belirsiz kalem | ☐ |
| 14 | MCU firmware ve haberleşme protokolü | 5-6 hafta | **Tahmin.** Faz 13 kartı olmadan sınanamaz | ☐ |
| 15 | Gerçek sürücü (`driver/`) + donanım-döngüde test (§8 adım 8) | 3-4 hafta | Sürücü arayüzü hazır (§4); iş uyum ve hata yönetimi | ☐ |
| 16 | Gerçek kolda kalibrasyon ve tekrarlanabilirlik ölçümü (§9) | 2-3 hafta | Araçlar hazır (Faz 5); ölçülecek olan mekaniğin kendisi | ☐ |
| 17 | **Öğretme arayüzü** — operatör yeni parça tipini ekrandan tanıtır | 2-3 hafta | **Tahmin.** §2 madde 8'in tutulmamış yarısı; kapsamı aşağıda | ☐ |
| 18 | Demo, video, teslim paketi | 2-3 hafta | Ekran yazıldı (Faz 7), kalan çekim ve paketleme | ☐ |

**Toplam kalan: 27-38 hafta — yaklaşık 6-9 ay.** Örtüşme yok, hepsi seri.
*(Düzeltildi 2026-09-08: özet satırları tablonun kendisiyle uyuşmuyordu —
"29-41" yazıyordu, açık fazların toplamı 27-38. Sebep, Faz 12 tahmini
2026-09-07'de 4-6'dan 7-11'e çıkarılırken özet satırlarının güncellenmemesi.)*

Bu toplamın dürüst okunuşu şudur: **Faz 12-14 (mekanik + elektronik + firmware) 18-25 hafta ile toplamın yarısından fazlası ve hiçbirinin süresi ölçülmedi.** O üç sayı eski ekip tablosundan devralındı; o tablo da ölçüme değil tahmine dayanıyordu. Tek kişide iki karşıt etki var — öğrenme yükü süreyi uzatır, koordinasyon yokluğu kısaltır — ve net etkisi ölçülmedi. İlk gerçek sayı çıktığında bu tablo güncellenir.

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

#### FAZ 11 KAPANDI — 2026-09-06

| Boşluk | Ne yazıldı |
|---|---|
| §4 arayüz katmanı | `app/panel.py` — operatörün tek kapısı; `app/ekran.py` saf çizim modülüne indi |
| §4 durum makinesi | `app/seans.py` — seans makinesi app katmanında, sürücününki yanında; ikisi panelde ayrı satır |
| §4 müdahale sınıfı | `yetenek/hatalar.py` — sınıflandırma tarifte, operatöre dört seçenek soruluyor |
| §9 seans başı rutini | `app/kalibrasyon_kontrol.py` — el-göz kayması, referansa karşı, 5.86 s |
| durdur / devam | `yetenek/kapi.py` + `yetenek/bekleme.py` — hareketin ORTASINDA |

**Teknik çekirdek planda bir döngüydü, dört çıktı.** `cevrim.bir_tur_kos()`
bloklayan bir çağrı ve bloklama tek yerde değildi: `yetenek/hareket.py`'de iki,
`yetenek/tarama.py`'de iki kopya. Faz 11'in ilk adımı bu yüzden yine bir
AYRIM oldu (Faz B ve C'deki gibi) ve kabul ölçütü de aynıydı — **yeniden
düzenleme ölçümü kıpırdatmamalı.** 20 turluk raporun her sayısı birebir aynı
çıktı ve fazın sonuna kadar öyle kaldı.

**Durdurma neden yeniden komutluyor.** `dur()` aktif komutu İPTAL eder
(driver/base.py); kaldığı yerden sürdürme diye bir şey yok. Bu yüzden "devam
et" hareketi baştan komutlar ve komutlamadan önce **çarpışma koruması yeniden
koşar**: durulan noktadan hedefe olan doğru, ilk taranan doğru değildir. İlk
taramanın sonucuna güvenmek, taranmamış bir yolu taranmış saymak olurdu.

**Operatör durdurması hata davranışını dinlemez.** Varsayılan
`atla_devam_et` sanayide doğrudur (bir deliğin tutmaması olağandır) ama
operatör durdurması bir arıza değil bir KARARDIR; uygulansaydı kol
durdurulduktan hemen sonra sıradaki deliğe giderdi.

**Kapının maliyeti ölçüldü:** tur başına 1370 yoklama, çağrı başına 60 ns —
koşunun %0.0004'ü. Kısma cv2 kapısındadır, yetenek katmanında değil; bedeli
gecikmedir ve `yoklama_araligi_s` kadardır (donanımsal acil stop bu gecikmeye
tabi değildir).

**Ekrana bakınca iki arıza çıktı** ve ikisi de kodu okuyarak değil, üretilen
PNG'ye bakarak bulundu:

1. Kalibrasyon kontrolünün masaya koyduğu satranç tahtası **orada kalıyordu**
   ve dedektör onu 10 sahte leke olarak görüyordu. Gerçek hücrede tahtayı
   operatör kaldırır; simülasyonda kaldıran yoktu — yani simülasyon gerçek
   hücrede olmayan bir bozulma üretiyordu.
2. Panel dolunca kalan satırları **sessizce düşürüyordu** ve uyarılar listenin
   sonunda olduğu için gizlenen ilk şey tam olarak operatörün görmesi gereken
   satırdı. Faz 11'in eklediği durum satırları bu hatayı erişilebilir hâle
   getirdi. Panel artık satır sayısına göre büyüyor ve yine de sığmıyorsa
   kaybın kendisi yazılıyor.

**Durdurma gerçek sürücüyle de gösterildi.** Testler sahte kolla koşuyor
(orada hareket sayaçla taklit ediliyor); güvenlik şartı olduğu için zincirin
tamamı simülatörle de denendi:

| Ne yapıldı | Sonuç |
|---|---|
| kesilmemiş tur | tamamlandı, 3 iniş |
| taramanın ortasında durdur | tur yarım, `operator_durdurdu`, 0 iniş |
| dolaşmanın ortasında durdur | tur yarım, 1/3 iniş — sıradaki deliğe GİDİLMEDİ |
| duraklat + devam | tur TAMAMLANDI, 3/3 iniş, uç kesilmemiş turla **aynı yerde (0.0000 mm)** |

Son satır duraklatmanın sonuca saydam olduğunu gösteriyor: koruma yeniden
koşup hareket yeniden komutlandığında kol aynı yere varıyor.

**Panel penceresi çevrim başlamadan açılır.** İlk yazımda `cv2.imshow` yalnız
tur sonunda çağrılıyordu, yani pencere ilk tur bitene kadar hiç açılmıyordu.
`cv2.waitKey` ancak açık bir pencere varken tuş yakalar — dolayısıyla **ilk
tur boyunca kol durdurulamıyordu** ve güvenlik şartı tam da en çok gerektiği
yerde tutmuyordu. Pencere artık bağlantıdan hemen sonra açılıyor ve kapının
her yoklamasında durum paneli tazeleniyor.

**Tazelenen şey yalnız durum panelidir, kamera karesi DEĞİL:** durum paneli
çizimi 0.66 ms, bir kamera karesi 565 ms (ölçüldü). Operatör ekranındaki
görüntü bu yüzden **taramada çekilen karedir** ve tur boyunca değişmez; kolun
hareketini canlı izlemek isteyen `--gui` ile PyBullet'in kendi 3B penceresini
açar. Sayıların tamamı ve neden canlı görüntü yapılmadığı §8 "Sanal kamera
yavaş" başlığında.

**Bu deneme bir arıza da buldu.** Temas beklemesi sırasında durdurulduğunda
kod, yorumunun söylediğinin aksine kolu güvenli yüksekliğe **çekmiyordu** —
alet delikte kalıyordu ve sonraki tur oradan başlayacaktı, yani tek bir
durdurma bütün çevrimi götürecekti. Düzeltildi; testi önce hatayı yakaladığı
doğrulanarak yazıldı. Diğer durdurma testleri bu yolu göremezdi çünkü
`temas_bekleme_s` orada sıfır ve bekleme döngüsüne hiç girilmiyor.

~~**Açık kalan:** §4'ün kurtarılabilir sınıfı "tekrar dene, sonra atla" diyor,
kod yalnız atlıyor.~~ **2026-09-09'da kapatıldı**; §3 yeniden koşuldu,
sayılar aynı kaldı (ayrıntı §3'te).

Test: **284 → 326**, CI yeşil.

### Faz 17 neden ayrı bir faz

**§2 madde 8 bir söz ve yarısı tutulmadı.** Belge diyor ki: *"Operatör yeni bir
plaka tipini 10 dakika içinde tanıtabilir."* §14 (2026-08-23) şartı daha da
netleştiriyor: *"tarif yazacak kişinin programcı olmaması gerekiyor."*

Bugün o iş şöyle yapılıyor:

```bash
.venv/bin/python app/ogretme.py --ad plaka_v2 \
    --boy 0.24 0.16 0.006 --cap 0.012 --derinlik 0.004 --tip delik_0=pim --olc
```

**12 bayraklı bir komut satırı**, ve `app/panel.py` onu hiç çağırmıyor. Faz 11
"bir seans altı betik gerektiriyor" boşluğunu kapattı ama kapsamı beş maddeydi
ve öğretme onlardan biri değildi — bilerek dışarıda bırakıldı (§10, Faz 11
kapsamı: "kalibrasyon ve öğretme kendi betikleri olarak kalır").

Yani ölçülen ile beyan edilen ayrışıyor: **beyan** "operatör 10 dakikada
tanıtır", **ölçülen** "12 bayraklı komut satırı yazmayı bilen biri tanıtır".

**Bu faz `cv2`'den çıkmayı zorunlu kılıyor ve sebebi teknik.** Operatörün
plaka boyunu, delik çapını, derinliği ve her deliğin tipini **yazması**
gerekiyor. `cv2.waitKey` tuş kodu döndürür; onunla kullanılabilir bir sayı
giriş alanı yapılamaz. Faz 11'de cv2 yetti çünkü orada girdi dört tuştan
ibaretti (durdur, duraklat, devam, çık); burada yetmiyor.

Kapı zaten bilinçli açık bırakılmıştı (§14, 2026-09-04): **ekran verisi
`yetenek/ozet.py`'de sunumdan ayrı tutuldu, böylece yeni bir sunum yazmak
mantığa dokunmayı gerektirmiyor.** Bu fazda yazılacak olan yeni sunum
katmanıdır, yeni sistem değil.

**Kapsam** — teknoloji tartışması değil, tek bir cümlenin karşılığı:
parça tarifinin ekrandan girilmesi · ölçülen delik konumlarının onaylanması ·
tarifin `config/parts/` altına yazılması · panelden tek tuşla açılması.

**Kapsam DIŞI: operatörün eşik ve ayar değiştirmesi.** Bu hiçbir yerde söz
verilmedi ve ucuz değil. §4'ün kuralı bütün ayarların `config/` altında,
sürüm kontrolünde durması; §3'ün her ölçümü **belirli bir ayar dosyasına**
bağlı. Operatör eşikleri ekrandan değiştirebilirse YAML makine tarafından
yazılır hâle gelir ve "ortalama sapma 0.037 mm" cümlesi hangi ayarla ölçüldüğü
bilinmeyen bir sayıya döner. Yapılacaksa önce değişikliğin KAYDI ve ölçümle
bağı tasarlanmalı — bu ayrı bir iştir ve fikir defterinde durur.

**Yeri neden burada.** Öğretme arayüzü donanım bağımsızlık çizgisinin
üstündedir, yani Faz 12-16 onu bozmaz. Demo ve teslimden (Faz 18) **önce**
gelmesinin sebebi teslim paketinin parçası olması: müşteriye "yeni parçayı
kendiniz tanıtırsınız" denecekse o akışın demo çekilmeden önce çalışıyor
olması gerekir.

#### Faz 17 nerede duruyor

- [x] **Adım 1 — öğretme çekirdeği komut satırından ayrıldı** (2026-09-08).
      Mantık `app/ogretme.py`'nin argparse'ına gömülüydü ve arayüz onu
      kopyalamadan çağıramazdı. Yeni modül `yetenek/ogretme.py`:
      `gecici_tarif` · `olc` · `yaz` **ayrı çağrılar** — arayüz araya
      operatörün ONAY ekranını koyacak, kapsamın ikinci maddesi budur.
      Ölçüm hiçbir şey yazmaz; yazmak ayrı bir karardır.
      `app/ogretme.py` ince bir bayrak okuyucusuna indi ve **davranışı
      değişmedi**: `tests/test_ogretme.py`'nin 22 testi *değiştirilmeden*
      geçiyor, kabul ölçütü buydu. Çekirdeğin karar yolları için 11 yeni
      test (`tests/test_ogretme_cekirdek.py`) render etmeden koşuyor —
      `tests/test_panel.py`'nin kalıbı.
      Ölçülen (aynı gün, `--olc`): 6 delik · 12 tur · saçılma 0.0247 mm ·
      doğruluk 0.034 mm ort / 0.136 mm en kötü · sistem süresi 7.1 s.
- [x] **Adım 2 — vizyon bug avı** (2026-09-08). Üç kusur da kapandı,
      gerekçeleri §14'te:
      **(a)** Görüntü/maske kenarına değen kontur artık reddediliyor. Ölçüldü:
      kırpılmış leke, alan süzgeci lekenin %63'ü kesilene kadar geçiriyordu ve
      merkezi **3.36 mm** kayıyordu — §3'ün toplam hata bütçesi kadar. Solidity
      hiç koruma vermiyordu (0.96-0.98), çünkü kesilmiş daire de dışbükeydir.
      **(b)** İki ölü ayar (`esikleme`, `dairesellik_bildir`) ya okunur ya
      silinir oldu; şema denetimi ters yöne genişletildi — `config/vision.yaml`
      içindeki HER anahtarın kodda bir okuyucusu olduğu sınanıyor.
      **(c)** Öğretilen tarif artık **elle düzenlenmeden** sahnenin parçası
      olabiliyor; eksik `simulasyon:` alanları `config/cell.yaml`'daki hücre
      varsayılanlarından geliyor. Adım 4'ün ("panelden tek tuşla aç") ön koşulu
      buydu.
      Ayrıca hiç koşulmamış `bulunamazsa_tum_goruntu` dalı ile **sıfırdan
      farklı mercek distorsiyonu** yolu teste bağlandı (`tests/
      test_dedektor_sentetik.py`, render etmiyor, 0.14 s). Distorsiyon bugüne
      kadar yalnız katsayıların sıfır olduğu durumda sınanmıştı; Faz 15'te ilk
      kırılacak yer orasıydı. Ölçülen: k1 = -0.10'da düzeltme uygulanınca
      0.16 mm ort / 0.26 en kötü, yok sayılınca **4.00 / 7.71 mm**.
      **Regresyon: sayılar değişmedi.** `app/olcum.py` 600 tespitte birebir
      aynı (0.047 / 0.197 mm, 0 kaçırılan); `app/senaryo.py --tur 20` birebir
      aynı (0.0366 / 0.5004 mm, 60/60 dokunuş, 6.65 s/delik).
      `config/parts/plaka_ogretilen.yaml` bayattı (eski 0.24x0.16 plakadan
      öğretilmişti, hücre 0.12x0.08 kullanıyor); yeniden öğretildi.
- [x] **Adım 3 — PySide6 öğretme penceresi** (2026-09-09). Yeni `arayuz/`
      paketi; **Qt yalnız orada**, `app/panel.py:15`'in cv2 için koyduğu
      kuralın aynısı. Üç sayfa: beyan formu → ölçüm → onay + kaydet.
      Karar veren mantık `arayuz/form.py`'de SAF durur ve PySide6 yüklü
      olmadan import edilir; testlerinin çoğu pencere açmadan koşar.
      Uçtan uca koşuldu (ekransız sürülerek): form → 7.3 s ölçüm → onay →
      `config/parts/<ad>.yaml`. Terminal görülmüyor, bayrak yazılmıyor.
      **Ölçüm ayrı SÜREÇTE koşuyor, iş parçacığında değil** — ve bu tahmin
      değil ölçüm: `QThread` ile arayüz yine donuyordu, çünkü PyBullet'ın
      yazılım oluşturucusu render boyunca GIL'i bırakmıyor. Olay döngüsünün
      kalp atışı (hedef 10 ms):
          QThread     92 atış · 100 ms'i aşan 12 blok · **6.56 s / 7.2 s bloklu**
          ayrı süreç  727 atış · 100 ms'i aşan **0** · **0.00 s bloklu**
      İkinci kazanç: ölçüm artık gerçekten İPTAL edilebiliyor; koşan bir iş
      parçacığı güvenle öldürülemez, süreç sonlandırılabilir.
      **Bağımlılık `PySide6-Essentials`, `PySide6` değil**: 106 MB'a karşı
      üstüne 450+ MB'lık `pyside6-addons` (QtWebEngine — gömülü Chromium,
      Qt3D, Charts, Multimedia). Hücre bilgisayarında hiçbiri koşmayacak.
      Python 3.9.6 ile kurulduğu ve `QT_QPA_PLATFORM=offscreen` altında
      QApplication açtığı sürüm sabitlenmeden ÖNCE doğrulandı.
      **Uçtan uca koşu bir hata yakaladı ve sessiz olanındandı**: açılır
      liste alfabetik sıralanınca varsayılan delik tipi `gecis` oluyordu
      (`hedef: false`), yani öğretilen plakada kol HİÇBİR deliğe gitmezdi ve
      hiçbir yerde hata görünmezdi — senaryo sessizce "0 dokunuş" derdi.
      Varsayılan ve katalog ayara taşındı, bekçi testi yazıldı.
- [x] **Adım 4a — panelden tek tuş** (2026-09-09). `config/cell.yaml →
      operator.tuslar.ogret` (`t`). Tuş YALNIZ kol durmuş hâlde
      (`devam_bekle`) kabul edilir; yoklama yolunda yok sayılır — çevrimin
      ortasında pencere açmak, operatörü kolu göremeden ekrana bakar hâlde
      bırakırdı. İkisi de testli.
      **Aynı süreçte açılıyor** ve bu ölçüldü, tahmin edilmedi: macOS'ta
      cv2 penceresi → `destroyAllWindows` → Qt `exec()` → yine cv2 penceresi
      → İKİNCİ Qt `exec()` sırası sınandı, beşi de çalıştı. Ayrı süreç
      ~2 saniyelik açılış bedeli ve iki taraf arasında durum taşıma demekti.
      **Öğretilen tarife panel GEÇİYOR** — dedektör, model ve sahne birlikte
      yenileniyor. Geçiş olmasaydı operatörün tarifi kullanmak için
      `config/cell.yaml`'ı elle düzenlemesi gerekirdi; madde 8'in kapatmaya
      çalıştığı engel tam olarak budur. Uçtan uca koşuldu: panel
      `delikli_plaka_kucuk` ile başladı, öğretme penceresinden yeni tarif
      yazıldı, panel ona geçti ve yeni parçayla gerçek bir tur koştu —
      6 delik bulundu, 5'ine gidildi (`delik_0` pim), `tamamlandi=True`.
      SINIR, açıkça: geçiş **o seans içindir**. `config/cell.yaml`
      değiştirilmez, çünkü ayarın makine tarafından yazılması §14'te
      (2026-09-07) reddedildi — hangi ölçümün hangi ayarla alındığı
      bilinmez hâle gelir. Panel yeniden başlatılınca hücrenin tanımlı
      parçasına döner.
- [ ] Adım 4b — **§2 madde 8'in uçtan uca süre ölçümü.** BU ÖLÇÜM HENÜZ
      YAPILMADI ve yazılımla yapılamaz: gerçek bir parçayı kumpasla ölçen
      bir insan gerekiyor. Uydurulmuş bir sayı, maddeyi kapatmak yerine
      belgeyi bozardı.
      Ölçülebilen yarısı hazır: arayüz, pencerenin açılmasından dosyanın
      yazılmasına kadar geçen süreyi kendisi loga yazıyor
      (`ogretme_arayuz_kaydetti … arayuz_suresi_s=`), yani kronometre
      tutmaya gerek yok. Sistemin payı 7.3 s ölçüldü.
      Bugüne kadar ölçülen fark, sayılabilir olan kısmıyla şudur:

          komut satırı   159 karakterlik komut · 7 bayrak · 8 sayı,
                         hepsi METRE/RADYAN (operatör kumpastan çevirir)
          arayüz         9 alan · hepsi MİLİMETRE/DERECE · terminal yok

      Madde 8'in *(yarım)* işareti ancak gerçek ölçüm 10 dakikanın altında
      çıkarsa kalkar. Protokol §3'te.

### Faz 18 nerede duruyor

Faz 18 (demo ve teslim) açılmadan önce, yönergeyle birlikte bir yol haritası
çıktı: *"operatör arayüzünü ve görüntü işleme kısımlarını geliştirelim."*
Üç başlık: vizyon yapısal hatalar · arayüz saha işi · proaktif açıklar.

- [x] **PR 0 — ölçüm zırhı** (2026-09-21). §3 rakamları sanıldığı kadar
      korunmuyordu: dedektörün doğruluğu 5-6 kat bozulabilir ve CI yeşil
      kalırdı. Eşikler `config/regresyon.yaml`'a taşındı, sınırlar ölçülene
      yaklaştırıldı (0.30/1.00 → 0.10/0.28 mm), oturtma artığına ilk kez
      MUTLAK sınır kondu ve `app/olcum.py` CI'a girdi. Belirlenimcilik
      önkoşuldu ve ölçüldü; macOS ↔ Linux farkı da ölçüldü ve **yok**.
- [x] **PR 1 — operatör güvenlik açıkları** (2026-09-21). §13 "operatör
      müdahale edemiyor" satırı 15 gündür "kapandı" diyordu ve YANLIŞTI:
      duraklatma fiilen çalışmıyordu. Altı açık kapatıldı; testler önce
      ESKİ kodda koşuldu ve düştü — zırh olduklarının kanıtı.
- [x] **PR 2 — yüzey parlaklığı uzamsal alan** (2026-09-22). Düzeltilen şey
      bozunum değil MODELİN VARSAYIMI: "plaka her yerde aynı parlaklıkta".
      Gradyan 0.4'te sapma 2.480 → 0.121 mm. Bozulmamış sahnede bit
      düzeyinde aynı — düzeltmenin kaydırma olmadığının kanıtı.
- [ ] **PR 3 — aydınlatmada oran sıkışması.** ATLANDI, iptal edilmedi.
      `config/vision.yaml` "aydınlatma değişse de oran korunur" diyor ve
      ölçüm yalanlıyor. PR 2 sonrası sorun "delik kayboluyor"dan
      "doygunlukta yanlış leke"ye döndü, yani hedef yeniden ölçülmeli.
      **PR 4 bu işin ölçüm aletini hazırladı** (doygunluk oranı); PR 3
      eşiğini uydurmak yerine o ekrandan gelen sayıyla seçecek.
- [x] **PR 4 — operatör kameranın gördüğünü görüyor** (2026-09-23).
      Ölçümden ÖNCE tek kare önizleme, başarısızlıkta son kare, tanı satırı.
      Sayılar §3'te ("Önizleme gecikmesi ve süreç sınırı"), kararlar §14'te
      (dördü, 2026-09-23). Dedektöre dokunuldu ve **§3 rakamları iki yolda
      da bit düzeyinde kıpırdamadı**: `app/olcum.py` dökümü 243 satır,
      `app/ogretme.py` dökümü 6 delik + 12 plaka pozu, ikisinde de `diff`
      boş. Testler 448 → 478.
- [x] **PR 5 — arayüz: yanlış seçimi önleme ve kurtarma** (2026-09-24).
      Altı iş: ölçüm sırasında **gerçek durdurma** · deliksiz reddin boş
      tabloya değil KAREYE düşmesi · plaka boyu çapraz kontrolü (girdisi
      PR 4'ün ürettiği `en_buyuk_aday_kenarlari_m`) · sessiz üzerine
      yazmanın bitmesi ve yedek · simetri uyarısının ÇİZİMDE görünmesi ·
      toplu tip ataması.

      Durdurma yeni altyapı istemedi: `yetenek/kapi.py` Faz 11'den beri
      duruyordu ve öğretme hücresi kapısız kuruluyordu. Sayılar §3'te
      ("Durdurma gecikmesi"), kararlar §14'te (2026-09-24). Çekirdeğe
      dokunuldu ve **§3 rakamları iki yolda da bit düzeyinde kıpırdamadı**:
      `app/olcum.py` dökümü 243 satır, `app/ogretme.py` dökümü 27 satır,
      ikisinde de `diff` boş; dayanıklılık kopma noktaları 7/7 aynı.
      Testler 478 → 548.
- [x] **PR 6 — altyapı ve kayıt** (2026-09-25). Beş iş: kalıcı log dosyası ·
      sessizce düşen delik adayları · zaman aşımı semantiği · dosya yolu
      güvenliği · test altyapısı (conftest/marker/lint). **6c** (iki ayrı
      kol bağlantısı) ve **6d** (ölçeğin tek skaler olması, önce ÖLÇ) bu
      tura girmedi.

      İki madde planlarken BÜYÜDÜ ve ikisi de ölçümle bulundu. (1) Log
      dosyası tek başına yetmiyordu: ölçüm süreci `spawn` ile doğduğu için
      log kurulumunu miras almıyor ve öğretme penceresinden koşan ölçümün
      BÜTÜN INFO telemetrisi düşüyordu. (2) Dedektörde dört eleme kapısı
      var, yol haritası birini sayıyordu; üçü sessiz, dördüncüsü DEBUG'a
      yazıldığı için INFO ayarında hiç basılmıyordu.

      Bir madde ise KÜÇÜLDÜ: `--ad ../cell` artık "sessiz üzerine yazma"
      değil — PR 5'in koruması deliği daraltmıştı, kalan kısmı kapandı.

      Kararlar §14'te (yedisi, 2026-09-25), log mimarisi §12'de. Dedektöre
      ve 33 dosyaya dokunuldu, **§3 rakamları bit düzeyinde kıpırdamadı**:
      `app/olcum.py` dökümü 243 satır, `diff` boş. Testler 548 → 577;
      `pytest -m "not agir"` 440 test 11.3 s (tam takım 64.5 s).

### Eski numaralandırma

Faz 0-8'lik eski sıralama (Faz 2 elektronik, Faz 5 görüntü işleme, Faz 8 arayüz) kaldırıldı. Paralel çalışan beş kişiye göre dizilmişti ve fiilen yapılan iş sırası ona uymadı: görüntü işleme bitti, elektroniğe hiç başlanmadı. Belgenin başka yerlerindeki ileriye dönük "Faz N" atıfları yeni tabloya göre güncellendi. §14 karar defterindeki atıflar **kayıt oldukları için** dokunulmadan bırakıldı; oradaki numaralar eski şemayı gösterir.


**İkinci kayma, 2026-09-07:** öğretme arayüzü Faz 17 olarak araya girdi ve
demo/teslim 17'den **18'e** kaydı. Aynı kural burada da geçerli — §14'teki
kayıtlar dokunulmadan bırakıldı, dolayısıyla 2026-09-05 tarihli kayıttaki
"Faz 17 (demo)" ifadesi **o günkü** numaralandırmayı gösterir; bugünkü
karşılığı Faz 18'dir.

### Faz 0'ın yedi belgesi

| # | Belge | Nerede | Durum |
|---|---|---|---|
| 1 | Şartname (erişim, yük, hassasiyet, çevrim) | §5 "Kol şartnamesi" | ☑ (2026-09-05, Faz 8) |
| 2 | URDF (eklem eksenleri, uzuvlar, limitler) | `urdf/kol.urdf`, `config/kol_tasarimi.yaml`'dan üretiliyor | ☑ (2026-09-05, Faz 8) |
| 3 | Sürücü arayüzü | §4 "Arayüzler" + `driver/` | ☑ |
| 4 | Haberleşme protokolü | — | ☐ Faz 14 |
| 5 | Koordinat sistemleri ve birimler | §4 "Koordinat çerçeveleri" | ☑ |
| 6 | Ayar dosyası formatı | §4 "Yapılandırma" + `config/` | ☑ |
| 7 | Log formatı | `common/log.py` başlığında tanımlı, belgede yok | ◐ |

**Faz 0 planlandığı gibi olmadı ve olmaması doğruydu.** "Kod yazmadan önce yedi belgeyi çıkar" kuralı, beş kişinin birbirinin arayüzünü beklediği bir ekipte anlamlıdır: orada belge, insanlar arası sözleşmedir. Tek kişide sözleşmenin karşı tarafı yok; arayüzler yazılırken belgelendi (§4) ve testle sabitlendi. Belge 1 ve 2 **donanım kararı gerektirdiği için** açık kalmıştı ve o karar Faz 8'de verilince yazıldılar — belge disiplini gevşediği için değil. Kalan tek açık belge (4, haberleşme protokolü) Faz 14'ün kartını bekliyor.

**Belge 1 ve 2 aynı gün kapandı ve sırası önemliydi:** önce URDF üretildi, sonra şartname ondan ÖLÇÜLEREK yazıldı. Tersi yapılsaydı şartname bir dilek listesi olurdu; şu hâlinde her satırının arkasında koşulabilir bir ölçüm var.

### Sıradaki iş

**FAZ 8 KAPANDI — 2026-09-05.** Altı maddenin altısı da bitti:

- [x] Şartnamedeki üç sayı belirlendi: plaka 240×160, delik çapı ve kabul edilebilir sapma (bütçe 3.0 mm, §3)
- [x] Şartname yazıldı: erişim, yük, hassasiyet, çevrim süresi — **§5 "Kol şartnamesi"**. Bugünkü ölçümler hedef değil, başlangıç noktası olarak girdi
- [x] `urdf/` dolduruldu — hazır model SEÇİLMEDİ, kendi kolumuz `config/kol_tasarimi.yaml`'dan üretiliyor (`kinematics/urdf_uret.py`)
- [x] Flanş/TCP düzeltmesi — IK kabul kontrolü artık TCP'ye bakıyor; yapısal 2.2 mm'lik tavan kalktı
- [x] Yeni URDF ile bütün §3 ölçümleri yeniden koşuldu, tablolara **yeni satır** eklendi (eskiler duruyor)
- [x] PR #1 birleştirildi (merge commit `19874b6`)

**Sonradan bulunan ve kapatılan iki boşluk.** `config/robot.yaml`,
`config/kol_tasarimi.yaml`, `kinematics/urdf_uret.py` ve üretilen URDF'in
kendi başlığı — dört yer — "tests/test_urdf.py sürüklenmediğini doğrular"
ve "tests/test_tasarim.py aynı sayıları ürettiğini doğrular" diyordu.
**İki test de yoktu.** Yani "URDF elle yazılmaz, türetilen sayı sürüklenmez"
iddiasının dayanağı hiç yazılmamıştı. Yazıldılar (11 test); ikisi de ilk
koşuda geçti, yani iddia doğruymuş — yalnız doğrulanmıyormuş.

### Sıradaki iş (Faz 11 öncesi)

**FAZ 10 KAPANDI — 2026-09-06.** Beş adımın beşi de bitti:

- [x] Adım 0: çarpışma boşlukları ölçüldü (100 tur, 552.738 örnek) ve eklem
      limitlerinin bir güvenlik mekanizması OLMADIĞI sayıyla gösterildi (%42.1)
- [x] Adım 1: plaka yerleşim zarfının tasarım kuralı testle bağlandı (pay 0.168 mm)
- [x] Adım 1c: kamera braketi URDF'e girdi; J2 torku braketle yeniden ölçüldü (§5)
- [x] Adım 2: `kinematics/carpisma.py` — taşınabilir model, yanlış-temiz 0
- [x] Adım 3: koruma `yetenek/` katmanında, `carpisma_riski` + bastırma bütçesi

**Faz 10'un asıl bulgusu planında yoktu:** kamera braketinin kütlesi eklenince
görev kırıldı ve sebebi tork sanıldı; ölçüldüğünde robotun cıvatalandığı
masayla arasındaki KALICI TEMAS çıktı. Düzeltilince §3'ün birincil ölçütü
7 kat iyileşti ve "sapmayı kol domine ediyor" sonucu çürüdü (aşağıda §3).

**FAZ 10 KAPANIŞININ İKİ ARTIĞI KAPATILDI — 2026-09-06:**

- [x] §5'in tork alt sınırı yeniden ölçüldü (`app/tork_dinamik_olcum.py`,
      yeni araç): mekanizma ayakta, ama "3.5 Nm'de diz" ve "0.897 mm
      indirgenemez taban" sonuçları çürüdü. §5 buna göre yeniden yazıldı
- [x] §5 ve README'nin sayıları §3 ile eşitlendi; "dikey en derin bastırma
      3.124 → 0.810 mm" satırının bir ORTALAMAYI bir EN DERİN ile
      karşılaştırdığı bulundu ve eşit uzunlukta yeniden ölçüldü (§3)

- [x] Faz 11: operatör arayüzü / kontrol paneli — **bitti 2026-09-06** (kapanış yukarıda)

### Sıradaki iş (Faz 12 öncesi)

- [ ] Çevrim süresi HEDEFİ belirlenir — ilk gerçek işin şartnamesiyle birlikte. (2026-09-09: alan artık boş değil ama hedef de değil — **7.5 s/delik regresyon sınırı** kondu ve CI'da korunuyor; bozulmayı yakalar, hedefin yerini tutmaz.)
- [x] ~~§4'ün kurtarılabilir sınıfı için "tekrar dene" yazılır~~ **2026-09-09**: `senaryo.azami_otomatik_deneme` (varsayılan 1), operatörün hakkından ayrı sayaç. §3 yeniden koşuldu, sayılar değişmedi — bugünkü koşuda hiç kurtarılabilir hata çıkmıyor, yol tetiklenmiyor. Testle sabitlendi.
- [ ] **Faz 12: mekanik** — hazır model seçimi, baskı, montaj. Yazılım sırası bitti; buradan sonrası kargo, baskı süresi ve yeniden yapım (§10 giriş)

### Faz 12 — nerede duruyoruz (2026-09-07)

**Adım 0 (yazılım, para harcanmadan önce) BİTTİ.** Amacı motoru satın alan
tabloyu üretmekti; üçü de ölçüldü ve **hiçbir ayar değiştirilmedi** — §3'ün
20 turluk ölçümü her adımdan sonra birebir aynı kaldı (`0.0366 / 0.5004 / 22.25`).

- [x] **0a — motorun DURDUĞU yer modele girdi.** §5'in yük tablosu, §5'in
      "Mekanik" bölümünün yasakladığı bir montajı ölçüyormuş. Yalnız J3'ün
      motorunu omuza almak J2 marjını 0.888 → **1.086**'ya çıkarıyor
      (`--motor-yerlesimi`)
- [x] **0b — tahrik türetiliyor**, iki bağımsız elle yazılmış sayı değil.
      Motor + eklem başına redüksiyondan; URDF birebir aynı kaldı
- [x] **0c — oran süpürmesi.** 12:1 → aşma 0.505 mm, çevrim +%2.9 ·
      16:1 → 0.122 mm, +%11. **24:1'e kadar tarama hatası 0** — korkulan hız
      bedeli başarısızlık olarak gelmedi
- [x] 0d — her adımdan sonra §3 regresyonu koşuldu ve karşılaştırıldı

**Adım 0'ın asıl bulgusu planında yoktu:** tork krizinin dörtte biri
modelleme hatasıydı ve kalanı yeni motor almadan kapanabiliyor. Faz 13'e
giren soru artık "hangi motoru alalım" değil, **"hangi oranı paketleyebiliriz"**
— ve o CAD'in sorusu.

**Sırada Adım 1:** CAD öğrenme + J2 modülü (Fusion 360 eğitim sürümü).
Dört ölçüm ve kabul ölçütleri: burulma rijitliği ≥ 1700 Nm/rad · boşluk
≤ 0.076° · 30 dk tutmada motor ≤ 60 °C · basılmış kesitin eğilmesi
(hesaplanan 0.17 mm ile karşılaştırılacak).

~~**Yazılımda kalan tek iş Faz 17'dir (öğretme arayüzü)**~~ ve donanım
bağımsızlık çizgisinin üstünde olduğu için Faz 12-16 onu bozmaz; sırası
teslimden hemen öncedir (gerekçesi yukarıda).

**2026-09-09 durumu:** Faz 17'nin dört adımının üçü ve dördüncüsünün tuş
yarısı bitti; §4'ün retry boşluğu ile §3'ün çevrim süresi alanı da kapandı.
**Yazılımda kalan tek iş, yazılımla yapılamayan tek iştir:** §2 madde 8'in
uçtan uca süre ölçümü (adım 4b) — gerçek bir parçayı kumpasla ölçen bir
insan gerekiyor. Protokol §3'te, arayüz süreyi kendisi logluyor.

---

## 11. Roller ve tek kişi gerçekliği

Rol tablosu kaldırıldı — dağıtılacak kimse yok. Yerine aynı altı alanın **ne kadarının bittiği** duruyor, çünkü tek kişide rol listesi bir görev dağılımı değil, bir öğrenme sırasıdır.

| Alan | Bu projedeki karşılığı | Durum |
|---|---|---|
| Kinematik | FK/IK, kalibrasyon, ölçüm araçları | Yazıldı ve ölçüldü (Faz 1, 5) |
| Görüntü işleme | Tespit, model oturtma, el-göz kalibrasyonu | Yazıldı ve ölçüldü (Faz 2, 5) |
| Entegrasyon | Arayüz uyumu, testler, CI | Sürüyor — 326 test (Faz 4) |
| Uygulama / operatör arayüzü | Kontrol paneli, durum, müdahale, seans rutini | ☑ **Bitti 2026-09-06** — `app/panel.py` (Faz 11) |
| Mekanik | Hazır model, baskı, montaj, URDF | URDF ve şartname bitti (Faz 8); baskı ve montaj başlanmadı (Faz 12) |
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
- `print` kullanılmaz — yapılandırılmış log yazılır (zaman damgası, süreç kimliği, olay tipi, veri)
- Kodda sabit sayı yok, hepsi ayar dosyasında
- Yeni bir arayüz uygulaması eklerken mevcut arayüz **değiştirilmez**
- Testler `pytest -m "not agir"` ile hızlı koşar (440 test, 11.3 s); tam takım 577 test, 64.5 s
- `ruff check .` CI kapısıdır ve testlerden önce koşar

**Log nerede durur (Faz 18 PR 6f).** `logs/<tarih>.log` — günlük tek dosya, depo kökünde ve gitignore'da. Pencere ile ölçüm süreci **aynı dosyaya** yazar; hangi satırın kimin olduğu satırdaki `pid=` alanından okunur. Saklama süresi `config/cell.yaml` → `log.dosya.saklama_gun` (30 gün), aşanlar açılışta silinir.

Sahada bir arızaya bakarken sıra şudur: `logs/<o gün>.log` açılır, `delik_elemesi` satırları aranır (delik adaylarının hangi kapıda elendiğini kare başına tek satırda söyler), sonra `ogretme_*` ve `olcum_*` olaylarına bakılır. Her satır `anahtar=deger` biçimindedir, yani `grep -o` ile sayı çekilebilir.

**Ayrı süreçte log kurulur.** `multiprocessing` "spawn" ile doğan süreç ana sürecin logging durumunu miras almaz: kök logger'da handler olmaz, Python'un `lastResort`'u devreye girer ve INFO/DEBUG **hiç** basılmaz. Yeni bir alt süreç yazan herkes ilk satırda `loglama.kur(...)` çağırmak zorundadır.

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
| Yerçekimi sarkması | J2 dengeleyici, motorlar tabanda. **2026-09-07'de ölçüldü:** motorların tabana yakın olması bir cila değil, marjı 0.888'den 1.086-1.582'ye çıkaran şeyin ta kendisi (§5). Dengeleyicinin asıl işi tepe torku DEĞİL, sürekli tutma akımı — yani aşağıdaki ısıl satır | Faz 12 |
| Isıl deformasyon | PETG/ABS, metal temaslı motor braketi, akım sınırı. **Henüz ölçülmedi ve Faz 12 adım 1'in kabul ölçütlerinden biri:** en kötü duruşu 30 dk tutan motorun gövde sıcaklığı ≤ 60 °C (PETG'nin Tg'si ~80 °C). Yerçekimi dengeleyicinin ve yüksek redüksiyonun ikisi de bu sayıyı düşürür | Faz 12 |
| Boşluk birikmesi | Kayış redüksiyon, çıkış enkoderi ile ölçüm. **2026-09-07'de sayıya bağlandı:** TCP kaldıracı 0.376 m olduğu için, 3.0 mm'lik bütçeden J2'ye 0.5 mm ayırmak **boşluk ≤ 0.076°** ve **burulma rijitliği ≥ 1700 Nm/rad** demek. Ucuz planet redüktörlerin boşluğu 0.5-1.5°, yani sınırın 7-20 katı — §5'in kayış kararı ilk kez bir sayıyla bağlandı | Faz 12, 16 |
| Kablo yorulması | Zincir/spiral, servis döngüsü, konnektör | Faz 13 |
| Kapsam kayması | Şartname dışına çıkılmaz | Sürekli |
| Entegrasyon süresi | Takvimde ayrı faz olarak korunur, kısılmaz | Faz 15 |
| Simülasyon-gerçek boşluğu | Parametreler gerçek ölçümden modele geri yazılır. Seri sırada bu boşluk tek seferde ve en sonda açılır (§10) | Faz 15-16 |
| Tek kişi durursa proje durur (bus factor 1) | Sigortası yok, hasar azaltması var: `main` her zaman çalışır, kararlar defterde gerekçeli, ölçümler yeniden üretilebilir (§11) | Sürekli |
| Donanım fazlarının süresi ölçülmedi | Tahmin olarak işaretlendi; ilk gerçek sayıda §10 tablosu güncellenir | Faz 12-14 |
| ~~Operatör müdahale edemiyor~~ **2026-09-06'da kapatıldı, 2026-09-21'de YENİDEN AÇILDI ve kapatıldı** | `app/panel.py`: durdur/devam hareketin ortasında, müdahale sınıfı hatada operatöre soruluyor, seans başı kalibrasyon kontrolü koşuyor. Kapının maliyeti ölçüldü (koşunun %0.0004'ü); tuş ile kolun durması arasındaki gecikme `yoklama_araligi_s` kadar. **Donanımsal acil stop'un yerine geçmez** — o hâlâ Faz 13'te. **DÜZELTME 2026-09-21:** bu satır 2026-09-06'dan beri "kapandı" diyordu ve YANLIŞTI — duraklatma fiilen çalışmıyordu (`devam_bekle` tuş beklemeden ~30 ms sonra DEVAM ile çıkıyordu, ayrıntısı §4'te). Açık, panel testlerinin gerçek kapı yerine sahte kapı kullanması yüzünden 15 gün görünmeden durdu. Artık gerçek `cv2.waitKey` davranışını (-1) taklit eden testlerle korunuyor | ☑ Faz 11, düzeltme Faz 18 |
| ~~Operatör ölçümün neden düştüğünü göremiyor~~ **KAPANDI 2026-09-23** | Öğretme arayüzü ölçüm düştüğünde yalnız bir sebep kodu (`plaka_yok`) yazıp forma dönüyordu: kadraj mı, ışık mı, beyan mı yanlış söylenmiyordu ve öğrenmenin tek yolu 7.2 saniyelik ölçümü yeniden koşmaktı. Risk `arayuz/form.py:17-19`'da yazılıydı ama §13'e hiç geçmemişti. Faz 18 PR 4: ölçümden ÖNCE tek kare önizleme, başarısızlıkta SON KARE, ve tanı satırı (yüzey parlaklığı · doygunluk · mm/piksel). Uçtan uca doğrulandı — yanlış beyanda ekran bulduğu konturun gerçek ölçüsünü söylüyor | ☑ Faz 18 |
| ~~Öğretme ölçümü durdurulamıyor~~ **KAPANDI 2026-09-24** | Öğretme hücresi `kapi` verilmeden kuruluyordu → `OtomatikKapi` → 3 poz / 12 kare / ~7 s boyunca operatörün tuşu yoktu. Tek çıkış `surec.terminate()` idi: PyBullet çağrısının ortasında SIGTERM ve **ölen kol bağlantısı**. Panelde (Faz 11) çalışan durdurma, öğretme yolunda hiç bağlanmamıştı. Faz 18 PR 5: `BayrakKapisi` ile yumuşak durdurma — kol hareket/kare döngüsünde duruyor, **bağlantı yaşıyor**, sonuç `operator_durdurdu` dönüyor; cevapsız kalırsa `terminate()`'e yükseliyor. Gecikme ölçüldü: 0.052-0.498 s, üst sınır bir kare render'ı. **Donanımsal acil stop'un yerine geçmez** | ☑ Faz 18 |
| ~~Öğretilen tarif var olanın üstüne sessizce yazılıyor~~ **KAPANDI 2026-09-24** | `yetenek/ogretme.yaz()` onay istemeden üzerine yazıyordu. Somut hasar: ad olarak `plaka` yazan bir operatör `config/parts/plaka.yaml`'i siliyordu — senaryonun referansı ve içinde öğretmenin **üretmediği** bir `simulasyon` bölümü olan dosya; `app/senaryo.py` bir daha koşmazdı ve sebebi görünmezdi. Faz 18 PR 5: koruma **çekirdekte** (sunumda değil — yazan üç taraf var), varsayılan katı, üzerine yazmadan önce `<ad>.yaml.yedek`. Arayüz adı YAZARKEN uyarıyor, Kaydet ilk tıklamada yazmıyor; komut satırı `--uzerine-yaz` istiyor ve kontrolü **ölçümden önce** yapıyor | ☑ Faz 18 |
| ~~Plaka boyu beyanı hiç çapraz kontrol edilmiyor~~ **KAPANDI 2026-09-24** | Çap için çapraz kontrol vardı (`azami_cap_farki_mm`), plaka boyu için yoktu. Risk `arayuz/form.py:16-19`'da 2026-09-09'dan beri yazılıydı: 0.12 yerine 12 yazılırsa *"sebebi operatöre hiç anlatılmaz."* Faz 18 PR 5: `boyut_capraz_kontrol` beyanı karede bulunan en büyük konturla karşılaştırıyor ve ondalık kaymasını ADIYLA söylüyor. Üçüncü dal en az onun kadar değerli — ölçü uyuşuyorsa beyanı **eliyor** ve operatörü kadraja/ışığa yolluyor | ☑ Faz 18 |
| **Yabancı cisim, kayan plaka, motor stall** | **Çarpışma koruması (Faz 10) BUNLARI ÖNLEMEZ** ve önlediğini iddia etmez: hareket öncesi kontrol yalnız modellediği dünyayı bilir. Sigortası akım/kuvvet ölçümüdür (§5 elektronik şartnamesi) ve MCU'daki servo döngüsüdür | Faz 13-14 |
| **Uç plakaya bastırıyor ve sebebi J2'nin torku** | Yeniden ölçüldü (2026-09-06): bugünkü 2.0 Nm'de en derin aşma 3.571 mm — 3.0 mm'lik bütçenin tamamı. Tork tavanı yükseldikçe tek yönlü düşüyor ve **diz yok**, yani yazılımla kapatılacak bir şey değil. Bağlayıcı karar Faz 12/13'te motor ve redüksiyon seçimidir (§5) | Faz 12-13 |
| Sapmanın en kötü durumu ortalamadan 17 kat büyük | 2026-09-06'da ölçüldü ve **sebebi bulunmadı**: cıvatalı temas düzeltilince ortalama 0.359 → 0.032 mm indi, en kötü 0.598 → 0.555 mm'de kaldı. Kuyruğu yapan şey ayrı bir mekanizmadır (§3) | Açık soru |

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
| 2026-09-06 | Dikey sapma ölçütün **YANINA** eklendi, yatay olan değiştirilmedi | §3'ün birincil ölçütü kurulduğundan beri yalnız yataydı (`_yatay_uzaklik_m`) ve dikey bileşen HİÇ ölçülmemişti; ölçülünce en derin bastırma 3.124 mm çıktı — en kötü yatay kol bileşeninin (0.488 mm) altı katı ve temas kuvvetini belirleyen bileşen o. `DokunSonucu.dikey_sapma_m` **işaretli**: negatif = bastırma, pozitif = değmemiş; ikisi bambaşka arızalardır ve mutlak değerde birbirini götürürler | Birincil ölçütü 3B mesafeye çevirmek daha dürüst tek sayı verirdi ama §3'teki bütün tablo (0.375/0.611 dahil) yataydır ve hiçbir satırı eskisiyle karşılaştırılamaz hâle gelirdi |
| 2026-09-06 | Bastırmanın tork kısmı **şartnameye şart olarak yazıldı**, bugün kod değiştirilmedi | Sebep ölçülerek mekanizmaya indirildi: J2 iniş süresinin %56'sında tork sınırında, kol frenleyemiyor. Tork bağlayıcı olmaktan 3.5 Nm'de çıkıyor (aşma 0.897 mm'de doyuyor). Bu bir kontrol ayarı değil §5'teki 1.00x marjın davranışa yansıması; motor ve redüksiyon kararı Faz 12/13'ün işidir ve bugün sim'de çözülmüş gibi göstermek gerçek kolda geri gelirdi | `kuvvet_pay_orani` 0.80 -> 1.00 tek satırdı ve 2.493 -> 1.283 mm kazandırıyordu; reddedildi çünkü o oran motorun anma torkunda sürülmemesi için var (step motor anma torkuna yakın adım kaçırır) ve neyi koruduğu hiç ölçülmedi. Ölçülmemiş bir güvenlik marjını 1.2 mm için harcamak sim'de kazanıp gerçekte kaybetmektir |
| 2026-09-07 | **Öğretme arayüzü ayrı ve numaralı faz oldu (Faz 17)**, demo/teslim 18'e kaydı | §2 madde 8 ("operatör yeni bir plaka tipini 10 dakika içinde tanıtabilir") bir SÖZ ve yarısı tutulmamıştı: araç var ama 12 bayraklı bir komut satırı ve `app/panel.py` onu hiç çağırmıyor. §14'ün (2026-08-23) "tarif yazacak kişinin programcı olmaması gerekiyor" şartı da tutulmuyor. Ölçülen ile beyan edilen ayrışması: beyan "10 dakikada tanıtır", ölçülen "komut satırı yazmayı bilen biri tanıtır" | Fikir defterine yazılabilirdi (§2 kapsam kuralı yeni fikirler için bunu söylüyor) ve reddedildi: bu yeni bir fikir değil, belgede duran bir sözün karşılığı. Faz 12'nin önüne de alınmadı — §10'un sıralama gerekçesi yazılımın kendini ispat etmesiydi ve etti; asıl ölçülmemiş risk artık mekanikte (Faz 12-14, toplamın yarısından fazlası ve hiçbirinin süresi ölçülmedi). Faz 18'den önce olması ise şart: teslim paketinde "yeni parçayı kendiniz tanıtırsınız" denecekse o akış demo çekilmeden çalışıyor olmalı |
| 2026-09-07 | Operatörün **eşik ve ayar değiştirmesi** kapsam dışı bırakıldı | Hiçbir yerde söz verilmedi ve ucuz değil: §4 bütün ayarların `config/` altında sürüm kontrolünde durmasını, §3'ün her ölçümü de BELİRLİ bir ayar dosyasını şart koşuyor. Operatör eşikleri ekrandan değiştirebilirse YAML makine tarafından yazılır hâle gelir ve "ortalama sapma 0.037 mm" hangi ayarla ölçüldüğü bilinmeyen bir sayıya döner | Yapılacaksa önce değişikliğin KAYDI ve ölçümle bağı tasarlanmalı. Fikir defterine yazıldı; gerçek müşteri işi çıkınca karara bağlanır |
| 2026-09-06 | §4'ün altı durumlu makinesi **SEANS** makinesi oldu, sürücüninki dört durumda kaldı | Faz 11'de sayıldı: altı durumun ikisi (`KALIBRASYON`, `ACIL_STOP`) kodun hiçbir yerinde ATANMIYORDU — yalnız tanımlandıkları satırda geçiyorlardı. Ayrım bir düzeltme değil doğrunun bulunmasıydı: kalibrasyon bir sürücü durumu değil, seans durumudur; sürücü kalibre edildiğini bilmez ve donanım bağımsızlık sınırının altında öyle bir kavram yoktur | Alternatif `DurumKodu`'na durum eklemekti ve reddedildi: sınırın ALTINA yeni sözleşme koyar, Faz 14'te MCU firmware'ine uygulaması zorunlu bir durum dayatırdı. Panel ikisini ayrı satırda gösteriyor — seans DURDURULDU iken sürücü HAZIR'dır ve bu ayrım "kol neden kıpırdamıyor" sorusunun cevabı |
| 2026-09-06 | **`ACIL_STOP` yazılımdan asla atanmaz** | Acil stop donanımsaldır (§5, §13) ve `driver/base.py`'nin `dur()` açıklaması bunu zaten söylüyordu. Operatörün durdurma tuşu `DURDURULDU`'ya götürür. Yazılımın `ACIL_STOP`'a geçebilmesi, olmayan bir donanım korumasını panelde varmış gibi göstermek olurdu | Durum tanımdan SİLİNMEDİ: gerçek hücrede acil stop zinciri bir geri besleme hattı olacak (Faz 13) ve o gün oraya dışarıdan gelinecek. Bir test her durumdan `ACIL_STOP`'a geçişin reddedildiğini doğruluyor |
| 2026-09-06 | Duraklamadan sonra **koruma yeniden koşar**, hareket yeniden komutlanır | `dur()` aktif komutu iptal eder; kaldığı yerden sürdürme yok. Devam etmek kalan yolu baştan komutlamaktır ve durulan noktadan hedefe olan doğru, ilk taranan doğru DEĞİLDİR. İlk taramanın sonucuna güvenmek, taranmamış bir yolu taranmış saymak olurdu | Bedeli: doğrusal iniş duraklamadan sonra farklı bir doğru parçası izler. Kabul edildi — alternatif, taranmamış yolda hareket etmek |
| 2026-09-06 | Hata sınıflandırması **tarifte**, kodda değil | §4'ün üç sınıfı 2026-08-17'den beri belgedeydi ve kodda yoktu: bütün sebepler tek düzlemdeydi, hepsine `atla_devam_et` uygulanıyordu, yani "müdahale gerektiren" sınıfı fiilen "atla ve devam et"ti. Hangi hatanın operatörü çağıracağı işten işe değişir: aynı `carpisma_riski` bir işte "atla, sonra bakarız", başka işte "kimse kola dokunmasın" demektir | Tanımsız sebep kurtarılabilir sayılır — tarifte adı geçmeyen yeni bir sebep çevrimi durdurmamalı. Yazım hatası sessizce o sınıfa düşerdi; bir test tarifteki her sebebin kodda gerçekten var olduğunu doğruluyor |
| 2026-09-06 | Seans başı kontrolü **el-göz kaymasını** ölçer, kol tekrarlanabilirliğini değil | "Poza git, komutlananla varılanı karşılaştır" çok daha ucuz ve kamerasız — ama braketin oynamasını GÖREMEZ: kol hedefine gitmeye devam eder, yalnız kamera başka yere bakar. §9'un yakalamak istediği arıza tam olarak budur | Yakaladığı ÖLÇÜLDÜ: `el_goz.yaml`'a enjekte edilen 1/3/5 mm kayma birebir geri okundu (§9 tablosu). O tablo olmasaydı "kontrol geçti" denemezdi: belirlenimci sahnede sapma 0.000 mm çıkıyor ve bu, kontrolün bir şey ölçtüğünü değil çökmediğini gösterir |
| 2026-09-06 | Kontrol eşiğinin **bilinen sınırı belgeye yazıldı** | Kat 3.0 ve o günkü saçılma 0.707 mm ile eşik 2.12 mm; yani 2 mm'lik bir kayma fark edilmeden geçer ve §3'ün 3.0 mm bütçesinin üçte ikisini yer. Doğru kat simülasyondan ÇIKARILAMAZ: kontrolün kendi tekrarlanabilirliği burada 0.000 mm ve gerçek hücrede olmayacak | Katı şimdi düşürmek yanlış alarm riskini ölçmeden artırmak olurdu. Gerçek kolda kontrol arka arkaya koşulup kendi saçılması ölçüldüğünde yeniden türetilecek (Faz 16) |
| 2026-09-06 | Panel dolunca satır gizlemek yerine **büyür**; gizlerse söyler | Eski davranış kalan satırları sessizce düşürüyordu ve uyarılar listenin SONUNDA duruyor — gizlenecek ilk şey, operatörün görmesi en gerekli satırdı. Faz 11'in eklediği durum satırları bu hatayı erişilebilir hâle getirdi | Kodu okuyarak değil, üretilen PNG'ye BAKARAK bulundu. Aynı bakış, kalibrasyon tahtasının masada kalıp dedektöre 10 sahte leke ürettiğini de gösterdi |
| 2026-09-06 | ~~Doğrusal yola yavaşlama profili~~ **iki biçimde denendi, ölçülerek reddedildi, kodu bırakılmadı** | (a) Ara nokta zamanlamasına yamuk profil: yavaşlama 0/5/10/20 mm -> aşma 2.298/2.351/2.358/2.358 mm, etkisiz. Sebebi de ölçüldü: `_motor_hedefi_gonder` her ara noktada servoya tam `maxVelocity` veriyor, yani servo her 2 mm'lik basamağa TAM HIZLA saldırıyor; ara noktanın ne zaman verildiği önemsiz (kol daima bir adım geride, 1.920 mm). (b) Servonun `maxVelocity`'sine rampa: 5 mm'de hiçbir iniş tamamlanmadı, 10 mm'de aşma 7.057 mm — daha kötü, çünkü yavaşlayan kol sükûnet eşiğini konum eşiğinden önce sağlıyor | Faz 10'un planı bu çözümü öngörüyordu ve gerekçesi sağlamdı ("gerçek MCU'nun zaten yapması gereken şey"). Ölçüm gerekçeyi çürüttü: kol frenleyemiyorsa sebep komutun hızı değil, frenleyecek torkun olmamasıdır. Etkisiz kod çevrim süresine mal olacağı için depoda bırakılmadı |
| 2026-09-06 | Kamera braketi robotun tarifine (URDF) girdi, kütlesiyle | Braket flanşa cıvatalı, alete değil: alet değişince kıpırdamaz. 2026-09-06'ya kadar yalnız ölçüm ikizinde ve KÜTLESİZ vardı, yani §5'in yük tablosu kolun taşıdığı gerçek bir kütleyi saymıyordu | Ölçüm ikizinde bırakmak ucuzdu ama üretim sahnesi gerçeği görmezdi; kütlesiz eklemek de aynı körlüğü sürdürürdü |
| 2026-09-06 | Braket uzvuna `<visual>` KONMADI, yalnız `<collision>` | Kameranın origin'i tam o kutunun merkezindedir; görsel gövde konsa kamera kendi mesh'inin içinde kalırdı ve TinyRenderer o düzende `getCameraImage`'da kilitleniyor (CI'ı 20 dk donduran arıza). Çarpışma gövdesi oluşturucuya görünmez | Görsel eklemek GUI'de güzel dururdu; yakın düzlemi büyütmek daha önce denendi ve ÇÖZMEDİ |
| 2026-09-06 | Robotun cıvatalandığı mobilyayla teması süzülüyor (`_civatali_temaslari_ele`) | ÖLÇÜLDÜ: PyBullet silindirlere 1 mm marj koyuyor, kaide sütunu bir silindir, yani robot masaya sürekli 1 mm gömülüydü. Kalıcı temas kısıtı motor kısıtlarıyla aynı çözücüde çözülüyor ve artığı FLANŞ YÜKÜYLE ölçekliyor — braket eklenince varış toleransını aştı (j4 71.87 mrad geride, uçta 9.674 mm). Cıvatalı bağlantı bir temas çifti değildir | Yerçekimi telafisi yazmak planlanmıştı ve GEREKMEDİ: hiçbir eklem doymuyordu (en yüksek %52.5), kazancı 4 katına çıkarmak ve süreyi 4 katına uzatmak da düzeltmiyordu. Sebep tork değil modelleme hatasıydı |
| 2026-09-06 | Süzülecek uzuvlar elle yazılmıyor, ölçülerek bulunuyor | Başlangıç duruşunda montaj kutusuna değen uzuvlar taranır ve loga yazılır; kol tasarımı değişirse liste kendiliğinden değişir | Sabit `link_1` listesi bugün doğru olurdu ama kaide değiştiği gün sessizce yanlış olurdu |
| 2026-09-06 | Taşınabilir çarpışma modeli bilinçli KARAMSAR | Kabul ölçütü tek yönlüdür: yanlış-temiz sıfır. Kutu kesitler çevrel yarıçapla sarılır (link_2 +7.0, link_3 +6.4 mm), kapsül-kutu mesafesinden örnekleme payı düşülür (1-Lipschitz gerekçesiyle kanıtlanmış alt sınır). Ölçüldü: 500 duruş / 4454 çift, yanlış-temiz 0, karar bandında en iyimser −0.012 mm | Kesin geometri (GJK) daha dar sonuç verirdi ama elle yazılan bir dışbükey mesafe çözücüsünün kendi hataları korumanın altına girerdi |
| 2026-09-06 | Alet DÜZ UÇLU silindir olarak modellendi, kapsül değil | ÖLÇÜLDÜ: kapsülün küresel ucu TCP'nin 8 mm altına sarkıyor; uç plakaya değdiğinde model "alet masanın içinde" diyordu ve koruma HER inişi reddediyordu. Sarkma gerçek değil, gövdenin yanlış modellenmesiydi | Kolun uzuvlarında kapsül KORUNDU: onlar hiçbir yüzeye yaklaşmıyor ve oradaki fazlalık güvenli yönde |
| 2026-09-06 | Koruma hareket ÖNCESİ çalışır, iniş sırasında gözcü yok | Hareket başladıktan sonra durdurmak gerçek kolda frenleme mesafesi kadar geç kalır ve o mesafe modellenmemiştir. Hiç başlamamak ölçülebilen tek garantidir | Her sim adımında tam tarama ölçüm aracının işini üretim yoluna taşırdı; iniş gözcüsü ise modellenmemiş bir sayıya güvenirdi |
| 2026-09-06 | Plaka DELİKLİ modellenir; alet↔parça çifti taramadan çıkarılmaz | Çift tamamen muaf tutulsaydı, oturtma kaydığında ya da hedef dolu yüzeye düştüğünde koruma "bu çift zaten muaf" derdi. Muafiyet yalnız hedef deliğin ağzıdır | İlk taslak çifti tamamen muaf tutuyordu; gözden geçirmede kör nokta bulundu |
| 2026-09-06 | Muafiyet silindiri OTURTULMUŞ deliğe çakılı, komutlanan hedefe değil | Hedefe göre kurulsaydı silindir hedefle birlikte kayardı: nereye komut verirsen orası "delik" sayılırdı ve kontrol hiçbir şey yakalamazdı | Hedeften kurmak bir satır daha kısaydı ve kontrolü tamamen boşa çıkarırdı |
| 2026-09-06 | Tork süpürmesi düzeltmeden sonra YENİDEN koşuldu ve önce aracı yazıldı (`app/tork_dinamik_olcum.py`) | §5'in "J2 için ölçülmüş alt sınır 3.5 Nm" satırı Faz 12/13'te MOTOR SEÇECEK, ama dayandığı süpürme cıvatalı temas düzeltmesinden önce koşulmuştu ve o düzeltme doğrudan aşmayı etkiliyor. Üstelik süpürmeyi yapan araç depoya girmemişti — §5'in kendi kaydettiği hatanın tekrarı. Sonuç: ana mekanizma (J2 doyuyor) AYAKTA ama üç sonuç çürüdü — 3.5 Nm'deki "diz" yok, 0.897 mm'lik "indirgenemez taban" yok (7.5 Nm'de 0.0002 mm), J3'ün %74'ü %0.5 | Eski sayılara güvenip Faz 12'ye geçmek en ucuzuydu ve motorun yanlış seçilmesiyle sonuçlanabilirdi: para harcandıktan sonra ortaya çıkan bir hata sınıfı. Aracı yazmadan tek seferlik bir betikle ölçmek de mümkündü — aynı hatayı üçüncü kez yapmak olurdu |
| 2026-09-06 | Aşma, iniş tamamlanmadıysa RAPORLANMAZ | ÖLÇÜLDÜ: `kuvvet_pay_orani` 0.40'ta (1.0 Nm) kol kendi ağırlığını tutamıyor, hiçbir iniş olmuyor — ama ÇÖKEN kol düzlemin altına geçtiği için araç bunu 12.46 mm'lik bir "aşma" olarak raporluyordu. O sayı bastırma değil düşmedir ve aşma sütununa yazılırsa torkun etkisi olduğundan büyük görünür. §3'ün eski tablosundaki `0.40 -> 25.703 mm` aynı sınıftandır | Satırı tabloda bırakıp dipnot düşmek mümkündü; ölçülemeyen bir şeye sayı yazmak, o sayının bir gün dipnotsuz kopyalanması demektir |
| 2026-09-06 | Aynı hedefteki ardışık dalışlar TEK iniş sayılır (birleştirme yarıçapı = `konum_tolerans_m`) | ÖLÇÜLDÜ: kol hedefe dalıp düzlemin üstüne çıkıyor ve oturmadan önce yeniden dalabiliyor; ham gruplama 20 turda 77 gezi / 60 iniş veriyordu ve her fazladan küçük gezi ortalamayı aşağı çekiyordu — ölçüm, ölçtüğü şeyi olduğundan İYİ gösteriyordu (0.671 yerine gerçek 0.810 mm) | Zaman sabitiyle birleştirmek (ör. "50 örnekten yakınsa aynı iniş") daha kolaydı ama ayarlanabilir bir sayı sonucu belirlerdi; varış konum toleransının fiziksel bir anlamı var: kol AYNI komutlanan noktadadır |
| 2026-09-06 | `azami_kuvvet_nm` 2.5 Nm bırakıldı (3.5'e çıkarılmadı) | Motor ve redüksiyon seçimi Faz 12/13'ün işidir; bugün değiştirmek ölçümü değil varsayımı değiştirmek olurdu. Marjın 1.00x → 0.888'e düştüğü §5'e yazıldı | 3.5 Nm bastırmayı 2.75 → 0.18 mm indiriyor (ölçüldü) ama NEMA17 8:1 varsayımını geçersiz kılar ve yeni motor seçimi gerektirir |
| 2026-09-07 | **Motorun DURDUĞU yer, sürdüğü eklemden ayrıldı** (`tasarim.tahrik.motor_yerlesimi`) | §5'in yük tablosu, §5'in "Mekanik" bölümünün YASAKLADIĞI bir montajı ölçüyordu: URDF her motoru kendi ekleminin merkezine koyuyor, şartname ise "motorlar mümkün olduğunca tabana yakın, kayış redüksiyonla sürülür" diyor. Model inşa edeceğimizden kötü bir makineyi tarif ediyordu ve farkın bedeli Faz 13'te motor parasıyla ödenecekti. Ölçüldü: yalnız j3'ün motorunu omuza almak marjı 0.888'den **1.086**'ya çıkarıyor, yani tavanın altına indiriyor — satın alınacak hiçbir şey olmadan | Yerleşimi doğrudan kimlik dışına yazmak en hızlısıydı ve REDDEDİLDİ: §3'ün bütün sayıları kimlik yerleşimiyle ölçüldü, değiştirmek onları karşılaştırılamaz kılardı. Mekanizma önce ölçüm DEĞİŞTİRMEDEN eklendi (kimlik eski URDF'i birebir üretiyor); hangi yerleşimin seçileceği CAD'de paketlemeye bakar. Motor kütlesini elle azaltmak da mümkündü — o, kütleyi taşımak değil yok etmek olurdu ve `tests/test_urdf.py` toplam kütlenin korunmasını şart koşuyor |
| 2026-09-07 | Uzaktan sürmenin **eksen eşlemesi** bedeli peşinen kayda geçti | J3'ü J2 çerçevesinden kayışla sürmek iki ekseni eşler (paralelkenar etkisi). Sonradan bulunsaydı "kol neden komutu tutmuyor" diye aranırdı. Terim DOĞRUSAL olduğu için kapalı form IK etkilenmiyor (`kinematics/analitik.py`); karşılığı Faz 14'ün MCU eklem eşlemesine yazılacak | Avara kasnakla mekanik olarak sıfırlamak da mümkün ve seçenek olarak duruyor; hangisinin seçileceği CAD'de paketlemeye bakar (Faz 12 adım 1) |
| 2026-09-07 | `app/tork_olcum.py --en-kotu-izgara` varsayılanı **9 → 13** | Araç, belgenin ondan üretildiğini söylediği sayıyı üretmiyordu: varsayılan ızgarayla 2.2432 Nm / marj 0.892, §5'te ise 2.252 / 0.888 yazıyor. Kontrol koşusu yapıldı — sapma `HEAD`'de de vardı, yani Faz 12'nin değişikliğinden değil. Sebep aramanın çözünürlüğü: seyrek ızgara en kötü duruşu ıskalayıp torku olduğundan KÜÇÜK raporluyor. 13'ten sonra sayı 0.002 Nm'lik bantta duruyor | Belgeyi 2.2432'ye güncellemek de mümkündü ve yanlış olurdu: 2.252 yakınsamış olan sayı, 2.2432 yakınsamamış olan. Varsayılanı 21'e çekmek daha da güvenliydi ama koşu süresini kazançsız uzatırdı — 13'ten sonra kazanç durmuş |
| 2026-09-07 | **Tahrik türetildi**: `azami_kuvvet_nm` + `azami_hiz_rad_s` yerine motor + eklem başına redüksiyon | İki sayı bağımsız yazılıyordu ama tek fiziksel seçimden geliyor ve ZIT yönde hareket ediyorlar. Ayrışmaları yalnız tutarsız bir çift yazılabilmesi değil; §5'in tork süpürmesi torku HIZDAN BAĞIMSIZ gibi fiyatlıyordu, oysa redüksiyonla alınan her Nm aynı oranda rad/s ödemesidir ve o bedelin bağlayıcı olabildiği ÖLÇÜLMÜŞTÜ (0.6 rad/s'de tarama pozları tutturulamıyordu). Türetme bugünkü URDF'i BİREBİR üretiyor, yani §3 kıpırdamadı | Türetilen sayıları `kol.tahrik` bloğuna KOPYALAMAK da mümkündü (uzuv boylarındaki kalıp) ve reddedildi: o türetme pahalı (geometri araması), bu ise üç çarpma — kopyalanan sayı er geç ayrışır (`config/robot.yaml`, "aynı sayı iki yerde durmasın"). `motor_tork_nm`'i 0.3125 yazıp yuvarlamadan kaçınmak da mümkündü; 0.314 tutuldu çünkü kaynağı belgenin kendi ifadesi ("8:1 -> 2.51 Nm") ve girdiyi çıktıya uydurmak olurdu |
| 2026-09-07 | `app/tork_olcum.py` tavanı **URDF'ten** okuyor, ayardan değil | Tahrik eklem başına türetilince "tasarim.tahrik.azami_kuvvet_nm" diye tek bir sayı kalmadı. URDF'ten okumak ayrıca doğru olanı: ölçülen kol, URDF'ten kurulan koldur — `app/tork_dinamik_olcum.py` tavanı zaten oradan türetiyordu ve iki araç aynı kaynağa bakmalı | Ayardan j2'nin oranını okuyup tekrar çarpmak mümkündü; aynı formülün ikinci kopyası olurdu ve URDF elle bozulsa fark etmezdi |
| 2026-09-07 | Oran süpürmesi `--pay`'in YERİNE geçmedi, YANINA kondu | İkisi farklı fiziksel müdahale: `--pay` torku hızdan bağımsız artırır ("daha büyük motor"), `--oran` ikisini birlikte değiştirir ("aynı motor, daha çok redüksiyon"). `--pay`'i silmek §5'in 2026-09-06 tablosunu karşılaştırılamaz kılardı; nitekim 8:1 satırı o tabloyu BİREBİR üretiyor (doyum %21.9, aşma 2.935 mm) ve bu, oran ekseninin eski ölçümü bozmadığının kanıtı | Yalnız `--oran` bırakmak daha temiz görünürdü ve kontrol koşusunu kaybettirirdi |
| 2026-09-07 | Oran SEÇİLMEDİ, yalnız fiyatlandı | Tablo oranın tek boyutunu ölçüyor. Seçimi belirleyen ve HENÜZ ÖLÇÜLMEYEN üç şey daha var: çıkış çözünürlüğü (8:1'de tam adım TCP'de 1.48 mm — 3.0 mm bütçenin yarısı), motor akımı/ısısı (§13), yansıyan atalet. Dördüncüsü mekanik: 12:1 ve üstü iki kademe kayış ister ve paketleme bedeli ancak CAD'de çıkar | 16:1'i bugün ayara yazmak cazipti — aşmayı 2.935'ten 0.122 mm'ye indiriyor. Reddedildi: §3'ün bütün ölçümleri 8:1 ile alındı ve inşa edilebilirliği doğrulanmamış bir oranı yazmak, simülasyonda kazanıp CAD'de kaybetmek olurdu (§14, 2026-09-06 ile aynı gerekçe) |
| 2026-09-07 | **AR4 sınıfı taban ALINMIYOR, mekanizması alınıyor** | §10 satır 1792 bu gerekçe için §14'e atıf yapıyordu ama kayıt yazılmamıştı (2026-09-08'de eklendi). Bizimki 0.376 m / 5 eksen, AR4 sınıfı ~0.6 m / 6 eksen. Erişim §5'e göre bir ÇIKTIdır: hazır geometriyi almak `app/tasarim_turet.py`'nin türetme zincirini ve §3'ün bütün ölçümlerini çöpe atar. Üstelik yerçekimi torku ~L⁴ ölçekleniyor — 1.6 kat uzun kol ≈ 6.5 kat tork, yani büyük kolu almak J2 sorununu ÇÖZMEZ, büyütür. 153 mm'lik uzuvlarımız yazıcıda tek parça çıkıyor; AR4 ölçeğinde parça bölünür ve her ek arayüz doğrudan boşluk bütçesinden yer | Hazır tabanı almak mekanik riski sıfırlardı ama satın alınan şey **başka bir makine** olurdu: erişim, tork ve ölçek zinciri baştan türetilirdi. Alınan şey mekanizma bilgisi (kayış yerleşimi, redüktör kalıbı), geometri değil |
| 2026-09-08 | **Kırpılmış kontur reddediliyor — eşik YOK, topolojik ölçüt var** | Görüntü/maske kenarına değen leke mevcut süzgeçlerin İKİSİNİ DE geçiyordu. Ölçüldü (0.542 mm/px, 12 mm delik): lekenin %63'ü kesilene kadar alan süzgecinden geçiyor ve merkezi **3.36 mm** kayıyor — §3'ün TOPLAM hata bütçesi kadar. Solidity hiç koruma vermiyor (kırpmanın her aşamasında 0.96-0.98), çünkü daireyi düz bir kenarla kesince kalan parça yine dışbükeydir. Sinsi tarafı: kayma eşleştiricinin `azami_artik_m`'sinin (3 mm) altında kaldıkça tespit GEÇERLİ inlier sayılır, oturtmayı içeriden bozar ve sapma istatistiğinde görünmez | Plan `dedektor.delik.kenar_payi_piksel` diye bir eşik öngörüyordu; ölçüm onu ÇÜRÜTTÜ. `config/vision.yaml`'ın kendi baş kuralı piksel eşiği yazmayı yasaklıyor ve soru zaten büyüklük sorusu değil: kontur bölgenin kenarına ya değer ya değmez. Teğet geçen sağlam deliği de elemenin bedeli sıfır (kayması 0.02 mm) ve tarama pozları zarfın köşesinde bile 89 piksel kenar payı bırakıyor. Ölçülen etki: `app/olcum.py` 600 tespitte **birebir aynı** (0.047 / 0.197 mm, 0 kaçırılan) |
| 2026-09-08 | Öğretilen tarifin eksik `simulasyon:` bölümü **hücrenin varsayılanlarından** dolduruluyor | `sim/sahne.py` altı alanı zorunlu okuyordu ve öğretilen tarifte o bölüm YOK — olmaması da doğru: öğretme gerçek bir parçayı ölçer, operatör kumpasla renk ölçemez. Sonuç: öğretilen tarif sahnenin parçası yapılamıyordu, operatörün YAML açıp renk yazması gerekiyordu. §2 madde 8'in "programcılık bilmeyen operatör" şartıyla çelişen tek somut engel buydu ve Faz 17'nin "panelden tek tuşla aç" maddesinin ön koşuluydu | Varsayılanları koda gömmek en kısa yoldu ve docs/CODING_RULES.md'yi ihlal ederdi. Tarife yazmak da reddedildi: renk, kütle ve gezinme zarfı PARÇANIN değil SİMÜLATÖRÜN bilgisidir — kolun nereye uzanabildiği hücrenin gerçeğidir. Gezinme aralığı bilerek **sıfır genişlikte**: öğretilen parçanın boyu bilinmediği için zarf türetilemez, uydurulmuş bir aralık büyük plakayı kadrajın dışına taşırdı. Tarifin kendi bölümü her zaman önce gelir (test) |
| 2026-09-08 | Ölü ayarlar temizlendi ve şema denetimi **ters yöne** çevrildi | `dedektor.plaka.esikleme` ve `dedektor.delik.dairesellik_bildir` gerekçeli yorumlarıyla dosyada duruyordu ama kod ikisini de hiç okumuyordu. Değerini değiştiren biri davranışın değişmesini bekler, hiçbir şey olmaz — docs/CODING_RULES.md'nin "kodda sabit sayı olmaz" kuralının tersten ihlali: sayı ayarda, davranış kodda sabit. `esikleme` artık OKUNUYOR ve doğrulanıyor (bilinmeyen değer `DedektorHatasi`), `dairesellik_bildir` SİLİNDİ | Yalnız iki ayarı düzeltmek üçüncüsünün doğmasını engellemezdi. `tests/test_dedektor.py`'deki AST denetimi zaten "kod olmayan ayarı okumasın" diyordu; yanına "ayar okunmayan davranışı anlatmasın" kondu. Yeni test, uydurma bir anahtar eklenerek kırıldığı doğrulanarak yazıldı |
| 2026-09-09 | **Arayüz PySide6 (Qt)** — Tk değil, FastAPI değil | Faz 17 metin girişi, tablo ve açılır liste istiyor; `app/ekran.py`'nin cv2 çizimi bunu yapamaz. ÖLÇÜLDÜ: bu makinede çalışan tek `tkinter` **Tk 8.5** (sistem Python 3.9.6) ve Retina'da bulanık çiziyor; Homebrew 3.14'te `_tkinter` hiç yok. Qt LGPL, Python 3.9 destekli ve gerçek giriş bileşenleri var | FastAPI + tarayıcı §14'te (2026-09-04) zaten "hedefin çevresine harcanan zaman" diye reddedilmişti ve itiraz hâlâ geçerli: hücre bilgisayarında sunucu, tarayıcı ve iki süreç arası durum eşitleme demek. Tk, sürüm engeli olmasa bile tabloyu ve açılır listeyi Qt kadar taşımıyor |
| 2026-09-09 | Bağımlılık **`PySide6-Essentials`**, `PySide6` değil | Kullandığımız her şey (QtCore/QtGui/QtWidgets) Essentials'ta. Fark ölçüldü: **106 MB** indirmeye karşı üstüne **450+ MB** `pyside6-addons`. Addons'ın getirdiği QtWebEngine gömülü bir Chromium'dur; Qt3D, Charts, Multimedia da öyle — hücre bilgisayarında hiçbiri koşmayacak, hepsi CI'da her koşuda ödenen bedel ve gereksiz saldırı yüzeyi | Tam paketi almak "ileride lazım olur" diye savunulabilirdi; lazım olduğu gün eklemek tek satır. Bugün ödemek ise her gün ödemek |
| 2026-09-09 | Ölçüm arayüzde **ayrı SÜREÇTE** koşuyor, iş parçacığında değil | Önce `QThread` yazıldı ve arayüz YİNE dondu: PyBullet'ın yazılım oluşturucusu `getCameraImage` boyunca GIL'i bırakmıyor. Olay döngüsünün kalp atışı ölçüldü (hedef 10 ms) — QThread: 12 blok × ~545 ms, **7.2 saniyenin 6.56'sı bloklu**; ayrı süreç: 100 ms'i aşan **sıfır** blok, **0.00 s**. İkinci kazanç: ölçüm gerçekten iptal edilebiliyor — koşan bir iş parçacığı güvenle öldürülemez, PyBullet çağrısının ortasında kesilirse süreç bozulur | İş parçacığı yeterli SANILDI ve ölçülene kadar öyle görünüyordu; gerçek kamerada da (Faz 15) yeterli OLACAK, çünkü USB yakalama GIL'i bırakır. Ama simülasyonda donan bir arayüz demoda (Faz 18) donar. "Gerçekte düzelir" diyerek geçmek, simülasyonu kandırmanın tersten hâli olurdu |
| 2026-09-09 | Öğretme ekranı **milimetre ve derece** ister | Birim kuralı (metre/radyan) KOD ve AYAR içindir; ekran sunum katmanıdır ve çevrim tek yerde yapılır (`arayuz/form.py`). Operatör kumpasa bakıyor ve kumpas 12.0 mm yazıyor; ondan 0.012 yazmasını istemek §2 madde 8'in "programcılık bilmeyen operatör" şartına konan gereksiz bir engel. Ondalık kayması 10 kat hatadır ve çap için çapraz kontrol var, PLAKA BOYU için YOK: 0.12 yerine 12 yazılsa dedektör alan süzgecini geçemez ve hata operatöre yalnız "plaka bulunamadı" diye görünür | Ekranda metre istemek kuralı tek satırda tutardı ama kuralı korumak için işi bozmak olurdu. Çevrimin iki yerde yapılması ise asıl tehlike; o yüzden sınır tek dosyada ve testle sabitlendi |
| 2026-09-09 | Delik tipi kataloğu ve varsayılanı **ayara** taşındı | Katalog `app/ogretme.py` içinde sabit bir sözlüktü ve arayüz de aynı listeyi gösterecekti — ikinci kopya ayrışsaydı aynı tip adı bir yerde geçerli bir yerde tanımsız olurdu. Varsayılanın ayara taşınması ise BİR HATANIN sonucu: açılır liste alfabetik sıralanınca başa `gecis` düşüyordu (`hedef: false`) ve öğretilen plakada kol hiçbir deliğe gitmiyordu. Hata hiçbir yerde görünmüyor — senaryo sessizce "0 dokunuş" der, sapma ölçüsü boş çıkar | Arayüzde "vida"yı sabit yazmak en kısa yoldu ve üçüncü kopyayı üretirdi. Hata uçtan uca koşuda yakalandı; bekçisi artık bir test: varsayılan tipin `hedef` alanı true olmak ZORUNDA |
| 2026-09-09 | Öğretme penceresi panelle **AYNI SÜREÇTE** açılıyor | Plan "ölç, sonra karar ver" diyordu ve ölçüldü: macOS'ta cv2 penceresi → `destroyAllWindows` → Qt `exec()` → yine cv2 penceresi → İKİNCİ Qt `exec()` sırası sınandı, beşi de çalıştı. Aynı süreç ~2 saniyelik açılış bedelini ve iki taraf arasında durum taşımayı ortadan kaldırıyor | Ayrı süreç daha yalıtımlıydı ve arayüz çökse panel ayakta kalırdı; onun yerine çağrı `try/except` ile sarıldı — pencere düşerse seans düşmez, kol durmuş hâlde bekler. NOT: ölçümün kendisi yine ayrı süreçte koşuyor, ama o başka bir sebeple (GIL) |
| 2026-09-09 | Öğretme tuşu YALNIZ kol durmuşken çalışır | `devam_bekle` içinde kabul edilir, `yokla` içinde yok sayılır. `yokla` kol HAREKET EDERKEN çağrılıyor; orada pencere açılsaydı operatör kolu göremeden ekrana bakar, kol da hareketine devam ederdi — Faz 11'in güvenlik şartının tam tersi | Her an kabul etmek "daha kullanışlı" görünürdü. Faz 11 zaten operatörün kolu görmesi için yapılmıştı; onu ilk yeni özellikte delmek, fazın kendisini iptal etmek olurdu. İki yön de testli |
| 2026-09-09 | Panel öğretilen tarife geçer ama `cell.yaml` DEĞİŞMEZ | Geçiş olmasaydı operatörün yeni tarifi kullanmak için ayar dosyasını elle düzenlemesi gerekirdi — §2 madde 8'in kapatmaya çalıştığı engelin ta kendisi. Dedektör, model ve sahne BİRLİKTE yenilenir; biri eskide kalsaydı hiçbir şey patlamaz, dedektör yanlış ölçüde plaka arar ve bütün tespit sessizce boşa düşerdi | Dosyayı kalıcı değiştirmek daha "tamamlanmış" görünürdü ve §14 (2026-09-07) tam olarak onu reddetti: ayar makine tarafından yazılırsa hangi ölçümün hangi ayarla alındığı bilinmez. Geçiş o seans içindir; hangi ürünün koştuğu mühendisin kararıdır |
| 2026-09-09 | Dayanıklılık **ölçüldü, düzeltilmedi** | Altı bozunum süpürüldü ve kopma noktaları §3'e yazıldı. Bulgular düzeltmeye çevrilmedi: hangi bozunumun gerçekten sorun olduğunu simülasyon söyleyemez. Gradyanı bugün düzeltmek, gerçek hücrede olmayan bir soruna kod yazmak olabilir; tablo ise Faz 15'te nereye bakılacağını hazır tutuyor | Bulunan her kusuru hemen düzeltmek doğal refleksti. Reddedildi çünkü düzeltmenin doğruluğu ancak gerçek kamerayla sınanabilir — sim'de kazanıp gerçekte kaybetme kalıbı. İki bulgu yine de bugünden not edildi: aydınlatma asimetrisi (`leke_esik_orani` oranı yukarı sıkıştırıyor) ve gradyanın SESSİZ olması (delik sayısı doğru, konum 2.48 mm kayıyor) |
| 2026-09-09 | Örtüşme ve kadraj kaymasında **delik kaybı kopma sayılmaz** | Örtülen ya da kadraj dışına çıkan delik gerçekten görünmüyor; görünmeyeni bulmadı diye dedektöre "koptu" demek ölçümü yanlış okumaktır. O iki bozunumda ölçüt yanlış tespit ile sapmadır — görünmeye devam eden delikler hâlâ doğru okunuyor mu | Tek bir ölçüt bütün bozunumlara uygulanabilirdi ve tablo daha düzenli görünürdü; ama örtüşme satırı "dedektör %10 örtüde koptu" derdi ve bu YANLIŞ bir cümledir. Ayrım ayarda duruyor (`gorunmezlik_bekleniyor`), kodda gömülü değil |
| 2026-09-09 | Simetri, ÖĞRETME anında uyarılıyor — ret değil | Öğretilen örüntü 180° dönme altında kendisiyle örtüşüyorsa ve besleme yönü beyan edilmediyse onay ekranında kırmızı satır çıkar. Ölçüldü: öncelsiz simetrik parçada 100 oturtmanın **100'ü belirsiz**, kimlik doğruluğu **%44**, oturtulmuş sapma 0.0196 → **37.58 mm**. Ham tespit ve oturtma artığı ise BİT DÜZEYİNDE AYNI kalıyor — hata sapma ölçüsünde görünmüyor. Düzeltmenin en ucuz olduğu an öğretme anıdır | Reddetmek düşünüldü ve reddedildi: operatör besleme yönünü gerçekten bilmiyor olabilir ve sistem zaten güvenli tarafa düşüyor (`yetenek/hedefler.py` belirsiz oturtmada hedef üretmiyor — ölçüldü, üretilen hedef 0). Kaydı engellemek, bilgisi olmayan operatörü hiç tanıtamaz hâle getirirdi |
| 2026-09-09 | Kurtarılabilir sınıf artık **tekrar deniyor** (`azami_otomatik_deneme`) | §4 2026-08-17'den beri o sınıf için "tekrar dene, atla" diyordu; kodda yalnız "atla" vardı. Sayaç operatörünkinden AYRI: paylaşsalardı makine, hücreye bakıp karar veren insanın "yeniden dene" hakkını tüketmiş olurdu | Tek sayaç daha basitti ve yanlış olurdu. Ayrıca fark simülasyonda ÖLÇÜLEMEZ — sim belirlenimci, ikinci deneme birincisinin kopyası; üstelik bugünkü koşuda hiç kurtarılabilir hata çıkmıyor (300/300 başarılı). Doğruluğu bu yüzden ölçümle değil testle sabitlendi: sahte kol ilk inişte düşüp ikincisinde tutuyor. Değer 1 seçildi çünkü bedeli bilinen ve küçük, kazancı ancak gerçek kolda ölçülebilir (Faz 16) |
| 2026-09-09 | §3'ün çevrim süresi alanına **hedef değil regresyon sınırı** yazıldı | Alan 2026-08-17'den beri "(doldurun)" ve tetiği "ilk gerçek işin şartnamesi" — öyle bir iş yok, sayı uydurulmadı. 7.5 s/delik sınırı hedefe ulaşmak için değil BOZULMAYI yakalamak için: hızı düşüren ya da yola adım ekleyen bir değişiklik çevrimi uzatıyordu ve hiçbir yerde görünmüyordu. Ölçülerek konuldu (bugünkü 6.65-6.81, sınır en kötünün %10 üstü) ve CI'da koşuyor | Hedef uydurmak alanı doldururdu ve hiçbir şey söylemezdi. Duvar saatiyle ölçmek de reddedildi: CI yükü altında kararsız olurdu. Süre sürücünün zaman damgasından geliyor (adım x dt), makineden bağımsız — iki koşu birebir aynı sayıyı verdi, o yüzden tek turluk (~3 s) bir test yetiyor |
| 2026-09-21 | Test eşikleri **ayara taşındı** (`config/regresyon.yaml`) | docs/CODING_RULES.md "kodda sabit sayı olmaz" diyor ve kural test tarafında uygulanmamıştı: `_ORTALAMA_ESIK_MM = 0.30` test kodunda duruyordu. Kalıp zaten vardı — çevrim süresi sınırı tarifte. Artık her sınırın yanında ölçüm günlüğü ve payı yazılı | Test eşiklerinin üretim ayarı olmadığı, dolayısıyla kuralın onları kapsamadığı savunulabilirdi. Reddedildi: bir sayının nereden geldiğini üç ay sonra soracak kişi için test eşiği ile üretim eşiği arasında fark yok. Dosya ayrı tutuldu ki üretim ayarıyla karışmasın |
| 2026-09-21 | Dedektör sınırları **5-6 kattan ~1.6 kata** daraltıldı | Ölçülen 0.047/0.210 mm, sınır 0.30/1.00 idi: doğruluk 5-6 kat bozulsa CI yeşil kalırdı. Daraltmadan ÖNCE belirlenimcilik ölçüldü (aynı yerleşimde 4e-8 mm fark, ayrı süreçte birebir aynı) — ölçülmeseydi sıkı sınır CI'ı kırılgan yapardı. Oturtma artığına ilk kez MUTLAK sınır kondu: göreli test ("oturtulmuş < ham") kimlik kaybını görmez, yaw önceli deneyinde ham bit düzeyinde aynı kalmışken oturtulmuş sapma 37.58 mm'ye çıkmıştı | Sınırı ölçülenin hemen üstüne çekmek (1.1x) daha sıkı olurdu ve reddedildi: macOS ile Linux CI arasındaki fark HENÜZ ÖLÇÜLMEDİ, yerelde ölçülemez. 1.6 kat o bilinmeyene ayrılan paydır ve ilk CI koşusu farkı söyleyince §3'e yazılacak — sınır sessizce gevşetilmeyecek |
| 2026-09-21 | `app/olcum.py` CI'a **kısa modda** girdi (`--tur`) | §3'ün birincil tablosunu üreten araç hiçbir testten geçmiyordu; sessizce bozulsaydı ancak elle koşan biri görürdü. 3 tur ~2.2 s ve çıkış kodu sapma, kaçırılan, yanlış sınıflandırma, oturtma geçerliliği, kimlik doğruluğu ve hedef listesinin hepsine birden bakıyor. Kısa koşunun yetmesi belirlenimcilikten geliyor, tahminden değil | Tam koşuyu (100 tur, ~30 s) CI'a koymak düşünüldü ve reddedildi: belirlenimcilik ölçüldüğü için 100 tur ile 3 tur aynı şeyi söylüyor, 100 tur yalnız kuyruğu daha iyi örnekliyor. `--tur` bayrağına VARSAYILAN VERİLMEDİ — verilseydi §3'ün tam koşusu sessizce kısalır ve tablodaki sayı artık 100 turu temsil etmezdi |
| 2026-09-21 | Duraklatma **fiilen çalışmıyordu**; çeviri artık "karar yok" diyebiliyor | `CviKapisi._tusu_karara_cevir` tanımadığı her tuş için DEVAM diyordu. `cv2.waitKey` tuş yokken -1 döner, `& 0xFF` onu 255 yapar; `devam_bekle` bu yüzden ~30 ms sonra DEVAM ile çıkıyor, hareket yeniden komutlanıyordu. Kök sebep aynı çevirinin İKİ ZIT bağlamda kullanılmasıydı: kol yürürken "tuş yok = devam" doğru, kol dururken "tuş yok = bekle" olmalı. Çeviri artık `Optional[Karar]` döndürüyor, kararı bağlam veriyor | Varsayılanı DURAKLA yapmak düşünüldü ve reddedildi: o zaman `yokla()` her turda duraklatırdı ve kol hiç yürümezdi. Bağlam parametresi (`kol_durmus`) ayrıca AYNI TUŞUN iki anlamını çözüyor — ayar boşluğu hem `duraklat` hem `devam` listesinde ve sıra yüzünden `devam`daki boşluk hiç görülmüyordu |
| 2026-09-21 | Panel testlerinin **sahte kapısı** bu açığı 15 gün gizledi | `tests/test_panel.py` gerçek `CviKapisi` yerine `ScriptliKapi` kullanıyordu ve sahte kapı "tuşa basılmadı" durumunu hiç üretmiyordu. Üstelik `test_bilinmeyen_tus_devam_der` adlı bir test hatayı SÖZLEŞME olarak sabitliyordu. Yeni testler `cv2.waitKey`i sahteleyip GERÇEK davranışını (-1) üretiyor ve "kaç kez çağrıldı" sayılıyor — "blokladı mı" sorusu ancak böyle cevaplanır | Sahte kapı hâlâ yerinde ve kalmalı: çoğu panel testi tuş davranışını değil çevrim mantığını sınıyor. Eklenen şey sahtenin yerine geçmiyor, sahtenin GÖREMEDİĞİ yeri kapatıyor. Her iki yeni test önce ESKİ kodda koşuldu ve ikisi de düştü — düşmeseydi zırh değil süs olurdu |
| 2026-09-21 | Ölümcül sınıf gerçekten **kilitleniyor**; `HAZIR → HATA` eklendi | §4 2026-08-17'den beri "dur ve kilitlen" diyordu, kod yalnız hedef döngüsünü kırıyordu: tur başlangıca DÖNÜYOR (bir hareket!) ve `tamamlandi=True` diyordu, panel sonraki tura giriyordu. Ayrıca durum makinesinde HAZIR→HATA yoktu ve `GecersizGecis` özgün hatayı maskeliyordu | Kilitlenmeyi `dolasma` katmanında yapmak düşünüldü ve reddedildi: orası tek bir deliğin sonucunu bilir, turun ne yapacağını değil. Karar `cevrim`de veriliyor ve `TurSonucu.olumcul` bayrağıyla taşınıyor — panelin tarifi yeniden okuyup sınıflandırmayı ikinci kez türetmesi, ayrışabilecek bir kopya olurdu |
| 2026-09-21 | Kurulum `try/finally` içine alındı; koruma sessiz kapanmıyor | `Panel.kos` içinde `_bagla()` try bloğunun DIŞINDAYDI: kol bağlandıktan sonra kamera/dedektör/model/sahne kurulumundan biri düşerse `_kes()` hiç koşmuyordu — gerçek hücrede bağlı ve enerjili bırakılmış bir kol. Ayrıca `Koruma.ayardan` `carpisma` bölümü yoksa (ya da adı yanlış yazılmışsa) tek satır log bile düşmeden `None` dönüyordu; fonksiyonun kendi docstring'i bunun tersini söylüyordu | Korumanın yokluğunda hareketi tamamen reddetmek düşünüldü ve bu tura alınmadı: `app/senaryo.py` ve ölçüm araçları korumasız da koşabilmeli, karar tarifin. Bugün yapılan şey sessizliği bitirmek — operatör ekranına `!koruma kapali` satırı bir sonraki turda eklenecek |
| 2026-09-21 | Kalibrasyon kontrolü **kesilebilir** oldu | `_Baglam.olc` hareketi `while not bitti_mi(): pass` ile bekliyordu; `yetenek/bekleme.py` tam bu kalıbı kaldırmak için yazılmıştı ama bu kopya gözden kaçmıştı. Kontrol SEANS BAŞINDA, panel penceresi açıkken koşuyor ve kol altı poza gidiyor — o süre boyunca durdurma tuşu çalışmıyordu | `bekleme.hareket_bitene_kadar` doğrudan çağrılamadı: o `Hucre` ister, kalibrasyon aracında `Hucre` yok (ve olmamalı — bu yetenek katmanı değil). Aynı karar `_bekle()` olarak kuruldu. Kapı İSTEĞE BAĞLI: verilmezse davranış birebir eski, böylece ölçüm araçları ve testler etkilenmiyor. Ölçüm araçlarındaki aynı kalıp bilerek bırakıldı — onlar operatörsüz koşuyor |
| 2026-09-22 | CI her koşuda **ölçümü loga yazıyor**; platform farkı ölçüldü ve YOK | Zırh yeşil/kırmızı söylüyordu ama SAYIYI söylemiyordu (pytest çıktıyı yutuyor). Eklenen adım `app/olcum.py --tur 10` koşturup sonucu loga düşürüyor — kapı değil KAYIT, kapı zaten `tests/test_olcum.py`. İlk koşu açık soruyu kapattı: macOS ile Linux basılan her basamakta aynı (0.048 / 0.155 / %100 / 0.0192). Belirlenimcilik platformu da kapsıyor | Sınırları şimdi daraltmak cazipti ve reddedildi: ~1.6 katlık pay yalnız platform için ayrılmamıştı — runner donanımı, kütüphane ara sürümleri ve tur sayısının kuyruğu ne kadar örneklediği de aynı payın içinde ve üçü de ölçülmedi. Bir bilinmeyenin sıfır çıkması diğer ikisini ölçülmüş yapmaz |
| 2026-09-22 | Yüzey parlaklığı **uzamsal alan** oldu; 2026-09-09'un "düzeltme üretme" kararı AŞILDI | O karar "hangi bozunumun gerçek sorun olduğunu sim söyleyemez" diyordu ve hâlâ doğru. Aşılmasının sebebi şu ayrım: düzeltilen şey bozunumun belirtisi değil, **modelin kendi varsayımı** — "plaka her yerde aynı parlaklıkta". Bu varsayım gerçek hücrede de yanlıştır, çünkü her aydınlatma bir miktar tek yönlüdür. Ölçülen: gradyan 0.4'te sapma 2.480 → 0.121 mm, kopma 0.4 → 0.7; parlama 80 → 120; örtüşme 0.1 → 0.2 | Gürültü için ön işleme eklemek aynı turda REDDEDİLDİ ve o karar değişmedi: PyBullet gürültüsüz, faydası sim'de ölçülemez. Ayrım burada net — gradyan düzeltmesi varsayımı onarıyor, blur eklemek belirtiyi bastırırdı. Doğruluğun kanıtı bozulmamış sahnenin BİT DÜZEYİNDE aynı kalması; kıpırdasaydı düzeltme değil kaydırma olurdu |
| 2026-09-22 | Gürültü dayanıklılığı **kötüleşti** (45 → 30) ve bu kabul edildi, gizlenmedi | Blok persentilleri gürültüyle oynuyor, eşik alanı da gürültülü oluyor; tek sayı bu açıdan daha kararlıydı. Kazanç üç bozunumda (gradyan, parlama, örtüşme), bedel birinde. PyBullet gürültüsüz olduğu için bu satır sentetik bir zorlamadır ama ölçülen bir gerilemedir | Pencereyi büyüterek gürültüyü kurtarmak denendi (süpürme §3'te): 6.0'da gürültü aynı kalıyor, gradyan ise 0.7'den 0.5'e DÜŞÜYOR. Yani takas pencereyle çözülmüyor; çözümü gerçek kamerada ön işlemedir ve o Faz 15'e ait |
| 2026-09-23 | Dedektör **tanı** üretiyor ama tanı HİÇBİR KARARA girmiyor | Üç sayı (ölçek, yüzey parlaklığı, doygunluk oranı) zaten hesaplanıyor ve yerel değişken olarak atılıyordu; operatör ekranı onlarsız "plaka yok"tan başka bir şey söyleyemiyordu. Sınır keskin çizildi: **ölç ve BİLDİR, asla DAVRAN.** Doygunluk oranı hiçbir eşiğe beslenmiyor, çünkü dedektörün doygunlukta ne YAPACAĞI ayrı bir işin konusu (PR 3) ve o iş bir eşik seçmek zorunda — eşiği uydurmak yerine bu ekrandan gelen ölçümle seçsin diye tanı önce geldi. Atıl olduğu KANITLANDI: `doygunluk_esigi` 250→200 oynatıldı, §3 rakamları bit düzeyinde aynı kaldı | `Detector` arayüzüne zorunlu bir `tani()` metodu eklemek reddedildi: "yüzey parlaklığı" klasik eşiklemeye özgü bir kavramdır, öğrenme tabanlı bir dedektörde karşılığı yoktur ve zorunlu metot onu bu sayıyı UYDURMAYA zorlardı. İsteğe bağlı `TaniVerebilen` protokolü kullanıldı. Tanıyı dedektörden BAĞIMSIZ hesaplamak da reddedildi — bildirilen parlaklık dedektörün kullandığı parlaklık olmazsa, operatöre dedektörün davranışını AÇIKLAMAYAN bir sayı gösterilmiş olurdu |
| 2026-09-23 | Önizleme tespitleri **çocuk süreçte cv2 ile** çiziliyor; `vision/cizim.py`'nin saf karar katmanına ayrılması REDDEDİLDİ | Yol haritası "karar mantığı saf bir katmana ayrılır, cv2 ve Qt aynı kararı iki backend'de uygular" diyordu. `vision/cizim.py` zaten yazılmış ve testli: etiket çakışma çözümü, kontrast şeridi, renkler ayardan. cv2 zaten ölçüm sürecinde. Aynı çizimi Qt'de yeniden yazmak, BUGÜN İKİNCİ BİR TÜKETİCİSİ OLMAYAN bir soyutlama üretmek olurdu — ve etiket yerleşimi metin genişliği ölçmeyi gerektirdiği için saf katmana bir "ölçer" enjekte etmeyi de gerektirirdi. cv2 sınırı korundu ve ilk kez TESTLE bağlandı: `arayuz/` ne cv2'yi ne de cv2 import eden bir vision modülünü içe aktarabiliyor | Ayrıştırma yapılsaydı renk/şekil kararları ilk kez doğrudan test edilebilir olurdu ve bu gerçek bir kazançtı. Ertelendi, iptal edilmedi: ikinci bir sunum (FastAPI, §14 2026-09-04) geldiği gün gerekçe doğar. Bugün yok |
| 2026-09-23 | Ölçüm süreci **uzun ömürlü** oldu — gerekçesi ÖLÇÜMDE ÇÜRÜDÜ, karar başka sebeplerle korundu | Gerekçe "her önizleme ~2 s bağlantı bedeli ödemesin" idi. **Ölçüldü: ilk önizleme 0.88 s, sonrakiler 0.71 s — kazanç önizleme başına 0.17 s**, varsayılanın onda biri. Varsayımın kaynağı bulundu: §14'ün (2026-09-09) "~2 saniyelik açılış bedeli" **Qt/panel** sürecini ölçüyordu, PyBullet bağlantısını değil; PyBullet DIRECT bağlanması 0.089 s. Karar yine de korundu, ama ARTIK BAŞKA GEREKÇELERLE: (1) "Ölç" aynı bağlantıyı kullanıyor, (2) pencere kapanınca çocuk bağlam yöneticisinden çıkıp kol bağlantısını KENDİ kapatıyor — `terminate()` bunu yapmaz ve gerçek hücrede kolun enerjili bırakılmaması demek budur, (3) gerçek sürücüde kolu tekrar tekrar bağlayıp kesmenin bedeli HİÇ ÖLÇÜLMEDİ ve sim bunu söyleyemez | Tek atımlığa dönmek değerlendirildi: 0.17 s daha yavaş, daha az kod. Reddedilmedi çünkü yanlıştı — yukarıdaki üç sebep yüzünden reddedildi ve üçü de süreyle ilgili değil. Çürüyen gerekçe SİLİNMEDİ, çürüdüğü yazıldı: üç ay sonra "bu karmaşıklık neden var" diye soran kişi hız cevabını bulup inanmamalı |
| 2026-09-23 | Öğretme penceresine **kamera görüntüsü girdi** — 2026-09-09'un "yeri burası değil, ayrı bir karardır" notu böyle kapandı | O not doğruydu ve karar şimdi verildi: görüntü AYRI SAYFADA duruyor, onay sayfası hâlâ fotoğrafı değil ÖLÇÜLEN GEOMETRİYİ çiziyor. İki sayfa iki farklı soruya bakıyor — önizleme "kamera ne görüyor", onay "tarife ne yazılacak". Kapattığı boşluk `arayuz/form.py:17-19`'da yazılıydı ve uçtan uca DOĞRULANDI: plaka boyu 120 yerine 12 mm beyan edildiğinde ekran 0.88 saniyede *"Plaka BULUNAMADI — bulduğum en büyük kontur 120x80 mm"* diyor. Eskiden bu, 7.2 saniyelik bir ölçümün sonunda sebepsiz bir "plaka_yok" idi | CANLI AKIŞ yine REDDEDİLDİ ve §8'in 2026-09-07 ölçümü hâlâ geçerli: 640x480 bir kare 565 ms. Akış, iş kamerasının çözünürlüğünü düşürmeyi gerektirirdi ve o da dedektörün girdisini değiştirip §3'ün bütün tablolarını yeniden koşturmak demekti. İstek üzerine TEK KARE yeterli: operatör kadraja sürekli değil, ölçümden önce bakıyor |
| 2026-09-22 | Arama bölgesi ile parlaklık referansı **ayrıldı** | Alan ilk denemede arama maskesinden hesaplandı ve bozulmamış sahnede 13 yanlış tespit çıktı: arama maskesi plakanın dışına bilerek taşıyor, kenar bloklarının persentili masa ile plaka arasına düşüyor ve eskiden tek parça olup alan süzgecine takılan masa halkası parçalanıp delik boyutuna iniyordu. İkisi farklı sorular — biri "nereye bakayım", diğeri "yüzey ne kadar parlak" | Halkayı ayrı bir süzgeçle elemek düşünüldü ve reddedildi: bu, yanlış maskeden doğan bir belirtiyi ikinci bir kuralla bastırmak olurdu. Sebep maskenin kendisiydi |
| 2026-09-22 | Gradyan testi **sentetik karede yazılamadı** ve sahte bir kare uydurulmadı | Önce `tests/test_dedektor_sentetik.py`'de denendi: elle çizilen plakada eski kod da yeni kod da aynı sapmayı veriyor (0.2548 mm, gradyan 0.0-0.8 arasında değişmiyor). Sebep sentetik karenin doğası — plaka 174, delik 17 DÜZ boyanıyor, geçiş tek piksel; eşiğin nereye düştüğü bir şeyi kıpırdatmıyor. Test render'lı dosyaya taşındı ve eski dedektörde **2.317 mm** ile düşüyor | Kareyi düşecek biçimde çizmek mümkündü ve yapılmadı: o, testin hatayı yakalaması değil, hatayı taklit eden bir kare uydurulması olurdu. Geçen bir test zırh değil süstür; ölçüt, testin ESKİ kodda düşmesidir |
| 2026-09-24 | Öğretme ölçümü **var olan kapıya takıldı**; yeni durdurma altyapısı YAZILMADI | `yetenek/kapi.py` ve `yetenek/bekleme.py` Faz 11'den beri duruyor ve `yokla()` her hareket yoklama döngüsünün İÇİNDE çağrılıyor; öğretme hücresi ise `kapi` verilmeden kuruluyordu. Gereken tek şey `BayrakKapisi` — çağrılabilir alan, `multiprocessing` bilmeyen bir kapı. **PR 4'ün bu konudaki gerekçesi YANLIŞTI** ve düzeltildi: `arayuz/isci.py` *"işbirlikçi iptal ancak poz sınırlarında (~2.5 s) tutardı ve `yetenek/` katmanına iptal kontrolleri serpiştirmeyi gerektirirdi"* diyordu; kontroller zaten serpiştirilmişti ve gecikme ölçüldüğünde **0.052-0.498 s** çıktı | Kuyruktan iptal bayrağı geçirmek reddedildi: çocuk bir isteği işlerken kuyruğu okuyamaz. `multiprocessing.Event`'i doğrudan `Hucre`'ye vermek de reddedildi — yetenek katmanına taşıma teknolojisi sokardı; çağrılabilir olunca aynı kapı `threading.Event`, ağ yoklaması ya da testte `lambda: True` ile çalışıyor |
| 2026-09-24 | Durdurma **iki kademeli**, operatörün gördüğü düğme BİR | Yumuşak durdurma kolu durduruyor ve **bağlantıyı yaşatıyor** (sonraki önizleme 0.683 s, `kurulus_s` değişmiyor); cevapsız kalırsa `terminate()` devreye giriyor. Kademeyi sistem seçiyor | İki düğme ("Durdur" + "İptal") reddedildi: operatöre kendi bilemeyeceği bir soru sorardı — kol o anda kamera render'ının mı hareketin mi ortasında. Yalnız yumuşak durdurma da reddedildi: `getCameraImage` ortasında kapı yoklanamıyor ve takılmış bir sürücüde hiçbir çıkış kalmazdı |
| 2026-09-24 | Kapı **kare döngüsünde de** yoklanıyor — `yetenek/bekleme.py` yetmiyor | Ölçüldü: yalnız hareket beklemelerinde yoklanırken durdurma gecikmesi **1.204 s**, kare döngüsüne de konunca **0.052-0.498 s**. Sebep basit — kare almak hareket değil ve poz başına dört kare ~2.4 saniye sürüyor, yani durdurma ancak bir sonraki poz geçişinde yakalanıyordu | Gecikmeyi kabul etmek mümkündü ("2.4 saniye de bir cevaptır") ve reddedildi: operatör düğmeye bastıktan sonra kolun kare almaya devam etmesini izliyor ve düğmenin çalışmadığını sanıyor. Kapısız hücrede satır atıl — `OtomatikKapi` daima DEVAM döndürüyor, §3 rakamları bit düzeyinde kıpırdamadı |
| 2026-09-24 | Üzerine yazma koruması **çekirdeğe** kondu, sunuma değil; ve **yedek alınıyor** | `yaz()` sessizce üzerine yazıyordu; ad olarak `plaka` yazan bir operatör senaryonun referans tarifini siliyordu. Koruma sunuma konsaydı YALNIZ o yolu korurdu — yazan üç taraf var (komut satırı, arayüz, yarınki üçüncüsü). Varsayılan katı: `uzerine_yaz=False` → `UzerineYazmaHatasi`. Öğretilmiş/elle yazılmış ayrımı yalnız UYARININ AĞIRLIĞINI değiştiriyor, davranışı değil | Elle yazılmış dosyayı tamamen reddetmek reddedildi: meşru bir yeniden öğretmeyi de bloklardı. İki ayrı davranış (birinde yedek, diğerinde değil) da reddedildi — ikisinden birinin sınanmadan kalması demekti. `QMessageBox` kullanılmadı: depoda hiç modal diyalog yok ve sayfa durumu olarak kurmak pencere açmadan sınanabiliyor |
| 2026-09-24 | Simetri uyarısı **çiziliyor**, ve gölge KARARIN kullandığı sayılardan | Uyarı 2026-09-09'dan beri yalnız metindi; metin belirsizliği anlatıyor, GÖSTERMİYOR. `simetrik_mi` içindeki yansıma hesabı `yansima_noktalari` olarak çıkarıldı ve hem karar hem çizim onu çağırıyor. Gölge **hale** olarak, delik çemberinden büyük çiziliyor — aynı yarıçapla çizilmişti ve GÖRÜNMÜYORDU: örüntü simetrikse yansımalar deliklerin tam üstüne düşüyor ve düz çember kesikliyi örtüyordu, yani gösterilmek istenen şey tam da onu görünmez kılıyordu (üretilen ekran görüntüsüne bakılarak bulundu) | Yansımayı çizim tarafında yeniden hesaplamak reddedildi: ayrışırlarsa uyarı "simetrik" derken çizim örtüşmeyen iki küme gösterir ve operatör hangisine inanacağını bilemezdi |
| 2026-09-24 | `arayuz/yerlesim.py` çıkarıldı — **üçüncü tüketici gelince**, öncesinde değil | Metre↔piksel dönüşümü `paintEvent` içinde gömülüydü ve tek tüketicisi vardı; PR 4'te `vision/cizim.py` için verilen "bugün ikinci tüketici yok, spekülatif genelleme olur" kararının ölçütü buydu. PR 5 iki tüketici daha ekledi (simetri gölgesi, tıklama isabet testi) ve ölçüt karşılandı. Üç kopya, ikisinin sessizce ayrışması demekti: ölçek kayması ekranda "delik orada değil" diye görünür, sebebi çizimde mi tıklamada mı belli olmazdı | Dönüşümü üç yerde tekrarlamak kısa vadede daha az dosya demekti. Modülün Qt'siz olması testlerin pencere açmadan koşmasını sağlıyor — `arayuz/form.py`'nin baştan beri uyguladığı ayrımın geometrik yarısı |
| 2026-09-25 | Log **dosyaya da** yazılıyor: GÜNLÜK TEK DOSYA (`logs/<tarih>.log`), iki süreç aynı dosyaya | Terminal kapanınca "dün gece hangi delik neden atlandı" sorusunun cevabı kayboluyordu; endüstriyel hücrede kalıcı denetim izi zorunlu. Dosya adı TARİHTEN türüyor, rotasyondan değil — iki süreç aynı anda döndürmeye kalkamaz, yani rotasyon yarışı yok. `O_APPEND` ile PIPE_BUF altındaki satırlar atomik. Satırda `pid=` var | **Süreç başına dosya**: sahiplik net ama bir olayı incelemek iki dosyayı zaman damgasından birleştirmek demekti; sahada ilk hareket "dün geceye bak". **Kuyrukla tek yazıcı**: en temiz dosyayı üretirdi ama yeni mesaj tipi, pompada dağıtım ve "pompa ölürse çocuğun logu susar" şartı getirirdi |
| 2026-09-25 | Ölçüm sürecinde log **yeniden kuruluyor** (`arayuz/olcum_sureci.kos`) | `spawn` ile doğan çocuk ana sürecin logging durumunu miras ALMIYOR. Ölçüldü: kök logger'da handler yok, seviye WARNING, `lastResort` devrede — yani INFO ve DEBUG hiç geçmiyor, WARNING/ERROR zaman damgasız ve kaynak adsız çıkıyor. Öğretme penceresinden koşan ölçümün BÜTÜN INFO telemetrisi bu satır yazılana kadar sessizce düşüyordu | Logu kuyruktan ana sürece taşımak: yukarıdaki satırın aynı gerekçesi. Ayarı ayrı bir kanaldan geçirmek: `hucre_cfg` zaten parametre olarak gidiyor |
| 2026-09-25 | `log:` ayarı `cell.yaml`'da BIRAKILDI (bilinçli koku) | Log bir koşturma özelliği, fiziksel hücre özelliği değil — yeri yanlış. Taşımak 14 giriş noktasına dokunmak demek ve bu PR'ın "rakamlar kıpırdamadı" savunmasını bulandırırdı | Ayrı `config/calisma.yaml`: doğru yer, ama ayrı bir turun işi. `app/tork_dinamik_olcum.py`'nin `cell.yaml`'ı ikinci kez okuması bu yanlış yerleşimin sonucu sanılmıştı; koda bakınca öyle değil — o dosyanın `main()`'inde `hucre_cfg` hiç yok |
| 2026-09-25 | Delik eleme sayaçları **tanı kanalına** girdi, ekrana değil | Dört eleme kapısının üçü hiçbir iz bırakmıyordu; dördüncüsü DEBUG'a yazıldığı için INFO ayarında hiç basılmıyordu. Sayılar `Tani`'ya konunca PR 4'ün "ölçer, davranmaz" kuralı korunuyor: hiçbiri bir eşiğe beslenmiyor ve §3 bit düzeyinde kıpırdamadı | Aday başına log satırı: bozulmamış sahnede bile kare başına onlarca leke eleniyor, günlük kullanılamaz hâle gelirdi. Ekranda göstermek: arayüz yüzeyini büyütürdü; sayı `Tani`'da durduğu için istendiğinde çekirdeğe dokunmadan eklenir |
| 2026-09-25 | Ölçüm zaman aşımı **toplam süre** oldu | Ayar "ölçüm bu sürede bitmezse" diyordu, kod "iki mesaj arasında bu kadar sessizlik olursa" yapıyordu: sayaç her mesajda sıfırlanıyordu ve 12 ilerleme mesajıyla 60 s'lik ayarın gerçek tavanı ~720 s idi. Belgelenen sözleşme ile davranış ayrıştığında güvenilen şey belgedir | Ayarın adını `mesajlar_arasi_azami_bosluk_s` yapmak: sıfır risk, ama ilerleme üreten takılmış bir ölçüm hâlâ ~720 s sürerdi. İki ayrı sınır (toplam + sessizlik): iki ayar, iki hata metni; bugünkü ihtiyacın üstünde |
| 2026-09-25 | Parça adı doğrulaması **çekirdekte** (`cikti_yolu`) | `--ad ../cell` komut satırında doğrulanmıyordu ve `config/parts/../cell.yaml`, yani hücre ayarının kendisini hedef gösteriyordu. PR 5'in üzerine yazma koruması deliği daralttı ama kapatmadı: `--uzerine-yaz` ile dosya gerçekten eziliyordu. Yazan üç taraf var, kapı hepsinin geçtiği yerde durmalı | Kalıbı formda tutmak: yalnız formu korurdu ve iki kopya ayrışsaydı bir ad formda geçerli, komut satırında geçersiz olurdu |
| 2026-09-25 | Lint: **ruff, dar küme (E, F, I)**; mypy YOK | Tek kişilik projede lint, üç ay sonra kendi koduna bakan kişinin sigortası. `line-length=100` uydurulmadı, ölçüldü: 31 746 satırda medyan 37, %99.5 92, en uzun 126 — sınır gövdenin kendi alışkanlığının üstünde ve yalnız aykırıları işaretliyor | Ruff varsayılanı (88): 263 ihlal, yani kitlesel yeniden biçimlendirme; sıfır-regresyon iddiasını bulandırırdı. mypy: tipsiz gövdede yüzlerce uyarı üretir, ayrı tur. Stil kuralları (N, D, ANN): kod Türkçe adlandırma kullanıyor, çoğuyla kavga eder |
| 2026-11-23 | Operatör ekranı TEK pencere ve sekmeli (Denetim · Parça tanıt · Olaylar, `app/operator_arayuz.py`); kol ve kamerayı aynı anda YALNIZ BİR sekme tutar, sahip değişince eskisi bağlantıyı bırakır. Denetlenecek tarif ekrandan seçilir; simülasyondaki masa plakası (`hucre.parca`) tariften BAĞIMSIZ kalır | Gerçek hücrede tek kamera ve tek kol var; iki pencere (ya da iki sekme) aynı anda bağlansaydı simülasyonda çalışıp sahada çakışırdı. Tarif ile plaka ayrı şeyler: tarif "neye bakıyoruz", plaka "önümüzde ne var" — yanlış tarif seçilirse KALDI/TEKRAR BAK çıkması DOĞRU davranış | İki bağlantıyı birlikte tutmak: simülasyonda iki ayrı sanal dünya açar, gerçek donanımda çakışır. Tarifi tek ayar dosyasında bırakmak: yeni tanıtılan parça denetimde kullanılamazdı. Tasarım bu işte geçici; yeniden tasarım yalnız widget dosyalarına dokunur |

### Fikir defteri

Faza alınmayan ama kaybedilmemesi gereken fikirler:

- **Operatörün ayar/eşik değiştirebildiği arayüz.** Kapsam dışı bırakıldı
  (§14, 2026-09-07). Yapılacaksa çözülmesi gereken şey ekran değil KAYIT:
  hangi ayar ne zaman kim tarafından değiştirildi ve o andan sonraki ölçümler
  hangi ayara ait. Bu çözülmeden eklenirse §3'ün bütün tabloları anlamını
  kaybeder. Gerçek müşteri işi çıkınca karara bağlanır.
- **Web arayüzü (FastAPI + tarayıcı).** §14 (2026-09-04) cv2 lehine
  reddetmişti; Faz 17 metin girişi gerektirdiği için soru yeniden açılacak.
  Maliyeti düşüren şey şu: ekran verisi `yetenek/ozet.py`'de sunumdan ayrı,
  yani değişen yalnız sunum olur. Uzaktan izleme gerekirse tek gerekçe budur.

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
