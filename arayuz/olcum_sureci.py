"""Ölçümün AYRI SÜREÇTE koşan yarısı — bu dosyada Qt YOKTUR ve olmamalı.

`multiprocessing` "spawn" ile çocuk süreci başlatırken hedef fonksiyonun
modülünü yeniden import eder. Hedef, Qt import eden bir modülde dursaydı her
ölçümde çocuk süreçte de PySide6 yüklenirdi — 318 MB'lık bir kütüphane,
hiç pencere açmayacak bir süreçte.

NEDEN İŞ PARÇACIĞI DEĞİL SÜREÇ — ölçüldü (2026-09-09):

Ölçüm önce `QThread` içinde koşuyordu ve arayüz yine dondu. Sebep GIL:
PyBullet'ın yazılım oluşturucusu (TinyRenderer) `getCameraImage` boyunca
GIL'i BIRAKMIYOR, dolayısıyla ana iş parçacığı render süresince hiç
çalışamıyor. Olay döngüsünün kalp atışı ölçüldü (hedef 10 ms):

    12 kare x ~545 ms bloklama = 7.2 saniyelik ölçümün 6.56 saniyesi
    en uzun bloklar: 567 · 565 · 550 · 549 · 548 · 547 ... ms

Yani iş parçacığı, yazılma sebebini çözmüyordu. Ayrı süreçte GIL paylaşılmaz.

İKİNCİ KAZANÇ, en az birincisi kadar önemli: ölçüm KESİLEBİLİR hâle geldi.
Koşan bir `QThread`'i güvenle öldürmenin yolu yoktur — PyBullet çağrısının
ortasında kesilen bir iş parçacığı süreci bozar. Süreç ise sonlandırılabilir.

DURDURMA İKİ KADEMELİ (Faz 18 PR 5) ve birinci kademe `terminate()` DEĞİL:

  1. YUMUŞAK — ana süreç bir olayı kurar, çocuk onu `BayrakKapisi` üzerinden
     görür (yetenek/kapi.py). Kolu durduran kod YENİDEN YAZILMADI:
     `yetenek/bekleme.py` Faz 11'den beri her hareket yoklama döngüsünün
     İÇİNDE `hucre.kapi.yokla()` çağırıyor ve `dur()`u orada veriyor.
     Bağlantı YAŞAR, ölçüm `operator_durdurdu` diye sonuçlanır.
  2. ZORLAMA — yumuşak durdurma ayardaki sürede cevap vermezse `terminate()`.
     Kamera render'ının (565 ms) ortası ya da takılmış bir sürücü için.

BU, PR 4'TE BU DOSYADA YAZILAN BİR GEREKÇEYİ DÜZELTİYOR. Orada *"işbirlikçi
iptal ancak poz sınırlarında (~2.5 s gecikmeyle) tutardı ve `yetenek/`
katmanına iptal kontrolleri serpiştirmeyi gerektirirdi"* yazıyordu. İkisi de
gerçek değildi: kontroller zaten serpiştirilmişti (`yetenek/bekleme.py` tam
bunun için yazılmış) ve gecikme poz sınırı değil bir sürücü adımı.

SÜREÇ UZUN ÖMÜRLÜ (Faz 18 PR 4). Eskiden her ölçümde doğup ölüyordu.
Önizleme eklenince bu kalıp pahalıya geldi: operatör beyanı düzeltip
TEKRAR TEKRAR önizliyor ve her önizleme kurulum bedelini yeniden öderdi
(kol bağlanması + URDF + kamera + sahne). Artık süreç pencere açılınca bir
kez doğuyor, istek kuyruğundan hem önizleme hem tam ölçüm isteklerini
karşılıyor.

PARÇA SAHNEYE YALNIZ AÇILIŞTA KONUR. `yerlestir()` her çağrıda rastgele
diziyi ilerletip parçayı başka yere koyuyor (sim/sahne.py); istek başına
çağrılsaydı önizleme ile ölçüm iki ayrı yerleşime bakardı. Gerekçesi ve
kapısı `yetenek/ogretme.baglanti_kur` içinde.

KARENİN SÜREÇ SINIRINDAN GEÇME BEDELİ ÖLÇÜLDÜ (2026-09-23) ve küçültmeye
değmiyor: 640x480x3 = 921 600 bayt, turşulama + çözme **0.05 ms** (20 koşunun
medyanı, en kötüsü de 0.05). Aynı karenin RENDER EDİLMESİ 565 ms sürüyor
(PROJE.md §8), yani taşıma üretimin **%0.01'i**. Paylaşımlı bellek de, JPEG
sıkıştırma da bu sayının yanında çözdüğünden çok sorun getirirdi —
`terminate()` edilen bir çocuk paylaşımlı segmenti sızdırır, JPEG ise
arayüze cv2 sokar ve tanı amaçlı bir görüntüye kayıplı artefakt bindirir.

HAM KARE KUYRUKTAN GEÇMEZ, ÇİZİLMİŞ KARE GEÇER. Çizimi burada yapmak
bilinçli bir karar (PROJE.md §14): cv2 zaten bu süreçte, `vision/cizim.py`
yazılmış ve testli (etiket çakışma çözümü, kontrast şeridi, renkler
ayardan). Aynı çizimi Qt'de yeniden yazmak, bugün ikinci bir tüketicisi
olmayan bir soyutlama üretmek olurdu.
"""

from __future__ import annotations

import time
from typing import Any, Mapping, Optional

from common import ayarlar
from common import log as loglama
from vision import cizim
from vision.detector import TIP_DELIK, TIP_PARCA
from yetenek import ogretme as cekirdek
from yetenek.kapi import BayrakKapisi

# --- istekler: ana süreç -> çocuk ----------------------------------------
ISTEK_ONIZLE = "onizle"
ISTEK_OLC = "olc"
ISTEK_KAPAN = "kapan"

# --- cevaplar: çocuk -> ana süreç ----------------------------------------
MESAJ_HAZIR = "hazir"
MESAJ_ILERLEME = "ilerleme"
MESAJ_ONIZLEME = "onizleme"
MESAJ_SONUC = "sonuc"
MESAJ_HATA = "hata"


class Onizleme:
    """Arayüze giden önizleme paketi — TURŞULANABİLİR olmak zorunda.

    `dataclass` değil sade sınıf: `multiprocessing` "spawn" ile çocuk
    sürece geçerken bu nesne turşulanıyor ve içine cv2 nesnesi, lambda ya
    da açık dosya sızarsa süreç SESSİZCE ölür — ana taraf kuyruktan hiçbir
    şey alamaz ve pencere "ölçülüyor" ekranında kalır. Alanlar bu yüzden
    yalnız ndarray, str, float ve None.

    kare_cizilmis_bgr: üzerine plaka konturu ve delik adayları ÇİZİLMİŞ
        kare, (H,W,3) uint8, BGR. Arayüz bunu olduğu gibi gösterir.

    boyut_uyarisi: `yetenek/ogretme.BoyutUyarisi` ya da None. Donmuş bir
        `dataclass` ve yalnız `str`/`float` taşıyor — turşulanabilirlik
        kuralını bozmuyor, `test_onizleme_cevabi_picklanabiliyor` kapsıyor.
    """

    def __init__(
        self,
        kare_cizilmis_bgr,
        poz_adi: str,
        delik_adayi: int,
        yuzey_parlakligi: Optional[float],
        doygunluk_orani: Optional[float],
        olcek_m: Optional[float],
        plaka_bulundu: bool,
        en_buyuk_aday_kenarlari_m: Optional[tuple],
        boyut_uyarisi: Optional[Any] = None,
        kurulus_s: float = 0.0,
        hareket_s: float = 0.0,
        kare_s: float = 0.0,
    ) -> None:
        self.kare_cizilmis_bgr = kare_cizilmis_bgr
        self.poz_adi = poz_adi
        self.delik_adayi = delik_adayi
        self.yuzey_parlakligi = yuzey_parlakligi
        self.doygunluk_orani = doygunluk_orani
        self.olcek_m = olcek_m
        self.plaka_bulundu = plaka_bulundu
        self.en_buyuk_aday_kenarlari_m = en_buyuk_aday_kenarlari_m
        self.boyut_uyarisi = boyut_uyarisi
        self.kurulus_s = kurulus_s
        self.hareket_s = hareket_s
        self.kare_s = kare_s


def onizleme_yap(
    gozlem: "cekirdek.Gozlem",
    hucre_cfg: Mapping[str, Any],
    beyan: Optional["cekirdek.Beyan"] = None,
    vision_cfg: Optional[Mapping[str, Any]] = None,
) -> Onizleme:
    """Gözlemi çizilmiş bir önizleme paketine çevirir. SAF — kol kullanmaz.

    Ayrı durması testler içindir: çizim ve etiket kararları render
    olmadan, süreç açmadan sınanabilsin.

    ETİKETLER KISA. Uzun etiket komşu deliği örtüyor (üretilen PNG'ye
    BAKILARAK bulundu); operatörün önizlemeden alması gereken şey "altı
    delik, iki sıra üç sütun, hepsi bulundu" ve bunu örtülmemiş işaretler
    söylüyor, sayı ise panelde duruyor.

    **"ASCII, çünkü cv2 Türkçe basamaz" GEREKÇESİ YANLIŞTI — ölçüldü
    2026-10-22.** `opencv-python==5.0.0.93` (requirements.txt:8, CI de
    aynısını kuruyor) `cv2.FONT_HERSHEY_SIMPLEX` ile Türkçeyi DOĞRU
    basıyor: "ölçülen sapma: gürültü dışında" ve İıĞğŞşÖöÇç tam çıkıyor.
    Eski OpenCV'lerde Hershey tabloları yalnız ASCII'ydi ve gerekçe o
    günden kalmış.

    Etiketler yine de bugün ASCII: değiştirmek bütün `--kaydet`
    görüntülerini ve satır testlerini oynatır, yani ayrı bir işin konusu.
    Değişen şey YASAK değil, gerekçenin doğrusu — artık bir tercih.
    """
    operator_cfg = ayarlar.al(hucre_cfg, "operator")

    isaretler = []
    cokgenler = []
    for tespit in gozlem.tespitler:
        if tespit.tip == TIP_PARCA:
            koseler = tespit.nitelikler.get("koseler_dunyada")
            if koseler:
                cokgenler.append(
                    cizim.Cokgen(tuple(koseler), "plaka", cizim.SINIF_PLAKA)
                )
        elif tespit.tip == TIP_DELIK:
            isaretler.append(
                cizim.Isaret(
                    tuple(tespit.poz_dunyada.konum_m),
                    tespit.durum(),
                    cizim.SINIF_ADAY,
                )
            )

    cizilmis = cizim.isaretleri_ciz(
        gozlem.kare_bgr,
        gozlem.ic_parametreler,
        gozlem.kamera_pozu_dunyada,
        isaretler,
        operator_cfg,
        cokgenler=cokgenler,
    )

    tani = gozlem.tani

    # PLAKA BOYU ÇAPRAZ KONTROLÜ burada koşuyor, arayüzde değil: karar
    # çekirdeğin (yetenek/ogretme.boyut_capraz_kontrol) ve Qt tarafına
    # yalnız sonucu geçiyor. Beyan ya da ayar verilmemişse (testlerin
    # çizim yolu) kontrol atlanır ve önizleme yine üretilir.
    boyut_uyarisi = None
    if beyan is not None and vision_cfg is not None and tani is not None:
        boyut_uyarisi = cekirdek.boyut_capraz_kontrol(
            beyan.boyut_m, tani.en_buyuk_aday_kenarlari_m, vision_cfg
        )

    return Onizleme(
        kare_cizilmis_bgr=cizilmis,
        poz_adi=gozlem.poz_adi,
        delik_adayi=len(isaretler),
        yuzey_parlakligi=None if tani is None else tani.yuzey_parlakligi,
        doygunluk_orani=None if tani is None else tani.doygunluk_orani,
        olcek_m=None if tani is None else tani.olcek_m,
        plaka_bulundu=bool(cokgenler) if tani is None else tani.plaka_bulundu,
        en_buyuk_aday_kenarlari_m=(
            None if tani is None else tani.en_buyuk_aday_kenarlari_m
        ),
        boyut_uyarisi=boyut_uyarisi,
    )


def kos(
    istek_kuyrugu,
    cevap_kuyrugu,
    dur_olayi,
    robot_cfg: Mapping[str, Any],
    hucre_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
) -> None:
    """Çocuk süreç: bir kez bağlanır, istekleri sırayla karşılar.

    `dur_olayi` operatörün "Durdur"udur ve kuyruktan GEÇMEZ: çocuk bir isteği
    işlerken kuyruğu okuyamaz (`olc()` içinde, saniyelerce). Ayrı bir olay,
    hareket döngüsünün içinden yoklanabilen tek kanaldır.

    OLAYI ÇOCUK TEMİZLEMEZ — temizleme ana taraftadır (arayuz/isci.py, istek
    gönderilirken). Çocuk kendi bayrağını temizleseydi, durdurma isteğiyle
    yarışır ve bazen kaybederdi.

    İSTİSNA DIŞARI SIZMAZ: sızsaydı çocuk süreç sessizce ölür, ana taraf
    kuyruktan hiçbir şey alamaz ve pencere "ölçülüyor" ekranında kalırdı.
    Hata da bir sonuçtur ve kuyruktan geçer.

    İSTEK BAŞINA YAKALANIR, SÜREÇ BAŞINA DEĞİL: bir önizlemenin patlaması
    süreci öldürmemeli — operatör ölçüyü düzeltip yeniden deneyebilmeli.
    Yalnız KURULUM istisnası ölümcüldür; bağlantı yoksa yapılacak iş de
    yoktur.
    """
    # PENCERE AÇILMAZ, ve bu çocuğun KENDİ sınırında zorlanıyor.
    #
    # Ölçülen sızıntı (2026-10-22): `app/panel.py:270-271` `--gui`yi
    # `_hucre_cfg["simulasyon"]`e YAZIYOR ve aynı sözlüğü öğretme
    # penceresine geçiriyor (`:354`). Zincirin hiçbir halkası onu geri
    # çevirmiyordu, yani `panel.py --gui` ile öğretme ölçümü de
    # `pb.GUI` açıyordu: operatörün beklemediği İKİNCİ bir PyBullet
    # penceresi, üstelik kolu göremediği bir süreçte.
    #
    # `app/ogretme_arayuz.py:38-39` bağımsız yolda zaten zorluyordu; burası
    # HER iki yolu birden kapatıyor. Çocuk hiçbir koşulda pencere açmamalı:
    # operatörün baktığı yüzey Qt penceresi, görüntü oradan geçiyor.
    #
    # LOG KURULUMUNDAN ÖNCE: pencere açmama bir GÜVENLİK kararı ve bozuk
    # bir `log:` bölümü yüzünden atlanabilir olmamalı.
    # `setdefault`: bölüm yoksa da kapatılmış sayılsın. `ayarlar.al` ile
    # okuyup yazmak, eksik bir `simulasyon:` bölümünde çocuğu ÖLDÜRÜRDÜ --
    # yani pencereyi kapatmak için eklenen satır, sürecin düşme sebebi
    # olurdu. Savunmacı olan şey burada doğru olan.
    hucre_cfg.setdefault("simulasyon", {})["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    # LOG BU SÜREÇTE YENİDEN KURULUR. `spawn` ile doğan çocuk ana sürecin
    # logging durumunu MİRAS ALMAZ: kök logger'da hiç handler olmaz ve
    # Python'un `lastResort`'u devreye girer (seviye WARNING, biçimsiz).
    # Ölçüldü (2026-09-25, taze yorumlayıcı): INFO ve DEBUG geçmiyor,
    # WARNING zaman damgasız ve kaynak adsız çıkıyor. Yani bu satır
    # yazılana kadar ÖLÇÜMÜN BÜTÜN INFO TELEMETRİSİ sessizce düşüyordu --
    # üstelik operatörün fiilen kullandığı yol burası.
    #
    # Ayar zaten elde: `hucre_cfg` parametreyle geliyor, yeni kanal gerekmedi.
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    baslangic = time.monotonic()
    try:
        kapi = BayrakKapisi(dur_olayi.is_set)
        with cekirdek.baglanti_kur(robot_cfg, hucre_cfg, vision_cfg, kapi) as (
            hucre,
            _parca_sahnesi,
        ):
            kurulus_s = time.monotonic() - baslangic
            cevap_kuyrugu.put((MESAJ_HAZIR, round(kurulus_s, 3)))
            _istekleri_karsila(
                istek_kuyrugu, cevap_kuyrugu, hucre, hucre_cfg, kurulus_s
            )
    except BaseException as hata:  # noqa: BLE001 — gerekçe docstring'de
        cevap_kuyrugu.put((MESAJ_HATA, f"{type(hata).__name__}: {hata}", None))


def _istekleri_karsila(
    istek_kuyrugu, cevap_kuyrugu, hucre, hucre_cfg, kurulus_s: float
) -> None:
    while True:
        istek = istek_kuyrugu.get()
        tur = istek[0]
        if tur == ISTEK_KAPAN:
            return

        try:
            # Beyan HER istekle geliyor ve dedektör her seferinde yenileniyor.
            # "Beyan değişti mi" diye sormuyoruz: durum tutmamak, durum
            # senkronlamamaktır.
            cekirdek.dedektoru_yenile(hucre, istek[1])

            if tur == ISTEK_ONIZLE:
                _onizlemeyi_karsila(
                    cevap_kuyrugu, hucre, hucre_cfg, kurulus_s, istek[1]
                )
            elif tur == ISTEK_OLC:
                _olcumu_karsila(cevap_kuyrugu, hucre, hucre_cfg, istek[1])
            else:
                cevap_kuyrugu.put((MESAJ_HATA, f"bilinmeyen istek: {tur}", None))
        except BaseException as hata:  # noqa: BLE001 — gerekçe `kos`ta
            cevap_kuyrugu.put((MESAJ_HATA, f"{type(hata).__name__}: {hata}", None))


def _onizlemeyi_karsila(
    cevap_kuyrugu, hucre, hucre_cfg, kurulus_s: float, beyan
) -> None:
    hareket_basi = time.monotonic()
    gozlem = cekirdek.onizleme_karesi(hucre)
    gecen_s = time.monotonic() - hareket_basi

    onizleme = onizleme_yap(gozlem, hucre_cfg, beyan, hucre.vision_cfg)
    onizleme.kurulus_s = round(kurulus_s, 3)
    # Hareket ve kare ayrı ayrı ölçülemiyor: `onizleme_karesi` ikisini
    # birlikte yapıyor ve arasına zamanlayıcı sokmak, kareyi pozla aynı
    # anda alma kuralını bulandırırdı. Toplam yazılıyor, kare süresi
    # PROJE.md §8'den biliniyor (640x480 -> 565 ms).
    onizleme.hareket_s = round(gecen_s, 3)
    onizleme.kare_s = 0.0
    cevap_kuyrugu.put((MESAJ_ONIZLEME, onizleme))


def _olcumu_karsila(cevap_kuyrugu, hucre, hucre_cfg, beyan) -> None:
    # Son kare bir yerel değişkende tutulur; her karede kuyruğa yazmak
    # 12 x 0.9 MB'lık gereksiz bir trafik olurdu. Ölçüm DÜŞTÜĞÜNDE
    # operatöre gösterilecek olan budur.
    son = {"gozlem": None}

    sonuc = cekirdek.olc(
        hucre,
        beyan,
        lambda asama, sira, toplam: cevap_kuyrugu.put(
            (MESAJ_ILERLEME, asama, sira, toplam)
        ),
        gozlemci=lambda gozlem: son.__setitem__("gozlem", gozlem),
    )

    onizleme = (
        None
        if son["gozlem"] is None
        else onizleme_yap(son["gozlem"], hucre_cfg, beyan, hucre.vision_cfg)
    )
    cevap_kuyrugu.put((MESAJ_SONUC, sonuc, onizleme))
