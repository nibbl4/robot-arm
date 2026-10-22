"""Çevrimin AYRI SÜREÇTE koşan yarısı — bu dosyada Qt YOKTUR ve olmamalı.

`arayuz/olcum_sureci.py`'nin KARDEŞİ: o öğretme ölçümünü taşır, bu çevrimi.
Oradaki bütün gerekçeler burada da geçerli ve tekrarlanmıyor; burada yalnız
bu dosyaya ÖZEL olanlar yazılı.

NEDEN AYRI SÜREÇ — ölçüldü (PROJE.md §8, Faz 17):

PyBullet'ın yazılım oluşturucusu `getCameraImage` boyunca GIL'i BIRAKMIYOR.
Çevrim Qt penceresiyle aynı programda koşarsa pencere donar: `QThread` ile
yapılan denemede 7.2 saniyelik ölçümün **6.56 saniyesi** bloklu geçti, en
uzun bloklar 567 · 565 · 550 ms. İkinci kazanç, en az birincisi kadar
önemli: koşan bir iş parçacığı güvenle öldürülemez, süreç öldürülebilir.

NEDEN `olcum_sureci.py` GENİŞLETİLMEDİ — üç gerekçe, üçü de ölçülü:

  1. KURULUM FARKLI. `olcum_sureci` `yetenek/ogretme.baglanti_kur`'u
     kullanıyor ve o bilerek `dedektor=None, model=None` ile `Hucre` kuruyor
     (dedektör operatörün beyanından doğar, beyan açılışta bilinmez).
     Çevrim ise `parca_cfg`'den dedektör + `parca_modeli.yukle` +
     `parca_sahnesi` + `Koruma` istiyor. Birleştirmek, bir kipte YARI KURULU
     bir `Hucre` demek olurdu.
  2. ZAMAN SEMANTİĞİ FARKLI — belirleyici olan bu. `arayuz/isci.py:343-372`
     her isteğe TOPLAM son tarih koyuyor. Operatör kola bakarken dakikalarca
     meşru biçimde bloklayan `devam_bekle()` o pompayla BAĞDAŞMAZ. Faz 18
     PR 6b tam olarak iki zaman semantiğinin ayrışmasıydı; üçüncüsünü aynı
     pompaya sokmak o hata sınıfını geri getirirdi.
  3. PATLAMA ALANI. `isci.py` 388 satır ve 75 Qt testinin altında geçiyor;
     öğretme yolu çalışıyor ve bu taşıma onu kırmamalı.

PAYLAŞILAN POMPA SOYUTLAMASI ŞİMDİ ÇIKARILMIYOR: `olcum_sureci.py:60-65`'in
ev kuralı, bugün ikinci tüketicisi olmayan soyutlama üretilmemesi. İki pompa
var olup tekrarı GÖRÜNÜR olunca, kabul ölçütü "sayılar birebir aynı" olan
ayrı bir turda çıkarılır.

İKİ KUYRUK YÜK TAŞIR, BİR DEĞİL. `istek_kuyrugu` istekleri, `kapi_kuyrugu`
operatörün CEVAPLARINI getirir. Gerekçe `olcum_sureci.py:231-233`'ün
`dur_olayi` için verdiğiyle aynı: `ISTEK_TURLAR` sırasında çocuk dakikalarca
`bir_tur_kos` içindedir ve `istek_kuyrugu.get()`'e HİÇ varmaz. Cevaplar o
kuyruğa konsaydı operatörün verdiği karar turun bitmesini beklerdi — oysa
turu sürdüren şey tam olarak o karardır.

DURDURMA VE DURAKLATMA KUYRUKTAN GEÇMEZ, `Event` kalır. `yokla()` tur başına
~1370 kez çağrılıyor (ölçüldü) ve kuyruğa dokunmamalı; gerekçe
`yetenek/kapi.py:233`'ün birinci kararında yazılı.

KURULUM ŞU AN `app/panel.py:269 _bagla` İLE İKİ KOPYA ve bu adı konmuş bir
borçtur, gizlenmiyor. Kopyayı Faz 19 Q7 kapatacak (`app/panel.py` başsıza
inerken). O güne kadar bekçi bir ÖLÇÜM: `tests/test_hucre_sureci.py`'nin
karşılaştırmalı testi, çocukta koşan turun sayılarının süreç içi
`bir_tur_kos` ile birebir aynı olmasını şart koşuyor. İki kurulum ayrışırsa
sayılar ayrışır ve test kırmızı yanar.

SATIRLARI ÇOCUK ÜRETİR ve bu yüzden bu dosya `app/`'tan içe aktarım yapar.
Yön aşağıdır ve meşrudur: PROJE.md §4'ün katman şemasında operatör arayüzü
uygulama mantığının ÜSTÜNDEDİR. `app/ekran.py` saf modüldür — pencere açmaz,
kola komut vermez (kendi docstring'i, Faz 11). Alternatifi Qt tarafının
`app/ekran.py`'yi import etmesiydi ve o YANLIŞ olurdu: `app/ekran.py`
`vision/cizim.py` üzerinden cv2 yükler, yani pencere sürecine 318 MB'lık
PySide6'nın yanına bir de cv2 girerdi. Burada cv2 ZATEN var ve olmalı.
"""

from __future__ import annotations

import contextlib
import logging
import queue
import time
from typing import Any, Mapping, Optional

from app import ekran, kalibrasyon_kontrol
from app.seans import surucu_satiri
from common import ayarlar, fabrika, parca_modeli
from common import log as loglama
from yetenek import cevrim
from yetenek import koruma as koruma_modulu
from yetenek import ozet as ozet_modulu
from yetenek.hucre import Hucre
from yetenek.kapi import KanalKapisi

_kayitci = logging.getLogger("arayuz.hucre_sureci")

# --- istekler: ebeveyn -> çocuk (istek_kuyrugu) --------------------------
ISTEK_KALIBRASYON = "kalibrasyonu_kontrol_et"
ISTEK_TURLAR = "turlari_kos"
ISTEK_KAPAN = "kapan"

# --- cevaplar: ebeveyn -> çocuk (kapi_kuyrugu, AYRI kuyruk) --------------
ISTEK_CEVAP = "operator_cevabi"

# --- yanıtlar: çocuk -> ebeveyn (cevap_kuyrugu) --------------------------
MESAJ_HAZIR = "hazir"
MESAJ_KALIBRASYON = "kalibrasyon_sonucu"
MESAJ_TUR = "tur"
MESAJ_BEKLIYOR = "bekliyor"
MESAJ_SORU = "soru"
MESAJ_CEVAPLANDI = "cevaplandi"
MESAJ_BITTI = "bitti"
MESAJ_HATA = "hata"


class TurPaketi:
    """Bir turun arayüze giden hâli — TURŞULANABİLİR olmak zorunda.

    `dataclass` değil sade sınıf ve alanlar yalnız `ndarray`, `str`, `float`,
    `bool`, `tuple`, `list` ve `None`: gerekçe `olcum_sureci.Onizleme`'de
    ölçülmüş olarak duruyor — içine cv2 nesnesi, lambda ya da açık dosya
    sızarsa çocuk süreç SESSİZCE ölür, ebeveyn kuyruktan hiçbir şey alamaz ve
    pencere "koşuyor" ekranında kalır.

    `TurSonucu` OLDUĞU GİBİ GEÇMEZ ve bu bilinçli: içinde tespitler,
    kareler ve poz nesneleri var; turşulanabilir olsa bile arayüze yetenek
    katmanının kelime dağarcığını sızdırırdı (§4: "arayüz, altındakinin
    kelime dağarcığını yukarı sızdırmaz").

    kare_cizilmis_bgr: üzerine tespitler ÇİZİLMİŞ kare, (H,W,3) uint8, BGR.
        Kol tarama pozuna hiç gidemediyse None — olağan bir durum
        (`app/ekran.py:kareyi_ciz`), arayüz o zaman yalnız satırları gösterir.

        KARE PİKSEL OLARAK GEÇER, çizimi burada yapılır. Bedeli ölçülmüş ve
        küçültmeye değmiyor: 640x480x3 = 921 600 bayt, turşulama + çözme
        0.05 ms, aynı karenin RENDER edilmesi 565 ms — taşıma üretimin
        %0.01'i (`olcum_sureci.py:52-58`). Kazancı ise büyük:
        `vision/cizim.py`'nin ÖLÇÜLMÜŞ etiket çakışma çözümü, kontrast
        şeridi ve kadraj dışı bastırması QPainter'da ikinci kez yazılmaz.

    panel_satirlari / durum_satirlari: METİN PİKSEL OLARAK GEÇMEZ — birkaç
        yüz baytlık `list[tuple[str, str]]`. Taşımanın kendini ödediği yer
        burası: Qt bunları gerçek yazı tipiyle boyayacak ve cv2 panelindeki
        `"+N satir gizlendi"` taşması ortadan kalkacak.

        `durum_satirlari` YALNIZ ÇOCUĞUN BİLEBİLECEĞİ satırları taşır:
        sürücü durumu ve varsa kalibrasyon kontrolü. Kol bağlantısının
        sahibi bu süreçtir (Faz 19 PR 6c-1), yani ebeveyn `durum_al()`
        çağıramaz. Seans durumu satırı ebeveynin işidir ve burada YOK.
    """

    def __init__(
        self,
        tur_sirasi: int,
        tur_sayisi: int,
        kare_cizilmis_bgr,
        panel_satirlari: list[tuple[str, str]],
        durum_satirlari: list[tuple[str, str]],
        olumcul: bool,
        tamamlandi: bool,
        sebep: str,
    ) -> None:
        self.tur_sirasi = tur_sirasi
        self.tur_sayisi = tur_sayisi
        self.kare_cizilmis_bgr = kare_cizilmis_bgr
        self.panel_satirlari = panel_satirlari
        self.durum_satirlari = durum_satirlari
        self.olumcul = olumcul
        self.tamamlandi = tamamlandi
        self.sebep = sebep


class _KuyrukKanali:
    """`OperatorKanali` sözleşmesinin `multiprocessing.Queue` karşılığı.

    BU SINIF BURADA DURUR, `yetenek/kapi.py`'DE DEĞİL. Kuralı o dosyanın
    kendisi koyuyor (`:204-212`): yetenek katmanı taşıma teknolojisi
    bilmez, kanal ÖRDEK TİPLİdir. `tests/test_mimari.py`'nin
    `test_kapi_sozlesmesi_tasima_bilmez`'i bunu kilitliyor ve kilit tam da
    bu dosya yazılırken işe yarıyor: süreç sınırını geçen kapıyı yazarken
    `yetenek/kapi.py`'ye bir `multiprocessing` import'u sokmak en kolay
    yanlış adım.

    İki kuyruk kullanır ve YÖNLERİ AYRIDIR: sorular `cevap_kuyrugu`'na
    (çocuk -> ebeveyn) yazılır, cevaplar `kapi_kuyrugu`'ndan (ebeveyn ->
    çocuk) okunur.
    """

    def __init__(self, cevap_kuyrugu, kapi_kuyrugu) -> None:
        self._cevap_kuyrugu = cevap_kuyrugu
        self._kapi_kuyrugu = kapi_kuyrugu

    def bekleme_gonder(self, jeton: int, secenekler: tuple[str, ...]) -> None:
        self._cevap_kuyrugu.put((MESAJ_BEKLIYOR, jeton, tuple(secenekler)))

    def soru_gonder(
        self, jeton: int, sebep: str, model_adi: str, secenekler: tuple[str, ...]
    ) -> None:
        self._cevap_kuyrugu.put(
            (MESAJ_SORU, jeton, sebep, model_adi, tuple(secenekler))
        )

    def cevap_al(self, zaman_asimi_s: float) -> Optional[tuple[int, str]]:
        """`(jeton, secim)` ya da süre dolduysa None.

        SÜRE DOLMASI BURADA BAŞARISIZLIK DEĞİL, NABIZ. Kapı bu çağrıyı kısa
        zaman aşımıyla döngüde yapıyor ve her turda durdurma bayrağını
        yokluyor (`yetenek/kapi.py:233`'ün ikinci kararı): çıplak bloklayan
        bir okuma, pencere kapanınca sonsuza kadar asılırdı.
        """
        try:
            mesaj = self._kapi_kuyrugu.get(timeout=zaman_asimi_s)
        except queue.Empty:
            return None

        if not mesaj or mesaj[0] != ISTEK_CEVAP:
            # Beklenmeyen mesaj SESSİZCE YUTULMAZ. Burayı `pass` ile geçmek,
            # ebeveyndeki bir hatayı "operatör cevap vermiyor" gibi
            # gösterirdi ve kapı sonsuza kadar beklerdi.
            loglama.uyari(
                _kayitci, "beklenmeyen_kapi_mesaji", tur=str(mesaj[0] if mesaj else None)
            )
            return None
        return (int(mesaj[1]), str(mesaj[2]))

    def bekleme_bitti(self, jeton: int, karar: str) -> None:
        self._cevap_kuyrugu.put((MESAJ_CEVAPLANDI, jeton, karar))


@contextlib.contextmanager
def cevrim_baglantisi(
    robot_cfg: Mapping[str, Any],
    hucre_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    parca_cfg: Mapping[str, Any],
    kapi,
):
    """Kol, kamera, dedektör, model, hücre ve sahneyi kurar; çıkışta kapatır.

    BAĞLANTI DA `try/finally` İÇİNDE ve bu `app/panel.py:235`'in ölçülmüş
    dersi: kurulum kolu bağladıktan SONRA kamera, dedektör, model ve sahneyi
    kuruyor. O dördünden biri düşerse (ayar eksik, tarif bozuk, dosya yok)
    kapatma hiç koşmazsa simülasyonda bedel sızan bir PyBullet istemcisi,
    gerçek hücrede BAĞLI VE ENERJİLİ BIRAKILMIŞ BİR KOLDUR.

    `kapi` ZORUNLU, `Hucre`'nin varsayılanına bırakılmıyor: varsayılan
    `OtomatikKapi` hiç bloklamaz ve hiç durdurmaz (`yetenek/hucre.py:46-50`).
    Operatör penceresinin sürdüğü bir çevrimde durdurulamayan bir kol,
    Faz 11'in güvenlik şartının sessizce kaybolması olurdu.
    """
    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    try:
        kamera = fabrika.kamera_yap(hucre_cfg, kol)
        kamera.baglan()
        try:
            hucre = Hucre(
                kol=kol,
                kamera=kamera,
                dedektor=fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg),
                model=parca_modeli.yukle(parca_cfg),
                robot_cfg=dict(robot_cfg),
                hucre_cfg=dict(hucre_cfg),
                vision_cfg=dict(vision_cfg),
                kapi=kapi,
            )
            # Simülasyonda parçayı sahne koyar; gerçek hücrede operatör
            # koymuştur ve bu None döner (common/fabrika.py). Aynı kod iki
            # ortamda da koşar.
            yield hucre, fabrika.parca_sahnesi_yap(hucre_cfg, kol)
        finally:
            kamera.kes()
    finally:
        kol.kes()


def kos(
    istek_kuyrugu,
    kapi_kuyrugu,
    cevap_kuyrugu,
    dur_olayi,
    duraklat_olayi,
    robot_cfg: Mapping[str, Any],
    hucre_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    senaryo_cfg: Mapping[str, Any],
    parca_cfg: Mapping[str, Any],
) -> None:
    """Çocuk süreç: bir kez bağlanır, istekleri sırayla karşılar.

    İSTİSNA DIŞARI SIZMAZ: sızsaydı çocuk süreç sessizce ölür, ebeveyn
    kuyruktan hiçbir şey alamaz ve pencere "koşuyor" ekranında kalırdı. Hata
    da bir sonuçtur ve kuyruktan geçer.

    İSTEK BAŞINA YAKALANIR, SÜREÇ BAŞINA DEĞİL: bir turun patlaması süreci
    öldürmemeli — operatör sebebi görüp yeniden deneyebilmeli. Yalnız
    KURULUM istisnası ölümcüldür; bağlantı yoksa yapılacak iş de yoktur.
    """
    # PENCERE AÇILMAZ ve bu çocuğun KENDİ sınırında zorlanıyor. Ölçülmüş
    # sızıntı (2026-10-22, `olcum_sureci.py:248-268`): `app/panel.py` `--gui`yi
    # `hucre_cfg["simulasyon"]`e YAZIYOR ve aynı sözlüğü alt katmanlara
    # geçiriyor; zincirin hiçbir halkası onu geri çevirmiyordu. Operatörün
    # baktığı yüzey Qt penceresidir, görüntü oradan geçer.
    #
    # LOG KURULUMUNDAN ÖNCE: pencere açmamak bir GÜVENLİK kararıdır ve bozuk
    # bir `log:` bölümü yüzünden atlanabilir olmamalı. `setdefault`: bölüm
    # yoksa da kapatılmış sayılsın — `ayarlar.al` ile okuyup yazmak, eksik bir
    # `simulasyon:` bölümünde çocuğu ÖLDÜRÜRDÜ, yani pencereyi kapatmak için
    # eklenen satır sürecin düşme sebebi olurdu.
    # `dict()` SIĞ kopyalar ve iç içe `simulasyon` sözlüğü çağıranla
    # PAYLAŞILIR; aşağıdaki iki yazma onun ayarını da değiştirirdi (ölçüldü,
    # `test_cocuk_pencere_ayarini_KENDI_sinirinda_kapatiyor`). Gerçek çocuk
    # süreçte ayar turşulanmış bir kopya olarak geldiği için fark görünmez —
    # süreç İÇİNDE çağrıldığında (testler, ve Q7'de panelin kendisi) görünür.
    # Çocuğun ebeveynin durumuna uzanmaması bu dosyanın temel kuralı.
    #
    # `.get(...) or {}`, `setdefault`tan farklı olarak YAML'ın boş bölümünü de
    # karşılıyor: `simulasyon:` yazıp altını boş bırakmak değeri None yapar ve
    # `setdefault` o None'ı geri verip `None["gui"]` ile çocuğu öldürürdü.
    hucre_cfg = dict(hucre_cfg)
    hucre_cfg["simulasyon"] = dict(hucre_cfg.get("simulasyon") or {})
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    baslangic_s = time.monotonic()
    try:
        # LOG BU SÜREÇTE YENİDEN KURULUR. `spawn` ile doğan çocuk ana sürecin
        # logging durumunu MİRAS ALMAZ: kök logger'da handler olmaz ve
        # Python'un `lastResort`'u devreye girer (seviye WARNING, biçimsiz,
        # kaynak adsız). Bu satır yazılana kadar çevrimin BÜTÜN INFO
        # telemetrisi sessizce düşerdi — üstelik operatörün fiilen kullandığı
        # yol burası.
        #
        # `try` İÇİNDE, ve bu `olcum_sureci.py:279`'dan BİLİNÇLİ bir ayrılış:
        # orada log kurulumu try'ın dışında duruyor, yani `log:` bölümü eksik
        # ya da bozuk bir ayarda `ayarlar.al` fırlıyor, istisna `kos`tan
        # DIŞARI sızıyor ve çocuk süreç sessizce ölüyor — ebeveyn kuyruktan
        # hiçbir şey alamaz, pencere "koşuyor" ekranında kalır. Bu dosyanın
        # docstring'i tam olarak bunun olmamasını söylüyor, o yüzden log
        # kurulumu da raporlanabilir bir hata. Pencere kapatma yukarıda ve
        # log'dan ÖNCE kalıyor: o bir güvenlik kararı ve `setdefault` ile
        # yazıldığı için fırlayamaz.
        loglama.kur(ayarlar.al(hucre_cfg, "log"))

        operator_cfg = ayarlar.al(hucre_cfg, "operator")
        kapi = KanalKapisi(
            _KuyrukKanali(cevap_kuyrugu, kapi_kuyrugu),
            durduruldu_mu=dur_olayi.is_set,
            # Sabit sayı yok: aralık `operator.yoklama_araligi_s`'den geliyor
            # ve anlamı (tuşa basma ile kolun durması arasındaki azami süre)
            # config/cell.yaml'da yazılı.
            yoklama_araligi_s=float(ayarlar.al(operator_cfg, "yoklama_araligi_s")),
            duraklatildi_mu=duraklat_olayi.is_set,
        )
        with cevrim_baglantisi(
            robot_cfg, hucre_cfg, vision_cfg, parca_cfg, kapi
        ) as (hucre, parca_sahnesi):
            kurulus_s = time.monotonic() - baslangic_s
            # HAZIR SİNYALİ GÖNDERİLİR ve Q1b onu BAĞLAR. `arayuz/isci.py:92`
            # aynı sinyali tanımlıyor ama pencere onu hiç bağlamıyor, yani
            # operatör kurulumun saniyeler sürdüğünü hiç öğrenmiyor.
            # Tekrarlanmıyor.
            cevap_kuyrugu.put((MESAJ_HAZIR, round(kurulus_s, 3)))
            _istekleri_karsila(
                istek_kuyrugu,
                cevap_kuyrugu,
                hucre,
                parca_sahnesi,
                hucre_cfg,
                senaryo_cfg,
            )
    except BaseException as hata:  # noqa: BLE001 — gerekçe docstring'de
        cevap_kuyrugu.put((MESAJ_HATA, f"{type(hata).__name__}: {hata}"))


def _istekleri_karsila(
    istek_kuyrugu,
    cevap_kuyrugu,
    hucre,
    parca_sahnesi,
    hucre_cfg: Mapping[str, Any],
    senaryo_cfg: Mapping[str, Any],
) -> None:
    while True:
        istek = istek_kuyrugu.get()
        tur = istek[0]
        if tur == ISTEK_KAPAN:
            return

        try:
            if tur == ISTEK_KALIBRASYON:
                _kalibrasyonu_karsila(cevap_kuyrugu, hucre, hucre_cfg)
            elif tur == ISTEK_TURLAR:
                _turlari_karsila(
                    cevap_kuyrugu,
                    hucre,
                    parca_sahnesi,
                    hucre_cfg,
                    senaryo_cfg,
                    int(istek[1]),
                )
            else:
                cevap_kuyrugu.put((MESAJ_HATA, f"bilinmeyen istek: {tur}"))
        except BaseException as hata:  # noqa: BLE001 — gerekçe `kos`ta
            cevap_kuyrugu.put((MESAJ_HATA, f"{type(hata).__name__}: {hata}"))


def _kalibrasyonu_karsila(cevap_kuyrugu, hucre, hucre_cfg: Mapping[str, Any]) -> None:
    """§9'un seans başı rutini — KAPI GEÇİLİR.

    Kontrol saniyeler sürüyor ve referans pozlara gidiyor; o sırada da kol
    durdurulabilmeli. Kapısız çağrıldığında davranış değişmez
    (`app/kalibrasyon_kontrol.py:109-115`), yani geçirmemek sessiz bir
    güvenlik kaybı olurdu.
    """
    sonuc = kalibrasyon_kontrol.kontrol_et(
        hucre.kol, hucre.kamera, dict(hucre_cfg), kapi=hucre.kapi
    )
    # `KontrolSonucu` NESNE OLARAK GEÇMEZ: `satirlar()` çıktısı + iki skaler
    # geçer. Turşulanabilirlik kuralı `TurPaketi`de yazılı ve aynısı burada
    # da geçerli — arayüzün ihtiyacı olan şey zaten bu üçü.
    cevap_kuyrugu.put(
        (MESAJ_KALIBRASYON, sonuc.gecti, sonuc.durum, sonuc.satirlar())
    )


def _turlari_karsila(
    cevap_kuyrugu,
    hucre,
    parca_sahnesi,
    hucre_cfg: Mapping[str, Any],
    senaryo_cfg: Mapping[str, Any],
    tur_sayisi: int,
) -> None:
    """İstenen sayıda tur koşar; her turun sonunda bir paket gönderir.

    ÖLÜMCÜL HATADA DURUR (§4: "dur ve kilitlen"). Kilidi SEANS tutar ve seans
    ebeveyndedir, yani burada yapılan şey yalnız durmak ve bayrağı paketle
    bildirmek: `olumcul` gelen turdan sonra ebeveyn yeni tur İSTEMEZ.
    Kararın iki yerde türetilmesi (burada bir, ebeveynde bir) ayrışabilecek
    bir kopya olurdu; `TurSonucu.olumcul` bayrağı tam bu yüzden var
    (`yetenek/cevrim.py:80-84`).
    """
    operator_cfg = ayarlar.al(hucre_cfg, "operator")

    for tur_sirasi in range(1, tur_sayisi + 1):
        if parca_sahnesi is not None:
            parca_sahnesi.yerlestir()

        tur = cevrim.bir_tur_kos(hucre, dict(senaryo_cfg))
        # Koruma durumu HER TUR bildiriliyor: sayaçlar seans boyu birikiyor,
        # yani son turun özeti seansın tamamını anlatır.
        ozet = ozet_modulu.ozetle(tur, koruma_modulu.ozet(hucre.koruma))

        loglama.olay(
            _kayitci,
            "tur_bitti",
            tur=tur_sirasi,
            tamamlandi=ozet.tamamlandi,
            sebep=ozet.sebep,
            bulunan_delik=ozet.bulunan_delik,
            islenen=ozet.islenen,
            olumcul=tur.olumcul,
        )

        cevap_kuyrugu.put(
            (MESAJ_TUR, _paket_yap(tur, ozet, hucre, operator_cfg, tur_sirasi, tur_sayisi))
        )
        if tur.olumcul:
            return

    cevap_kuyrugu.put((MESAJ_BITTI,))


def _paket_yap(
    tur, ozet, hucre, operator_cfg: dict, tur_sirasi: int, tur_sayisi: int
) -> TurPaketi:
    """Turu arayüze geçecek düz veriye çevirir — kare piksel, metin veri."""
    tarama = ekran.gosterilecek_tarama(tur)
    kare = ekran.kareyi_ciz(
        tarama, hucre.model, hucre.kamera.ic_parametreler(), operator_cfg
    )
    return TurPaketi(
        tur_sirasi=tur_sirasi,
        tur_sayisi=tur_sayisi,
        kare_cizilmis_bgr=kare,
        panel_satirlari=ekran.panel_satirlari(ozet, tarama, tur_sirasi, tur_sayisi),
        durum_satirlari=_durum_satirlari(hucre),
        olumcul=bool(tur.olumcul),
        tamamlandi=bool(ozet.tamamlandi),
        sebep=str(ozet.sebep),
    )


def _durum_satirlari(hucre) -> list[tuple[str, str]]:
    """Yalnız bu sürecin bilebileceği durum satırları.

    Sürücü durumu buradan geçmek ZORUNDA: kol bağlantısının sahibi bu
    süreçtir (Faz 19 PR 6c-1, `driver/base.py:149`) ve ebeveyn
    `durum_al()` çağırabilseydi tek sahiplik kuralı çiğnenirdi.

    Seans durumu satırı BURADA YOK ve bu bilinçli: seans makinesi operatörün
    eylemlerine tepki veriyor (`app/seans.py`) ve pencerenin yanında durması
    gerekir. İkisi panelde ayrı satır olarak birleşir — `app/panel.py:529`
    bunun niçin tek satıra indirilmediğini anlatıyor.
    """
    return [("surucu", surucu_satiri(hucre.kol.durum_al().durum))]
