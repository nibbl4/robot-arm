"""Çevrim işçisinin testleri (Faz 19 Q1b).

İŞÇİ KURULURKEN SÜREÇ DOĞMUYOR (`arayuz/hucre_iscisi.py`, `isci.py:129-135`
kalıbı) ve bu dosyanın hızlı kalmasının sebebi o: aşağıdaki testler pencere
de açmıyor, PyBullet de açmıyor. Pompa sahte kuyruklarla besleniyor
(`tests/test_ogretme_arayuz.py:703-760` kalıbı).

Sonda BİR ağır test var ve portun ikinci ölçümünü o yapıyor: operatör
"Durdur"a bastığında kol GERÇEKTEN ne kadar sonra duruyor.
"""

from __future__ import annotations

import importlib.util
import queue
import time

import pytest

from arayuz import hucre_sureci
from common import ayarlar
from yetenek.sonuclar import SEBEP_OPERATOR_DURDURDU

# DİKKAT: modül düzeyinde `importorskip` KULLANILMAZ — dosyanın tamamını
# atlatır. Atlama yalnız Qt isteyen testlere takılır
# (`tests/test_ogretme_arayuz.py:272-276`'nın kuralı).
_QT_VAR = importlib.util.find_spec("PySide6") is not None
qt_gerekli = pytest.mark.skipif(not _QT_VAR, reason="PySide6 kurulu degil")


@pytest.fixture(scope="module")
def cfgler() -> dict:
    hucre_cfg = ayarlar.yukle("cell.yaml")
    hucre_cfg["simulasyon"]["gui"] = False
    return {
        "robot_cfg": {},
        "hucre_cfg": hucre_cfg,
        "vision_cfg": {},
        "senaryo_cfg": {},
        "parca_cfg": {},
    }


def _isci(cfgler: dict):
    """Qt'siz kurulabilen işçi — `run()` çağrılmadığı için süreç doğmaz."""
    from arayuz.hucre_iscisi import HucreIscisi

    return HucreIscisi(
        cfgler["robot_cfg"],
        cfgler["hucre_cfg"],
        cfgler["vision_cfg"],
        cfgler["senaryo_cfg"],
        cfgler["parca_cfg"],
    )


def _isciyi_birak(isci) -> None:
    """Kuyrukları bırakır. `cancel_join_thread` şart — gerekçe Faz 19 Q1a'da
    ölçüldü (`tests/test_ogretme_arayuz.py:_isciyi_birak`): yazılıp okunmayan
    bir kuyruk, tek başına `close()` ile kapatılırsa çöp toplanırken sahipsiz
    bir `BrokenPipeError` izi basıyor."""
    for kuyruk in (isci._istek_kuyrugu, isci._kapi_kuyrugu):
        kuyruk.cancel_join_thread()
        kuyruk.close()
        # `join_thread()` ŞART: olmadan besleyici iş parçacığı test bittikten
        # SONRA kapanıyor ve izi başka bir testin çıktısına düşüyor (ölçüldü:
        # bu dosya tek başına temiz, ağır testle birlikte bir iz basıyor).
        kuyruk.join_thread()


# --- kurulum: süreç doğmuyor, bütçe ayardan geliyor ----------------------


@qt_gerekli
def test_kurucu_surec_DOGURMUYOR(cfgler) -> None:
    """Doğursaydı işçiyi kuran her test bir PyBullet süreci açardı ve bütün
    Qt takımı hızlı kümeden düşerdi."""
    isci = _isci(cfgler)
    try:
        assert isci._surec is None
        assert not isci.isRunning()
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_durdurma_butcesi_AYARDAN_okunuyor(cfgler) -> None:
    """Kodda sabit sayı yok: bütçe `operator.azami_durdurma_suresi_s`'den."""
    isci = _isci(cfgler)
    try:
        assert isci._azami_durdurma_s == float(
            ayarlar.al(cfgler["hucre_cfg"], "operator.azami_durdurma_suresi_s")
        )
    finally:
        _isciyi_birak(isci)


# --- istekler ve cevaplar AYRI kuyruklarda -------------------------------


@qt_gerekli
def test_cevap_KAPI_kuyruguna_gidiyor_istek_kuyruguna_DEGIL(cfgler) -> None:
    """Cevap istek kuyruğuna yazılsaydı turun bitmesini beklerdi.

    Çocuk `devam_bekle()` içindeyken istek kuyruğunu OKUMUYOR; oysa turu
    sürdüren şey tam olarak bu cevap.
    """
    isci = _isci(cfgler)
    try:
        isci.cevapla(4, "devam")

        assert isci._kapi_kuyrugu.get(timeout=2) == (
            hucre_sureci.ISTEK_CEVAP, 4, "devam",
        )
        with pytest.raises(queue.Empty):
            isci._istek_kuyrugu.get(timeout=0.3)
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_istekler_istek_kuyruguna_gidiyor(cfgler) -> None:
    isci = _isci(cfgler)
    try:
        isci.kalibrasyonu_kontrol_et()
        isci.turlari_kos(3)

        assert isci._istek_kuyrugu.get(timeout=2) == (
            hucre_sureci.ISTEK_KALIBRASYON,
        )
        assert isci._istek_kuyrugu.get(timeout=2) == (
            hucre_sureci.ISTEK_TURLAR, 3,
        )
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_istek_gonderilince_bayat_durdurma_temizleniyor(cfgler) -> None:
    """Durdurulan bir çevrimden sonra "Başlat"a basılırsa yeniden koşmalı.

    Olay kurulu kalsaydı yeni çevrim ilk hareket yoklamasında anında durur
    ve operatör düğmeye bastığı hâlde hiçbir şey olmadığını görürdü.
    """
    isci = _isci(cfgler)
    try:
        isci.durdur()
        assert isci._dur_olayi.is_set()

        isci.turlari_kos(1)

        assert not isci._dur_olayi.is_set(), "bayat durdurma yeni istege tasindi"
        assert isci._durdurma_baslangici_s is None
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_duraklat_ve_devam_olayi_ceviriyor(cfgler) -> None:
    """Duraklatma da kuyruktan GEÇMEZ: `yokla()` tur başına ~1370 kez
    çağrılıyor ve kuyruğa dokunmamalı."""
    isci = _isci(cfgler)
    try:
        isci.duraklat()
        assert isci._duraklat_olayi.is_set()
        isci.devam()
        assert not isci._duraklat_olayi.is_set()
        with pytest.raises(queue.Empty):
            isci._istek_kuyrugu.get(timeout=0.3)
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_kapat_ONCE_durdurup_sonra_KAPAN_koyuyor(cfgler) -> None:
    """Sıra ters olsaydı pencere kapanırken KİLİTLENİRDİ.

    Çocuk tur koşuyorsa ya da operatörün cevabını bekliyorsa istek
    kuyruğunu okumuyor; tek başına KAPAN koymak hiç okunmayacak bir mesaj
    bırakmak olurdu. Durdurma olayı kapıyı çözer, tur kapanır, çocuk istek
    kuyruğuna döner ve KAPAN'ı orada görür.
    """
    isci = _isci(cfgler)
    try:
        isci.kapat()

        assert isci._dur_olayi.is_set(), "kapat() durdurma olayini kurmadi"
        assert isci._istek_kuyrugu.get(timeout=2) == (hucre_sureci.ISTEK_KAPAN,)
    finally:
        _isciyi_birak(isci)


# --- pompa: mesajlar sinyallere ------------------------------------------


class _SahteSurec:
    """`is_alive()` cevabı sabit olan en küçük süreç taklidi."""

    def __init__(self, yasiyor: bool = True) -> None:
        self._yasiyor = yasiyor
        self.exitcode = None if yasiyor else 1
        self.terminate_sayisi = 0

    def is_alive(self) -> bool:
        return self._yasiyor

    def terminate(self) -> None:
        self.terminate_sayisi += 1
        self._yasiyor = False


def _pompayi_besle(isci, mesajlar, yasiyor: bool = True, kapanis: bool = True):
    """Pompaya verilen mesajları yedirir ve yayılan sinyalleri toplar.

    Gerçek süreç yok: `_kuyrugu_bosalt` yalnız bir kuyruk ve `is_alive()`
    istiyor. Pompa kuyruk boşalınca `is_alive()` False görüp çıkar.

    `kapanis` varsayılan olarak True: çıkış İSTENEN bir kapanış sayılır ve
    pompa sessizce döner. False verilirse aynı ölüm SESSİZ ÖLÜM olur ve
    `basarisiz` yayılır — ikisi ayrı şeyler ve ayrı sınanıyor.
    """
    kuyruk: queue.Queue = queue.Queue()
    for mesaj in mesajlar:
        kuyruk.put(mesaj)

    yayilan: list[tuple] = []
    isci.hazir.connect(lambda s: yayilan.append(("hazir", s)))
    isci.kalibrasyon.connect(
        lambda g, d, s: yayilan.append(("kalibrasyon", g, d, s))
    )
    isci.tur_bitti.connect(lambda p: yayilan.append(("tur_bitti", p)))
    isci.bekliyor.connect(lambda j, s: yayilan.append(("bekliyor", j, s)))
    isci.soruldu.connect(
        lambda j, sb, m, s: yayilan.append(("soruldu", j, sb, m, s))
    )
    isci.cevaplandi.connect(lambda j, k: yayilan.append(("cevaplandi", j, k)))
    isci.bitti.connect(lambda: yayilan.append(("bitti",)))
    isci.basarisiz.connect(lambda m: yayilan.append(("basarisiz", m)))

    isci._surec = _SahteSurec(yasiyor)
    isci._kapanis_istendi = kapanis
    isci._kuyrugu_bosalt(kuyruk)
    return yayilan


@qt_gerekli
def test_mesajlar_dogru_sinyallere_gidiyor(cfgler) -> None:
    isci = _isci(cfgler)
    try:
        yayilan = _pompayi_besle(
            isci,
            [
                (hucre_sureci.MESAJ_HAZIR, 3.5),
                (hucre_sureci.MESAJ_KALIBRASYON, True, "gecti", [("a", "b")]),
                (hucre_sureci.MESAJ_BEKLIYOR, 1, ("devam", "durdur")),
                (hucre_sureci.MESAJ_SORU, 2, "ulasilamaz", "d3", ("atla",)),
                (hucre_sureci.MESAJ_CEVAPLANDI, 2, "atla"),
                (hucre_sureci.MESAJ_TUR, "paket-yerine-gecen"),
                (hucre_sureci.MESAJ_BITTI,),
            ],
            yasiyor=False,
        )

        adlar = [y[0] for y in yayilan]
        assert adlar == [
            "hazir", "kalibrasyon", "bekliyor", "soruldu", "cevaplandi",
            "tur_bitti", "bitti",
        ]
        assert yayilan[0] == ("hazir", 3.5)
        assert yayilan[2] == ("bekliyor", 1, ("devam", "durdur"))
        assert yayilan[3] == ("soruldu", 2, "ulasilamaz", "d3", ("atla",))
        assert yayilan[5] == ("tur_bitti", "paket-yerine-gecen")
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_bilinmeyen_mesaj_pompayi_DUSURMUYOR(cfgler, caplog) -> None:
    """Yeni bir mesaj tipi eklenip dağıtımı unutulursa çevrim SESSİZCE
    hataya düşmemeli; sorun kendi adıyla loglanır."""
    isci = _isci(cfgler)
    try:
        with caplog.at_level("WARNING"):
            yayilan = _pompayi_besle(
                isci,
                [("bambaska", 1), (hucre_sureci.MESAJ_BITTI,)],
                yasiyor=False,
            )

        assert "bilinmeyen_cevrim_mesaji" in caplog.text
        assert [y[0] for y in yayilan] == ["bitti"]
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_mesaj_birakmadan_olen_surec_SESSIZ_kalmiyor(cfgler) -> None:
    """Sessiz kalınsaydı pencere sonsuza kadar "koşuyor" derdi."""
    isci = _isci(cfgler)
    try:
        yayilan = _pompayi_besle(isci, [], yasiyor=False, kapanis=False)

        assert len(yayilan) == 1
        assert yayilan[0][0] == "basarisiz"
        assert "beklenmedik sekilde sonlandi" in yayilan[0][1]
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_ISTENEN_kapanis_hata_olarak_bildirilmiyor(cfgler, caplog) -> None:
    """`kapat()`tan sonra çıkan çocuk bir arıza DEĞİL, planlanan son.

    Ayrım olmasaydı pencereyi kapatan operatör, kapanış anında ekranda
    "cevrim sureci beklenmedik sekilde sonlandi" görürdü. `arayuz/isci.py`
    bugün bu ayrımı yapmıyor (`:257-266`) ve orada görünmemesinin tek sebebi
    pencerenin o anda zaten kapanıyor olması.
    """
    isci = _isci(cfgler)
    try:
        isci.kapat()
        assert isci._kapanis_istendi is True

        with caplog.at_level("INFO"):
            yayilan = _pompayi_besle(isci, [], yasiyor=False)

        assert yayilan == [], f"istenen kapanis sinyal yaydi: {yayilan}"
        assert "cevrim_sureci_kapandi" in caplog.text
    finally:
        _isciyi_birak(isci)


# --- durdurmanın iki kademesi --------------------------------------------


@qt_gerekli
def test_durdurma_butcesi_dolmadan_zorlamaya_YUKSELMIYOR(cfgler) -> None:
    """Kol duruyor olabilir; bütçe dolmadan `terminate()` bağlantıyı
    gereksiz yere öldürürdü."""
    isci = _isci(cfgler)
    try:
        isci.durdur()
        assert not isci._durdurmayi_zorlamali()
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_durdurma_cevapsiz_kalinca_zorlamaya_yukseliyor(cfgler) -> None:
    """Kamera render'ının ortasında kapı yoklanamıyor; takılan bir sürücüde
    yumuşak durdurma hiç cevap vermeyebilir."""
    isci = _isci(cfgler)
    try:
        isci.durdur()
        # Son tarih MONOTONİK saatten okunuyor, mesaj başına sayaçtan değil.
        isci._durdurma_baslangici_s = time.monotonic() - (
            isci._azami_durdurma_s + 1.0
        )
        assert isci._durdurmayi_zorlamali()

        yayilan = _pompayi_besle(isci, [])
        assert yayilan[-1][0] == "basarisiz"
        assert "zorla sonlandirildi" in yayilan[-1][1]
        assert isci._surec.terminate_sayisi == 1
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_tur_gelince_durdurma_butcesi_kalkiyor(cfgler) -> None:
    """Çocuktan nihai cevap geldi: durdurma yerine oturdu, zorlama gündemden
    kalkar."""
    isci = _isci(cfgler)
    try:
        isci.durdur()
        _pompayi_besle(
            isci, [(hucre_sureci.MESAJ_TUR, "paket")], yasiyor=False
        )
        assert isci._durdurma_baslangici_s is None
        assert not isci._durdurmayi_zorlamali()
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_BEKLIYOR_durdurma_butcesini_kaldirmiyor(cfgler) -> None:
    """`MESAJ_BEKLIYOR` "durdurma tuttu" demez, "operatörü bekliyorum" der.

    Bütçeyi kaldırsaydı, operatöre soru göndermiş ama durdurmaya cevap
    vermeyen takılmış bir çocuk zorlamaya HİÇ yükselmezdi.
    """
    isci = _isci(cfgler)
    try:
        isci.durdur()
        baslangic = isci._durdurma_baslangici_s
        _pompayi_besle(
            isci,
            [(hucre_sureci.MESAJ_BEKLIYOR, 1, ("devam", "durdur"))],
            yasiyor=False,
        )
        assert isci._durdurma_baslangici_s == baslangic
    finally:
        _isciyi_birak(isci)


# --- katman sınırı -------------------------------------------------------


def test_isci_cv2_ice_aktarmiyor() -> None:
    """Pencere tarafı cv2 görmez — kural `tests/test_mimari.py`'de türetilerek
    koşuyor, burada adıyla da duruyor: satırları ÇOCUK üretiyor, bu dosya
    `app/`'a hiç dokunmuyor."""
    import pathlib
    import sys

    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
    from test_mimari import ice_aktarilanlar

    adlar = ice_aktarilanlar(
        pathlib.Path(__file__).resolve().parent.parent / "arayuz" / "hucre_iscisi.py"
    )
    assert "cv2" not in {ad.split(".")[0] for ad in adlar}
    assert not [ad for ad in adlar if ad.startswith("app")], (
        "Qt tarafi app/ import ediyor -- cv2 pencere surecine girer"
    )


# --- ASIL ÖLÇÜM: operatör Durdur'a bastığında kol ne kadar sonra duruyor --


@qt_gerekli
@pytest.mark.agir
@pytest.mark.parametrize("bekleme_s", [0.1, 0.3, 0.5, 0.7])
def test_durdurma_gecikmesi_OLCULDU(bekleme_s: float) -> None:
    """Gerçek çocuk süreçte, tur ORTASINDA durdurma gecikmesi ölçülüyor.

    Öğretme yolunda bu beş kez ölçülmüştü (0.052 · 0.219 · 0.333 · 0.465 ·
    0.498 s) ve üst sınır bir kare render'ının kalanı. Çevrim yolu AYNI
    mekanizmayı kullanıyor ama ayrı bir kapı (`KanalKapisi`) üzerinden ve
    ayrı bir kuyruk düzeniyle; ölçüm tekrarlanmadan "aynıdır" denmez.

    DÖRT AYRI AN ÖLÇÜLÜYOR (`bekleme_s`) ve bu şart: gecikme, durdurmaya
    basıldığı anın kare render'ı içinde nereye denk geldiğine bağlı. Tek
    andan ölçmek, hep aynı yere denk gelen bir ölçümü "üst sınır" sanmak
    olurdu — ilk koşuda beş tekrarın hepsi 0.171-0.182 s çıktı, çünkü hepsi
    aynı anı örnekliyordu.

    ÖLÇÜLEN (2026-10-23, macOS, simülasyon):

        basıldığı an  0.1 s -> gecikme 0.563 s
                      0.3 s ->         0.384 s
                      0.5 s ->         0.182 s
                      0.7 s ->         0.016 s

    BASILMA ANI + GECİKME ≈ SABİT (0.663 · 0.684 · 0.682 · 0.716 s) ve bu
    toplamın sabitliği ölçümün kendisinden daha çok şey söylüyor: gecikme
    "karenin kalanı" değil, BİR SONRAKİ KAPI YOKLAMASINA KALAN SÜRE.
    Yoklanmayan tek aralık `yetenek/tarama.py:107-116`: kare alınması +
    tespit + oturtma. Kapı hareket ve durulum beklemelerinin İÇİNDE her
    turda yoklanıyor (`yetenek/bekleme.py:52,74`), o yüzden geç basıldığında
    gecikme 16 ms'e iniyor.

    ÖĞRETME YOLUNUN KARE DÖNGÜSÜ DÜZELTMESİ BURAYA GEREKMİYOR.
    `yetenek/ogretme.py:585-594` kare döngüsüne bir yoklama ekliyor ve
    gerekçesi orada ölçülü (poz başına DÖRT kare ~2.4 s; yoklama olmadan
    durdurma 1.204 s'de yakalanıyordu). Çevrimin taraması poz başına TEK
    kare alıyor, yani arka arkaya yoklanmayan bir kare dizisi yok —
    eklenecek yoklama render'ın ortasına giremez ve kazanç yalnız tespit +
    oturtma kadar olurdu. Ölçüm yapılmadan "aynı hata burada da var"
    denmedi; ölçüldü ve yoktu.

    0.563 s, öğretme yolunda ölçülen üst sınırın (0.498 s) bir miktar
    ÜSTÜNDE ve sebebi bu: oradaki kesilemez birim bir render, buradaki
    render + görüntü işleme hattı. İkisi aynı iş değil.

    KABUL ÖLÇÜTÜ: gecikme ayardaki zorlama
    bütçesinin (`operator.azami_durdurma_suresi_s`) altında kalmalı, yoksa
    yumuşak durdurma pratikte hiç tutmuyor ve her durdurma `terminate()`'e
    yükseliyor demektir — bağlantı her seferinde ölür.

    Ölçülen şey SÜREÇLER ARASI gecikme: olay kurulduğu an ile çocuğun
    `operator_durdurdu` sebebiyle kapanan turu bildirdiği an arası.
    """
    import multiprocessing

    senaryo_cfg = ayarlar.yukle("senaryo/delik_dolasma.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False
    robot_cfg = ayarlar.yukle("robot.yaml")
    vision_cfg = ayarlar.yukle("vision.yaml")
    parca_cfg = ayarlar.yukle(ayarlar.al(senaryo_cfg, "senaryo.parca"))

    baglam = multiprocessing.get_context("spawn")
    istek_kuyrugu = baglam.Queue()
    kapi_kuyrugu = baglam.Queue()
    cevap_kuyrugu = baglam.Queue()
    dur_olayi = baglam.Event()
    duraklat_olayi = baglam.Event()

    surec = baglam.Process(
        target=hucre_sureci.kos,
        args=(
            istek_kuyrugu, kapi_kuyrugu, cevap_kuyrugu, dur_olayi, duraklat_olayi,
            robot_cfg, hucre_cfg, vision_cfg, senaryo_cfg, parca_cfg,
        ),
        daemon=True,
    )
    surec.start()
    try:
        hazir = cevap_kuyrugu.get(timeout=300)
        assert hazir[0] == hucre_sureci.MESAJ_HAZIR, f"kurulum dustu: {hazir}"

        istek_kuyrugu.put((hucre_sureci.ISTEK_TURLAR, 1))
        # Tur BAŞLADIKTAN sonra durduruluyor: hemen durdurmak, kapının ilk
        # yoklamasını ölçmek olurdu ve ölçülmek istenen şey hareketin
        # ORTASINDAN dönüş.
        time.sleep(bekleme_s)

        basildi_s = time.monotonic()
        dur_olayi.set()

        while True:
            mesaj = cevap_kuyrugu.get(timeout=300)
            if mesaj[0] == hucre_sureci.MESAJ_TUR:
                gecikme_s = time.monotonic() - basildi_s
                paket = mesaj[1]
                break
            if mesaj[0] == hucre_sureci.MESAJ_HATA:
                raise AssertionError(f"cocuk hata verdi: {mesaj[1]}")

        print(f"\nOLCULEN durdurma gecikmesi ({bekleme_s} s sonra): {gecikme_s:.3f} s")
        azami_s = float(ayarlar.al(hucre_cfg, "operator.azami_durdurma_suresi_s"))
        assert gecikme_s < azami_s, (
            f"durdurma gecikmesi {gecikme_s:.3f} s, zorlama butcesi {azami_s} s -- "
            "yumusak durdurma pratikte tutmuyor"
        )
        assert not paket.tamamlandi, "durdurulan tur tamamlandi dondu"
        assert paket.sebep == SEBEP_OPERATOR_DURDURDU, (
            f"tur '{paket.sebep}' sebebiyle kapandi, durdurma gorulmemis"
        )

        istek_kuyrugu.put((hucre_sureci.ISTEK_KAPAN,))
    finally:
        surec.join(timeout=30)
        if surec.is_alive():
            surec.terminate()
        for kuyruk in (istek_kuyrugu, kapi_kuyrugu, cevap_kuyrugu):
            kuyruk.cancel_join_thread()
            kuyruk.close()
            kuyruk.join_thread()
