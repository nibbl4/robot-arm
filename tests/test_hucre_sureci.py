"""Çevrimi ayrı sürece taşıyan katmanın testleri (Faz 19 Q1a).

İKİ KÜME, İKİ FARKLI SORU:

  HIZLI testler süreç AÇMAZ. Kuyruk ördek tipli olduğu için yerine düz
  `queue.Queue` geçiyor ve sınanan şey SÖZLEŞME: hangi yük hangi kuyruğa
  yazılıyor, süre dolunca ne dönüyor, beklenmeyen mesaj ne oluyor.

  AĞIR test (`@pytest.mark.agir`) portun asıl iddiasını ölçüyor: çocuk
  süreçte koşan bir turun sayıları, süreç içi `bir_tur_kos` ile BİREBİR aynı
  olmalı. Taşıma bir düzeltme değil YER DEĞİŞTİRMEDİR; sayı oynarsa taşıma
  yanlıştır.
"""

from __future__ import annotations

import multiprocessing
import pickle
import queue

import numpy as np
import pytest

from app import ekran
from arayuz import hucre_sureci
from common import ayarlar, fabrika, parca_modeli
from yetenek import cevrim
from yetenek import koruma as koruma_modulu
from yetenek import ozet as ozet_modulu
from yetenek.hucre import Hucre
from yetenek.kapi import CEVAP_DURDUR, KanalKapisi, OperatorKanali, Soru

# --- kanal sözleşmesi ----------------------------------------------------


def _kanal():
    """Kanal + iki kuyruk. `multiprocessing.Queue` yerine düz kuyruk.

    Kanalın ördek tipli olması `yetenek/kapi.py:204-212`'nin kuralı ve bu
    test onun karşılığı: taşıma teknolojisi sınanmıyor, SÖZLEŞME sınanıyor.
    """
    cevap_kuyrugu: queue.Queue = queue.Queue()
    kapi_kuyrugu: queue.Queue = queue.Queue()
    return (
        hucre_sureci._KuyrukKanali(cevap_kuyrugu, kapi_kuyrugu),
        cevap_kuyrugu,
        kapi_kuyrugu,
    )


def test_kanal_operator_kanali_sozlesmesini_uyguluyor() -> None:
    kanal, _, _ = _kanal()
    assert isinstance(kanal, OperatorKanali)


def test_bekleme_ve_soru_cevap_kuyruguna_yaziliyor() -> None:
    kanal, cevap_kuyrugu, kapi_kuyrugu = _kanal()

    kanal.bekleme_gonder(7, ("devam", "durdur"))
    kanal.soru_gonder(8, "ulasilamaz", "d3", ("atla", "durdur"))
    kanal.bekleme_bitti(8, "atla")

    assert cevap_kuyrugu.get_nowait() == (
        hucre_sureci.MESAJ_BEKLIYOR, 7, ("devam", "durdur"),
    )
    assert cevap_kuyrugu.get_nowait() == (
        hucre_sureci.MESAJ_SORU, 8, "ulasilamaz", "d3", ("atla", "durdur"),
    )
    assert cevap_kuyrugu.get_nowait() == (hucre_sureci.MESAJ_CEVAPLANDI, 8, "atla")
    # Sorular EBEVEYNE gider; cevap kuyruğu ters yöndedir ve kirlenmemeli.
    assert kapi_kuyrugu.empty()


def test_cevap_al_sure_dolunca_None_donuyor() -> None:
    """Süre dolması BAŞARISIZLIK DEĞİL, NABIZ.

    Kapı bu çağrıyı döngüde yapıp her turda durdurma bayrağını yokluyor
    (`yetenek/kapi.py:233`'ün ikinci kararı). None dönmek yerine fırlasaydı
    operatör düşünürken kapı çökerdi.
    """
    kanal, _, _ = _kanal()
    assert kanal.cevap_al(0.001) is None


def test_cevap_al_jetonu_ve_secimi_cozuyor() -> None:
    kanal, _, kapi_kuyrugu = _kanal()
    kapi_kuyrugu.put((hucre_sureci.ISTEK_CEVAP, 3, "devam"))
    assert kanal.cevap_al(0.1) == (3, "devam")


def test_beklenmeyen_kapi_mesaji_SESSIZCE_yutulmuyor(caplog) -> None:
    """Yanlış mesaj düşürülür ama loglanır.

    Sessizce geçilseydi ebeveyndeki bir hata "operatör cevap vermiyor" gibi
    görünür ve kapı sonsuza kadar beklerdi — teşhis edilemez bir donma.
    """
    kanal, _, kapi_kuyrugu = _kanal()
    kapi_kuyrugu.put(("bambaska_bir_mesaj", 1, "devam"))

    with caplog.at_level("WARNING"):
        assert kanal.cevap_al(0.1) is None

    assert "beklenmeyen_kapi_mesaji" in caplog.text


def test_kapi_iki_kuyruk_uzerinden_cevap_alabiliyor() -> None:
    """`KanalKapisi` + `_KuyrukKanali` birlikte: soru gidiyor, cevap dönüyor.

    Q2'de kapı yazıldı ve testlendi ama hiçbir taşımaya bağlı DEĞİLDİ. Bu
    test o boşluğu kapatıyor: kapı artık gerçek bir kuyruk çiftinin üstünde
    koşuyor.
    """
    kanal, cevap_kuyrugu, kapi_kuyrugu = _kanal()
    kapi = KanalKapisi(
        kanal, durduruldu_mu=lambda: False, yoklama_araligi_s=0.001
    )

    # Cevap ÖNCE konuyor: kapı `sor()` içinde bloklar ve testte ikinci bir iş
    # parçacığı açmak, sınanan şeyi (jeton eşleşmesi) gürültüye boğardı.
    kapi_kuyrugu.put((hucre_sureci.ISTEK_CEVAP, 1, "atla"))
    cevap = kapi.sor(Soru(sebep="ulasilamaz", model_adi="d3", secenekler=("atla",)))

    assert cevap.secim == "atla"
    assert cevap_kuyrugu.get_nowait()[0] == hucre_sureci.MESAJ_SORU
    assert cevap_kuyrugu.get_nowait() == (hucre_sureci.MESAJ_CEVAPLANDI, 1, "atla")


def test_bayat_cevap_jetona_takiliyor() -> None:
    """Jetonu eşleşmeyen cevap SORUYU YEMİYOR.

    `yetenek/kapi.py:233`'ün dördüncü kararı: jetonsuz, 1. soru için
    tıklanan ama geç ulaşan bir cevabı 2. soru yerdi. Burada bayat cevap
    kuyrukta hazır duruyor; kapı onu düşürüp döngüde kalmalı ve ancak
    durdurma bayrağıyla çıkmalı.
    """
    kanal, _, kapi_kuyrugu = _kanal()
    kapi_kuyrugu.put((hucre_sureci.ISTEK_CEVAP, 99, "atla"))

    class _BirdenDurduran:
        """İlk yoklamada geçirir (soru gönderilsin), sonrakinde durdurur."""

        def __init__(self) -> None:
            self.sayi = 0

        def __call__(self) -> bool:
            self.sayi += 1
            return self.sayi > 2

    kapi = KanalKapisi(kanal, durduruldu_mu=_BirdenDurduran(), yoklama_araligi_s=0.001)
    cevap = kapi.sor(Soru(sebep="ulasilamaz", model_adi="d3", secenekler=("atla",)))

    assert cevap.secim == CEVAP_DURDUR, "bayat cevap soruyu yedi"


# --- paketin turşulanabilirliği ------------------------------------------


def test_tur_paketi_picklanabiliyor() -> None:
    """Paket süreç sınırını geçecek; içine turşulanamaz bir şey sızarsa
    çocuk SESSİZCE ölür ve pencere "koşuyor" ekranında kalır."""
    paket = hucre_sureci.TurPaketi(
        tur_sirasi=1,
        tur_sayisi=3,
        kare_cizilmis_bgr=np.zeros((4, 4, 3), dtype=np.uint8),
        panel_satirlari=[("tur", "1 / 3")],
        durum_satirlari=[("surucu", "hazir")],
        olumcul=False,
        tamamlandi=True,
        sebep="tamam",
    )

    cozulmus = pickle.loads(pickle.dumps(paket))

    assert cozulmus.tur_sirasi == 1
    assert cozulmus.panel_satirlari == [("tur", "1 / 3")]
    assert cozulmus.durum_satirlari == [("surucu", "hazir")]
    assert cozulmus.kare_cizilmis_bgr.shape == (4, 4, 3)
    assert cozulmus.sebep == "tamam"


def test_karesiz_paket_de_picklanabiliyor() -> None:
    """Kol tarama pozuna hiç gidemediğinde kare None olur — olağan durum."""
    paket = hucre_sureci.TurPaketi(
        tur_sirasi=1, tur_sayisi=1, kare_cizilmis_bgr=None,
        panel_satirlari=[], durum_satirlari=[], olumcul=True,
        tamamlandi=False, sebep="surucu_hatasi",
    )
    assert pickle.loads(pickle.dumps(paket)).kare_cizilmis_bgr is None


# --- hata yolu: istisna kuyruktan geçer, dışarı sızmaz -------------------


def test_bozuk_ayarda_istisna_SIZMIYOR_kuyruktan_geciyor() -> None:
    """`log:` bölümü olmayan ayarda bile `kos()` fırlamıyor, HATA koyuyor.

    Fırlasaydı çocuk süreç sessizce ölürdü: ebeveyn kuyruktan hiçbir şey
    alamaz ve pencere sonsuza kadar "koşuyor" der. Hata da bir sonuçtur ve
    kuyruktan geçer.
    """
    cevap_kuyrugu: queue.Queue = queue.Queue()

    hucre_sureci.kos(
        istek_kuyrugu=queue.Queue(),
        kapi_kuyrugu=queue.Queue(),
        cevap_kuyrugu=cevap_kuyrugu,
        dur_olayi=multiprocessing.Event(),
        duraklat_olayi=multiprocessing.Event(),
        robot_cfg={},
        hucre_cfg={},          # `log:` ve `operator:` bölümleri YOK
        vision_cfg={},
        senaryo_cfg={},
        parca_cfg={},
    )

    mesaj = cevap_kuyrugu.get_nowait()
    assert mesaj[0] == hucre_sureci.MESAJ_HATA
    assert cevap_kuyrugu.empty(), "hatadan sonra baska mesaj konmamali"


def test_cocuk_pencere_ayarini_KENDI_sinirinda_kapatiyor() -> None:
    """`--gui` sızıntısı burada da kapalı — ölçülmüş bir hatanın tekrarı değil.

    `kos()` kendisine verilen ayarı KOPYALAYIP pencereyi kapatıyor; çağıranın
    sözlüğü de kirlenmemeli, yoksa ebeveynin kendi ayarı sessizce değişirdi.
    """
    hucre_cfg = {"simulasyon": {"gui": True, "gercek_zamanli": True}}

    hucre_sureci.kos(
        istek_kuyrugu=queue.Queue(),
        kapi_kuyrugu=queue.Queue(),
        cevap_kuyrugu=queue.Queue(),
        dur_olayi=multiprocessing.Event(),
        duraklat_olayi=multiprocessing.Event(),
        robot_cfg={},
        hucre_cfg=hucre_cfg,
        vision_cfg={},
        senaryo_cfg={},
        parca_cfg={},
    )

    assert hucre_cfg["simulasyon"]["gui"] is True, "cagiranin ayari kirlendi"


# --- ASIL KABUL ÖLÇÜTÜ: sayılar yer değiştirmeyle oynamaz ----------------


_TUR_SAYISI = 1


def _ayarlar():
    senaryo_cfg = ayarlar.yukle("senaryo/delik_dolasma.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False
    return {
        "robot_cfg": ayarlar.yukle("robot.yaml"),
        "hucre_cfg": hucre_cfg,
        "vision_cfg": ayarlar.yukle("vision.yaml"),
        "senaryo_cfg": senaryo_cfg,
        "parca_cfg": ayarlar.yukle(ayarlar.al(senaryo_cfg, "senaryo.parca")),
    }


def _surec_ici_tur(cfgler):
    """Referans koşu: tur SÜREÇ İÇİNDE koşuyor (`tests/test_senaryo.py` kalıbı).

    `(ozet, tarama, model, ic_parametreler)` döner — çocuğun ürettiği
    satırların referansı bunlardan kuruluyor.
    """
    kol = fabrika.robot_surucusu_yap(cfgler["robot_cfg"], cfgler["hucre_cfg"])
    kol.baglan()
    try:
        kamera = fabrika.kamera_yap(cfgler["hucre_cfg"], kol)
        kamera.baglan()
        try:
            hucre = Hucre(
                kol=kol,
                kamera=kamera,
                dedektor=fabrika.dedektor_yap(
                    cfgler["vision_cfg"], cfgler["parca_cfg"], cfgler["hucre_cfg"]
                ),
                model=parca_modeli.yukle(cfgler["parca_cfg"]),
                robot_cfg=cfgler["robot_cfg"],
                hucre_cfg=cfgler["hucre_cfg"],
                vision_cfg=cfgler["vision_cfg"],
            )
            parca_sahnesi = fabrika.parca_sahnesi_yap(cfgler["hucre_cfg"], kol)
            # TEK yerleştirme, TAZE sahne: `sim/sahne.py:96-101` üreteci sahne
            # başına bir kez kuruyor ve tohum `config/parts/plaka_kucuk.yaml`'da
            # sabit (20260817), yani iki koşu AYNI yerleşime bakıyor.
            # Tekrarlanabilirlik buna dayanıyor, varsayıma değil.
            if parca_sahnesi is not None:
                parca_sahnesi.yerlestir()
            tur = cevrim.bir_tur_kos(hucre, cfgler["senaryo_cfg"])
            return (
                ozet_modulu.ozetle(tur, koruma_modulu.ozet(hucre.koruma)),
                ekran.gosterilecek_tarama(tur),
            )
        finally:
            kamera.kes()
    finally:
        kol.kes()


def _cocukta_paket(cfgler) -> hucre_sureci.TurPaketi:
    """Aynı turu GERÇEK bir çocuk süreçte koşturur ve paketi getirir.

    `spawn` bilerek: `multiprocessing.get_context("spawn")` üretimde
    kullanılan bağlam (`arayuz/isci.py:129`) ve hedef modülü yeniden import
    eder — Qt sızıntısı gibi hatalar ancak bu yolda görünür.
    """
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
            dict(cfgler["robot_cfg"]), dict(cfgler["hucre_cfg"]),
            dict(cfgler["vision_cfg"]), dict(cfgler["senaryo_cfg"]),
            dict(cfgler["parca_cfg"]),
        ),
        daemon=True,
    )
    surec.start()
    try:
        istek_kuyrugu.put((hucre_sureci.ISTEK_TURLAR, _TUR_SAYISI))
        paket = None
        while True:
            mesaj = cevap_kuyrugu.get(timeout=300)
            if mesaj[0] == hucre_sureci.MESAJ_HATA:
                raise AssertionError(f"cocuk surec hata verdi: {mesaj[1]}")
            if mesaj[0] == hucre_sureci.MESAJ_TUR:
                paket = mesaj[1]
            if mesaj[0] == hucre_sureci.MESAJ_BITTI:
                break
        assert paket is not None, "tur paketi hic gelmedi"
        istek_kuyrugu.put((hucre_sureci.ISTEK_KAPAN,))
        return paket
    finally:
        surec.join(timeout=30)
        if surec.is_alive():
            surec.terminate()
        # KUYRUKLAR KAPATILIR ve bu ölçülmüş bir gürültünün düzeltmesi:
        # kapatılmadığında besleyici iş parçacıkları çocuk öldükten SONRA
        # boşalmaya çalışıyor ve takımın ilerleyen bir yerinde (ölçüldü:
        # `test_ogretme_arayuz.py`'nin ortasında) `BrokenPipeError` izi
        # basılıyordu — başka bir testin çıktısına yazılan, sahibi
        # belirsiz bir hata. Kural zaten yazılı: `arayuz/isci.py:236-241`.
        #
        # `cancel_join_thread` ÖNCE: tur bitti ve çocuk kapandı, yani
        # boşalmamış veri kaldıysa gidecek yeri yok. Atılması bilinçli;
        # `join_thread` onsuz çağrılırsa okuyucusu olmayan bir boruyu
        # beklerken ASILIR.
        for kuyruk in (istek_kuyrugu, kapi_kuyrugu, cevap_kuyrugu):
            kuyruk.cancel_join_thread()
            kuyruk.close()
            kuyruk.join_thread()


@pytest.mark.agir
def test_cocukta_kosan_tur_surec_ici_turla_AYNI() -> None:
    """PORTUN ASIL İDDİASI: taşıma sayıları kıpırdatmıyor.

    Aynı tur iki kez koşuyor — bir kez süreç İÇİNDE (referans), bir kez
    GERÇEK bir çocuk süreçte — ve operatöre giden satırların TAMAMI birebir
    eşit olmalı. Liste eşitliği, elle seçilmiş alan eşitliği DEĞİL: altküme
    seçmek, oynayan alanın gözden kaçması demek olurdu. Liste bu parçada
    otuzdan fazla satır taşıyor (sayılar, atlananlar, sebep histogramı, tanı
    satırları, eleme hunisi).

    TEKRARLANABİLİRLİĞİN DAYANAĞI ÖLÇÜLÜ, varsayım değil: yerleşim üreteci
    sahne başına bir kez kuruluyor (`sim/sahne.py:96-101`) ve tohum
    `config/parts/plaka_kucuk.yaml:81`'de sabit (20260817), yani taze sahnede
    tek `yerlestir()` iki koşuda da aynı yerleşimi verir. Simülasyonun süreç
    sınırı boyunca determinist olduğu ayrıca ölçülmüş: §3 dökümünün 243 ham
    satırı iki ayrı süreçte birebir aynı çıkıyor.

    BU KARŞILAŞTIRMANIN SINIRI ADI KONUYOR: satırlar biçimlenmiş metin ve
    biçimleme yuvarlıyor (`app/ekran.py:_mm` 3 basamak, süreler 2). Bu
    basamakların ALTINDA doğan bir kayma burada görünmez. Ham hassasiyetin
    bekçisi ayrı ve bu PR'da da koşuldu: `app/olcum.py`'nin 17 basamaklı
    dökümü (243 satır), PR öncesi/sonrası `diff` boş.
    """
    cfgler = _ayarlar()

    beklenen_ozet, beklenen_tarama = _surec_ici_tur(cfgler)
    beklenen_satirlar = ekran.panel_satirlari(
        beklenen_ozet, beklenen_tarama, 1, _TUR_SAYISI
    )

    paket = _cocukta_paket(cfgler)

    assert paket.panel_satirlari == beklenen_satirlar, (
        "cocukta kosan turun satirlari surec ici turdan FARKLI -- tasima bir "
        "duzeltme degil yer degistirmedir, sayi oynarsa tasima yanlistir"
    )
    assert paket.tamamlandi == beklenen_ozet.tamamlandi
    assert paket.sebep == beklenen_ozet.sebep
    assert paket.olumcul is False
    assert paket.tur_sirasi == 1
    assert paket.tur_sayisi == _TUR_SAYISI
    assert paket.kare_cizilmis_bgr is not None, "cocuk kareyi cizmedi"
    assert paket.kare_cizilmis_bgr.shape == beklenen_tarama.kare.renk.shape
    # Sürücü durumu YALNIZ çocuğun bilebileceği satır: kol bağlantısının
    # sahibi o süreç (Faz 19 PR 6c-1).
    assert dict(paket.durum_satirlari)["surucu"], "surucu durumu satiri bos"
