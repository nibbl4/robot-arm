"""Qt kısayollarının testleri (Faz 19 Q3) — PySide6 KURULU OLMADAN KOŞAR.

Sınanan şey tuşun basılması değil ÇEVİRİ ve KARAR: ayardaki ad Qt dizisine
doğru çevriliyor mu, aynı tuş iki eyleme bağlanmış mı, paylaşılan boşluk o
durumda hangi eylemi gösteriyor.

cv2 tarafının karşılığı `tests/test_panel.py` ve iki dosyanın ortak noktası
bir beyaz liste: tek meşru çakışma `("duraklat", "devam")`. İki yerde ayrı
ayrı yazıldığı için ayrışabilir — bu yüzden aşağıda kaynak dosyalar
karşılaştırılıyor.
"""

from __future__ import annotations

import copy

import pytest

from arayuz import kisayollar
from common import ayarlar


@pytest.fixture(scope="module")
def tuslar_cfg() -> dict:
    return ayarlar.al(ayarlar.yukle("cell.yaml"), "operator.tuslar")


# --- çeviri ---------------------------------------------------------------


def test_ozel_adlar_qt_dizisine_cevriliyor() -> None:
    """`app/panel.py:_OZEL_TUSLAR`'ın ikizi: orada OpenCV kodu, burada Qt
    metni. Tek ayar, iki sunum — operatörün ezberi bozulmuyor."""
    assert kisayollar.qt_dizisi("bosluk") == "Space"
    assert kisayollar.qt_dizisi("esc") == "Esc"


def test_tek_harfli_adlar_oldugu_gibi_geciyor() -> None:
    """Qt onları zaten anlıyor; tabloya koymak ikinci bir doğru olurdu."""
    assert kisayollar.qt_dizisi("s") == "s"
    assert kisayollar.qt_dizisi("q") == "q"


def test_ayardaki_butun_eylemler_cevriliyor(tuslar_cfg) -> None:
    tablo = kisayollar.kisayollar(tuslar_cfg)
    assert set(tablo) == set(kisayollar.ETIKETLER)
    assert all(tablo[ad] for ad in tablo), f"tusu olmayan eylem: {tablo}"


def test_ayardaki_SIRA_korunuyor(tuslar_cfg) -> None:
    """İlk tuş, arayüzün etiketinde göstereceği olandır. Küme kullanılsaydı
    ekranda görünen tuş her koşuda değişebilirdi."""
    cfg = copy.deepcopy(dict(tuslar_cfg))
    cfg["devam"] = ["c", "bosluk"]
    assert kisayollar.kisayollar(cfg)["devam"] == ("c", "Space")

    cfg["devam"] = ["bosluk", "c"]
    assert kisayollar.kisayollar(cfg)["devam"] == ("Space", "c")


# --- çakışma reddi --------------------------------------------------------


def test_depodaki_ayarda_KAZARA_cakisma_yok(tuslar_cfg) -> None:
    """Çakışsaydı davranış kontrol SIRASINA bağlı kalırdı ve ayara bakan
    biri bunu göremezdi (`tests/test_panel.py`'nin aynı gerekçesi)."""
    assert kisayollar.cakisanlar(tuslar_cfg) == []


def test_mesru_cift_cakisma_SAYILMIYOR(tuslar_cfg) -> None:
    """Boşluk hem duraklat hem devam listesinde ve bu KASITLI — bir aç/kapa
    niyeti, gerekçesi config/cell.yaml'da yazılı."""
    tablo = kisayollar.kisayollar(tuslar_cfg)
    assert set(tablo["duraklat"]) & set(tablo["devam"]), (
        "ayar artik boslugu paylasmiyor -- bu testin dayanagi degismis"
    )
    assert kisayollar.cakisanlar(tuslar_cfg) == []


def test_yeni_cakisma_YAKALANIYOR(tuslar_cfg) -> None:
    cfg = copy.deepcopy(dict(tuslar_cfg))
    cfg["ogret"] = ["d"]  # 'durdur' ile aynı tuş
    bulunan = kisayollar.cakisanlar(cfg)
    assert ("durdur", "ogret", "d") in bulunan


def test_cik_ve_durdur_cakismasi_da_yakalaniyor(tuslar_cfg) -> None:
    """İkisi cv2 tarafında aynı karara (DURDUR) çıkıyor ama AYNI DEĞİL:
    çıkış seansı kapatıyor, durdurma kolu durduruyor. Tuşları paylaşmaları
    operatörün "dur" demek isterken programı kapatması olurdu."""
    cfg = copy.deepcopy(dict(tuslar_cfg))
    cfg["cik"] = ["d", "esc"]
    assert ("cik", "durdur", "d") in kisayollar.cakisanlar(cfg)


def test_mesru_cakisma_listesi_cv2_tarafiyla_AYNI() -> None:
    """İki beyaz liste ayrı dosyada yazılı; ayrışırlarsa bir tuş bir
    arayüzde meşru, diğerinde çakışma sayılır.

    Kaynak metinden bakılıyor, import ile değil: `tests/test_panel.py`'nin
    listesi bir testin GÖVDESİNDE duruyor ve dışarıdan okunamıyor.
    """
    import pathlib

    kaynak = (
        pathlib.Path(__file__).resolve().parent / "test_panel.py"
    ).read_text(encoding="utf-8")

    assert 'beklenen_cakisma = {frozenset({"devam", "duraklat"})}' in kaynak, (
        "cv2 tarafinin beyaz listesi degismis -- iki taraf ayristi"
    )
    assert kisayollar.MESRU_CAKISMALAR == frozenset(
        {frozenset({"duraklat", "devam"})}
    )


# --- BOŞLUK: tahmin değil DURUM ------------------------------------------


def test_kol_yururken_bosluk_DURAKLAT(tuslar_cfg) -> None:
    assert (
        kisayollar.bosluk_eylemi(tuslar_cfg, kol_durmus=False)
        == kisayollar.EYLEM_DURAKLAT
    )


def test_kol_durmusken_bosluk_DEVAM(tuslar_cfg) -> None:
    """`app/panel.py:167-200`'ün ayrımının aynısı. Bağlam olmasaydı kontrol
    sırası birini daima yutardı — nitekim yutuyordu: `devam` listesindeki
    boşluk hiç görülmüyordu (Faz 18'de ölçülüp düzeltildi)."""
    assert (
        kisayollar.bosluk_eylemi(tuslar_cfg, kol_durmus=True)
        == kisayollar.EYLEM_DEVAM
    )


def test_birincil_etiket_duruma_gore_degisiyor(tuslar_cfg) -> None:
    """Operatör tuşun o an NE YAPACAĞINI okuyabiliyor; cv2 panelinde bu
    bilgi hiç görünmüyordu."""
    yururken = kisayollar.birincil_etiket(tuslar_cfg, kol_durmus=False)
    durmusken = kisayollar.birincil_etiket(tuslar_cfg, kol_durmus=True)

    assert yururken == "DURAKLAT"
    assert durmusken == "DEVAM"
    assert yururken != durmusken


def test_birincil_etikette_DURDUR_hic_gecmiyor(tuslar_cfg) -> None:
    """DURDUR daima ayrı ve farklı renkli bir hedef. Tek düğmeye indirmek,
    config/cell.yaml'ın "biraz bakayım" ile "bu işi iptal et" ayrımını
    savunan gerekçesini çiğnemek olurdu."""
    for kol_durmus in (True, False):
        assert "DURDUR" not in kisayollar.birincil_etiket(tuslar_cfg, kol_durmus)


# --- ekranda görünen tuş cetveli -----------------------------------------


def test_eylem_tablosu_butun_eylemleri_gosteriyor(tuslar_cfg) -> None:
    """cv2 paneli hangi tuşun ne yaptığını HİÇBİR yerde göstermiyordu;
    operatörün onu bilmesinin tek yolu YAML okumaktı."""
    satirlar = kisayollar.eylem_tablosu(tuslar_cfg)
    etiketler = [etiket for etiket, _ in satirlar]

    assert len(satirlar) == len(kisayollar.ETIKETLER)
    assert "Durdur" in etiketler
    assert "Yeni parca tanit" in etiketler


def test_eylem_tablosu_PANEL_satir_biciminde(tuslar_cfg) -> None:
    """`app/ekran.py`'nin satır biçimiyle aynı: aynı yere, operatörün
    okuduğu panele gidiyor."""
    for satir in kisayollar.eylem_tablosu(tuslar_cfg):
        assert isinstance(satir, tuple) and len(satir) == 2
        assert all(isinstance(parca, str) for parca in satir)


def test_birden_fazla_tus_HEPSI_gosteriliyor(tuslar_cfg) -> None:
    """Boşluk `devam`a da bağlıyken ekranda yalnız "c" yazması, çalışan bir
    tuşu saklamak olurdu."""
    satirlar = dict(kisayollar.eylem_tablosu(tuslar_cfg))
    assert satirlar["Devam"] == "c / Space"


# --- katman sınırı --------------------------------------------------------


def test_saf_moduller_QT_ice_aktarmiyor() -> None:
    """İkisi de PySide6 yüklü olmadan import edilebilmeli — yoksa testleri
    hızlı kümeden düşer ve `arayuz/__init__.py`'nin kuralı kaybolur."""
    import pathlib
    import sys

    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
    from test_mimari import ice_aktarilanlar

    kok = pathlib.Path(__file__).resolve().parent.parent / "arayuz"
    for dosya in ("bicim.py", "kisayollar.py"):
        kokler = {ad.split(".")[0] for ad in ice_aktarilanlar(kok / dosya)}
        assert "PySide6" not in kokler, f"arayuz/{dosya} Qt import ediyor"
        assert "cv2" not in kokler, f"arayuz/{dosya} cv2 import ediyor"
