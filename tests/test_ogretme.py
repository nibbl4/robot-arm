"""Öğretme modunun testleri (PROJE.md §2 madde 8, Faz B).

Testler RENDER ETMEZ: vision/ogretme.py saf bir modüldür, tespit listesi
tüketir ve tarif üretir. Simülatör açılmadığı için takım saniyenin altında
koşar. Uçtan uca doğrulama app/ogretme.py --olc'nin işidir.

Korunan şey bir sayı değil bir AYRIM: sistem konumları ölçer, operatör
plaka ölçüsünü, delik çapını ve delik tipini beyan eder. Ayrım karışırsa
sistem ölçemediği bir şeye sayı vermeye başlar.
"""

from __future__ import annotations

import math

import pytest
import yaml

from common import parca_modeli
from driver.base import Poz
from vision import ogretme
from vision.detector import TIP_DELIK, TIP_PARCA, Tespit

# Eşleştiricinin kullandığı sayının aynısı (config/vision.yaml).
_AZAMI_ARTIK_M = 0.003


def _delik_tespiti(x: float, y: float, cap_m: float = 0.012) -> Tespit:
    return Tespit(
        tip=TIP_DELIK,
        poz_dunyada=Poz(konum_m=(x, y, 0.306), yonelim_quat=(0.0, 0.0, 0.0, 1.0)),
        guven=0.9,
        nitelikler={"durum": "bos", "cap_m": cap_m},
    )


def _plaka_tespiti(x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> Tespit:
    return Tespit(
        tip=TIP_PARCA,
        poz_dunyada=Poz.rpy_den([x, y, 0.306], [0.0, 0.0, yaw]),
        guven=1.0,
        nitelikler={"uzun_kenar_m": 0.24},
    )


def _beyan(tip_atamalari: dict | None = None) -> dict:
    return {
        "boyut_m": [0.24, 0.16, 0.006],
        "cap_m": 0.012,
        "derinlik_m": 0.004,
        "dolu_cikinti_m": 0.002,
        "varsayilan_tip": "vida",
        "yaw_araligi_rad": [-0.5, 0.5],
        "tip_atamalari": tip_atamalari or {},
        "tipler": {
            "vida": {"hedef": True},
            "pim": {"hedef": False},
            "gecis": {"hedef": False},
        },
    }


# --- plaka çerçevesine indirme -------------------------------------------


def test_delikler_plaka_cercevesine_iner() -> None:
    """Dünya koordinatı parçaya sabit koordinata çevrilir.

    Tarife girecek olan, parça masada nerede durursa dursun aynı kalan
    sayıdır. Plaka 0.5 m öteye kaydırılınca delik konumları DEĞİŞMEMELİ.
    """
    delik_dunyada = (0.55, 0.02)
    indirilen = ogretme.plaka_cercevesine_indir(
        [_plaka_tespiti(x=0.50, y=0.0), _delik_tespiti(*delik_dunyada)]
    )
    assert indirilen is not None
    _, noktalar = indirilen

    assert len(noktalar) == 1
    assert noktalar[0][0] == pytest.approx(0.05, abs=1e-9)
    assert noktalar[0][1] == pytest.approx(0.02, abs=1e-9)


def test_donmus_plakada_da_ayni_yerel_konum() -> None:
    """Plaka döndüğünde de aynı delik aynı yerel koordinatı vermeli."""
    yaw = 0.4
    yerel_x, yerel_y = 0.07, -0.04
    dunya_x = 0.50 + yerel_x * math.cos(yaw) - yerel_y * math.sin(yaw)
    dunya_y = 0.00 + yerel_x * math.sin(yaw) + yerel_y * math.cos(yaw)

    indirilen = ogretme.plaka_cercevesine_indir(
        [_plaka_tespiti(x=0.50, y=0.0, yaw=yaw), _delik_tespiti(dunya_x, dunya_y)]
    )
    assert indirilen is not None
    _, noktalar = indirilen
    assert noktalar[0][0] == pytest.approx(yerel_x, abs=1e-6)
    assert noktalar[0][1] == pytest.approx(yerel_y, abs=1e-6)


def test_plaka_yoksa_delik_konumu_anlamsiz() -> None:
    """Çapa noktası olmadan delik konumları hiçbir şey ifade etmez."""
    assert ogretme.plaka_cercevesine_indir([_delik_tespiti(0.55, 0.02)]) is None


# --- turların birleştirilmesi --------------------------------------------


def test_turlar_ortalanir_ve_sacilma_bildirilir() -> None:
    """Konum turların ortalamasıdır; saçılma ayrıca raporlanır.

    Saçılmanın bildirilmesi şart: ortalama almak gürültüyü GİZLER. Titreşim
    ya da kayan parça yalnız saçılmada görünür.
    """
    turlar = [
        [(0.070, -0.040, 0.012)],
        [(0.072, -0.040, 0.012)],
        [(0.068, -0.040, 0.012)],
    ]
    sonuc = ogretme.birlestir(turlar, _AZAMI_ARTIK_M, 0.8)

    assert sonuc.gecerli
    assert len(sonuc.delikler) == 1
    delik = sonuc.delikler[0]
    assert delik.merkez_xy_parcada_m[0] == pytest.approx(0.070, abs=1e-9)
    assert delik.gorulme == 3
    # İki tur ±2 mm sapmış, biri tam ortada: RMS = sqrt(2/3)*2 mm
    assert delik.sacilma_m == pytest.approx(0.002 * math.sqrt(2.0 / 3.0), abs=1e-9)
    assert delik.en_kotu_sapma_m == pytest.approx(0.002, abs=1e-9)


def test_hayalet_leke_elenir() -> None:
    """Turların çoğunda görülmeyen küme tarife GİRMEZ.

    Tek karede beliren bir yansıma ya da gölge de küme kurar. Bu eleme
    olmadan öğretilen tarife hayalet delik girer ve kol boşluğa iner —
    üretimde parçayı bozan, sapma ölçüsünde ise HİÇ görünmeyen bir hata.
    """
    gercek = (0.070, -0.040, 0.012)
    turlar = [[gercek] for _ in range(10)]
    turlar[0].append((0.0, 0.0, 0.012))  # yalnız bir turda görülen leke

    sonuc = ogretme.birlestir(turlar, _AZAMI_ARTIK_M, 0.8)

    assert sonuc.gecerli
    assert [delik.merkez_xy_parcada_m[0] for delik in sonuc.delikler] == [
        pytest.approx(0.070, abs=1e-9)
    ]
    assert sonuc.elenen_kume == 1


def test_komsu_delik_ayni_kumeye_dusmez() -> None:
    """Eşleme eşiği delik yarıçapından küçük: komşuya kaymaz."""
    turlar = [[(0.0, 0.0, 0.012), (0.070, 0.0, 0.012)] for _ in range(4)]
    sonuc = ogretme.birlestir(turlar, _AZAMI_ARTIK_M, 0.8)
    assert len(sonuc.delikler) == 2


def test_siralama_gurultuye_ragmen_belirlenimci() -> None:
    """Adlar deliklerin gerçek dizilişini yansıtmalı, gürültünün sırasını değil.

    REGRESYON: ham (y, x) sıralaması bunu sağlamıyordu. Aynı satırdaki
    deliklerin y'leri ölçüm gürültüsü yüzünden birbirine eşit çıkmıyor
    (-0.040024 / -0.039998 / -0.039968 m — gerçek koşudan alınmış değerler),
    dolayısıyla karşılaştırma ilk alanda bitiyor ve x hiç devreye girmiyordu.
    Sonuç: aynı plaka iki kez öğretildiğinde farklı adlar çıkabiliyordu ve ad
    eşleştirme kimliğidir.
    """
    turlar = [
        [
            (0.070047, -0.039998, 0.012),
            (-0.069983, -0.040024, 0.012),
            (-0.000037, -0.039968, 0.012),
            (0.069832, 0.039924, 0.012),
            (-0.069975, 0.040020, 0.012),
            (0.000050, 0.040057, 0.012),
        ]
        for _ in range(4)
    ]
    sonuc = ogretme.birlestir(turlar, _AZAMI_ARTIK_M, 0.8)

    assert sonuc.gecerli
    x_sirasi = [delik.merkez_xy_parcada_m[0] for delik in sonuc.delikler]
    y_sirasi = [delik.merkez_xy_parcada_m[1] for delik in sonuc.delikler]

    # Önce alt satır (y<0), sonra üst satır; her satırda x artan.
    assert all(y < 0 for y in y_sirasi[:3]) and all(y > 0 for y in y_sirasi[3:])
    assert x_sirasi[:3] == sorted(x_sirasi[:3])
    assert x_sirasi[3:] == sorted(x_sirasi[3:])


def test_tursuz_ogretme_reddedilir() -> None:
    sonuc = ogretme.birlestir([], _AZAMI_ARTIK_M, 0.8)
    assert not sonuc.gecerli
    assert sonuc.sebep == ogretme.SEBEP_TUR_YETERSIZ


# --- yaw kontrolü ---------------------------------------------------------


def test_yaw_aralik_disi_plaka_reddedilir() -> None:
    """Plaka beyan edilen besleme yönünde durmuyorsa öğretme reddedilir.

    Ters duran plakadan ölçülen liste kendi içinde TUTARLIDIR ve hiçbir yerde
    hataya yol açmaz — yalnızca parçanın gerçeğine göre 180° dönüktür ve her
    koşuda kimlikler ters atanır. Sessizce yanlış olan bu tür şeyler için
    kontrol öğretme anında yapılmalı.
    """
    assert ogretme.yaw_kabul(_plaka_tespiti(yaw=0.2).poz_dunyada, [-0.5, 0.5])
    assert not ogretme.yaw_kabul(_plaka_tespiti(yaw=1.4).poz_dunyada, [-0.5, 0.5])


def test_besleme_yonu_bilinmiyorsa_yaw_kontrolu_yok() -> None:
    """Aralık null ise kontrol yapılmaz; belirsizliği eşleştirici raporlar."""
    assert ogretme.yaw_kabul(_plaka_tespiti(yaw=2.5).poz_dunyada, None)


# --- tarife çevirme: ölçülen ile beyan edilen ----------------------------


def _ornek_sonuc() -> ogretme.OgretmeSonucu:
    turlar = [
        [
            (-0.070, -0.040, 0.012),
            (0.000, -0.040, 0.012),
            (0.070, -0.040, 0.012),
            (-0.070, 0.040, 0.012),
            (0.000, 0.040, 0.012),
            (0.070, 0.040, 0.012),
        ]
        for _ in range(4)
    ]
    return ogretme.birlestir(turlar, _AZAMI_ARTIK_M, 0.8)


def test_tarif_izgarasiz_ve_acik_listeli() -> None:
    """Konumlar ÖLÇÜLDÜ, ızgaradan türetilmedi — biçim bunu göstermeli."""
    tarif = ogretme.tarife_cevir("plaka_v2", _ornek_sonuc(), _beyan(), _beyan()["tipler"])
    delikler = tarif["parca"]["delikler"]

    assert delikler["izgara"] is None
    assert len(delikler["ek_delikler"]) == 6
    assert delikler["ozel_tipler"] == []


def test_beyan_edilen_tip_tarife_gecer() -> None:
    """Tip operatörden gelir; sistem onu ölçemez (pim ile vida optik olarak aynı)."""
    beyan = _beyan({"delik_0": "pim", "delik_4": "gecis"})
    tarif = ogretme.tarife_cevir("plaka_v2", _ornek_sonuc(), beyan, beyan["tipler"])

    tipler = {
        delik["ad"]: delik["tip"] for delik in tarif["parca"]["delikler"]["ek_delikler"]
    }
    assert tipler["delik_0"] == "pim"
    assert tipler["delik_4"] == "gecis"
    assert tipler["delik_1"] == "vida", "atanmayan delik varsayilan tipi almali"


def test_ad_tip_degisince_degismez() -> None:
    """Ad kimliktir, tipi taşımaz.

    Ad tipi taşısaydı operatör bir deliği pim diye işaretlediğinde adı da
    değişirdi ve kimlik kırılırdı — üstelik tipin beyan edildiği bayrak
    (--tip <ad>=<tip>) o adı kullanıyor.
    """
    sonuc = _ornek_sonuc()
    tipsiz = ogretme.tarife_cevir("p", sonuc, _beyan(), _beyan()["tipler"])
    beyan = _beyan({"delik_0": "pim"})
    tipli = ogretme.tarife_cevir("p", sonuc, beyan, beyan["tipler"])

    adlar = lambda tarif: [d["ad"] for d in tarif["parca"]["delikler"]["ek_delikler"]]
    assert adlar(tipsiz) == adlar(tipli)
    assert all(not ad.startswith("vida") for ad in adlar(tipli))


def test_tarifte_simulasyon_bolumu_yok() -> None:
    """Öğretme gerçek bir parçayı ölçer, sahne süslemesi üretmez.

    Renk, kütle ve hangi deliğin dolu olduğu simülasyona aittir (Faz B, B0)
    ve operatörün kumpasla ölçebileceği şeyler değildir.
    """
    tarif = ogretme.tarife_cevir("plaka_v2", _ornek_sonuc(), _beyan(), _beyan()["tipler"])
    assert "simulasyon" not in tarif


def test_simulasyon_bolumsuz_tarif_sahnenin_parcasi_olabiliyor() -> None:
    """Öğretilen tarif, ELLE DÜZENLENMEDEN sahnenin parçası olabilmeli.

    Yukarıdaki testin diğer yarısı ve Faz 17'nin "panelden tek tuşla aç"
    maddesinin ön koşulu. Bölüm tarifte yok — doğrusu da bu — ama sim/sahne.py
    onu 2026-09-08'e kadar ZORUNLU okuyordu: altı alanın (gövde rengi, kütle,
    delik renkleri, gezinme aralıkları) altısı da AyarHatasi veriyordu.
    Operatörün YAML açıp renk yazması gerekiyordu; §2 madde 8'in
    "programcılık bilmeyen operatör" şartıyla çelişen tek somut engel buydu.

    DİKKAT — bu kusur `--parca` ile GÖRÜNMEZ: o bayrak yalnız dedektörün
    oturttuğu MODELİ değiştirir, sahnenin parçasını değil. Sahne parçasını
    hucre.parca.tanim_dosyasi belirler ve kusur ancak orada ortaya çıkar.
    Test o yüzden sahneyi doğrudan kurar.
    """
    import copy

    from common import ayarlar, fabrika
    from sim.sahne import ParcaSahnesi

    tarif = ogretme.tarife_cevir("plaka_v2", _ornek_sonuc(), _beyan(), _beyan()["tipler"])
    assert "simulasyon" not in tarif, "on kosul: tarifte sahne suslemesi yok"

    hucre_cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    kol = fabrika.robot_surucusu_yap(ayarlar.yukle("robot.yaml"), hucre_cfg)
    kol.baglan()
    try:
        sahne = ParcaSahnesi(tarif, hucre_cfg, kol.istemci())
        poz = sahne.yerlestir()
    finally:
        kol.kes()

    # Parça masanın üstünde ve delikleri modelden geldiği gibi duruyor.
    assert poz.konum_m[2] == pytest.approx(
        float(ayarlar.al(hucre_cfg, "hucre.calisma_yuzeyi_yuksekligi_m"))
        + float(ayarlar.al(tarif, "parca.govde.boyut_m")[2]) / 2.0,
        abs=1e-9,
    )
    assert len(sahne.delikler()) == len(ayarlar.al(tarif, "parca.delikler.ek_delikler"))


def test_tarifin_kendi_simulasyon_bolumu_hucre_varsayilanini_yener() -> None:
    """Varsayılanlar yalnız BOŞLUĞU doldurur, mevcut değeri ezmez.

    Ters olsaydı plaka_kucuk gibi kendi renk ve gezinme zarfını ölçmüş
    tarifler sessizce hücrenin varsayılanına düşerdi ve §3'ün bütün ölçümleri
    tek bir noktada yapılmış olurdu — sapma sahte biçimde küçülürdü.
    """
    import copy

    from common import ayarlar, fabrika
    from sim.sahne import ParcaSahnesi

    hucre_cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False
    parca_cfg = ayarlar.yukle(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi"))

    varsayilan_x = ayarlar.al(
        hucre_cfg, "hucre.parca.simulasyon_varsayilanlari.yerlesim.rastgele.x_araligi_m"
    )
    tarif_x = ayarlar.al(parca_cfg, "simulasyon.yerlesim.rastgele.x_araligi_m")
    assert list(tarif_x) != list(varsayilan_x), "test anlamsiz: iki aralik ayni"

    kol = fabrika.robot_surucusu_yap(ayarlar.yukle("robot.yaml"), hucre_cfg)
    kol.baglan()
    try:
        sahne = ParcaSahnesi(parca_cfg, hucre_cfg, kol.istemci())
        pozlar = [sahne.yerlestir().konum_m[0] for _ in range(5)]
    finally:
        kol.kes()

    assert min(pozlar) >= float(tarif_x[0]) and max(pozlar) <= float(tarif_x[1])
    assert len(set(pozlar)) > 1, "tarifin zarfi yok sayildi; parca tek noktada"


def test_yazilan_tarif_geri_okunabilir(tmp_path) -> None:
    """GİDİŞ-DÖNÜŞ: üretilen tarif mevcut hattan değişiklik olmadan geçmeli.

    Öğretme modunun bütün değeri buna bağlı. Tarif okunamıyorsa öğretme bir
    dosya üretmiş ama sistem onu kullanamıyor demektir.
    """
    beyan = _beyan({"delik_0": "pim"})
    tarif = ogretme.tarife_cevir("plaka_v2", _ornek_sonuc(), beyan, beyan["tipler"])

    dosya = tmp_path / "plaka_v2.yaml"
    dosya.write_text(yaml.safe_dump(tarif, allow_unicode=True), encoding="utf-8")
    geri = yaml.safe_load(dosya.read_text(encoding="utf-8"))

    model = parca_modeli.yukle(geri)

    assert model.ad == "plaka_v2"
    assert len(model.delikler) == 6
    # Izgarasız tarifte satır/sütun yoktur; eşleştirici zaten onlara bakmaz.
    assert all(delik.satir is None and delik.sutun is None for delik in model.delikler)
    # Beyan edilen pim hedef değildir; kol oraya gitmez.
    assert model.delik("delik_0").tip == "pim"
    assert not model.delik("delik_0").hedef
    assert len(model.hedef_delikler()) == 5


def test_kumeleme_olcum_sirasindan_bagimsiz() -> None:
    """Aynı ölçümler farklı sırayla gelince aynı kümelenmeli.

    REGRESYON: kümeleme eşiği önce kümenin KAYAN ORTALAMASINA göre
    uygulanıyordu, yani kabul yarıçapı üyeler katıldıkça kayıyordu. Tek bir
    delik, ölçümlerin geliş sırasına göre birden çok kümeye bölünebiliyordu —
    tarifte hayalet delik ya da eksik delik demek.

    Ölçümler gerçek çalışma bölgesinden: app/ogretme.py --olc koşusunda
    saçılma 0.084 mm ölçüldü, eşik ise 3 mm.
    """
    olcumler = [
        (0.070000, -0.040000, 0.012),
        (0.070084, -0.039950, 0.012),
        (0.069930, -0.040061, 0.012),
        (0.070045, -0.039972, 0.012),
    ]

    for sira in ([0, 1, 2, 3], [3, 1, 0, 2], [2, 3, 1, 0], [1, 0, 3, 2]):
        turlar = [[olcumler[indeks]] for indeks in sira]
        sonuc = ogretme.birlestir(turlar, _AZAMI_ARTIK_M, 0.8)

        assert sonuc.gecerli, f"sira {sira} ogretmeyi bozdu"
        assert len(sonuc.delikler) == 1, (
            f"sira {sira}: tek delik {len(sonuc.delikler)} kumeye bolundu"
        )
        assert sonuc.delikler[0].gorulme == 4


def test_sacilma_esige_yaklasinca_kumeleme_bolunebilir() -> None:
    """Kümelemenin SINIRI: saçılma eşiğin yarısını aşarsa sıra önemli olur.

    Bu bir kusur değil, tek geçişli kümelemenin matematiksel sınırı: iki
    ölçüm birbirinden eşikten uzaksa hiçbir sıralama onları aynı deliğe
    koyamaz. 0.072 ile 0.068 arası 4 mm, eşik 3 mm — çapa hangisi olursa
    olsun diğeri dışarıda kalır.

    Test bunu YAKALAMAK için değil, sınırın nerede olduğunu YAZILI tutmak
    için var: config/vision.yaml'daki azami_sacilma_mm eşiği bu yüzden
    eslestirici.azami_artik_m'nin yarısından küçük tutulmalıdır. Gerçek
    saçılma 0.084 mm ölçüldü, yani bu bölgeye hiç girilmiyor.
    """
    olcumler = [(0.072, -0.040, 0.012), (0.070, -0.040, 0.012), (0.068, -0.040, 0.012)]
    kume_sayilari = set()

    for sira in ([0, 1, 2], [1, 0, 2], [2, 1, 0]):
        sonuc = ogretme.birlestir(
            [[olcumler[indeks]] for indeks in sira], _AZAMI_ARTIK_M, 0.0
        )
        kume_sayilari.add(len(sonuc.delikler))

    assert len(kume_sayilari) > 1, (
        "sacilma esigi asarken kumeleme siraya bagimli olmali; "
        "bagimsiz cikiyorsa bu testin dayandigi sinir degismis demektir"
    )


# --- araç: uçtan uca öğretme (render eder, bir kez koşar) ----------------
#
# tests/test_kalibrasyon.py'nin kalıbı: pahalı koşu module-scope bir
# fixture'da bir kez yapılır, testler sonucu paylaşır. Kare sayısı ayardan
# DÜŞÜRÜLÜR — asıl koşu app/ogretme.py'nin işi, buradaki amaç aracın
# bozulmadığını görmek.


@pytest.fixture(scope="module")
def ogretme_kosusu():
    import copy

    from app import ogretme as ogretme_araci
    from common import ayarlar, fabrika

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    vision_cfg = copy.deepcopy(ayarlar.yukle("vision.yaml"))
    # Testte poz başına 2 kare: 3 tarama pozu × 2 = 6 tur. Render pahalıdır
    # (~0.65 s/kare) ve buradaki soru "araç çalışıyor mu", "ne kadar iyi" değil.
    vision_cfg["ogretme"]["poz_basina_kare"] = 2

    # Operatörün kumpasla beyan ettiği sayılar. HÜCREDEKİ parçadan okunur,
    # elle yazılmaz: sahneye hangi plaka konduysa operatör onu ölçer. Elle
    # yazıldığında ikisi sessizce ayrışıyordu — Faz 8'de hücre plaka_kucuk'e
    # geçti, buradaki beyan 0.24x0.16'da kaldı ve öğretme plakayı hiç
    # bulamadı ("plaka_bulunamadi", 0 tur).
    sahnedeki_parca = ayarlar.yukle(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi"))
    beyan = {
        "boyut_m": list(ayarlar.al(sahnedeki_parca, "parca.govde.boyut_m")),
        "cap_m": float(ayarlar.al(sahnedeki_parca, "parca.delikler.cap_m")),
        "derinlik_m": float(ayarlar.al(sahnedeki_parca, "parca.delikler.derinlik_m")),
        "dolu_cikinti_m": float(
            ayarlar.al(sahnedeki_parca, "parca.delikler.dolu_cikinti_m")
        ),
        "varsayilan_tip": "vida",
        "yaw_araligi_rad": list(
            ayarlar.al(sahnedeki_parca, "parca.yonelim_onceli.yaw_araligi_rad")
        ),
        "tip_atamalari": {"delik_0": "pim"},
        "tipler": {
            "vida": {"hedef": True},
            "pim": {"hedef": False},
            "gecis": {"hedef": False},
        },
    }

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    dedektor = fabrika.dedektor_yap(
        vision_cfg, ogretme_araci._gecici_tarif(beyan), hucre_cfg
    )
    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    parca_sahnesi.yerlestir()

    try:
        turlar, plaka_pozlari = ogretme_araci._turlari_topla(
            kol, kamera, dedektor, robot_cfg, hucre_cfg, vision_cfg
        )
    finally:
        kamera.kes()
        kol.kes()

    sonuc = ogretme.birlestir(
        turlar,
        azami_artik_m=_AZAMI_ARTIK_M,
        asgari_gorulme_orani=float(vision_cfg["ogretme"]["asgari_gorulme_orani"]),
    )
    yield {
        "sonuc": sonuc,
        "beyan": beyan,
        "plaka_pozlari": plaka_pozlari,
        "gercek_delikler": parca_sahnesi.delikler(),
    }


def test_arac_sahnedeki_butun_delikleri_buluyor(ogretme_kosusu) -> None:
    sonuc = ogretme_kosusu["sonuc"]
    assert sonuc.gecerli, sonuc.sebep
    assert len(sonuc.delikler) == len(ogretme_kosusu["gercek_delikler"])
    assert sonuc.elenen_kume == 0, "hayalet leke kume kurdu"


def test_ogretilen_konumlar_gercege_yakin(ogretme_kosusu) -> None:
    """Öğretmenin DOĞRULUĞU — simülasyonda gerçek biliniyor, ona karşı ölçülür.

    Eşik ölçülenin birkaç katıdır; görevi "öğretme iyi mi" demek değil,
    BOZULMAYI yakalamaktır. Ölçüm günlüğü (12 tur, app/ogretme.py --olc):
    ortalama 0.070 mm, en kötü 0.185 mm. Bütçe 3.0 mm (PROJE.md §3).
    """
    sonuc = ogretme_kosusu["sonuc"]
    gercekler = [
        delik.merkez_pozu_parcada.konum_m[:2]
        for delik in ogretme_kosusu["gercek_delikler"]
    ]

    sapmalar_mm = []
    for olculen in sonuc.delikler:
        en_yakin = min(
            math.dist(olculen.merkez_xy_parcada_m, gercek) for gercek in gercekler
        )
        sapmalar_mm.append(en_yakin * 1000.0)

    # Sınırlar ayardan; ölçülen 0.070 ort / 0.185 en kötü (config/regresyon.yaml).
    from common import ayarlar as _ayarlar

    _reg = _ayarlar.yukle("regresyon.yaml")
    en_kotu_sinir = float(_ayarlar.al(_reg, "ogretme.azami_en_kotu_sapma_mm"))
    ortalama_sinir = float(_ayarlar.al(_reg, "ogretme.azami_ortalama_sapma_mm"))

    assert max(sapmalar_mm) < en_kotu_sinir, (
        f"en kotu sapma {max(sapmalar_mm):.4f} mm, sinir {en_kotu_sinir} mm"
    )
    assert sum(sapmalar_mm) / len(sapmalar_mm) < ortalama_sinir


def test_arac_sacilmayi_esigin_altinda_tutuyor(ogretme_kosusu) -> None:
    """Ölçülen 0.084 mm; eşik config/vision.yaml'da 0.5 mm."""
    from common import ayarlar

    sinir_mm = float(ayarlar.al(ayarlar.yukle("vision.yaml"), "ogretme.esikler.azami_sacilma_mm"))
    assert ogretme_kosusu["sonuc"].azami_sacilma_m * 1000.0 < sinir_mm


def test_arac_ciktisi_hattan_gecer(ogretme_kosusu, tmp_path) -> None:
    """Öğretilen tarif mevcut hattan değişiklik olmadan geçmeli.

    Öğretme modunun bütün değeri buna bağlı: dosya üretilmiş ama sistem onu
    kullanamıyorsa iş bitmemiştir.
    """
    from app import ogretme as ogretme_araci

    beyan = ogretme_kosusu["beyan"]
    tarif = ogretme.tarife_cevir(
        "plaka_arac", ogretme_kosusu["sonuc"], beyan, beyan["tipler"]
    )
    dosya = tmp_path / "plaka_arac.yaml"
    ogretme_araci._tarifi_yaz(dosya, tarif, ogretme_kosusu["sonuc"], beyan)

    geri = yaml.safe_load(dosya.read_text(encoding="utf-8"))
    model = parca_modeli.yukle(geri)

    assert len(model.delikler) == len(ogretme_kosusu["sonuc"].delikler)
    assert not model.delik("delik_0").hedef, "beyan edilen pim hedef olmamali"
    # Başlıkta hangi sayının ölçüldüğü, hangisinin beyan olduğu yazmalı.
    metin = dosya.read_text(encoding="utf-8")
    assert "ÖLÇÜLDÜ" in metin and "BEYAN" in metin


def test_arac_plakayi_yaw_araliginda_buluyor(ogretme_kosusu) -> None:
    """Sahne parçayı beyan edilen besleme yönünde koyar; öğretme onu görmeli."""
    aralik = ogretme_kosusu["beyan"]["yaw_araligi_rad"]
    assert ogretme_kosusu["plaka_pozlari"]
    assert all(ogretme.yaw_kabul(poz, aralik) for poz in ogretme_kosusu["plaka_pozlari"])


# --- simetri uyarısı (Faz 17, kimlik/simetri) ----------------------------
#
# Simetrik bir örüntüde görüntüde parçanın hangi ucunun ileri baktığını
# söyleyen HİÇBİR ŞEY yoktur. Eşleştirici bunu uydurmaz, belirsiz diye
# raporlar — ama operatör o raporu ancak kol çalışırken görür. Öğretme
# anında sormak bedavadır; sonradan düzeltmek yeniden öğretmektir.


def _delik(ad: str, x: float, y: float) -> ogretme.OlculenDelik:
    return ogretme.OlculenDelik(
        ad=ad, merkez_xy_parcada_m=(x, y), gorulme=12,
        sacilma_m=2e-5, en_kotu_sapma_m=4e-5, olculen_cap_m=0.0133,
    )


def test_izgara_oruntusu_simetrik_bulunuyor() -> None:
    """2x3 ızgara 180° dönme altında kendisiyle örtüşür — hücredeki plaka."""
    delikler = tuple(
        _delik(f"delik_{sira}", x, y)
        for sira, (x, y) in enumerate(
            (dx, dy) for dy in (-0.020, 0.020) for dx in (-0.035, 0.0, 0.035)
        )
    )
    assert ogretme.simetrik_mi(delikler, _AZAMI_ARTIK_M)


def test_simetriyi_bozan_tek_delik_yetiyor() -> None:
    """Bir delik kaydırılınca örüntü artık kendisiyle örtüşmez.

    Gerçek parçalarda simetriyi kıran şey genelde budur: tek bir işaret
    deliği. Test onun YETTİĞİNİ sabitliyor — yetmeseydi kırıcı delik
    koymanın anlamı kalmazdı.
    """
    delikler = (
        _delik("delik_0", -0.035, -0.020),
        _delik("delik_1", 0.0, -0.020),
        _delik("delik_2", 0.035, -0.020),
        _delik("delik_3", -0.035, 0.020),
        _delik("delik_4", 0.0, 0.020),
        _delik("delik_5", 0.020, 0.020),      # kaydırıldı
    )
    assert not ogretme.simetrik_mi(delikler, _AZAMI_ARTIK_M)


def test_tolerans_eslestiricininkiyle_ayni_mertebede() -> None:
    """Eşik `azami_artik_m` olmalı: eşleştiricinin 'aynı delik' mesafesi.

    Simetri testi daha SIKI olsaydı, eşleştiricinin belirsiz bulacağı bir
    parçayı biz simetrik saymaz ve uyarı hiç çıkmazdı — yani uyarı, asıl
    tehlikeyi kaçırırdı.
    """
    # ÜÇ delikle sınanır, iki delikle DEĞİL: iki noktalı bir küme kendi
    # ağırlık merkezine göre her zaman simetriktir, orada tolerans hiçbir
    # şeyi ayırt edemez (aşağıdaki teste bakınız).
    def _sira(kayma_m: float):
        return (
            _delik("delik_0", -0.035, 0.0),
            _delik("delik_1", 0.0, 0.0),
            _delik("delik_2", 0.035 - kayma_m, 0.0),
        )

    assert ogretme.simetrik_mi(_sira(_AZAMI_ARTIK_M), _AZAMI_ARTIK_M)
    assert not ogretme.simetrik_mi(_sira(_AZAMI_ARTIK_M * 3.0), _AZAMI_ARTIK_M)


def test_iki_delik_her_zaman_simetrik() -> None:
    """İki noktalı örüntü kendi merkezine göre HER ZAMAN 180° simetriktir.

    Matematiksel bir gerçek, kusur değil — ve sonucu şu: `asgari_tespit_sayisi`
    2 olduğu için iki delikli bir parça öncelsiz öğretilirse uyarı DAİMA
    çıkar. Doğrusu da budur; iki delikten yönelim çözülemez.
    """
    for ikinci_x in (0.01, 0.035, 0.2):
        delikler = (_delik("delik_0", -0.035, 0.0), _delik("delik_1", ikinci_x, 0.0))
        assert ogretme.simetrik_mi(delikler, _AZAMI_ARTIK_M)


def test_tek_delik_simetrik_sayilmaz() -> None:
    """Tek delikte yönelim zaten çözülemez; öğretme `asgari_delik`te reddedilir."""
    assert not ogretme.simetrik_mi((_delik("delik_0", 0.0, 0.0),), _AZAMI_ARTIK_M)
    assert not ogretme.simetrik_mi((), _AZAMI_ARTIK_M)
