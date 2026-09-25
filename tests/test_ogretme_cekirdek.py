"""Öğretme çekirdeğinin testleri — yetenek/ogretme.py.

Buradaki testler RENDER ETMEZ ve SİMÜLATÖR KURMAZ: sınanan şey ölçüm değil,
KARAR yollarıdır — hangi sonuç kabul edilir, hangisi reddedilir, ret kim
tarafından loglanır, ölçüm dosya yazar mı. `tests/test_panel.py`'nin kalıbı
budur ve aynı sebeple: çekirdek sunumdan bağımsız olduğu için sahte bir
bağlam yazmak kolaydır, ve bunun kolay olması bağımsızlığın kanıtıdır.

Ölçümün kendisinin doğruluğu (delik konumları gerçeğe ne kadar yakın)
tests/test_ogretme.py'nin işidir ve orada gerçek sahneyle koşulur.
"""

from __future__ import annotations

import copy

import pytest

from common import ayarlar
from driver.base import SurucuHatasi
from driver.camera import Kare
from vision import ogretme as ogretme_mantigi
from yetenek import ogretme as cekirdek
from yetenek import tarama as tarama_yetenegi
from yetenek.kapi import BayrakKapisi, OtomatikKapi
from yetenek.sonuclar import SEBEP_OPERATOR_DURDURDU, SEBEP_SURUCU_HATASI, SEBEP_TAMAM


def _hep_tamam(hucre, tarama_pozu) -> str:
    """Kol her poza gidebiliyor. `tarama_pozuna_git` SEBEP döner, bool değil."""
    return SEBEP_TAMAM


def _hep_basarisiz(hucre, tarama_pozu) -> str:
    """Kol hiçbir poza gidemiyor — ARIZA (operatör durdurması değil)."""
    return SEBEP_SURUCU_HATASI


@pytest.fixture
def vision_cfg() -> dict:
    return copy.deepcopy(ayarlar.yukle("vision.yaml"))


@pytest.fixture
def beyan() -> cekirdek.Beyan:
    return cekirdek.Beyan(
        ad="plaka_test",
        boyut_m=(0.12, 0.08, 0.006),
        cap_m=0.012,
        derinlik_m=0.004,
        dolu_cikinti_m=0.002,
        varsayilan_tip="vida",
        yaw_araligi_rad=(-0.5, 0.5),
        tip_atamalari={"delik_0": "pim"},
        tipler={
            "vida": {"hedef": True},
            "pim": {"hedef": False},
            "gecis": {"hedef": False},
        },
    )


def _delik(ad: str, cap_m: float = 0.012, sacilma_m: float = 0.0) -> ogretme_mantigi.OlculenDelik:
    return ogretme_mantigi.OlculenDelik(
        ad=ad,
        merkez_xy_parcada_m=(0.02, 0.02),
        gorulme=12,
        sacilma_m=sacilma_m,
        en_kotu_sapma_m=sacilma_m,
        olculen_cap_m=cap_m,
    )


def _ham(delikler, azami_sacilma_m: float = 0.0) -> ogretme_mantigi.OgretmeSonucu:
    return ogretme_mantigi.OgretmeSonucu(
        gecerli=True,
        sebep=ogretme_mantigi.SEBEP_TAMAM,
        delikler=tuple(delikler),
        tur_sayisi=12,
        elenen_kume=0,
        azami_sacilma_m=azami_sacilma_m,
    )


class SahteHucre:
    """`olc`'un ihtiyaç duyduğu tek şey ayar sözlükleridir.

    Kol/kamera/dedektör yalnız `turlari_topla` içinde kullanılır ve o
    fonksiyon testlerde yerine konuyor — böylece karar yolları render
    olmadan sınanabiliyor.
    """

    def __init__(self, vision_cfg: dict, kapi=None) -> None:
        self.vision_cfg = vision_cfg
        self.hucre_cfg = {"tarama": {"pozlar": []}}
        self.kol = None
        self.kamera = None
        self.dedektor = None
        # Gerçek `Hucre` kapı verilmezse `OtomatikKapi` takıyor
        # (yetenek/hucre.py); sahtesi de takmalı, yoksa test gerçek
        # hücrenin varsayılanını sınamamış olur.
        self.kapi = kapi if kapi is not None else OtomatikKapi()


# --- beyan ---------------------------------------------------------------


def test_sozlukten_kurulan_beyan_komut_satiriyla_ayni(beyan) -> None:
    """Komut satırının sözlüğü ile tipli Beyan aynı şeyi anlatmalı.

    İki biçimin ayrışması sessiz bir arıza olurdu: arayüz bir şey, komut
    satırı başka bir şey öğretirdi.
    """
    sozluk = {
        "boyut_m": [0.12, 0.08, 0.006],
        "cap_m": 0.012,
        "derinlik_m": 0.004,
        "dolu_cikinti_m": 0.002,
        "varsayilan_tip": "vida",
        "yaw_araligi_rad": [-0.5, 0.5],
        "tip_atamalari": {"delik_0": "pim"},
        "tipler": beyan.tipler,
    }
    assert cekirdek.Beyan.sozlukten(sozluk, ad="plaka_test") == beyan


def test_besleme_yonu_bilinmiyorsa_yaw_none_kalir() -> None:
    """`--yaw-araligi-yok` None üretir; boş listeye dönüşmemeli.

    None ile [] farklıdır: None "bilinmiyor", [] "hiçbir yönelim kabul
    edilmiyor" demektir ve ikincisi her plakayı reddederdi.
    """
    sozluk = {
        "boyut_m": [0.1, 0.1, 0.006],
        "cap_m": 0.01,
        "derinlik_m": 0.004,
        "dolu_cikinti_m": 0.002,
        "varsayilan_tip": "vida",
        "yaw_araligi_rad": None,
    }
    assert cekirdek.Beyan.sozlukten(sozluk).yaw_araligi_rad is None


def test_gecici_tarifte_delik_listesi_bos(beyan) -> None:
    """Öğretme sıfır delikle başlar — bulacağı şey odur."""
    tarif = cekirdek.gecici_tarif(beyan)
    assert tarif["parca"]["delikler"]["ek_delikler"] == []
    assert tarif["parca"]["delikler"]["izgara"] is None
    # Dedektörün okuduğu dört alan beyandan gelmeli.
    assert tarif["parca"]["govde"]["boyut_m"] == [0.12, 0.08, 0.006]
    assert tarif["parca"]["delikler"]["cap_m"] == 0.012


# --- kabul kararı --------------------------------------------------------


def test_plaka_bulunamazsa_olcum_reddedilir(monkeypatch, vision_cfg, beyan) -> None:
    monkeypatch.setattr(
        cekirdek,
        "turlari_topla",
        lambda hucre, ilerleme=None, gozlemci=None: ([], [], cekirdek.SEBEP_TAMAM),
    )
    sonuc = cekirdek.olc(SahteHucre(vision_cfg), beyan)

    assert not sonuc.kabul
    assert sonuc.sebep == ogretme_mantigi.SEBEP_PLAKA_YOK
    # Eşiğe hiç gelmedi: reddi çağıran loglamalı, çekirdek değil.
    assert not sonuc.esikte_reddedildi


def test_sacilma_esigi_asilinca_tarif_yazilamaz(monkeypatch, vision_cfg, beyan) -> None:
    """Kötü bir öğretmeyi dosyaya yazmak hatayı sonraki koşulara bulaştırır."""
    sinir_mm = float(ayarlar.al(vision_cfg, "ogretme.esikler.azami_sacilma_mm"))
    asiri_m = (sinir_mm + 1.0) / 1000.0

    monkeypatch.setattr(
        cekirdek,
        "turlari_topla",
        lambda hucre, ilerleme=None, gozlemci=None: (
            [()], [None], cekirdek.SEBEP_TAMAM
        ),
    )
    monkeypatch.setattr(ogretme_mantigi, "yaw_kabul", lambda poz, aralik: True)
    monkeypatch.setattr(
        ogretme_mantigi,
        "birlestir",
        lambda *a, **k: _ham([_delik("delik_0"), _delik("delik_1")], asiri_m),
    )

    sonuc = cekirdek.olc(SahteHucre(vision_cfg), beyan)
    assert not sonuc.kabul
    assert sonuc.sebep == ogretme_mantigi.SEBEP_SACILMA_BUYUK
    # Eşik reddini çekirdek logladı; çağıran ikinci kez loglamamalı.
    assert sonuc.esikte_reddedildi


def test_asgari_delik_altinda_reddedilir(monkeypatch, vision_cfg, beyan) -> None:
    monkeypatch.setattr(
        cekirdek,
        "turlari_topla",
        lambda hucre, ilerleme=None, gozlemci=None: (
            [()], [None], cekirdek.SEBEP_TAMAM
        ),
    )
    monkeypatch.setattr(ogretme_mantigi, "yaw_kabul", lambda poz, aralik: True)
    monkeypatch.setattr(
        ogretme_mantigi, "birlestir", lambda *a, **k: _ham([_delik("delik_0")])
    )

    sonuc = cekirdek.olc(SahteHucre(vision_cfg), beyan)
    assert not sonuc.kabul
    assert sonuc.sebep == ogretme_mantigi.SEBEP_DELIK_YOK


def test_yaw_araligi_disinda_plaka_reddedilir(monkeypatch, vision_cfg, beyan) -> None:
    monkeypatch.setattr(
        cekirdek,
        "turlari_topla",
        lambda hucre, ilerleme=None, gozlemci=None: (
            [()], [None], cekirdek.SEBEP_TAMAM
        ),
    )
    monkeypatch.setattr(ogretme_mantigi, "yaw_kabul", lambda poz, aralik: False)

    sonuc = cekirdek.olc(SahteHucre(vision_cfg), beyan)
    assert not sonuc.kabul
    assert sonuc.sebep == ogretme_mantigi.SEBEP_YAW_ARALIK_DISI


def test_cap_uyarisi_kabulu_dusurmez(monkeypatch, vision_cfg, beyan) -> None:
    """Çap ölçümü alan tabanlıdır ve gölge onu şişirir — uyarır, reddetmez.

    Tarife yine operatörün kumpas değeri girer; ölçülen çap yalnız çapraz
    kontroldür (config/vision.yaml'da ölçülmüş sistematik %11 şişme).
    """
    sinir_mm = float(ayarlar.al(vision_cfg, "ogretme.esikler.azami_cap_farki_mm"))
    sapkin_cap_m = beyan.cap_m + (sinir_mm + 1.0) / 1000.0

    monkeypatch.setattr(
        cekirdek,
        "turlari_topla",
        lambda hucre, ilerleme=None, gozlemci=None: (
            [()], [None], cekirdek.SEBEP_TAMAM
        ),
    )
    monkeypatch.setattr(ogretme_mantigi, "yaw_kabul", lambda poz, aralik: True)
    monkeypatch.setattr(
        ogretme_mantigi,
        "birlestir",
        lambda *a, **k: _ham([_delik("delik_0", sapkin_cap_m), _delik("delik_1")]),
    )

    sonuc = cekirdek.olc(SahteHucre(vision_cfg), beyan)
    assert sonuc.kabul, "çap uyarısı öğretmeyi reddetmemeli"
    assert [uyari.delik for uyari in sonuc.cap_uyarilari] == ["delik_0"]
    assert sonuc.azami_cap_farki_mm(beyan) > sinir_mm


# --- ölçüm yazmaz --------------------------------------------------------


def test_olcum_dosya_yazmaz(monkeypatch, vision_cfg, beyan, tmp_path) -> None:
    """`olc` ile `yaz` ayrı çağrılar: araya operatörün ONAYI girecek (Faz 17).

    Tek bir `ogret()` çağrısı olsaydı onaya yer kalmaz, ölçüm doğrudan
    referans hâline gelirdi.
    """
    monkeypatch.setattr(
        cekirdek,
        "turlari_topla",
        lambda hucre, ilerleme=None, gozlemci=None: (
            [()], [None], cekirdek.SEBEP_TAMAM
        ),
    )
    monkeypatch.setattr(ogretme_mantigi, "yaw_kabul", lambda poz, aralik: True)
    monkeypatch.setattr(
        ogretme_mantigi,
        "birlestir",
        lambda *a, **k: _ham([_delik("delik_0"), _delik("delik_1")]),
    )
    monkeypatch.setattr(cekirdek.ayarlar, "CONFIG_KOKU", tmp_path)

    sonuc = cekirdek.olc(SahteHucre(vision_cfg), beyan)
    assert sonuc.kabul
    assert list(tmp_path.rglob("*.yaml")) == [], "ölçüm hiçbir şey yazmamalı"

    # Yazmak ayrı bir karar ve ayrı bir çağrı.
    yol = cekirdek.yaz(
        cekirdek.cikti_yolu(beyan.ad), cekirdek.tarife_cevir(beyan, sonuc), sonuc.ogretme
    )
    assert yol.exists()
    assert yol == tmp_path / "parts" / "plaka_test.yaml"


# --- ilerleme bildirimi --------------------------------------------------


def test_ilerleme_her_poz_ve_kare_icin_bildirilir(monkeypatch, vision_cfg) -> None:
    """Arayüz ölçüm sırasında donmamalı; tek kanca bu geri çağrıdır.

    Ölçüm üç poza gidip poz başına birkaç kare alıyor (~7 s). Geri çağrı saf
    Python'dur — çekirdek Qt tanımaz.
    """
    vision_cfg["ogretme"]["poz_basina_kare"] = 2

    class SahteKamera:
        def poz_al_dunyada(self):
            return None

        def kare_al(self):
            # `Gozlem` karenin RENK dizisini taşıyor (ölçüm düştüğünde
            # operatöre son kare gösterilebilsin diye), o yüzden sahte
            # kamera da kare biçiminde bir şey üretmeli.
            return Kare(renk=object(), derinlik_m=None, zaman_damgasi_s=0.0)

        def ic_parametreler(self):
            return None

    class SahteDedektor:
        def bul(self, kare, ic, poz):
            return []

    hucre = SahteHucre(vision_cfg)
    hucre.kamera = SahteKamera()
    hucre.dedektor = SahteDedektor()
    hucre.hucre_cfg = {
        "tarama": {
            "pozlar": [
                {"ad": "poz_a", "konum_m": [0, 0, 0], "rpy_rad": [0, 0, 0]},
                {"ad": "poz_b", "konum_m": [0, 0, 0], "rpy_rad": [0, 0, 0]},
            ]
        }
    }

    monkeypatch.setattr(tarama_yetenegi, "tarama_pozuna_git", _hep_tamam)
    monkeypatch.setattr(
        ogretme_mantigi, "plaka_cercevesine_indir", lambda tespitler: None
    )

    bildirimler: list[tuple[str, int, int]] = []
    cekirdek.turlari_topla(hucre, ilerleme=lambda *kayit: bildirimler.append(kayit))

    pozlar = [kayit for kayit in bildirimler if kayit[0] == cekirdek.ASAMA_POZ]
    kareler = [kayit for kayit in bildirimler if kayit[0] == cekirdek.ASAMA_KARE]
    assert pozlar == [(cekirdek.ASAMA_POZ, 1, 2), (cekirdek.ASAMA_POZ, 2, 2)]
    assert len(kareler) == 4, "2 poz × 2 kare"


def test_ilerleme_verilmezse_olcum_yine_kosar(monkeypatch, vision_cfg) -> None:
    """Komut satırı geri çağrı vermez; None geçilmesi bir hata olmamalı."""
    hucre = SahteHucre(vision_cfg)
    hucre.hucre_cfg = {"tarama": {"pozlar": []}}
    turlar, pozlar, _sebep = cekirdek.turlari_topla(hucre)
    assert turlar == [] and pozlar == []


# --- önizleme ve gözlemci (Faz 18 PR 4) ----------------------------------


def _sahte_bakis_hucresi(
    vision_cfg: dict, poz_adlari=("poz_a", "poz_b"), kapi=None
):
    """Kolu ve kamerayı taklit eden, render etmeyen hücre."""

    class SahteKamera:
        def poz_al_dunyada(self):
            return None

        def kare_al(self):
            return Kare(renk=object(), derinlik_m=None, zaman_damgasi_s=0.0)

        def ic_parametreler(self):
            return None

    class SahteDedektor:
        def bul(self, kare, ic, poz):
            return []

    hucre = SahteHucre(vision_cfg, kapi=kapi)
    hucre.kamera = SahteKamera()
    hucre.dedektor = SahteDedektor()
    hucre.hucre_cfg = {
        "tarama": {
            "pozlar": [
                {"ad": ad, "konum_m": [0, 0, 0], "rpy_rad": [0, 0, 0]}
                for ad in poz_adlari
            ]
        }
    }
    return hucre


def test_gozlemci_her_kareyi_goruyor(monkeypatch, vision_cfg) -> None:
    """Ölçüm sırasında görülen HER kare gözlemciye düşmeli.

    Kanca, ölçüm düştüğünde operatöre son kareyi gösterebilmek için var:
    bugün ekranda yalnız "plaka_yok" yazıyor ve kadraj mı ışık mı beyan mı
    yanlış söylenmiyor.
    """
    vision_cfg["ogretme"]["poz_basina_kare"] = 3
    hucre = _sahte_bakis_hucresi(vision_cfg)

    monkeypatch.setattr(tarama_yetenegi, "tarama_pozuna_git", _hep_tamam)
    monkeypatch.setattr(
        ogretme_mantigi, "plaka_cercevesine_indir", lambda tespitler: None
    )

    gorulenler: list = []
    cekirdek.turlari_topla(hucre, gozlemci=gorulenler.append)

    assert len(gorulenler) == 2 * 3, "poz x kare sayisi kadar gozlem bekleniyordu"
    assert [g.poz_adi for g in gorulenler[:3]] == ["poz_a"] * 3
    assert [g.poz_adi for g in gorulenler[3:]] == ["poz_b"] * 3
    for gozlem in gorulenler:
        assert gozlem.kare_bgr is not None


def test_gozlemcisiz_olcum_ayni_yolu_kosuyor(monkeypatch, vision_cfg) -> None:
    """Gözlemci verilmediğinde davranış BİREBİR eskisi gibi olmalı.

    Komut satırı hiçbir şey geçmiyor (app/ogretme.py); kanca oraya
    sızsaydı aynı ölçüm iki yoldan farklı koşardı.
    """
    vision_cfg["ogretme"]["poz_basina_kare"] = 2
    hucre = _sahte_bakis_hucresi(vision_cfg)

    monkeypatch.setattr(tarama_yetenegi, "tarama_pozuna_git", _hep_tamam)
    monkeypatch.setattr(
        ogretme_mantigi, "plaka_cercevesine_indir", lambda tespitler: None
    )

    turlar, pozlar, _sebep = cekirdek.turlari_topla(hucre)
    assert turlar == [] and pozlar == []


def test_onizleme_pozu_ADIYLA_seciliyor(monkeypatch, vision_cfg) -> None:
    """Önizleme, ayarda ADI yazan poza gitmeli — listenin ilkine değil.

    Pozların sırası bir gün değişirse önizleme sessizce başka bir açıdan
    bakmaya başlar ve operatör ölçümün kullanacağı kadrajı gördüğünü sanır.
    """
    vision_cfg["ogretme"]["onizleme_pozu"] = "poz_b"
    hucre = _sahte_bakis_hucresi(vision_cfg)

    gidilen: list[str] = []

    def _git(hucre, poz):
        gidilen.append(str(poz["ad"]))
        return SEBEP_TAMAM

    monkeypatch.setattr(tarama_yetenegi, "tarama_pozuna_git", _git)

    gozlem = cekirdek.onizleme_karesi(hucre)

    assert gidilen == ["poz_b"], "listenin ilkine gidilmis"
    assert gozlem.poz_adi == "poz_b"


def test_onizleme_pozu_tanimsizsa_AYAR_HATASI(monkeypatch, vision_cfg) -> None:
    """Ayarda olmayan poz adı sessizce ilk poza düşmemeli."""
    vision_cfg["ogretme"]["onizleme_pozu"] = "boyle_bir_poz_yok"
    hucre = _sahte_bakis_hucresi(vision_cfg)

    monkeypatch.setattr(tarama_yetenegi, "tarama_pozuna_git", _hep_tamam)

    with pytest.raises(ayarlar.AyarHatasi):
        cekirdek.onizleme_karesi(hucre)


def test_onizleme_poza_gidemezse_SUSMUYOR(monkeypatch, vision_cfg) -> None:
    """Kol poza gidemediyse önizleme boş kare döndürmemeli, HATA vermeli.

    Boş bir önizleme "kamera bir şey görmüyor" diye okunur; oysa sorun
    kolun oraya hiç gitmemiş olmasıdır.
    """
    vision_cfg["ogretme"]["onizleme_pozu"] = "poz_a"
    hucre = _sahte_bakis_hucresi(vision_cfg)

    monkeypatch.setattr(tarama_yetenegi, "tarama_pozuna_git", _hep_basarisiz)

    with pytest.raises(SurucuHatasi):
        cekirdek.onizleme_karesi(hucre)


def test_dedektoru_yenile_yeni_beyani_kullaniyor(monkeypatch, vision_cfg, beyan) -> None:
    """Beyan değişince dedektör yeni ÖLÇÜLERLE kurulmalı.

    Uzun ömürlü ölçüm süreci bağlantıyı açık tutarken operatör ölçüleri
    düzeltip yeniden önizliyor. Dedektör yenilenmezse önizleme bir önceki
    beyanın aradığı şeyi gösterir ve operatör düzelttiğini sanır.
    """
    hucre = SahteHucre(vision_cfg)
    hucre.hucre_cfg = {}

    verilen: list = []

    def _sahte_yap(vision_cfg, parca_cfg, hucre_cfg):
        verilen.append(parca_cfg)
        return object()

    from common import fabrika

    monkeypatch.setattr(fabrika, "dedektor_yap", _sahte_yap)

    cekirdek.dedektoru_yenile(hucre, beyan)

    assert hucre.dedektor is not None
    assert len(verilen) == 1
    assert (
        ayarlar.al(verilen[0], "parca.govde.boyut_m")[0] == beyan.boyut_m[0]
    ), "dedektor beyanin olculeriyle kurulmadi"


# --- operatör durdurması (Faz 18 PR 5) -----------------------------------
#
# Öğretme hücresi bugüne kadar kapısız kuruluyordu (OtomatikKapi) ve 3 poz /
# 12 kare / ~7 s boyunca operatörün durdurma tuşu yoktu. Tek çıkış süreci
# terminate etmekti — PyBullet çağrısının ortasında SIGTERM ve ölen bağlantı.


def test_durdurma_SONRAKI_POZA_GITMIYOR(monkeypatch, vision_cfg) -> None:
    """Bu dosyadaki en kritik test: "Durdur" bütün poz döngüsünü kırmalı.

    Poza gidilememesi bir ARIZADIR ve sıradaki poz denenir; operatörün
    durdurması bir KARARDIR ve denenmez. İkisi aynı `False`'a indirgenseydi
    "Durdur"a basan operatör kolun bir sonraki poza gitmesini izlerdi —
    düğmenin yalan söylemesi.
    """
    hucre = _sahte_bakis_hucresi(vision_cfg, poz_adlari=("poz_a", "poz_b", "poz_c"))
    gidilen: list[str] = []

    def _durdur(hucre_, tarama_pozu) -> str:
        gidilen.append(str(tarama_pozu["ad"]))
        return SEBEP_OPERATOR_DURDURDU

    monkeypatch.setattr(tarama_yetenegi, "tarama_pozuna_git", _durdur)

    turlar, pozlar, sebep = cekirdek.turlari_topla(hucre)

    assert gidilen == ["poz_a"], f"durdurmadan sonra da gezilmis: {gidilen}"
    assert sebep == SEBEP_OPERATOR_DURDURDU
    assert turlar == [] and pozlar == []


def test_poza_gidilemezse_SONRAKI_POZ_DENENIYOR(monkeypatch, vision_cfg) -> None:
    """Arıza yolunun bugünkü davranışı KORUNUYOR — durdurmanın ikizi değil."""
    hucre = _sahte_bakis_hucresi(vision_cfg, poz_adlari=("poz_a", "poz_b", "poz_c"))
    gidilen: list[str] = []

    def _ariza(hucre_, tarama_pozu) -> str:
        gidilen.append(str(tarama_pozu["ad"]))
        return SEBEP_SURUCU_HATASI

    monkeypatch.setattr(tarama_yetenegi, "tarama_pozuna_git", _ariza)

    _turlar, _pozlar, sebep = cekirdek.turlari_topla(hucre)

    assert gidilen == ["poz_a", "poz_b", "poz_c"], "ariza butun turu dusurdu"
    assert sebep == SEBEP_TAMAM, "ariza durdurmayla karistirildi"


def test_durdurulan_olcum_PLAKA_YOK_demiyor(monkeypatch, vision_cfg, beyan) -> None:
    """İlk pozda durdurulan ölçümde hiç plaka pozu toplanmamış olur.

    Sıra ters olsaydı operatöre kendi bastığı düğmenin sonucu "plaka
    görülemedi" diye gösterilir, o da parçayı yeniden yerleştirmeye
    çalışırdı.
    """
    hucre = _sahte_bakis_hucresi(vision_cfg)
    monkeypatch.setattr(
        cekirdek,
        "turlari_topla",
        lambda hucre_, ilerleme=None, gozlemci=None: (
            [], [], SEBEP_OPERATOR_DURDURDU
        ),
    )

    sonuc = cekirdek.olc(hucre, beyan)

    assert not sonuc.kabul
    assert sonuc.sebep == SEBEP_OPERATOR_DURDURDU
    assert sonuc.delikler == ()


def test_kapisiz_ogretme_hucresi_bugunku_davranista(vision_cfg) -> None:
    """Kapı verilmeyen hücre `OtomatikKapi` takar ve HİÇ durdurmaz.

    §3'ün bütün rakamları bu yoldan koşuyor: komut satırı, senaryo ve
    testler kapı geçmiyor. Kapı eklenirken bu yolun kıpırdamaması şart.
    """
    from yetenek.hucre import Hucre
    from yetenek.kapi import OtomatikKapi

    hucre = Hucre(
        kol=None,
        kamera=None,
        dedektor=None,
        model=None,
        robot_cfg={},
        hucre_cfg={},
        vision_cfg=vision_cfg,
    )
    assert isinstance(hucre.kapi, OtomatikKapi)
    assert hucre.kapi.yokla().value == "devam"


# --- plaka boyu çapraz kontrolü (Faz 18 PR 5) ----------------------------
#
# Boşluğu `arayuz/form.py:16-19` kendisi yazmıştı: çap için çapraz kontrol
# var, plaka boyu için yoktu ve 0.12 yerine 12 yazılınca dedektör "plaka
# bulunamadı" deyip sebebini söyleyemiyordu.


def test_ondalik_kaymasi_yakalaniyor(vision_cfg) -> None:
    """Operatör 120 yerine 12 mm yazdı: tek teşhis edilebilir hata sınıfı."""
    uyari = cekirdek.boyut_capraz_kontrol(
        (0.012, 0.008, 0.006), (0.120, 0.080), vision_cfg
    )
    assert uyari is not None
    assert uyari.durum == cekirdek.BOYUT_ONDALIK_KAYMASI
    assert uyari.oran == pytest.approx(10.0)


def test_ters_yonlu_ondalik_kaymasi_da_yakalaniyor(vision_cfg) -> None:
    """12 mm'lik parçayı 120 mm diye beyan etmek de aynı hata."""
    uyari = cekirdek.boyut_capraz_kontrol(
        (0.120, 0.080, 0.006), (0.012, 0.008), vision_cfg
    )
    assert uyari is not None
    assert uyari.durum == cekirdek.BOYUT_ONDALIK_KAYMASI
    assert uyari.oran == pytest.approx(0.1)


def test_uyusan_beyan_OLCUYU_ELIYOR(vision_cfg) -> None:
    """Bu dal en az diğeri kadar değerli: beyanı eleyip operatörü kadraja
    ve ışığa yolluyor."""
    uyari = cekirdek.boyut_capraz_kontrol(
        (0.120, 0.080, 0.006), (0.123, 0.082), vision_cfg
    )
    assert uyari is not None and uyari.durum == cekirdek.BOYUT_UYUYOR


def test_EKSEN_SIRASI_TAKASI_hata_sayilmiyor(vision_cfg) -> None:
    """`minAreaRect`'in (genişlik, yükseklik) sırası konturun dönüşüne göre
    değişir.

    Sırayı olduğu gibi karşılaştırmak, doğru ölçüyü ama eksenleri ters
    beyan eden operatöre VAR OLMAYAN bir hata gösterirdi. Parçanın hangi
    kenarının X olduğu ayrı bir sorudur ve cevabı besleme yönü beyanıdır.
    """
    duz = cekirdek.boyut_capraz_kontrol(
        (0.120, 0.080, 0.006), (0.120, 0.080), vision_cfg
    )
    takas = cekirdek.boyut_capraz_kontrol(
        (0.120, 0.080, 0.006), (0.080, 0.120), vision_cfg
    )
    assert duz is not None and takas is not None
    assert duz.durum == takas.durum == cekirdek.BOYUT_UYUYOR
    assert duz.olculen_mm == takas.olculen_mm


def test_alakasiz_kontur_UYUSMUYOR_diyor(vision_cfg) -> None:
    """Ne ondalık hatası ne de uyum: masada başka bir parça olabilir."""
    uyari = cekirdek.boyut_capraz_kontrol(
        (0.120, 0.080, 0.006), (0.300, 0.040), vision_cfg
    )
    assert uyari is not None and uyari.durum == cekirdek.BOYUT_UYUSMUYOR


def test_tek_kenarin_on_kati_ondalik_kaymasi_SAYILMIYOR(vision_cfg) -> None:
    """Ondalık hatası her iki kenarı birden kaydırır; tek kenarın on katı
    olması yanlış parça ya da yanlış ölçüm demektir."""
    uyari = cekirdek.boyut_capraz_kontrol(
        (0.012, 0.080, 0.006), (0.120, 0.080), vision_cfg
    )
    assert uyari is not None and uyari.durum != cekirdek.BOYUT_ONDALIK_KAYMASI


def test_kontur_yoksa_uyari_da_yok(vision_cfg) -> None:
    """Plaka bulunduysa `en_buyuk_aday_kenarlari_m` None (vision/tani.py) —
    karşılaştıracak bir uyuşmazlık da yok."""
    assert cekirdek.boyut_capraz_kontrol(
        (0.120, 0.080, 0.006), None, vision_cfg
    ) is None


def test_sifir_beyan_cokmuyor(vision_cfg) -> None:
    """Form sıfır boyu zaten reddediyor ama çekirdek ona güvenmemeli."""
    assert cekirdek.boyut_capraz_kontrol(
        (0.0, 0.0, 0.0), (0.120, 0.080), vision_cfg
    ) is None
    assert cekirdek.boyut_capraz_kontrol(
        (0.120, 0.080, 0.006), (0.0, 0.0), vision_cfg
    ) is None


# --- üzerine yazma koruması (Faz 18 PR 5) --------------------------------
#
# `yaz()` 2026-09-24'e kadar var olan tarifin üstüne SESSİZCE yazıyordu ve
# ad olarak `plaka` yazan bir operatör senaryonun referans tarifini geri
# alınamaz biçimde siliyordu.


def _tarif_ve_sonuc():
    from vision import ogretme as mantik

    return {"parca": {"ad": "x"}}, mantik.OgretmeSonucu(
        gecerli=True, sebep=mantik.SEBEP_TAMAM, delikler=(), tur_sayisi=1
    )


def test_var_olan_tarifin_ustune_IZINSIZ_yazilmiyor(tmp_path) -> None:
    yol = tmp_path / "plaka.yaml"
    yol.write_text("elle yazilmis icerik\n", encoding="utf-8")
    tarif, sonuc = _tarif_ve_sonuc()

    with pytest.raises(cekirdek.UzerineYazmaHatasi):
        cekirdek.yaz(yol, tarif, sonuc)

    assert yol.read_text(encoding="utf-8") == "elle yazilmis icerik\n"


def test_izin_verilince_yaziyor_ve_YEDEK_aliyor(tmp_path) -> None:
    """Yedek operatörün geri dönüş yolu: onay bir kez verilir, hata kalıcıdır."""
    yol = tmp_path / "plaka.yaml"
    eski = "# Delikli plaka\nsimulasyon:\n  bu_bolum_ogretmeden_cikmaz: true\n"
    yol.write_text(eski, encoding="utf-8")
    tarif, sonuc = _tarif_ve_sonuc()

    cekirdek.yaz(yol, tarif, sonuc, uzerine_yaz=True)

    assert cekirdek.yedek_yolu(yol).read_text(encoding="utf-8") == eski
    assert yol.read_text(encoding="utf-8").startswith(cekirdek.URETILDI_IMI)


def test_yeni_dosyada_yedek_ALINMIYOR(tmp_path) -> None:
    """Yedeklenecek bir şey yok; boş bir .yedek dosyası kafa karıştırırdı."""
    yol = tmp_path / "yeni.yaml"
    tarif, sonuc = _tarif_ve_sonuc()

    cekirdek.yaz(yol, tarif, sonuc)

    assert yol.exists()
    assert not cekirdek.yedek_yolu(yol).exists()


def test_tarif_durumu_ELLE_YAZILMISI_ayiriyor() -> None:
    """Depodaki gerçek dosyalar üzerinde: ayrım işe yaramazsa uyarı da yanlış
    ağırlıkta çıkar."""
    from common import ayarlar

    parts = ayarlar.CONFIG_KOKU / "parts"
    assert cekirdek.tarif_durumu(parts / "plaka.yaml") == cekirdek.TARIF_ELLE_YAZILMIS
    assert (
        cekirdek.tarif_durumu(parts / "plaka_ogretilen.yaml")
        == cekirdek.TARIF_OGRETILMIS
    )
    assert cekirdek.tarif_durumu(parts / "boyle_bir_parca_yok.yaml") == cekirdek.TARIF_YOK


def test_URETILDI_IMI_yazilan_basligin_ILK_SATIRI(tmp_path) -> None:
    """Sabit ile başlık ayrışırsa `tarif_durumu` her dosyayı 'elle yazılmış'
    sayar ve üretilmiş tarifler gereksiz yere ağır uyarı alır."""
    yol = tmp_path / "yeni.yaml"
    tarif, sonuc = _tarif_ve_sonuc()

    cekirdek.yaz(yol, tarif, sonuc)

    ilk_satir = yol.read_text(encoding="utf-8").splitlines()[0]
    assert ilk_satir.startswith(cekirdek.URETILDI_IMI)
    assert cekirdek.tarif_durumu(yol) == cekirdek.TARIF_OGRETILMIS


def test_okunamayan_dosya_ELLE_YAZILMIS_sayiliyor(tmp_path) -> None:
    """Şüphede ağır olan taraf seçilir: yanlış tarafa düşmek dosyayı siler."""
    yol = tmp_path / "bozuk.yaml"
    yol.write_bytes(b"\xff\xfe\x00bozuk")

    assert cekirdek.tarif_durumu(yol) == cekirdek.TARIF_ELLE_YAZILMIS


def test_KARE_DONGUSUNDE_de_durdurulabiliyor(monkeypatch, vision_cfg) -> None:
    """Kare almak HAREKET DEĞİLDİR ve `yetenek/bekleme.py` orada yoklamaz.

    Poz başına dört kare ~2.4 saniye sürüyor; yoklama kare döngüsünde
    olmasaydı durdurma ancak bir sonraki poz geçişinde yakalanırdı.
    ÖLÇÜLDÜ (2026-09-24): yoklama eklenmeden önce 1.204 s, sonra
    0.052-0.498 s (gecikme o anki kare render'ının kalanı).
    """
    vision_cfg["ogretme"]["poz_basina_kare"] = 4
    durduruldu = {"evet": False}
    hucre = _sahte_bakis_hucresi(
        vision_cfg, kapi=BayrakKapisi(lambda: durduruldu["evet"])
    )
    monkeypatch.setattr(tarama_yetenegi, "tarama_pozuna_git", _hep_tamam)

    alinan_kare = {"sayi": 0}
    asil_bak = cekirdek.bak

    def _sayan_bak(hucre_, poz_adi=""):
        alinan_kare["sayi"] += 1
        # İkinci karede operatör "Durdur"a bastı.
        if alinan_kare["sayi"] == 2:
            durduruldu["evet"] = True
        return asil_bak(hucre_, poz_adi)

    monkeypatch.setattr(cekirdek, "bak", _sayan_bak)

    _turlar, _pozlar, sebep = cekirdek.turlari_topla(hucre)

    assert sebep == SEBEP_OPERATOR_DURDURDU
    # Üçüncü kare HİÇ alınmamalı: iki poz x dört kare = 8 kare olacaktı.
    assert alinan_kare["sayi"] == 2, f"durdurmadan sonra kare alinmis: {alinan_kare}"


def test_kapisiz_hucrede_kare_dongusu_YOKLAMAYI_atlamiyor(monkeypatch, vision_cfg) -> None:
    """`OtomatikKapi` daima DEVAM döner: yoklama satırı komut satırı
    yolunda ATIL ve §3'ün rakamları kıpırdamaz."""
    vision_cfg["ogretme"]["poz_basina_kare"] = 3
    hucre = _sahte_bakis_hucresi(vision_cfg)
    monkeypatch.setattr(tarama_yetenegi, "tarama_pozuna_git", _hep_tamam)
    monkeypatch.setattr(
        ogretme_mantigi, "plaka_cercevesine_indir", lambda tespitler: None
    )

    gorulenler: list = []
    _turlar, _pozlar, sebep = cekirdek.turlari_topla(hucre, gozlemci=gorulenler.append)

    assert sebep == SEBEP_TAMAM
    assert len(gorulenler) == 2 * 3, "kapisiz hucrede kare sayisi degisti"


# --- ad doğrulaması: dosya yolu tek geçitten (Faz 18 PR 6e) --------------


@pytest.mark.parametrize(
    "ad",
    [
        "../cell",          # config/parts/../cell.yaml = config/cell.yaml
        "../../etc/passwd",
        "/mutlak/yol",
        "plaka/alt",
        "plaka.yaml",       # nokta: uzantıyı çekirdek koyar
        "plaka v2",         # boşluk
        "",
    ],
)
def test_cikti_yolu_tehlikeli_adi_REDDEDIYOR(ad) -> None:
    """Ad dosya yoluna doğrudan giriyor; kapı `cikti_yolu`'nda.

    `--ad ../cell` komut satırında doğrulanmıyordu ve
    `config/parts/../cell.yaml`, yani hücre ayarının ta kendisini hedef
    gösteriyordu. PR 5'in üzerine yazma koruması bu deliği daralttı ama
    kapatmadı: `--uzerine-yaz` ile birlikte dosya gerçekten eziliyordu.
    """
    with pytest.raises(cekirdek.GecersizAdHatasi):
        cekirdek.cikti_yolu(ad)


def test_cikti_yolu_gecerli_adi_config_parts_altina_koyuyor() -> None:
    yol = cekirdek.cikti_yolu("plaka-v2_kucuk")

    assert yol.parent == cekirdek.ayarlar.CONFIG_KOKU / "parts"
    assert yol.name == "plaka-v2_kucuk.yaml"


def test_ad_kalibi_TEK_YERDE_duruyor() -> None:
    """Form ile çekirdek aynı kalıbı kullanmalı.

    İki kopya ayrışsaydı bir ad formda geçerli, komut satırında geçersiz
    olurdu — ya da tersi, ki tehlikeli olan o.
    """
    from arayuz import form

    assert form._AD_KALIBI is cekirdek.AD_KALIBI
