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
from vision import ogretme as ogretme_mantigi
from yetenek import ogretme as cekirdek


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

    def __init__(self, vision_cfg: dict) -> None:
        self.vision_cfg = vision_cfg
        self.hucre_cfg = {"tarama": {"pozlar": []}}
        self.kol = None
        self.kamera = None
        self.dedektor = None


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
    monkeypatch.setattr(cekirdek, "turlari_topla", lambda hucre, ilerleme=None: ([], []))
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
        cekirdek, "turlari_topla", lambda hucre, ilerleme=None: ([()], [None])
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
        cekirdek, "turlari_topla", lambda hucre, ilerleme=None: ([()], [None])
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
        cekirdek, "turlari_topla", lambda hucre, ilerleme=None: ([()], [None])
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
        cekirdek, "turlari_topla", lambda hucre, ilerleme=None: ([()], [None])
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
        cekirdek, "turlari_topla", lambda hucre, ilerleme=None: ([()], [None])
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
            return None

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

    monkeypatch.setattr(cekirdek, "_tarama_pozuna_git", lambda hucre, poz: True)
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
    turlar, pozlar = cekirdek.turlari_topla(hucre)
    assert turlar == [] and pozlar == []
