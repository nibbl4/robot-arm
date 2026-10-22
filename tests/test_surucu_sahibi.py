"""Kol bağlantısı sahipliğinin testleri (Faz 19, 6c).

GERÇEK HÜCREDE TEK KOL VAR ve simülasyon bunu gizliyor:
`sim/pybullet_driver.py:109` her `baglan()`da kendi `BulletClient`ini
açıyor, yani iki sürücü iki AYRI EVRENE bağlanıyor ve ikisi de çalışıyor.
Gerçek sürücüde (Faz 15) aynı seri port ya çakışır ya ikincisini reddeder.

Bugün paneli öğretmeye bağlayan yolda bu fiilen oluyor: `app/panel.py:272`
kendi kolunu bağlıyor, `:337` onu BIRAKMADAN öğretme penceresini açıyor ve
ölçüm süreci `yetenek/ogretme.py:349` ile kendi kolunu kuruyor.

**Bu testler PyBullet AÇMAZ.** Depoda `RobotDriver` türeten bir sahte
sürücü hiç yoktu — `tests/test_yetenek.py:41` `SahteKol`'un `baglan`/`kes`i
bile yok, çünkü bugüne kadar sınanan şey hep hareketti, yaşam döngüsü
değildi. `SahteSurucu` o boşluğu kapatıyor ve soyut arayüzün tamamını
uyguluyor; bir metot eklenirse bu dosya derlenmez ve haber verir.
"""

from __future__ import annotations

from typing import Sequence

import pytest

from driver import base as temel
from driver.base import (
    DurumKodu,
    Poz,
    RobotDriver,
    RobotDurumu,
    SurucuHatasi,
)


class SahteSurucu(RobotDriver):
    """`RobotDriver`ın TAMAMINI uygulayan, hiçbir şeye bağlanmayan sürücü."""

    def __init__(self, ad: str = "sahte") -> None:
        self._ad = ad
        self._acik = False
        self._durum = DurumKodu.KAPALI

    # --- yaşam döngüsü: sınanan yer burası ---
    def baglan(self) -> None:
        if self._acik:
            return
        temel.baglanti_kaydet(self, self._ad, kati=self.kati)
        self._acik = True
        self._durum = DurumKodu.HAZIR

    def kes(self) -> None:
        temel.baglanti_birak(self)
        self._acik = False
        self._durum = DurumKodu.KAPALI

    kati = False

    # --- sözleşmenin geri kalanı: sınanmıyor, VAR OLMAK zorunda ---
    def durum_al(self) -> RobotDurumu:
        return RobotDurumu(
            durum=self._durum,
            eklem_acilari_rad=(0.0,) * 5,
            uc_pozu_tabanda=Poz.rpy_den((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            zaman_damgasi_s=0.0,
        )

    def eklem_git(self, acilar_rad: Sequence[float]) -> None:
        pass

    def poz_git(self, poz_tabanda: Poz) -> None:
        pass

    def dogrusal_git(self, poz_tabanda: Poz) -> None:
        pass

    def bitti_mi(self) -> bool:
        return True

    def dur(self) -> None:
        pass

    def ileri_kinematik(self, acilar_rad: Sequence[float]) -> Poz:
        return Poz.rpy_den((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))

    def ters_kinematik(self, poz_tabanda: Poz, tohum_rad: Sequence[float]):
        return tuple(tohum_rad)

    def uc_ofseti_ayarla(self, ofset_poz_flans_cercevesinde: Poz) -> None:
        pass

    def eklem_limitleri_rad(self) -> tuple[tuple[float, float], ...]:
        return ((-3.14, 3.14),) * 5


@pytest.fixture(autouse=True)
def temiz_kayit():
    """Her test TEMİZ kayıtla başlar ve ardında iz bırakmaz.

    Kayıt bir modül genelidir; sızan bir giriş sonraki testi "ikinci
    bağlantı" sanılır hâle getirir ve testler ÇALIŞMA SIRASINA bağımlı olur.
    """
    temel._acik_baglantilar.clear()
    yield
    temel._acik_baglantilar.clear()


def test_tek_baglanti_sessiz(caplog) -> None:
    """Tek kol bağlantısı olağandır; uyarı üretmemeli."""
    kol = SahteSurucu()
    with caplog.at_level("WARNING"):
        kol.baglan()
    assert "ikinci_kol_baglantisi" not in caplog.text
    assert temel.acik_baglanti_adlari() == ("sahte",)


def test_ikinci_baglanti_UYARIYOR(caplog) -> None:
    """İkinci bağlantı varsayılan kipte açılır ama SESSİZ kalmaz.

    Sessiz kalsaydı gerçek hücrede görülecek hatanın sebebi hiçbir yerde
    yazmazdı.
    """
    birinci, ikinci = SahteSurucu("panel"), SahteSurucu("ogretme")
    birinci.baglan()
    with caplog.at_level("WARNING"):
        ikinci.baglan()
    assert "ikinci_kol_baglantisi" in caplog.text
    # Uyarı İKİ SAHİBİ de söylemeli: hangisinin kaldığı tek başına yetmez.
    assert "panel" in caplog.text and "ogretme" in caplog.text
    assert set(temel.acik_baglanti_adlari()) == {"panel", "ogretme"}


def test_kati_kipte_ikinci_baglanti_REDDEDILIYOR() -> None:
    """`hucre.tek_kol_baglantisi: true` ile ikinci bağlantı yükseltiyor."""
    birinci = SahteSurucu("panel")
    birinci.baglan()

    ikinci = SahteSurucu("ogretme")
    ikinci.kati = True
    with pytest.raises(SurucuHatasi, match="ikinci baglanti"):
        ikinci.baglan()


def test_kes_birakiyor_ve_sonraki_baglanti_temiz(caplog) -> None:
    """Bırakılan kol yeniden bağlanmayı engellememeli — el değiştirme yolu."""
    birinci = SahteSurucu("panel")
    birinci.baglan()
    birinci.kes()
    assert temel.acik_baglanti_adlari() == ()

    ikinci = SahteSurucu("ogretme")
    ikinci.kati = True  # katı kipte bile geçmeli: ortada açık bağlantı yok
    with caplog.at_level("WARNING"):
        ikinci.baglan()
    assert "ikinci_kol_baglantisi" not in caplog.text


def test_baglam_yoneticisi_ISTISNADA_da_birakiyor() -> None:
    """`__exit__` → `kes()` yolu kaydı düşürmeli.

    `driver/base.py`nin `with` desteği 2026-09-21'de bir sızıntı yüzünden
    öne çıkmıştı: bağlanmış ve enerjili bırakılmış bir kol. Kayıt o yolda
    da temizlenmezse sonraki her bağlantı yanlış alarm üretirdi.
    """
    with pytest.raises(ValueError):
        with SahteSurucu("panel"):
            raise ValueError("ici patlasin")
    assert temel.acik_baglanti_adlari() == ()


def test_cift_kes_hata_degil() -> None:
    """`kes()` sözleşmesi: "zaten kapalıyken çağrılması hata değildir"."""
    kol = SahteSurucu()
    kol.baglan()
    kol.kes()
    kol.kes()
    assert temel.acik_baglanti_adlari() == ()


def test_unutulan_surucu_YANLIS_ALARM_uretmiyor(caplog) -> None:
    """`kes()` çağrılmadan çöpe giden sürücü kayıtta kalmamalı.

    Kalsaydı kayıt kendi yanlış alarmını üretirdi: tek bir unutulmuş sürücü
    yüzünden sonraki her bağlantı "ikinci bağlantı" sanılırdı. Zayıf
    referansla çözülüyor.
    """
    import gc

    SahteSurucu("unutulan").baglan()
    gc.collect()

    ikinci = SahteSurucu("panel")
    with caplog.at_level("WARNING"):
        ikinci.baglan()
    assert "ikinci_kol_baglantisi" not in caplog.text
    assert temel.acik_baglanti_adlari() == ("panel",)


def test_sahte_surucu_ARAYUZUN_TAMAMINI_uyguluyor() -> None:
    """Soyut arayüze metot eklenirse bu dosya haber vermeli.

    `SahteSurucu()` kurulabiliyorsa `RobotDriver`ın bütün soyut metotları
    uygulanmış demektir — Python aksi hâlde kurdurmaz.
    """
    assert isinstance(SahteSurucu(), RobotDriver)
    assert not getattr(RobotDriver, "__abstractmethods__", set()) - set(
        dir(SahteSurucu)
    )


# --- --gui sızıntısı -----------------------------------------------------


def test_olcum_cocugu_PENCERE_ACMIYOR() -> None:
    """`panel.py --gui` öğretme ölçümüne de GUI açtırıyordu; çocuk onu kapatır.

    Ölçülen yol: `app/panel.py:270-271` `--gui`yi `_hucre_cfg`ye yazıyor ve
    aynı sözlüğü öğretme penceresine geçiriyor (`:354`); zincirin hiçbir
    halkası geri çevirmiyordu. Sonuç, operatörün beklemediği ikinci bir
    PyBullet penceresi — üstelik kolu göremediği bir süreçte.

    Çocuğun gövdesi çağrılmadan sınanıyor: `kos()` gerçekten bağlanmaya
    çalışır, biz yalnız ayarın ÇOCUKTA ne hâle geldiğine bakıyoruz.
    """
    import multiprocessing

    from arayuz import olcum_sureci

    hucre_cfg = {
        "simulasyon": {"gui": True, "gercek_zamanli": True},
        "log": {"seviye": "WARNING"},
    }
    istek = multiprocessing.Queue()
    cevap = multiprocessing.Queue()
    try:
        istek.put((olcum_sureci.ISTEK_KAPAN,))
        olcum_sureci.kos(istek, cevap, multiprocessing.Event(), {}, hucre_cfg, {})
    except BaseException:
        # Kurulum bu sahte ayarla düşebilir; sınanan şey ONDAN ÖNCE
        # koşan satır.
        pass
    finally:
        istek.close()
        cevap.close()

    assert hucre_cfg["simulasyon"]["gui"] is False
    assert hucre_cfg["simulasyon"]["gercek_zamanli"] is False
