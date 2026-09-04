"""Tarama yeteneği: bak, anla, hedef listesi üret.

Sanayideki "önce git, sonra bak" kalıbı: kol bilinen bir poza yerleşir,
orada durur, kamera oradan bakar. Hareket hâlindeyken kare almak, uçtaki
kamerada görüntüyle pozun uyuşmaması demektir ve tespitler kayar.

Zincirin tamamı burada kapanır:

    tarama pozuna git → kare + kamera pozu (AYNI ANDA) → dedektör
    → eşleştirici (kimlik) → hedef listesi (karar)

Üst katman yalnız listeyi görür; hangi tarama pozunun işe yaradığını,
kaç poz denendiğini, oturtmanın neden reddedildiğini sonuç nesnesi taşır.
"""

from __future__ import annotations

import logging
from typing import Any

from common import ayarlar
from common import log as loglama
from driver.base import Poz, SurucuHatasi
from vision import eslestirici
from yetenek import hedefler as hedef_secici
from yetenek.hareket import git
from yetenek.hucre import Hucre
from yetenek.sonuclar import (
    SEBEP_HEDEF_YOK,
    SEBEP_OTURTMA_GECERSIZ,
    SEBEP_TAMAM,
    SEBEP_TESPIT_YOK,
    SEBEP_VARILAMADI,
    TaramaSonucu,
)

_kayitci = logging.getLogger(__name__)


def tara(hucre: Hucre, tara_cfg: dict[str, Any]) -> TaramaSonucu:
    """Tarama pozlarını sırayla dener, ilk başarılı sonucu döndürür.

    Birden çok poz denenmesinin sebebi tek bir bakış geometrisine körleşmemek:
    plaka kenara yakın düştüğünde ya da bir delik kolun gölgesinde kaldığında
    başka bir açıdan bakmak çözer. `ilk_basarili_yeter` kapatılırsa hepsi
    denenir ve en çok hedef üreten seçilir (çevrim süresi pahasına).
    """
    poz_adlari = list(ayarlar.al(tara_cfg, "tarama_pozlari"))
    ilk_yeter = bool(ayarlar.varsa(tara_cfg, "ilk_basarili_yeter", True))
    tanimli = {
        str(ayarlar.al(poz, "ad")): poz
        for poz in ayarlar.al(hucre.hucre_cfg, "tarama.pozlar")
    }

    baslangic_s = hucre.kol.durum_al().zaman_damgasi_s
    en_iyi: TaramaSonucu | None = None
    denenen = 0

    for ad in poz_adlari:
        if ad not in tanimli:
            raise SurucuHatasi(
                f"senaryoda tanimsiz tarama pozu: {ad!r} "
                f"(cell.yaml'da olanlar: {sorted(tanimli)})"
            )
        denenen += 1
        sonuc = _tek_pozda_tara(hucre, tanimli[ad], ad, denenen, baslangic_s)
        if sonuc.basarili and ilk_yeter:
            return sonuc
        if en_iyi is None or len(sonuc.hedefler) > len(en_iyi.hedefler):
            en_iyi = sonuc

    return en_iyi if en_iyi is not None else TaramaSonucu(False, SEBEP_VARILAMADI)


def _tek_pozda_tara(
    hucre: Hucre, tarama_pozu: dict, ad: str, denenen: int, baslangic_s: float
) -> TaramaSonucu:
    if not _tarama_pozuna_git(hucre, tarama_pozu):
        return TaramaSonucu(
            False, SEBEP_VARILAMADI, kullanilan_tarama_pozu=ad, denenen_poz_sayisi=denenen
        )

    bekleme_s = float(ayarlar.al(hucre.hucre_cfg, "tarama.bekleme_s"))
    if bekleme_s > 0.0:
        _bekle(hucre, bekleme_s)

    # Poz ve kare AYNI ANDA alınır; arası açılırsa dünya koordinatları kayar.
    kamera_pozu_dunyada = hucre.kamera.poz_al_dunyada()
    kare = hucre.kamera.kare_al()
    tespitler = hucre.dedektor.bul(kare, hucre.kamera.ic_parametreler(), kamera_pozu_dunyada)
    if not tespitler:
        return TaramaSonucu(
            False, SEBEP_TESPIT_YOK, kullanilan_tarama_pozu=ad, denenen_poz_sayisi=denenen,
            kare=kare, kamera_pozu_dunyada=kamera_pozu_dunyada,
        )

    oturtma = eslestirici.oturt(tespitler, hucre.model, hucre.vision_cfg)
    liste = hedef_secici.sec(oturtma, hucre.model, hucre.vision_cfg)
    sure_s = hucre.kol.durum_al().zaman_damgasi_s - baslangic_s

    if not liste.gecerli:
        return TaramaSonucu(
            False,
            SEBEP_OTURTMA_GECERSIZ,
            kullanilan_tarama_pozu=ad,
            denenen_poz_sayisi=denenen,
            oturtma=oturtma,
            sure_s=sure_s,
            kare=kare,
            kamera_pozu_dunyada=kamera_pozu_dunyada,
        )

    loglama.olay(
        _kayitci,
        "tarama_tamam",
        poz=ad,
        hedef=len(liste.hedefler),
        atlanan=len(liste.atlananlar),
        artik_mm=round(oturtma.artik_rms_m * 1000.0, 4),
    )
    return TaramaSonucu(
        basarili=bool(liste.hedefler),
        sebep=SEBEP_TAMAM if liste.hedefler else SEBEP_HEDEF_YOK,
        hedefler=liste.hedefler,
        atlananlar=liste.atlananlar,
        kullanilan_tarama_pozu=ad,
        denenen_poz_sayisi=denenen,
        oturtma=oturtma,
        sure_s=sure_s,
        kare=kare,
        kamera_pozu_dunyada=kamera_pozu_dunyada,
    )


def _tarama_pozuna_git(hucre: Hucre, tarama_pozu: dict) -> bool:
    """Kolu tarama pozuna götürür — önce başlangıç duruşundan geçerek.

    Ters kinematik yerel bir çözücüdür ve mevcut eklem durumundan tohumlanır;
    bir tarama pozundan diğerine doğrudan geçildiğinde bilek limite dayanıp
    çözüm bulunamayabiliyor (ölçüldü, config/cell.yaml'daki not). Bilinen bir
    duruştan gitmek diziyi belirlenimci kılar — aynı senaryo her koşuda aynı
    yolu izler, bu da ölçümün tekrarlanabilirliğinin şartıdır.
    """
    if not baslangic_durusuna_don(hucre):
        return False
    hedef = Poz.rpy_den(
        ayarlar.al(tarama_pozu, "konum_m"), ayarlar.al(tarama_pozu, "rpy_rad")
    )
    return git(hucre, hucre.tabandan_dunyaya(hedef)).basarili


def baslangic_durusuna_don(hucre: Hucre) -> bool:
    """Kolu ayardaki başlangıç eklem duruşuna götürür.

    Eklem uzayında gidilir: ters kinematik gerekmez, dolayısıyla çözümsüz
    kalma ihtimali yoktur. Bir çevrim bittiğinde ve hata sonrası toparlanmada
    dönülecek bilinen nokta budur.
    """
    try:
        hucre.kol.eklem_git(ayarlar.al(hucre.robot_cfg, "robot.baslangic_eklem_acilari_rad"))
        while not hucre.kol.bitti_mi():
            pass
    except SurucuHatasi as hatasi:
        loglama.uyari(
            _kayitci, "baslangic_durusuna_donulemedi", sebep=type(hatasi).__name__
        )
        return False
    return True


def _bekle(hucre: Hucre, sure_s: float) -> None:
    baslangic = hucre.kol.durum_al().zaman_damgasi_s
    while hucre.kol.durum_al().zaman_damgasi_s - baslangic < sure_s:
        hucre.kol.bitti_mi()
