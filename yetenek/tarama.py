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
from vision.tani import TaniVerebilen
from yetenek import bekleme
from yetenek import hedefler as hedef_secici
from yetenek.hareket import git
from yetenek.hucre import Hucre
from yetenek.kapi import Karar
from yetenek.sonuclar import (
    SEBEP_HEDEF_YOK,
    SEBEP_OPERATOR_DURDURDU,
    SEBEP_OTURTMA_GECERSIZ,
    SEBEP_SURUCU_HATASI,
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
        if sonuc.sebep == SEBEP_OPERATOR_DURDURDU:
            # Sıradaki poz DENENMEZ: operatör durdurduysa başka bir açıdan
            # bakmak da bir harekettir ve o da durdurulmuş sayılır.
            return sonuc
        if en_iyi is None or len(sonuc.hedefler) > len(en_iyi.hedefler):
            en_iyi = sonuc

    return en_iyi if en_iyi is not None else TaramaSonucu(False, SEBEP_VARILAMADI)


def _tek_pozda_tara(
    hucre: Hucre, tarama_pozu: dict, ad: str, denenen: int, baslangic_s: float
) -> TaramaSonucu:
    varis_sebebi = tarama_pozuna_git(hucre, tarama_pozu)
    if varis_sebebi != SEBEP_TAMAM:
        return TaramaSonucu(
            False, varis_sebebi, kullanilan_tarama_pozu=ad, denenen_poz_sayisi=denenen
        )

    bekleme_s = float(ayarlar.al(hucre.hucre_cfg, "tarama.bekleme_s"))
    if bekleme_s > 0.0:
        if bekleme.sure_bekle(hucre, bekleme_s) is not Karar.DEVAM:
            # Durulum beklemesi kesildi: kare alınmaz. Alınsaydı kol daha
            # titrerken çekilmiş bir kareden hedef üretilirdi.
            return TaramaSonucu(
                False,
                SEBEP_OPERATOR_DURDURDU,
                kullanilan_tarama_pozu=ad,
                denenen_poz_sayisi=denenen,
            )

    # Poz ve kare AYNI ANDA alınır; arası açılırsa dünya koordinatları kayar.
    kamera_pozu_dunyada = hucre.kamera.poz_al_dunyada()
    kare = hucre.kamera.kare_al()
    tespitler, tani = _bul(hucre, kare, kamera_pozu_dunyada)
    if not tespitler:
        return TaramaSonucu(
            False, SEBEP_TESPIT_YOK, kullanilan_tarama_pozu=ad, denenen_poz_sayisi=denenen,
            kare=kare, kamera_pozu_dunyada=kamera_pozu_dunyada, tani=tani,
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
            tani=tani,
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
        tani=tani,
    )


def _bul(hucre: Hucre, kare, kamera_pozu_dunyada: Poz):
    """Tespitleri ve -- dedektör verebiliyorsa -- o karenin tanısını alır.

    Tanı İSTEĞE BAĞLI bir yetenektir ve bu bilinçli: "yüzey parlaklığı" ya
    da "doygunluk oranı" klasik eşiklemeye özgü kavramlardır, öğrenme
    tabanlı bir dedektörde karşılıkları yoktur (vision/tani.py:111-116).
    Zorunlu bir metot onu bu sayıları UYDURMAYA zorlardı. Çağıran soruyor,
    yoksa tanısız çalışıyor.

    `TaniVerebilen` `runtime_checkable` olduğu için `isinstance` yalnız
    metot VARLIĞINA bakar; belgelenen kullanım da bu.

    ÜRETİM DEDEKTÖRÜNDE İKİ YOL AYNI KODDUR: `PlakaDedektoru.bul`
    (plaka_dedektoru.py:137) gövdesi `return self.bul_ve_tani(...)[0]`.
    Yani bu değişiklik §3 rakamlarını kıpırdatamaz ve
    tests/test_dedektor_sentetik.py:480 iki yolun float eşitliğini zaten
    koruyor. Kıpırdarsa dedektörde bir ayrışma var demektir.
    """
    ic_parametreler = hucre.kamera.ic_parametreler()
    if isinstance(hucre.dedektor, TaniVerebilen):
        tespitler, tani = hucre.dedektor.bul_ve_tani(
            kare, ic_parametreler, kamera_pozu_dunyada
        )
        return list(tespitler), tani
    return hucre.dedektor.bul(kare, ic_parametreler, kamera_pozu_dunyada), None


def tarama_pozuna_git(hucre: Hucre, tarama_pozu: dict) -> str:
    """Kolu tarama pozuna götürür — önce başlangıç duruşundan geçerek.

    Başarılıysa `tamam`, değilse başarısızlık SEBEBİ döner. Sebep taşınmak
    zorunda: operatör durdurması ile erişilemeyen bir poz aynı şey değildir
    ve ikincisinde sıradaki tarama pozu denenir, birincisinde denenmez.

    **PUBLIC, çünkü ikinci tüketicisi var** (Faz 18 PR 5): öğretme yeteneği
    de aynı pozlara aynı şekilde gidiyor ve bugüne kadar bunun bir KOPYASINI
    taşıyordu. Kopya, öğretme yolunda operatör durdurmasını bool'a düşürüp
    sürücü arızasından ayırt edilemez kılmıştı. Tek fonksiyon = tek sözleşme.

    Ters kinematik yerel bir çözücüdür ve mevcut eklem durumundan tohumlanır;
    bir tarama pozundan diğerine doğrudan geçildiğinde bilek limite dayanıp
    çözüm bulunamayabiliyor (ölçüldü, config/cell.yaml'daki not). Bilinen bir
    duruştan gitmek diziyi belirlenimci kılar — aynı senaryo her koşuda aynı
    yolu izler, bu da ölçümün tekrarlanabilirliğinin şartıdır.
    """
    donus_sebebi = baslangic_durusuna_don(hucre)
    if donus_sebebi != SEBEP_TAMAM:
        return donus_sebebi
    hedef = Poz.rpy_den(
        ayarlar.al(tarama_pozu, "konum_m"), ayarlar.al(tarama_pozu, "rpy_rad")
    )
    sonuc = git(hucre, hucre.tabandan_dunyaya(hedef))
    return SEBEP_TAMAM if sonuc.basarili else sonuc.sebep


def baslangic_durusuna_don(hucre: Hucre) -> str:
    """Kolu ayardaki başlangıç eklem duruşuna götürür.

    Eklem uzayında gidilir: ters kinematik gerekmez, dolayısıyla çözümsüz
    kalma ihtimali yoktur. Bir çevrim bittiğinde ve hata sonrası toparlanmada
    dönülecek bilinen nokta budur.

    **BOOL DEĞİL SEBEP DÖNER** (Faz 11). Başarılıysa `tamam`. `if not ...`
    biçiminde çağrılırsa hiçbir hata yakalanmaz — her sebep dolu bir metindir
    ve doğrudur. Sebep bool'un yerine geçti çünkü operatör durdurması ile
    sürücü hatası aynı şey değildir: birincisi bir karar, ikincisi bir arıza.
    """
    try:
        hedef_acilar = ayarlar.al(hucre.robot_cfg, "robot.baslangic_eklem_acilari_rad")
        while True:
            hucre.kol.eklem_git(hedef_acilar)
            karar = bekleme.hareket_bitene_kadar(hucre)
            if karar is Karar.DEVAM:
                break
            # Eklem uzayında gidiliyor: yeniden komutlamak için koruma
            # denetimine gerek yok, çünkü hedef duruş sabit ve bilinen
            # noktadır — git() ile aradaki fark budur.
            if karar is Karar.DURDUR or hucre.kapi.devam_bekle() is Karar.DURDUR:
                loglama.uyari(_kayitci, "baslangica_donus_durduruldu")
                return SEBEP_OPERATOR_DURDURDU
    except SurucuHatasi as hatasi:
        loglama.uyari(
            _kayitci, "baslangic_durusuna_donulemedi", sebep=type(hatasi).__name__
        )
        return SEBEP_SURUCU_HATASI
    return SEBEP_TAMAM

