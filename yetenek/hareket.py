"""Hareket yetenekleri: git ve dokun.

Bu iki fonksiyon, uygulama kodunun sürücüyle olan bütün temasını üstlenir.
Senaryo "şu deliğe dokun" der; poza gitme, bekleme, durum yoklama, hata
durumunda kolu güvenli yüksekliğe çekme buraya kapanır.

**Yaw neden burada hesaplanıyor:** ters kinematik yerel bir çözücüdür ve
mevcut eklem durumundan tohumlanır. Uç yönelimi kolun uzanma yönüyle
hizalanmazsa bilek ekseni limite dayanır ve çözüm bulunamaz — bu ölçülmüş
bir davranıştır (config/cell.yaml ve app/demo.py yorumlarına bakınız) ve
gerçek kolda da aynen olur, çalışma alanının gerçeğidir. demo.py her poz
için yaw'ı elle yazıyordu; senaryoda hedefler görüntüden geldiği için elle
yazmak mümkün değil, hesaplanmak zorunda.
"""

from __future__ import annotations

import logging
import math
from typing import Any

from common import ayarlar
from common import log as loglama
from driver.base import DurumKodu, IKCozumsuz, LimitIhlali, Poz, SurucuHatasi
from yetenek.hucre import Hucre
from yetenek.sonuclar import (
    SEBEP_IK_COZUMSUZ,
    SEBEP_KALKAMADI,
    SEBEP_LIMIT_IHLALI,
    SEBEP_SURUCU_HATASI,
    SEBEP_TAMAM,
    SEBEP_VARILAMADI,
    SEBEP_ZAMAN_ASIMI,
    DokunSonucu,
    GitSonucu,
)

_kayitci = logging.getLogger(__name__)


def git(hucre: Hucre, hedef_poz_dunyada: Poz, dogrusal: bool = False) -> GitSonucu:
    """Ucu verilen poza götürür ve varışı doğrular.

    dogrusal=True ise uç düz çizgi izler (deliğe iniş gibi yaklaşmalarda).
    İstisna fırlatmaz: sürücünün üç ayrı hata yolu (IK çözümsüz, limit
    ihlali, zaman aşımı) sebebe çevrilir.
    """
    hedef_tabanda = hucre.dunyadan_tabana(hedef_poz_dunyada)
    baslangic_s = hucre.kol.durum_al().zaman_damgasi_s

    try:
        if dogrusal:
            hucre.kol.dogrusal_git(hedef_tabanda)
        else:
            hucre.kol.poz_git(hedef_tabanda)
    except IKCozumsuz:
        return _basarisiz(hucre, SEBEP_IK_COZUMSUZ, baslangic_s)
    except LimitIhlali:
        return _basarisiz(hucre, SEBEP_LIMIT_IHLALI, baslangic_s)
    except SurucuHatasi:
        return _basarisiz(hucre, SEBEP_SURUCU_HATASI, baslangic_s)

    try:
        while not hucre.kol.bitti_mi():
            pass
    except SurucuHatasi:
        return _basarisiz(hucre, SEBEP_SURUCU_HATASI, baslangic_s)

    durum = hucre.kol.durum_al()
    if durum.durum is not DurumKodu.HAZIR:
        # bitti_mi() "hedefe varıldı" demez, "hareket bitti" der. Zaman aşımı
        # ve IK başarısızlığı da hareketi bitirir; ayrımı durum yapar.
        sebep = SEBEP_ZAMAN_ASIMI if durum.durum is DurumKodu.HATA else SEBEP_VARILAMADI
        return _basarisiz(hucre, sebep, baslangic_s)

    return GitSonucu(
        basarili=True,
        sebep=SEBEP_TAMAM,
        varilan_poz_dunyada=hucre.uc_pozu_dunyada(),
        sure_s=durum.zaman_damgasi_s - baslangic_s,
    )


def dokun(hucre: Hucre, model_adi: str, hedef_poz_dunyada: Poz, dokun_cfg: dict[str, Any]) -> DokunSonucu:
    """Deliğin üstüne gider, iner, temas eder, kalkar.

    Üç aşama: yaklaşma (serbest yol) → iniş (düz çizgi) → kalkış (düz çizgi).
    İniş ve kalkışın düz çizgi olması şart: serbest yolda uç deliğin içinden
    ya da plakanın üstünden geçebilir.

    Herhangi bir aşama başarısız olursa kol **güvenli yüksekliğe çekilir**.
    Bu olmazsa kol deliğin içinde takılı kalır ve sonraki hedef denemesi de
    düşer — tek bir hata bütün çevrimi götürür.
    """
    yaklasma_yuksekligi_m = float(ayarlar.al(dokun_cfg, "yaklasma_yuksekligi_m"))
    inis_derinligi_m = float(ayarlar.al(dokun_cfg, "inis_derinligi_m"))
    temas_bekleme_s = float(ayarlar.varsa(dokun_cfg, "temas_bekleme_s", 0.0))

    hizalanmis = _uc_yonelimini_hizala(hucre, hedef_poz_dunyada, dokun_cfg)
    yaklasma = _yuksekligi_degistir(hizalanmis, yaklasma_yuksekligi_m)
    inis = _yuksekligi_degistir(hizalanmis, -inis_derinligi_m)
    baslangic_s = hucre.kol.durum_al().zaman_damgasi_s

    yaklasma_sonucu = git(hucre, yaklasma)
    if not yaklasma_sonucu.basarili:
        return _dokun_basarisiz(hucre, model_adi, inis, yaklasma_sonucu.sebep, baslangic_s)

    inis_sonucu = git(hucre, inis, dogrusal=True)
    if not inis_sonucu.basarili:
        # Kol iniş yolunun ortasında kalmış olabilir; yaklaşmaya geri çekilir.
        _guvenli_yukseklige_cek(hucre, yaklasma)
        return _dokun_basarisiz(hucre, model_adi, inis, inis_sonucu.sebep, baslangic_s)

    # Temas anı: uç aşağıdayken FİİLİ poz okunur. Ölçülen sayı budur.
    uc_pozu = hucre.uc_pozu_dunyada()
    sapma_m = _yatay_uzaklik_m(uc_pozu, inis)
    dikey_sapma_m = _dikey_fark_m(uc_pozu, inis)

    if temas_bekleme_s > 0.0:
        _bekle(hucre, temas_bekleme_s)

    kalkis_sonucu = git(hucre, yaklasma, dogrusal=True)
    if not kalkis_sonucu.basarili:
        _guvenli_yukseklige_cek(hucre, yaklasma)
        return DokunSonucu(
            basarili=False,
            sebep=SEBEP_KALKAMADI,
            model_adi=model_adi,
            hedef_poz_dunyada=inis,
            uc_pozu_dunyada=uc_pozu,
            sapma_m=sapma_m,
            dikey_sapma_m=dikey_sapma_m,
            sure_s=hucre.kol.durum_al().zaman_damgasi_s - baslangic_s,
        )

    return DokunSonucu(
        basarili=True,
        sebep=SEBEP_TAMAM,
        model_adi=model_adi,
        hedef_poz_dunyada=inis,
        uc_pozu_dunyada=uc_pozu,
        sapma_m=sapma_m,
        dikey_sapma_m=dikey_sapma_m,
        sure_s=hucre.kol.durum_al().zaman_damgasi_s - baslangic_s,
    )


# --- yardımcılar ---------------------------------------------------------


def _uc_yonelimini_hizala(hucre: Hucre, hedef: Poz, dokun_cfg: dict[str, Any]) -> Poz:
    """Ucun yönelimini belirler: aşağı bakar, yaw kolun uzanma yönünde.

    Roll/pitch ayardan gelir (yatay plakada roll=pi, yani uç dik aşağı).
    Yaw hesaplanır çünkü uç kendi ekseni etrafında simetriktir — o serbestlik
    derecesi ters kinematiği rahatlatmak için kullanılır.

    EĞİK PARÇADA bu yetmez: o zaman roll/pitch delik ekseninden türetilmeli.
    Bugünkü parça yatay, ayar da öyle söylüyor; varsayım ayarda görünür
    durduğu için değiştiği gün burası kod değil ayar değişikliğidir.
    """
    roll, pitch = ayarlar.al(dokun_cfg, "uc_roll_pitch_rad")
    if not bool(ayarlar.varsa(dokun_cfg, "yaw_otomatik", True)):
        return hedef

    taban = hucre.robot_tabani_dunyada()
    yaw = math.atan2(
        hedef.konum_m[1] - taban.konum_m[1],
        hedef.konum_m[0] - taban.konum_m[0],
    )
    return Poz.rpy_den(hedef.konum_m, [float(roll), float(pitch), yaw])


def _yuksekligi_degistir(poz: Poz, delta_z_m: float) -> Poz:
    return Poz(
        konum_m=(poz.konum_m[0], poz.konum_m[1], poz.konum_m[2] + delta_z_m),
        yonelim_quat=poz.yonelim_quat,
    )


def _yatay_uzaklik_m(sol: Poz, sag: Poz) -> float:
    """Yalnız x-y. Dikey bileşen buraya KARIŞTIRILMAZ: delik ağzının z'si
    ölçülen değil bilinen bir büyüklüktür (yüzey yüksekliği), o yüzden yatay
    sapma görüntü+kol doğruluğunun ölçüsüdür.

    DİKKAT — bu gerekçe HEDEFİN z'si içindir, kolun VARDIĞI z'nin hatası
    için değil. İkisi ayrı şeylerdir ve ikincisi 2026-09-06'ya kadar hiç
    ölçülmedi. Ölçülünce en derin bastırma 3.124 mm çıktı, yani buradaki
    yatay sayının altı katı. Dikey bileşen artık _dikey_fark_m ile ayrıca
    taşınıyor; bu fonksiyon §3'ün geçmişiyle karşılaştırılabilirlik için
    olduğu gibi bırakıldı."""
    return math.dist(sol.konum_m[:2], sag.konum_m[:2])


def _dikey_fark_m(uc_pozu: Poz, hedef: Poz) -> float:
    """Ucun komutlanan düzleme göre İŞARETLİ dikey konumu.

    negatif = düzlemin altında (bastırma) · pozitif = üstünde (değmemiş).
    İşaret bilerek korunuyor; gerekçesi yetenek/sonuclar.py DokunSonucu.
    """
    return uc_pozu.konum_m[2] - hedef.konum_m[2]


def _bekle(hucre: Hucre, sure_s: float) -> None:
    """Sürücünün kendi zaman tabanında bekler — duvar saatinde değil.

    Simülasyon gerçek zamansız koştuğunda time.sleep() saatlerce beklemek
    ya da hiç beklememek anlamına gelirdi.
    """
    baslangic = hucre.kol.durum_al().zaman_damgasi_s
    while hucre.kol.durum_al().zaman_damgasi_s - baslangic < sure_s:
        hucre.kol.bitti_mi()


def _guvenli_yukseklige_cek(hucre: Hucre, guvenli_poz: Poz) -> None:
    """Hata sonrası kolu deliğin üstüne çeker. Başarısız olursa sessiz kalır.

    Buradaki hata bilerek yutulur: zaten bir hata yönetimi içindeyiz ve
    kurtarma girişiminin kendisi çevrimi düşürmemeli. Loga yazılır.
    """
    try:
        sonuc = git(hucre, guvenli_poz)
        if not sonuc.basarili:
            loglama.uyari(_kayitci, "guvenli_yukseklige_cekilemedi", sebep=sonuc.sebep)
    except SurucuHatasi as hatasi:
        loglama.uyari(_kayitci, "guvenli_yukseklige_cekilemedi", sebep=type(hatasi).__name__)


def _basarisiz(hucre: Hucre, sebep: str, baslangic_s: float) -> GitSonucu:
    loglama.uyari(_kayitci, "git_basarisiz", sebep=sebep)
    return GitSonucu(
        basarili=False,
        sebep=sebep,
        varilan_poz_dunyada=hucre.uc_pozu_dunyada(),
        sure_s=hucre.kol.durum_al().zaman_damgasi_s - baslangic_s,
    )


def _dokun_basarisiz(
    hucre: Hucre, model_adi: str, hedef: Poz, sebep: str, baslangic_s: float
) -> DokunSonucu:
    loglama.uyari(_kayitci, "dokun_basarisiz", delik=model_adi, sebep=sebep)
    return DokunSonucu(
        basarili=False,
        sebep=sebep,
        model_adi=model_adi,
        hedef_poz_dunyada=hedef,
        uc_pozu_dunyada=hucre.uc_pozu_dunyada(),
        sure_s=hucre.kol.durum_al().zaman_damgasi_s - baslangic_s,
    )
