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
from typing import Any, Optional

from common import ayarlar
from common import log as loglama
from driver.base import DurumKodu, IKCozumsuz, LimitIhlali, Poz, SurucuHatasi
from yetenek import bekleme
from yetenek import koruma as koruma_modulu
from yetenek.hucre import Hucre
from yetenek.kapi import Karar
from yetenek.sonuclar import (
    SEBEP_BASTIRMA_BUTCESI,
    SEBEP_CARPISMA_RISKI,
    SEBEP_IK_COZUMSUZ,
    SEBEP_KALKAMADI,
    SEBEP_LIMIT_IHLALI,
    SEBEP_OPERATOR_DURDURDU,
    SEBEP_SURUCU_HATASI,
    SEBEP_TAMAM,
    SEBEP_VARILAMADI,
    SEBEP_ZAMAN_ASIMI,
    DokunSonucu,
    GitSonucu,
)

_kayitci = logging.getLogger(__name__)


def git(
    hucre: Hucre,
    hedef_poz_dunyada: Poz,
    dogrusal: bool = False,
    izinli_delik: Optional["koruma_modulu.IzinliDelik"] = None,
) -> GitSonucu:
    """Ucu verilen poza götürür ve varışı doğrular.

    dogrusal=True ise uç düz çizgi izler (deliğe iniş gibi yaklaşmalarda).
    İstisna fırlatmaz: sürücünün üç ayrı hata yolu (IK çözümsüz, limit
    ihlali, zaman aşımı) sebebe çevrilir.

    KOMUT VERİLMEDEN ÖNCE YOL TARANIR (Faz 10 adım 3). Riskliyse kol hiç
    kıpırdamaz ve sebep `carpisma_riski` olur. `izinli_delik` yalnız
    `dokun` tarafından verilir: aletin plakaya girmesine izin verilen tek
    yer komutlanan hedef deliktir (yetenek/koruma.py).

    OPERATÖR HAREKETİN ORTASINDA DURDURABİLİR (Faz 11). İki yol var ve ikisi
    de aşağıdaki döngüde birleşiyor:

        duraklat → kol durur, operatör devam derse hareket YENİDEN KOMUTLANIR
        durdur   → kol durur, sebep `operator_durdurdu` ile başarısız dönülür

    Duraklamadan sonra koruma denetimi YENİDEN koşar ve bu bir ayrıntı değil:
    `dur()` komutu iptal ettiği için (driver/base.py) devam etmek kalan yolu
    baştan komutlamaktır, ve durulan noktadan hedefe olan doğru ilk taranan
    doğru DEĞİLDİR. İlk taramanın sonucuna güvenmek, taranmamış bir yolu
    taranmış saymak olurdu.
    """
    hedef_tabanda = hucre.dunyadan_tabana(hedef_poz_dunyada)
    baslangic_s = hucre.kol.durum_al().zaman_damgasi_s

    while True:
        engel = _koruma_denetimi(hucre, hedef_tabanda, dogrusal, izinli_delik)
        if engel is not None:
            loglama.uyari(
                _kayitci, "koruma_hareketi_reddetti",
                cift=engel.cift,
                bosluk_mm=round(engel.bosluk_m * 1000.0, 3),
                ara_nokta=engel.ara_nokta,
                dogrusal=dogrusal,
            )
            return _basarisiz(hucre, SEBEP_CARPISMA_RISKI, baslangic_s)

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
            karar = bekleme.hareket_bitene_kadar(hucre)
        except SurucuHatasi:
            return _basarisiz(hucre, SEBEP_SURUCU_HATASI, baslangic_s)

        if karar is Karar.DEVAM:
            break
        if karar is Karar.DURDUR or hucre.kapi.devam_bekle() is Karar.DURDUR:
            return _basarisiz(hucre, SEBEP_OPERATOR_DURDURDU, baslangic_s)

        loglama.olay(_kayitci, "hareket_yeniden_komutlaniyor", dogrusal=dogrusal)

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


def dokun(
    hucre: Hucre, model_adi: str, hedef_poz_dunyada: Poz, dokun_cfg: dict[str, Any]
) -> DokunSonucu:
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

    # Aletin plakaya girmesine izin verilen TEK yer bu deliktir. Üç hareketin
    # üçüne de verilir: yaklaşırken ve kalkarken de alet plakanın başka bir
    # yerine dalmamalıdır.
    izinli_delik = _izinli_delik(hucre, model_adi)

    yaklasma_sonucu = git(hucre, yaklasma, izinli_delik=izinli_delik)
    if not yaklasma_sonucu.basarili:
        return _dokun_basarisiz(hucre, model_adi, inis, yaklasma_sonucu.sebep, baslangic_s)

    inis_sonucu = git(hucre, inis, dogrusal=True, izinli_delik=izinli_delik)
    if not inis_sonucu.basarili:
        # Kol iniş yolunun ortasında kalmış olabilir; yaklaşmaya geri çekilir.
        _guvenli_yukseklige_cek(hucre, yaklasma)
        return _dokun_basarisiz(hucre, model_adi, inis, inis_sonucu.sebep, baslangic_s)

    # Temas anı: uç aşağıdayken FİİLİ poz okunur. Ölçülen sayı budur.
    uc_pozu = hucre.uc_pozu_dunyada()
    sapma_m = _yatay_uzaklik_m(uc_pozu, inis)
    dikey_sapma_m = _dikey_fark_m(uc_pozu, inis)

    # BASTIRMA BÜTÇESİ. Koruma bunu önceden göremez: bastırma hareket
    # SIRASINDA oluşur ve kolun komutunu aşmasıdır. Ek yoklama maliyeti yok —
    # dikey sapma zaten yukarıda okundu. Aşılırsa dokunuş başarısız sayılır ve
    # kol güvenli yüksekliğe çekilir; bir sonraki deliğe sessizce geçilmez.
    butce_m = _bastirma_butcesi_m(hucre)
    if butce_m is not None and dikey_sapma_m < -butce_m:
        loglama.uyari(
            _kayitci, "bastirma_butcesi_asildi",
            delik=model_adi,
            bastirma_mm=round(-dikey_sapma_m * 1000.0, 3),
            butce_mm=round(butce_m * 1000.0, 3),
        )
        _guvenli_yukseklige_cek(hucre, yaklasma)
        return DokunSonucu(
            basarili=False,
            sebep=SEBEP_BASTIRMA_BUTCESI,
            model_adi=model_adi,
            hedef_poz_dunyada=inis,
            uc_pozu_dunyada=uc_pozu,
            sapma_m=sapma_m,
            dikey_sapma_m=dikey_sapma_m,
            sure_s=hucre.kol.durum_al().zaman_damgasi_s - baslangic_s,
        )

    if temas_bekleme_s > 0.0:
        if bekleme.sure_bekle(hucre, temas_bekleme_s) is not Karar.DEVAM:
            # UÇ PLAKANIN İÇİNDEYKEN DURDURULDU. Ölçüm alınmaz ve kol
            # güvenli yüksekliğe ÇEKİLİR: bırakılırsa alet delikte kalır,
            # sonraki tur oradan başlar ve tek durdurma bütün çevrimi
            # götürür (bu fonksiyonun docstring'indeki gerekçe).
            #
            # Çekme hareketi de yoklanır, yani operatör tuşu basılı
            # tutuyorsa o da durur. Doğrusu budur: kolun kıpırdamamasını
            # isteyen operatörün kararı, kurtarma girişiminden önce gelir.
            # Çekilemezse `_guvenli_yukseklige_cek` loga yazar.
            _guvenli_yukseklige_cek(hucre, yaklasma)
            return _dokun_basarisiz(
                hucre, model_adi, yaklasma, SEBEP_OPERATOR_DURDURDU, baslangic_s
            )

    kalkis_sonucu = git(hucre, yaklasma, dogrusal=True, izinli_delik=izinli_delik)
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


def _koruma_denetimi(
    hucre: Hucre,
    hedef_tabanda: Poz,
    dogrusal: bool,
    izinli_delik: Optional["koruma_modulu.IzinliDelik"],
) -> Optional["koruma_modulu.KorumaSonucu"]:
    """Yolu komut verilmeden önce tarar. Risk yoksa None döner.

    IK ÇÖZÜLEMEZSE KORUMA SUSAR ve None döner: o hatayı sürücü kendi
    kelimeleriyle bildirecek (`ik_cozumsuz`). Korumanın çözümsüz bir hedefi
    "çarpışma riski" diye raporlaması, sebebi yanlış adlandırmak olurdu.

    Duruşlar SÜRÜCÜNÜN çözücüsünden alınır (koruma kendi IK'ini yazmaz);
    doğrusal harekette yol, sürücünün komutladığı düz çizginin aynı adımla
    örneklenmiş hâlidir. Yönelim hedefinkinde tutulur: `dokun` üç hareketin
    üçünde de aynı yönelimi kullanır (yaklaşma, iniş, kalkış), yani çizgi
    boyunca yönelim zaten sabittir.
    """
    koruma = hucre.koruma
    if koruma is None:
        return None

    durum = hucre.kol.durum_al()
    baslangic_acilari = durum.eklem_acilari_rad
    hedef_acilar = koruma_modulu.hedef_durusu(
        hucre.kol, hedef_tabanda, baslangic_acilari
    )
    if hedef_acilar is None:
        return None

    if not dogrusal:
        duruslar = koruma.eklem_yolu(baslangic_acilari, hedef_acilar)
    else:
        duruslar = _dogrusal_duruslar(
            hucre, durum.uc_pozu_robot_tabaninda, hedef_tabanda, baslangic_acilari
        )
        if duruslar is None:
            return None

    sonuc = koruma.denetle(duruslar, izinli_delik)
    return None if sonuc.guvenli else sonuc


def _dogrusal_duruslar(
    hucre: Hucre,
    baslangic_tabanda: Poz,
    hedef_tabanda: Poz,
    tohum: Any,
) -> Optional[list[tuple[float, ...]]]:
    """Düz çizginin ara noktalarını eklem duruşlarına çevirir.

    Adım, sürücünün kendi `dogrusal_adim_m`'i ile aynıdır — koruma başka bir
    sıklıkla tararsa, sürücünün geçtiği bir noktayı atlayabilir.

    Bir ara nokta çözülemezse None döner ve koruma susar: hareketi sürücü
    zaten `ik_cozumsuz` ile düşürecektir.
    """
    adim_m = float(ayarlar.al(hucre.robot_cfg, "hareket.dogrusal_adim_m"))
    baslangic = baslangic_tabanda.konum_m
    hedef = hedef_tabanda.konum_m
    uzunluk = math.dist(baslangic, hedef)
    sayi = max(2, int(math.ceil(uzunluk / adim_m)) + 1)

    duruslar: list[tuple[float, ...]] = []
    onceki = tohum
    for adim in range(sayi):
        oran = adim / (sayi - 1)
        ara = Poz(
            konum_m=tuple(
                b + (h - b) * oran for b, h in zip(baslangic, hedef)
            ),
            yonelim_quat=hedef_tabanda.yonelim_quat,
        )
        cozum = koruma_modulu.hedef_durusu(hucre.kol, ara, onceki)
        if cozum is None:
            return None
        duruslar.append(cozum)
        onceki = cozum
    return duruslar


def _izinli_delik(hucre: Hucre, model_adi: str) -> Optional["koruma_modulu.IzinliDelik"]:
    """Hedef deliğin izin silindiri — koruma için.

    Silindiri koruma kendisi kurar ve merkezini OTURTMADAN alır, buradan
    verilen hedeften değil: hedefe göre kurulsaydı muafiyet hedefle birlikte
    kayardı (yetenek/koruma.py, `izinli_delik`).
    """
    if hucre.koruma is None:
        return None
    carpisma_cfg = ayarlar.varsa(hucre.robot_cfg, "carpisma")
    if carpisma_cfg is None:
        return None
    return hucre.koruma.izinli_delik(
        model_adi, float(ayarlar.varsa(carpisma_cfg, "oturtma_payi_m", 0.0))
    )


def _bastirma_butcesi_m(hucre: Hucre) -> Optional[float]:
    """Bastırma bütçesi — ayarda yoksa kontrol yapılmaz (None)."""
    carpisma_cfg = ayarlar.varsa(hucre.robot_cfg, "carpisma")
    if carpisma_cfg is None:
        return None
    butce = ayarlar.varsa(carpisma_cfg, "bastirma_butcesi_m")
    return float(butce) if butce is not None else None



def uc_yonelimi(hedef: Poz, taban_dunyada: Poz, dokun_cfg: dict[str, Any]) -> Poz:
    """Ucun yönelimini belirler: aşağı bakar, yaw kolun uzanma yönünde.

    Roll/pitch ayardan gelir (yatay plakada roll=pi, yani uç dik aşağı).
    Yaw hesaplanır çünkü uç kendi ekseni etrafında simetriktir — o serbestlik
    derecesi ters kinematiği rahatlatmak için kullanılır.

    EĞİK PARÇADA bu yetmez: o zaman roll/pitch delik ekseninden türetilmeli.
    Bugünkü parça yatay, ayar da öyle söylüyor; varsayım ayarda görünür
    durduğu için değiştiği gün burası kod değil ayar değişikliğidir.

    NEDEN AÇIK (alt çizgisiz): bu kural artık çevrimin dışından da soruluyor.
    `app/tork_olcum.py` J2 torkunu görev duruşlarında ölçerken kolun o hedefe
    HANGİ duruşla gideceğini bilmek zorunda — kamera braketi alet ekseninin
    70 mm yanında olduğu için yaw, braketin moment kolunu doğrudan döndürür.
    Kuralın ikinci bir kopyası yazılsaydı sessizce ayrışırdı: ölçüm bir duruşu,
    çevrim başkasını kullanırdı ve fark yalnız sayılarda görünürdü.
    """
    roll, pitch = ayarlar.al(dokun_cfg, "uc_roll_pitch_rad")
    if not bool(ayarlar.varsa(dokun_cfg, "yaw_otomatik", True)):
        return hedef

    yaw = math.atan2(
        hedef.konum_m[1] - taban_dunyada.konum_m[1],
        hedef.konum_m[0] - taban_dunyada.konum_m[0],
    )
    return Poz.rpy_den(hedef.konum_m, [float(roll), float(pitch), yaw])


def _uc_yonelimini_hizala(hucre: Hucre, hedef: Poz, dokun_cfg: dict[str, Any]) -> Poz:
    return uc_yonelimi(hedef, hucre.robot_tabani_dunyada(), dokun_cfg)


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
