"""Yeteneklerin döndürdüğü sonuç nesneleri ve başarısızlık sebepleri.

Yetenekler istisna fırlatmaz. Sanayi yazılımında bir deliğin başarısız
olması olağan bir olaydır, olağanüstü değil: kol atlar, sayar, devam eder.
İstisna fırlatmak çağıranı try/except'e boğar ve "kaç delik neden atlandı"
sorusunu cevapsız bırakır.

Sebep sabitleri operatör ekranına ve loga aynen çıkar (PROJE.md §2 madde 7:
"atlanan ve sebebi").
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

from driver.base import Pose

# --- başarısızlık sebepleri ---------------------------------------------

REASON_OK = "tamam"
REASON_IK_UNSOLVABLE = "ik_cozumsuz"
REASON_LIMIT_VIOLATION = "limit_ihlali"
REASON_TIMEOUT = "zaman_asimi"
REASON_DRIVER_ERROR = "surucu_hatasi"
REASON_NOT_REACHED = "varilamadi"
REASON_NO_DETECTION = "tespit_yok"
REASON_INVALID_FIT = "oturtma_gecersiz"
REASON_NO_TARGET = "hedef_yok"
REASON_COULD_NOT_RETRACT = "kalkamadi"

# Koruma (Faz 10 adım 3) hareketi BAŞLAMADAN reddetti: taranan yolun bir ara
# noktasında bir çift, payın altına iniyordu. Kol hiç kıpırdamadı.
REASON_COLLISION_RISK = "carpisma_riski"

# Operatör hareketin ORTASINDA durdurdu (Faz 11). Bir arıza değil bir
# KARARDIR ve öyle raporlanır: kol durduruldu, alet güvenli yüksekliğe
# çekildi, tur orada bitti. `atla_devam_et` bu sebepte uygulanmaz — operatör
# durdurduktan sonra bir sonraki deliğe gitmek tuşun anlamını yok ederdi
# (skills/tour.py).
REASON_OPERATOR_STOPPED = "operator_durdurdu"

# Uç plakaya bütçeden fazla bastırdı. Koruma bunu ÖNCEDEN göremez (bastırma
# hareket sırasında oluşur); iniş bittikten sonra ölçülen dikey sapma
# bütçeyle karşılaştırılır. Bir sonraki deliğe geçmeden görünür olsun diye.
REASON_PRESS_BUDGET = "bastirma_butcesi_asildi"


@dataclass(frozen=True)
class MoveResult:
    """Bir noktaya gitme girişiminin sonucu.

    varilan_poz_dunyada: kolun FİİLEN durduğu yer — komutlanan hedef değil.
        İkisinin farkı kol doğruluğudur ve ölçülen şey odur.
    sure_s: sürücünün kendi zaman tabanında geçen süre (sim zamanı ya da
        kontrol kartı zamanı); duvar saati değildir.
    """

    success: bool
    reason: str
    reached_pose_in_world: Optional[Pose] = None
    duration_s: float = 0.0


@dataclass(frozen=True)
class TouchResult:
    """Bir deliğe inip kalkma girişiminin sonucu — birincil ölçütün kaynağı.

    sapma_m: uç indiğinde komutlanan hedeften YATAY uzaklık. PROJE.md §3'ün
        birincil ölçütünün KOL bileşenidir. Gerçek delik merkezine olan
        uzaklık (toplam sapma) burada hesaplanamaz: yetenek katmanı gerçek
        değerleri bilmez ve bilmemelidir — o ölçüm app/scenario.py'nin işidir.

    dikey_sapma_m: aynı anın DİKEY bileşeni. **İŞARETLİ ve öyle kalmalı:**

            negatif  uç komutlanan düzlemin ALTINDA — plakaya bastırıyor
            pozitif  uç düzlemin ÜSTÜNDE — hedefe hiç değmemiş

        İkisi bambaşka arızalardır. Bastırma gerçek hücrede kolu eğer, plakayı
        kaydırır ya da motoru kilitler; değmemek ise işin yapılmadığı anlamına
        gelir. Mutlak değer alınırsa bu ayrım kaybolur ve iki arıza tek sayıda
        birbirini götürür — bu yüzden `abs()` uygulanmaz.

        AYRI ALAN OLMASININ SEBEBİ: `sapma_m` yatay kalmak zorunda. §3'teki
        bütün geçmiş ölçümler yataydır ve ölçüt değiştirilirse hiçbiri
        eskisiyle karşılaştırılamaz. Dikey bileşen bu yüzden yerine değil
        YANINA konuyor (PROJE.md §14).

        Bu bileşen 2026-09-06'ya kadar HİÇ ÖLÇÜLMEMİŞTİ ve ölçüldüğünde
        en derin bastırma 3.124 mm çıktı — en kötü yatay kol bileşeninin
        (0.488 mm) altı katı. Temas kuvvetini belirleyen bileşen budur.
    """

    success: bool
    reason: str
    model_name: str = ""
    target_pose_in_world: Optional[Pose] = None
    tip_pose_in_world: Optional[Pose] = None
    error_m: float = 0.0
    vertical_error_m: float = 0.0
    duration_s: float = 0.0


@dataclass(frozen=True)
class ScanResult:
    """Bir tarama turunun sonucu: hedef listesi ve nasıl elde edildiği.

    kare / kamera_pozu_dunyada: kararın çıktığı GÖRÜNTÜ ve o anki kamera pozu.
        Sunum verisi değil, kararın girdisidir — "sistem neye bakarak böyle
        dedi" sorusunun cevabı. Operatör ekranı tespitleri bu karenin üstüne
        çizer (app/screen.py) ve bir sapma büyüdüğünde bakılacak ilk yer
        burasıdır.

        Karar bunlardan TÜREMEZ: hedefler ve oturtma zaten hesaplanmıştır,
        bu ikisi yalnızca beraberinde taşınır. İkisi de None olabilir —
        tarama poza hiç gidemediyse ortada kare de yoktur.

    tani: o karenin teşhis sayıları (vision/diagnostics.py `Tani`) — `kare` ile
        aynı sınıftan bir YOLCU, karara girmez. Dedektörün tanı üretmesi
        İSTEĞE BAĞLI bir yetenektir (`TaniVerebilen`), o yüzden None
        olabilir ve olması olağandır.

        En değerli dalı `SEBEP_TESPIT_YOK`: "delik neden bulunamadı"
        sorusunun cevabı (yüzey parlaklığı, doygunluk, ölçek, hangi
        kapıda kaç aday elendi) tam orada üretiliyordu ve bugüne kadar
        yalnız loga gidiyordu.
    """

    success: bool
    reason: str
    targets: tuple = ()
    skipped_items: tuple = ()
    used_scan_pose: str = ""
    tried_pose_count: int = 0
    pose_fit: object = None
    duration_s: float = 0.0
    frame: object = None
    camera_pose_in_world: object = None
    diagnostics: object = None


@dataclass(frozen=True)
class TourResult:
    """Hedef listesinin tamamının dolaşılması."""

    success: bool
    reason: str
    touches: tuple[TouchResult, ...] = field(default_factory=tuple)
    failed_count: int = 0
    duration_s: float = 0.0
