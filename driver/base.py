"""Robot sürücü arayüzü — donanım bağımsızlık sınırının kendisi.

Bu dosyanın üstündeki hiçbir katman, altta simülasyon mu gerçek kol mu
bağlı olduğunu bilmez. Sürücü, altındakinin kelime dağarcığını yukarı
sızdırmaz: burada "eklem 3'ün adım sayısı" diye bir şey yoktur, "uç şu
pozda" vardır.

Birimler istisnasız metre ve radyan. Her poz hangi çerçevede olduğunu
değişken adında taşır (ör. ``hedef_poz_robot_tabaninda``).
"""

from __future__ import annotations

import logging
import math
import os
import weakref
from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import Enum
from typing import Sequence

from common import log as loglama

_kayitci = logging.getLogger(__name__)


class DurumKodu(Enum):
    """Sürücü durum makinesi. Her geçiş loglanır."""

    KAPALI = "kapali"
    KALIBRASYON = "kalibrasyon"
    HAZIR = "hazir"
    CALISIYOR = "calisiyor"
    HATA = "hata"
    ACIL_STOP = "acil_stop"


class SurucuHatasi(Exception):
    """Sürücü katmanının ölümcül olmayan hatası."""


class IKCozumsuz(SurucuHatasi):
    """Ters kinematik istenen poz için çözüm üretemedi."""


class LimitIhlali(SurucuHatasi):
    """İstenen hedef eklem limitlerinin dışında."""


@dataclass(frozen=True)
class Poz:
    """Konum ve yönelim. Hangi çerçevede olduğu değişken adında taşınır.

    konum_m: metre cinsinden (x, y, z)
    yonelim_quat: birim kuaterniyon (x, y, z, w) — PyBullet ile aynı sıra
    """

    konum_m: tuple[float, float, float]
    yonelim_quat: tuple[float, float, float, float]

    @classmethod
    def rpy_den(
        cls,
        konum_m: Sequence[float],
        rpy_rad: Sequence[float],
    ) -> "Poz":
        """Roll-pitch-yaw (radyan, ZYX sırasıyla uygulanan iç dönmeler) ile kurar.

        Ayar dosyalarında yönelim rpy olarak yazılır; kuaterniyon elle
        yazılacak bir şey değildir.
        """
        yarim_roll, yarim_pitch, yarim_yaw = (a / 2.0 for a in rpy_rad)
        sr, cr = math.sin(yarim_roll), math.cos(yarim_roll)
        sp, cp = math.sin(yarim_pitch), math.cos(yarim_pitch)
        sy, cy = math.sin(yarim_yaw), math.cos(yarim_yaw)
        return cls(
            konum_m=(float(konum_m[0]), float(konum_m[1]), float(konum_m[2])),
            yonelim_quat=(
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
                cr * cp * cy + sr * sp * sy,
            ),
        )

    def konum_farki_m(self, oteki: "Poz") -> float:
        """İki poz arasındaki öteleme mesafesi, metre."""
        return math.dist(self.konum_m, oteki.konum_m)

    def aci_farki_rad(self, oteki: "Poz") -> float:
        """İki yönelim arasındaki en kısa dönme açısı, radyan (0..pi).

        Bağıl kuaterniyonun açısı atan2 ile hesaplanır. Bunun yerine akla ilk
        gelen ``2*acos(nokta_carpim)`` biçimi sıfıra yakın açılarda kötü
        koşulludur: kuaterniyonun boyu birimden 1e-8 saparsa (tek duyarlıklı
        bir kaynaktan geldiyse sapar) açı 1e-4 rad görünür. atan2 biçimi hem
        küçük açılarda duyarlı hem de normalizasyon hatasına dayanıklıdır —
        ölçüm sayısı üreten bir fonksiyonda bu şarttır.

        Kuaterniyonun işareti önemsizdir: q ile -q aynı dönmedir.
        """
        x1, y1, z1, w1 = self.yonelim_quat
        x2, y2, z2, w2 = oteki.yonelim_quat

        # Bağıl dönme: q_bagil = q1* · q2
        bagil_w = w1 * w2 + x1 * x2 + y1 * y2 + z1 * z2
        bagil_x = w1 * x2 - x1 * w2 - y1 * z2 + z1 * y2
        bagil_y = w1 * y2 + x1 * z2 - y1 * w2 - z1 * x2
        bagil_z = w1 * z2 - x1 * y2 + y1 * x2 - z1 * w2

        vektor_boyu = math.sqrt(bagil_x * bagil_x + bagil_y * bagil_y + bagil_z * bagil_z)
        return 2.0 * math.atan2(vektor_boyu, abs(bagil_w))


@dataclass(frozen=True)
class RobotDurumu:
    """Bir andaki robot durumu — sürücünün yukarı bildirdiği tek veri paketi.

    zaman_damgasi_s: sürücünün kendi zaman tabanı, saniye. Simülasyonda sim
    zamanı, gerçek donanımda kontrol kartının zamanıdır. Duvar saati değildir;
    yalnızca kendi içinde monoton ve karşılaştırılabilir olduğu garanti edilir.

    UÇ POZU İLE FLANŞ POZU AYRI TAŞINIR ve ayrım bilinçlidir:

      uc_pozu   = TCP, yani uç ofseti uygulanmış hâl. Alet değişince DEĞİŞİR.
      flans_pozu = tool0, yani flanş yüzü. Alet değişince DEĞİŞMEZ.

    Flanşa cıvatalanmış her şey — en başta kamera braketi — flanş pozunu
    kullanmak zorundadır. Kamera bir zamanlar TCP'ye zincirleniyordu ve bu,
    tornavida ucu vantuzla değiştirildiğinde kamerayı sessizce yerinden
    oynatan bir hataydı: yazılımda kamera taşınmış olurdu, gerçekte braket
    yerinde duruyor olurdu. İkisinin ayrı taşınması o hatayı yapısal olarak
    imkânsız kılar.

    İkisi AYNI ANIN fotoğrafıdır. Ayrı çağrılarla alınsalardı kol arada
    kıpırdayabilirdi; uçtaki kamerada bu, görüntü ile pozun uyuşmaması
    demektir ve bütün tespitler kayar (yetenek/tarama.py).
    """

    eklem_acilari_rad: tuple[float, ...]
    eklem_hizlari_rad_s: tuple[float, ...]
    uc_pozu_robot_tabaninda: Poz
    flans_pozu_robot_tabaninda: Poz
    durum: DurumKodu
    zaman_damgasi_s: float


# --- kol bağlantısı sahipliği --------------------------------------------
#
# GERÇEK HÜCREDE TEK KOL VAR. Simülasyon bunu gizliyor:
# `sim/pybullet_driver.py` her `baglan()`da kendi `BulletClient`ini açıyor,
# yani iki sürücü iki AYRI EVRENE bağlanıyor ve ikisi de çalışıyor. Gerçek
# sürücüde (Faz 15) aynı seri port ya da aynı soket ya çakışır ya ikincisini
# reddeder — ve o gün görülecek hata, sebebi bu dosyada yazmayan bir hata
# olurdu.
#
# Bugün paneli öğretmeye bağlayan yolda bu fiilen oluyor: `app/panel.py`
# kendi kolunu bırakmadan öğretme penceresini açıyor ve ölçüm süreci kendi
# kolunu kuruyor.
#
# KAYIT SÜREÇ İÇİDİR ve bunu bilmek şart: çocuk sürecin bağlantısını
# GÖREMEZ. Süreç içi tekrarı bu kayıt yakalar; süreçler arası sahiplik ayrı
# bir mekanizmanın (bırak/tut el değiştirmesi) işi. İki mekanizma, çünkü iki
# ayrı başarısızlık biçimi var.

_acik_baglantilar: "dict[int, tuple[str, weakref.ref]]" = {}


def _olu_kayitlari_temizle() -> None:
    """`kes()` çağrılmadan çöpe giden sürücüleri kayıttan düşürür.

    Olmazsa, yalnızca unutulmuş bir sürücü yüzünden sonraki her bağlantı
    "ikinci bağlantı" sanılırdı — yani kayıt, kendi yanlış alarmını üretirdi.
    """
    for anahtar in [a for a, (_, zayif) in _acik_baglantilar.items() if zayif() is None]:
        _acik_baglantilar.pop(anahtar, None)


def baglanti_kaydet(surucu: object, ad: str, kati: bool = False) -> None:
    """Açılan kol bağlantısını kaydeder; ikincisini bildirir.

    `kati=False` (varsayılan) UYARIR, `kati=True` YÜKSELTİR. Varsayılanın
    gevşek olması bilinçli ve geçici: bugün çalışan panel→öğretme yolu
    gerçekten iki bağlantı açıyor ve onu bu turda kırmak, birazdan doğru
    kılınacak bir değişmezi erken dayatmak olurdu. Ayar
    `hucre.tek_kol_baglantisi` ile açılır.
    """
    _olu_kayitlari_temizle()
    oncekiler = [onceki_ad for onceki_ad, _ in _acik_baglantilar.values()]
    if oncekiler:
        if kati:
            raise SurucuHatasi(
                f"kol zaten bagli ({', '.join(oncekiler)}); ikinci baglanti: {ad}"
            )
        loglama.uyari(
            _kayitci,
            "ikinci_kol_baglantisi",
            yeni=ad,
            mevcut=", ".join(oncekiler),
            pid=os.getpid(),
        )
    _acik_baglantilar[id(surucu)] = (ad, weakref.ref(surucu))


def baglanti_birak(surucu: object) -> None:
    """Kapanan bağlantıyı kayıttan düşürür. Kayıtlı değilse sessiz.

    Sessizliği `kes()`in sözleşmesinden geliyor: "zaten kapalıyken
    çağrılması hata değildir."
    """
    _acik_baglantilar.pop(id(surucu), None)
    _olu_kayitlari_temizle()


def acik_baglanti_adlari() -> tuple[str, ...]:
    """Bu SÜREÇTE açık görünen kol bağlantıları — teşhis ve test için."""
    _olu_kayitlari_temizle()
    return tuple(ad for ad, _ in _acik_baglantilar.values())


class RobotDriver(ABC):
    """Robot kol sürücüsü. Simülasyon ve gerçek donanım aynı arayüzü uygular.

    Hareket metotları **bloklamaz**: hedefi verir ve hemen dönerler. Hareketin
    bitip bitmediği :meth:`bitti_mi` ile yoklanır. Bu bölüşüm bilinçlidir —
    gerçek sistemde hareketi MCU kendi deterministik döngüsünde yürütür,
    bilgisayar döngünün içinde değildir.

    Tipik kullanım::

        kol.poz_git(hedef_poz_robot_tabaninda)
        while not kol.bitti_mi():
            ...  # bu arada kamera okunabilir, arayüz güncellenebilir
        if kol.durum_al().durum is not DurumKodu.HAZIR:
            hata_yonet()
    """

    # --- yaşam döngüsü ---------------------------------------------------

    @abstractmethod
    def baglan(self) -> None:
        """Donanımı/simülatörü açar ve robotu başlangıç durumuna getirir.

        Başarılıysa durum KAPALI'dan HAZIR'a geçer.
        """

    @abstractmethod
    def kes(self) -> None:
        """Bağlantıyı kapatır ve kaynakları bırakır. Durum KAPALI olur.

        Zaten kapalıyken çağrılması hata değildir.
        """

    def __enter__(self) -> "RobotDriver":
        self.baglan()
        return self

    def __exit__(self, *_) -> None:
        self.kes()

    # --- durum -----------------------------------------------------------

    @abstractmethod
    def durum_al(self) -> RobotDurumu:
        """Anlık durumu döndürür. Bloklamaz.

        Uç pozu, :meth:`uc_ofseti_ayarla` ile verilen ofset uygulanmış hâlde,
        robot tabanı çerçevesinde bildirilir.
        """

    # --- hareket ---------------------------------------------------------

    @abstractmethod
    def eklem_git(
        self,
        hedef_eklem_acilari_rad: Sequence[float],
        hiz_olcegi: float | None = None,
    ) -> None:
        """Eklem uzayında hedefe hareketi başlatır ve hemen döner.

        hiz_olcegi: 0..1 arası, ayar dosyasındaki hız limitlerinin oranı.
        None ise ayar dosyasındaki varsayılan kullanılır.

        Hedef eklem limitlerinin dışındaysa hareket başlatılmaz, durum HATA
        olur ve LimitIhlali yükseltilir.
        """

    @abstractmethod
    def poz_git(
        self,
        hedef_poz_robot_tabaninda: Poz,
        hiz_olcegi: float | None = None,
    ) -> None:
        """Ucu verilen poza götürür; izlenen yol serbesttir.

        Ters kinematikle eklem hedefi bulunur, hareket eklem uzayında yapılır.
        Uç düz çizgi izlemez — engel veya dar geçit varsa dogrusal_git kullanın.
        Çözüm bulunamazsa durum HATA olur ve IKCozumsuz yükseltilir.
        """

    @abstractmethod
    def dogrusal_git(
        self,
        hedef_poz_robot_tabaninda: Poz,
        hiz_olcegi: float | None = None,
    ) -> None:
        """Ucu mevcut pozdan hedefe **düz çizgi** üzerinde götürür.

        Yol ara noktalara bölünür, her ara nokta için ters kinematik çözülür.
        Deliğe iniş gibi yaklaşma hareketlerinde bu metot kullanılır.
        Ara noktalardan biri çözülemezse durum HATA olur ve IKCozumsuz yükseltilir.
        """

    @abstractmethod
    def dur(self) -> None:
        """Aktif hareketi kontrollü biçimde durdurur ve komutu iptal eder.

        Sonrasında bitti_mi() derhâl True döner, durum HAZIR olur.
        Acil stop değildir — acil stop donanımsaldır ve yazılımdan bağımsızdır.
        """

    @abstractmethod
    def bitti_mi(self) -> bool:
        """Son verilen hareket komutunun **artık yürümediğini** bildirir.

        DİKKAT: Bu metot "hedefe varıldı" demez, "hareket bitti" der.
        True dönmesinin üç ayrı sebebi olabilir:

        1. **Varıldı.** Hedef tolerans içinde ve kol sükûnete erdi:
           - eklem hareketinde her eklem için ``|q - q_hedef| <= eklem_tolerans_rad``
           - kartezyen hareketlerde ``||p - p_hedef|| <= konum_tolerans_m`` ve
             yönelim farkı ``<= yonelim_tolerans_rad``
           - ayrıca tüm eklem hızları ``sukunet_hiz_esigi_rad_s`` altında
           Toleranslar config/robot.yaml içindeki ``hareket`` bölümünden gelir;
           kodda sabit değildir. Durum HAZIR olur.

        2. **İptal edildi.** dur() çağrıldı. Durum HAZIR olur.

        3. **Başarısız oldu.** ``zaman_asimi_s`` aşıldı, ters kinematik
           çözülemedi ya da limit ihlal edildi. Durum HATA (ya da dış
           müdahalede ACIL_STOP) olur.

        Bu yüzden başarı yalnızca bu metotla anlaşılmaz; çağıran taraf
        ``durum_al().durum`` değerine bakmak zorundadır.

        Hiç hareket komutu verilmemişken True döner. Asla bloklamaz.
        """

    # --- uç elemanı ------------------------------------------------------

    @abstractmethod
    def uc_ofseti_ayarla(self, ofset_poz_flans_cercevesinde: Poz) -> None:
        """Uç nokta (TCP) ofsetini flanş çerçevesine göre tanımlar.

        Tornavida ucu, vakum pedi gibi elemanlar takıldığında çağrılır.
        Bu çağrıdan sonra:
          - durum_al() ucun pozunu değil, TCP'nin pozunu bildirir
          - poz_git / dogrusal_git hedefleri TCP için yorumlanır

        Ofset sıfır Poz ise TCP flanşla çakışır.
        """

    # --- kinematik hesap -------------------------------------------------
    #
    # Aşağıdaki üç metot KOLU HAREKET ETTİRMEZ. Saf hesaptır: sorulur,
    # cevaplanır, kol yerinden oynamaz ve durum değişmez. Hareket için
    # poz_git / eklem_git kullanılır.
    #
    # Arayüzde durmalarının sebebi PROJE.md §8 adım 2'dir: "1000 rastgele
    # pozda geri hesaplama hatası" bir kabul testidir ve gerçek kola
    # geçildiğinde de koşmalıdır. Ölçüm aracı simülasyonun içine elle
    # uzanırsa o test donanıma taşınmaz.

    @abstractmethod
    def ileri_kinematik(self, eklem_acilari_rad: Sequence[float]) -> Poz:
        """Verilen eklem duruşunda TCP'nin nerede olacağını hesaplar.

        Dönen poz **robot tabanı çerçevesindedir** ve uç ofseti uygulanmıştır
        (yani flanşın değil, TCP'nin pozudur) — durum_al()'ın bildirdiğiyle
        aynı büyüklük.

        Kolun o an nerede durduğundan bağımsızdır: sorulan duruşa gitmez,
        oradaki sonucu hesaplar.

        Eklem sayısı uyuşmazsa SurucuHatasi yükseltilir. Limit kontrolü
        YAPILMAZ; limit dışı bir duruş sorulabilir, cevabı hesaplanır.
        """

    @abstractmethod
    def ters_kinematik(
        self,
        hedef_poz_robot_tabaninda: Poz,
        tohum_acilar_rad: Sequence[float] | None = None,
    ) -> tuple[float, ...]:
        """Hedef TCP pozu için eklem açılarını çözer. Kol hareket etmez.

        tohum_acilar_rad verilmezse kolun **o anki duruşu** tohum olur —
        çalışan sistemdeki davranış budur ve ölçüm de bunu ölçmelidir.
        Çözümü aranan duruşun kendisiyle tohumlamak cevabı çözücüye
        söylemektir; ölçüm olduğundan iyi çıkar.

        Dönen açılar eklem limitlerinin içindedir. Çözüm hedefi tutturamıyorsa
        (ayar dosyasındaki ik.kabul_mesafesi_m / ik.kabul_acisi_rad aşılırsa)
        IKCozumsuz yükseltilir — hedef erişilemez demektir.

        Aynı poza birden çok duruş çözüm olabilir; hangisinin geleceği
        tohuma bağlıdır. Bu bir belirsizlik değil, kolun gerçeğidir.
        """

    @abstractmethod
    def eklem_limitleri_rad(self) -> tuple[tuple[float, float], ...]:
        """Eklem başına (alt, ust) konum limiti, eklem sırasında.

        Güvenlik payı uygulanmış **etkin** limitlerdir: sürücünün gerçekten
        izin verdiği aralık, URDF'in ham değeri değil. eklem_git bu aralığın
        dışını reddeder.
        """
