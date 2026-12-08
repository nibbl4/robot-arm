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

from common import log

_logger = logging.getLogger(__name__)


class StatusCode(Enum):
    """Sürücü durum makinesi. Her geçiş loglanır."""

    OFF = "off"
    CALIBRATION = "calibration"
    READY = "ready"
    RUNNING = "running"
    ERROR = "error"
    EMERGENCY_STOP = "emergency_stop"


class DriverError(Exception):
    """Sürücü katmanının ölümcül olmayan hatası."""


class IKUnsolvable(DriverError):
    """Ters kinematik istenen poz için çözüm üretemedi."""


class LimitViolation(DriverError):
    """İstenen hedef eklem limitlerinin dışında."""


@dataclass(frozen=True)
class Pose:
    """Konum ve yönelim. Hangi çerçevede olduğu değişken adında taşınır.

    position_m: metre cinsinden (x, y, z)
    orientation_quat: birim kuaterniyon (x, y, z, w) — PyBullet ile aynı sıra
    """

    position_m: tuple[float, float, float]
    orientation_quat: tuple[float, float, float, float]

    @classmethod
    def from_rpy(
        cls,
        position_m: Sequence[float],
        rpy_rad: Sequence[float],
    ) -> "Pose":
        """Roll-pitch-yaw (radyan, ZYX sırasıyla uygulanan iç dönmeler) ile kurar.

        Ayar dosyalarında yönelim rpy olarak yazılır; kuaterniyon elle
        yazılacak bir şey değildir.
        """
        half_roll, half_pitch, half_yaw = (a / 2.0 for a in rpy_rad)
        sr, cr = math.sin(half_roll), math.cos(half_roll)
        sp, cp = math.sin(half_pitch), math.cos(half_pitch)
        sy, cy = math.sin(half_yaw), math.cos(half_yaw)
        return cls(
            position_m=(float(position_m[0]), float(position_m[1]), float(position_m[2])),
            orientation_quat=(
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
                cr * cp * cy + sr * sp * sy,
            ),
        )

    def position_distance_m(self, other: "Pose") -> float:
        """İki poz arasındaki öteleme mesafesi, metre."""
        return math.dist(self.position_m, other.position_m)

    def angle_distance_rad(self, other: "Pose") -> float:
        """İki yönelim arasındaki en kısa dönme açısı, radyan (0..pi).

        Bağıl kuaterniyonun açısı atan2 ile hesaplanır. Bunun yerine akla ilk
        gelen ``2*acos(nokta_carpim)`` biçimi sıfıra yakın açılarda kötü
        koşulludur: kuaterniyonun boyu birimden 1e-8 saparsa (tek duyarlıklı
        bir kaynaktan geldiyse sapar) açı 1e-4 rad görünür. atan2 biçimi hem
        küçük açılarda duyarlı hem de normalizasyon hatasına dayanıklıdır —
        ölçüm sayısı üreten bir fonksiyonda bu şarttır.

        Kuaterniyonun işareti önemsizdir: q ile -q aynı dönmedir.
        """
        x1, y1, z1, w1 = self.orientation_quat
        x2, y2, z2, w2 = other.orientation_quat

        # Bağıl dönme: q_bagil = q1* · q2
        relative_w = w1 * w2 + x1 * x2 + y1 * y2 + z1 * z2
        relative_x = w1 * x2 - x1 * w2 - y1 * z2 + z1 * y2
        relative_y = w1 * y2 + x1 * z2 - y1 * w2 - z1 * x2
        relative_z = w1 * z2 - x1 * y2 + y1 * x2 - z1 * w2

        vector_norm = math.sqrt(
            relative_x * relative_x + relative_y * relative_y + relative_z * relative_z
        )
        return 2.0 * math.atan2(vector_norm, abs(relative_w))


@dataclass(frozen=True)
class RobotState:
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
    demektir ve bütün tespitler kayar (skills/scan.py).
    """

    joint_angles_rad: tuple[float, ...]
    joint_velocities_rad_s: tuple[float, ...]
    tip_pose_in_robot_base: Pose
    flange_pose_in_robot_base: Pose
    state: StatusCode
    timestamp_s: float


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

_open_connections: "dict[int, tuple[str, weakref.ref]]" = {}


def _purge_dead_records() -> None:
    """`kes()` çağrılmadan çöpe giden sürücüleri kayıttan düşürür.

    Olmazsa, yalnızca unutulmuş bir sürücü yüzünden sonraki her bağlantı
    "ikinci bağlantı" sanılırdı — yani kayıt, kendi yanlış alarmını üretirdi.
    """
    for key in [a for a, (_, weak) in _open_connections.items() if weak() is None]:
        _open_connections.pop(key, None)


def register_connection(driver: object, name: str, strict: bool = False) -> None:
    """Açılan kol bağlantısını kaydeder; ikincisini bildirir.

    `kati=False` (varsayılan) UYARIR, `kati=True` YÜKSELTİR. Varsayılanın
    gevşek olması bilinçli ve geçici: bugün çalışan panel→öğretme yolu
    gerçekten iki bağlantı açıyor ve onu bu turda kırmak, birazdan doğru
    kılınacak bir değişmezi erken dayatmak olurdu. Ayar
    `cell.single_arm_connection` ile açılır.
    """
    _purge_dead_records()
    previous_ones = [previous_name for previous_name, _ in _open_connections.values()]
    if previous_ones:
        if strict:
            raise DriverError(
                f"the arm is already connected ({', '.join(previous_ones)}); second connection: "
                f"{name}"
            )
        log.warning(
            _logger,
            "second_arm_connection",
            new=name,
            existing=", ".join(previous_ones),
            pid=os.getpid(),
        )
    _open_connections[id(driver)] = (name, weakref.ref(driver))


def release_connection(driver: object) -> None:
    """Kapanan bağlantıyı kayıttan düşürür. Kayıtlı değilse sessiz.

    Sessizliği `kes()`in sözleşmesinden geliyor: "zaten kapalıyken
    çağrılması hata değildir."
    """
    _open_connections.pop(id(driver), None)
    _purge_dead_records()


def open_connection_names() -> tuple[str, ...]:
    """Bu SÜREÇTE açık görünen kol bağlantıları — teşhis ve test için."""
    _purge_dead_records()
    return tuple(name for name, _ in _open_connections.values())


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
    def connect(self) -> None:
        """Donanımı/simülatörü açar ve robotu başlangıç durumuna getirir.

        Başarılıysa durum KAPALI'dan HAZIR'a geçer.
        """

    @abstractmethod
    def disconnect(self) -> None:
        """Bağlantıyı kapatır ve kaynakları bırakır. Durum KAPALI olur.

        Zaten kapalıyken çağrılması hata değildir.
        """

    def __enter__(self) -> "RobotDriver":
        self.connect()
        return self

    def __exit__(self, *_) -> None:
        self.disconnect()

    # --- durum -----------------------------------------------------------

    @abstractmethod
    def get_state(self) -> RobotState:
        """Anlık durumu döndürür. Bloklamaz.

        Uç pozu, :meth:`uc_ofseti_ayarla` ile verilen ofset uygulanmış hâlde,
        robot tabanı çerçevesinde bildirilir.
        """

    # --- hareket ---------------------------------------------------------

    @abstractmethod
    def move_joints(
        self,
        target_joint_angles_rad: Sequence[float],
        speed_scale: float | None = None,
    ) -> None:
        """Eklem uzayında hedefe hareketi başlatır ve hemen döner.

        hiz_olcegi: 0..1 arası, ayar dosyasındaki hız limitlerinin oranı.
        None ise ayar dosyasındaki varsayılan kullanılır.

        Hedef eklem limitlerinin dışındaysa hareket başlatılmaz, durum HATA
        olur ve LimitIhlali yükseltilir.
        """

    @abstractmethod
    def move_to_pose(
        self,
        target_pose_in_robot_base: Pose,
        speed_scale: float | None = None,
    ) -> None:
        """Ucu verilen poza götürür; izlenen yol serbesttir.

        Ters kinematikle eklem hedefi bulunur, hareket eklem uzayında yapılır.
        Uç düz çizgi izlemez — engel veya dar geçit varsa dogrusal_git kullanın.
        Çözüm bulunamazsa durum HATA olur ve IKCozumsuz yükseltilir.
        """

    @abstractmethod
    def move_linear(
        self,
        target_pose_in_robot_base: Pose,
        speed_scale: float | None = None,
    ) -> None:
        """Ucu mevcut pozdan hedefe **düz çizgi** üzerinde götürür.

        Yol ara noktalara bölünür, her ara nokta için ters kinematik çözülür.
        Deliğe iniş gibi yaklaşma hareketlerinde bu metot kullanılır.
        Ara noktalardan biri çözülemezse durum HATA olur ve IKCozumsuz yükseltilir.
        """

    @abstractmethod
    def stop(self) -> None:
        """Aktif hareketi kontrollü biçimde durdurur ve komutu iptal eder.

        Sonrasında bitti_mi() derhâl True döner, durum HAZIR olur.
        Acil stop değildir — acil stop donanımsaldır ve yazılımdan bağımsızdır.
        """

    @abstractmethod
    def is_done(self) -> bool:
        """Son verilen hareket komutunun **artık yürümediğini** bildirir.

        DİKKAT: Bu metot "hedefe varıldı" demez, "hareket bitti" der.
        True dönmesinin üç ayrı sebebi olabilir:

        1. **Varıldı.** Hedef tolerans içinde ve kol sükûnete erdi:
           - eklem hareketinde her eklem için ``|q - q_hedef| <= joint_tolerance_rad``
           - kartezyen hareketlerde ``||p - p_hedef|| <= position_tolerance_m`` ve
             yönelim farkı ``<= orientation_tolerance_rad``
           - ayrıca tüm eklem hızları ``settle_speed_threshold_rad_s`` altında
           Toleranslar config/robot.yaml içindeki ``hareket`` bölümünden gelir;
           kodda sabit değildir. Durum HAZIR olur.

        2. **İptal edildi.** dur() çağrıldı. Durum HAZIR olur.

        3. **Başarısız oldu.** ``timeout_s`` aşıldı, ters kinematik
           çözülemedi ya da limit ihlal edildi. Durum HATA (ya da dış
           müdahalede ACIL_STOP) olur.

        Bu yüzden başarı yalnızca bu metotla anlaşılmaz; çağıran taraf
        ``durum_al().durum`` değerine bakmak zorundadır.

        Hiç hareket komutu verilmemişken True döner. Asla bloklamaz.
        """

    # --- uç elemanı ------------------------------------------------------

    @abstractmethod
    def set_tip_offset(self, offset_pose_in_flange_frame: Pose) -> None:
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
    def forward_kinematics(self, joint_angles_rad: Sequence[float]) -> Pose:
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
    def inverse_kinematics(
        self,
        target_pose_in_robot_base: Pose,
        seed_angles_rad: Sequence[float] | None = None,
    ) -> tuple[float, ...]:
        """Hedef TCP pozu için eklem açılarını çözer. Kol hareket etmez.

        tohum_acilar_rad verilmezse kolun **o anki duruşu** tohum olur —
        çalışan sistemdeki davranış budur ve ölçüm de bunu ölçmelidir.
        Çözümü aranan duruşun kendisiyle tohumlamak cevabı çözücüye
        söylemektir; ölçüm olduğundan iyi çıkar.

        Dönen açılar eklem limitlerinin içindedir. Çözüm hedefi tutturamıyorsa
        (ayar dosyasındaki ik.accept_distance_m / ik.accept_angle_rad aşılırsa)
        IKCozumsuz yükseltilir — hedef erişilemez demektir.

        Aynı poza birden çok duruş çözüm olabilir; hangisinin geleceği
        tohuma bağlıdır. Bu bir belirsizlik değil, kolun gerçeğidir.
        """

    @abstractmethod
    def joint_limits_rad(self) -> tuple[tuple[float, float], ...]:
        """Eklem başına (alt, ust) konum limiti, eklem sırasında.

        Güvenlik payı uygulanmış **etkin** limitlerdir: sürücünün gerçekten
        izin verdiği aralık, URDF'in ham değeri değil. eklem_git bu aralığın
        dışını reddeder.
        """
