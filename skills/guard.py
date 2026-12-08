"""Hareket öncesi çarpışma koruması (Faz 10, adım 3).

NEDEN VAR — ölçülmüş bir sayı: sürücünün hareket öncesinde yaptığı tek kontrol
eklem limitidir ve **limitlerin İÇİNDE 5000 duruşun %42.1'i çarpışıyor**, en
derin girme −157.7 mm (PROJE.md §3, Faz 10 adım 0). Görev yolunun bugüne kadar
temiz kalmasını sağlayan hiçbir mekanizma yoktu; yalnız hedeflerin nereye
düştüğünün tesadüfüydü.

--- KOMUT VERİLMEDEN ÖNCE ---

Koruma yolu ÖNCEDEN tarar ve riskliyse kol hiç kıpırdamaz; hareket sırasında
gözcülük yapmaz. Gerekçe: hareket başladıktan sonra durdurmak, gerçek kolda
frenleme mesafesi kadar geç kalır ve o mesafe modellenmemiştir. Hiç
başlamamak, ölçülebilen tek garantidir.

--- İKİ SINIF ÇİFT, ÇÜNKÜ TEMAS GÖREVİN KENDİSİ ---

`inis_derinligi_m: 0.0` — uç plaka yüzeyine DOKUNUR (§2, vida sıkılmıyor).
Yani tek bir "boşluk ≥ pay" kuralı yazılamaz:

  1. HİÇ DEĞMEMELİ — uzuv↔mobilya, uzuv↔uzuv, braket↔her şey, alet↔masa.
  2. DEĞMESİ GÖREV — alet↔parça. Ama çift taramadan ÇIKARILMAZ: plaka
     **delikli** modellenir ve muafiyet yalnız KOMUTLANAN HEDEF DELİĞİN
     silindiridir.

İkinci maddenin gerekçesi bir kör noktadır: çift tamamen muaf tutulsaydı,
oturtma kaydığında ya da hedef dolu yüzeye düştüğünde koruma "bu çift zaten
muaf" derdi ve alet plakanın çeperine dalardı. Delikli modelde o durum
hareket ÖNCESİNDE yakalanır.

--- NEYİ KAPSAMADIĞI (yazılımda taklit edilmez) ---

Masadaki yabancı cisim, plakanın kayması ve motor stall'ı bu koruma tarafından
ÖNLENMEZ: hareket öncesi kontrol yalnız modellediği dünyayı bilir. Bunların
sigortası akım/kuvvet ölçümüdür ve §5'in elektroniğine aittir (Faz 13/14).
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import numpy as np

from common import log, settings
from common.part_model import PartModel
from driver.base import DriverError, Pose, RobotDriver
from kinematics import collision, frames

_logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class AllowedHole:
    """Aletin plakaya DEĞMESİNE izin verilen tek yer: komutlanan hedef delik.

    "Girmesine" değil "değmesine" — ve bu ayrım ÖLÇÜLEREK öğrenildi. İlk
    tasarım aleti deliğin içinden geçiriyor sanıyordu ve izin yarıçapını
    `delik/2 - alet/2` diye hesaplıyordu. Gerçek sayılar:

        delik çapı 12 mm  -> yarıçap 6.0 mm
        alet çapı  16 mm  -> yarıçap 8.0 mm

    Yani UÇ DELİĞE SIĞMIYOR ve sığmaması doğru: §2 vida sıkmıyor, uç delik
    AĞZINDA duruyor (`inis_derinligi_m: 0.0`). Formül negatif yarıçap verip
    muafiyeti tamamen kapatıyordu ve koruma her inişi reddediyordu.

    Doğru ölçüt ucun NEREDE değdiğidir: alet ekseni deliğin ağzının içinde
    kaldığı sürece temas görevin kendisidir. Plakanın başka bir yerine
    değiyorsa — oturtma kaymış, hedef dolu yüzeye düşmüş, öğretilen poz
    yanlış — o temas görev değildir ve hareket reddedilir.

    Derinlik bu sınıfın işi DEĞİLDİR: onu bastırma bütçesi ölçer
    (skills/motion.py), çünkü bastırma hareket sırasında oluşur ve yol
    taramasıyla önceden görülemez.
    """

    center_in_base: np.ndarray
    radius_m: float


@dataclass(frozen=True)
class GuardResult:
    """Bir yol taramasının sonucu."""

    safe: bool
    pair: str
    clearance_m: float
    waypoint: int


class Guard:
    """Yolu taşınabilir modelle tarar. PyBullet bilmez, sürücü tipini bilmez."""

    def __init__(
        self,
        model: collision.ArmModel,
        furniture: Sequence[collision.Box],
        margin_m: float,
        sampling_step_m: float,
        joint_step_rad: float,
        mount_box_name: Optional[str],
        start_angles: Sequence[float],
    ) -> None:
        self._model = model
        self._furniture = list(furniture)
        self._margin_m = margin_m
        self._sampling_step_m = sampling_step_m
        self._joint_step_rad = joint_step_rad
        self._part: Optional[collision.Box] = None
        self._part_pose_in_base: Optional[Pose] = None
        self._part_model: Optional[PartModel] = None

        self._skipped = model.structural_pairs(start_angles)
        mount = next(
            (k for k in self._furniture if k.name == mount_box_name), None
        )
        if mount is not None:
            self._skipped |= collision.bolted_pairs(
                model, start_angles, mount, sampling_step_m
            )

        # Görev yolunda fiilen görülen en dar boşluk — payın ölçülerek
        # seçilebilmesi için biriktirilir (varsayımla değil).
        self.observed_tightest_m = math.inf
        self.observed_tightest_pair = ""
        self.checked_moves = 0
        self.rejected_moves = 0

    @classmethod
    def from_settings(
        cls,
        robot_cfg: dict[str, Any],
        cell_cfg: dict[str, Any],
    ) -> Optional["Guard"]:
        """Ayardan kurar; `carpisma.etkin` kapalıysa None döner.

        None dönmesi "koruma yok" demektir ve çağıran bunu bilerek karşılar:
        korumanın sessizce devre dışı kalması, olmamasından kötüdür.
        """
        collision_cfg = settings.if_present(robot_cfg, "carpisma")
        if collision_cfg is None:
            # AYAR BÖLÜMÜ HİÇ YOK. `varsa()` sessizce None döndüğü için bu,
            # bölüm silindiğinde de ADI YANLIŞ YAZILDIĞINDA da aynı sonucu
            # verir ve 2026-09-21'e kadar TEK SATIR LOG BİLE düşmüyordu:
            # koruma kapanıyor, her hareket korumasız koşuyor, hiçbir yerde
            # görünmüyordu. Bu docstring'in kendi cümlesine aykırıydı —
            # "korumanın sessizce devre dışı kalması, olmamasından kötüdür".
            log.warning(
                _logger,
                "koruma_kurulamadi",
                reason="carpisma_bolumu_yok",
                effect="hareketler korumasiz kosacak",
            )
            return None
        if not bool(settings.if_present(collision_cfg, "etkin", True)):
            # Bilinçli kapatma. Yine de loglanır: hangi ölçümün korumasız
            # alındığı sonradan sorulacak bir sorudur.
            log.warning(
                _logger,
                "koruma_kapali",
                reason="carpisma.etkin=false",
                effect="hareketler korumasiz kosacak",
            )
            return None

        tool_path = settings.if_present(cell_cfg, "alet.tanim_dosyasi")
        model = collision.ArmModel.from_settings(
            settings.load(str(settings.get(robot_cfg, "robot.tasarim_dosyasi"))),
            settings.load(str(tool_path)) if tool_path else None,
        )

        base = _pose_from_settings(settings.get(cell_cfg, "hucre.robot_tabani_dunyada"))
        furniture = [
            collision.Box.from_pose(
                str(settings.get(box, "ad")),
                frames.express_in_frame(
                    _pose_from_settings(settings.get(box, "poz_dunyada")), base
                ),
                settings.get(box, "boyut_m"),
            )
            for box in settings.if_present(cell_cfg, "hucre.kutular", [])
        ]

        return cls(
            model=model,
            furniture=furniture,
            margin_m=float(settings.get(collision_cfg, "koruma_payi_m")),
            sampling_step_m=float(settings.get(collision_cfg, "model_ornekleme_adimi_m")),
            joint_step_rad=float(settings.get(collision_cfg, "eklem_ara_nokta_araligi_rad")),
            mount_box_name=settings.if_present(
                cell_cfg, "hucre.robot_tabani_dunyada.monte_edildigi_kutu"
            ),
            start_angles=settings.get(robot_cfg, "robot.baslangic_eklem_acilari_rad"),
        )

    @property
    def tool_radius_m(self) -> float:
        return self._model.tool_radius_m

    # --- sahne bilgisi ---------------------------------------------------

    def report_part(
        self,
        part_pose_in_base: Optional[Pose],
        size_m: Optional[Sequence[float]],
        model: Optional[PartModel] = None,
    ) -> None:
        """Parçanın yerini OTURTMADAN alır — simülasyonun bildiği gerçekten değil.

        Ekranın kuralıyla aynı ilke (PROJE.md §4): koruma yalnız gerçek
        hücrede de elde edilebilen bir sayıya dayanır. Oturtma yoksa parça
        engel listesinde de yoktur ve bu bilinçlidir — uydurulmuş bir parça
        pozu, olmayan bir engeli korumaktan kötüdür.
        """
        self._part_pose_in_base = part_pose_in_base
        self._part_model = model
        if part_pose_in_base is None or size_m is None:
            self._part = None
            return
        self._part = collision.Box.from_pose("parca", part_pose_in_base, size_m)

    def _obstacles(self) -> list[collision.Box]:
        return self._furniture + ([self._part] if self._part is not None else [])

    # --- yol taraması ----------------------------------------------------

    def joint_path(
        self, start_angles: Sequence[float], target_angles: Sequence[float]
    ) -> list[tuple[float, ...]]:
        """Serbest hareketin ara noktaları — eklem uzayında düz.

        Sürücü bütün eklemleri aynı anda hedefe sürüyor (POSITION_CONTROL),
        yani izlenen yol eklem uzayında düze yakındır. Ara nokta sayısı en çok
        oynayan eklemden çıkar: hiçbir eklem iki ara nokta arasında
        `eklem_ara_nokta_araligi_rad`'dan fazla dönmez.
        """
        if target_angles is None:
            raise DriverError("koruma cozumsuz bir hedefe yol kuramaz")
        start = np.asarray(start_angles, dtype=float)
        target = np.asarray(target_angles, dtype=float)
        largest = float(np.max(np.abs(target - start))) if target.size else 0.0
        step = max(2, int(math.ceil(largest / self._joint_step_rad)) + 1)
        return [
            tuple(start + (target - start) * ratio)
            for ratio in np.linspace(0.0, 1.0, step)
        ]

    def inspect(
        self,
        configurations: Sequence[Sequence[float]],
        allowed_hole: Optional[AllowedHole] = None,
    ) -> GuardResult:
        """Duruş dizisini tarar. İlk riskli ara noktada durur ve onu bildirir.

        Erken çıkış bilinçli: karar zaten verilmiştir (hareket edilmeyecek) ve
        raporlanacak şey ilk ihlaldir — kol oraya kadar bile gitmeyecektir.
        """
        self.checked_moves += 1
        obstacles = self._obstacles()
        for order, angles in enumerate(configurations):
            bodies = {g.name: g for g in self._model.bodies(angles)}
            clearances = collision.clearances(
                self._model, angles, obstacles, self._sampling_step_m, self._skipped
            )
            for pair, clearance_m in clearances.items():
                if clearance_m < self.observed_tightest_m and not self._task_contact(
                    pair, bodies, allowed_hole
                ):
                    self.observed_tightest_m = clearance_m
                    self.observed_tightest_pair = pair
                if clearance_m >= self._margin_m:
                    continue
                if self._task_contact(pair, bodies, allowed_hole):
                    continue
                self.rejected_moves += 1
                return GuardResult(False, pair, clearance_m, order)
        return GuardResult(True, "", math.inf, 0)

    def _task_contact(
        self,
        pair: str,
        bodies: dict[str, collision.Capsule],
        allowed_hole: Optional[AllowedHole],
    ) -> bool:
        """Bu yaklaşma görevin kendisi mi — yani alet, İZİNLİ DELİĞİN içinde mi.

        Yalnız `alet <-> parca` çifti için geçerlidir ve yalnız aletin ucu
        deliğin silindirinde kalıyorsa. Alet plakanın başka bir yerine
        yaklaşıyorsa (oturtma kaymış, hedef dolu yüzeye düşmüş) bu False
        döner ve hareket reddedilir — korumanın kör noktası tam burasıydı.
        """
        if allowed_hole is None:
            return False
        if {"alet", "parca"} != {part.strip() for part in pair.split("<->")}:
            return False
        tool = bodies.get("alet")
        if tool is None:
            return False
        # Ucun (segmentin plakaya bakan ucu) delik eksenine yatay uzaklığı.
        end = tool.end_b_m if tool.end_b_m[2] <= tool.end_a_m[2] else tool.end_a_m
        horizontal = float(np.linalg.norm(end[:2] - allowed_hole.center_in_base[:2]))
        return horizontal <= allowed_hole.radius_m

    def allowed_hole(self, model_name: str, fit_margin_m: float) -> Optional[AllowedHole]:
        """Muafiyet silindirini OTURTULMUŞ deliğin üstüne kurar.

        MERKEZ KOMUTLANAN HEDEFTEN ALINMAZ ve bu kritik: hedefe göre kurulsaydı
        silindir hedefle birlikte kayardı ve kontrol hiçbir şey yakalayamazdı —
        nereye komut verirsen orası "delik" sayılırdı. Merkez, oturtmanın
        bulduğu parça pozu ile modelin delik örüntüsünden hesaplanır; yani
        muafiyet, kolun gitmesi SÖYLENEN yere değil, deliğin GERÇEKTEN
        bulunduğu yere aittir.

        Bu ayrım şu üç durumu yakalar: öğretilen poz yanlış, hedef listesi
        kaymış, oturtma başka bir deliğe oturmuş. Üçünde de alet plakanın
        dolu yüzeyine inerdi.

        Delik modelde yoksa ya da parça hiç oturtulmadıysa None döner —
        muafiyet YOK demektir, yani plaka delisiz bir kutu sayılır ve alet ona
        hiç değemez. Bilinmeyen bir hedefe muafiyet tanımaktansa hareketi
        reddetmek doğrudur.

        Yarıçap deliğin AĞZIDIR, oturtma payı kadar daraltılmış; alet yarıçapı
        düşülmez (IzinliDelik açıklaması). Pay ÇIKARILIR, eklenmez — muafiyeti
        genişletmek güvensiz yöndür.
        """
        if self._part_model is None or self._part_pose_in_base is None:
            return None
        try:
            hole = self._part_model.hole(model_name)
        except Exception:  # noqa: BLE001 - model adı bilinmiyorsa muafiyet yok
            return None
        radius = hole.diameter_m / 2.0 - fit_margin_m
        if radius <= 0.0:
            return None
        center_in_part = (
            float(hole.center_xy_in_part_m[0]),
            float(hole.center_xy_in_part_m[1]),
            0.0,
        )
        return AllowedHole(
            center_in_base=np.asarray(
                frames.transform_point(self._part_pose_in_base, center_in_part),
                dtype=float,
            ),
            radius_m=radius,
        )


def target_configuration(
    arm: RobotDriver, target_pose_in_base: Pose, seed: Sequence[float]
) -> Optional[tuple[float, ...]]:
    """Hedefin eklem karşılığı — sürücünün kendi çözücüsünden.

    Koruma kendi IK'ini yazmaz: sürücü hangi çözümü seçecekse yol o çözüme
    göre taranmalıdır. İkinci bir çözücü, kolun gitmeyeceği bir yolu
    denetlemek olurdu.
    """
    try:
        return tuple(arm.inverse_kinematics(target_pose_in_base, seed))
    except DriverError:
        return None


def _pose_from_settings(record: dict[str, Any]) -> Pose:
    return Pose.from_rpy(settings.get(record, "konum_m"), settings.get(record, "rpy_rad"))


@dataclass(frozen=True)
class GuardSummary:
    """Korumanın operatöre gösterilebilir hâli — ALANLARI `bosluk_raporu` ile AYNI.

    İkisinin aynı alanları taşıması tesadüf değil, kural: aynı sayı hem loga
    hem ekrana gidiyor ve ayrışırlarsa "dün gece neden reddetti" sorusunun
    iki ayrı cevabı olur. `bosluk_raporu` bu nesneyi loglar.

    `kurulu` NEDEN AYRI BİR ALAN: `Hucre.koruma` `carpisma:` bloğu yoksa ya
    da adı yanlış yazıldıysa sessizce None kalıyor (skills/cell.py:41-44)
    ve o hücrede her hareket KORUMASIZ. Sayaçların sıfır olması ile
    korumanın hiç kurulmamış olması EKRANDA aynı görünemez; tests/
    test_koruma.py:226 bunu "korumanın sessizce devre dışı kalması,
    olmamasından kötüdür" diye yazıyor.

    Sayaçlar SEANS BOYU birikir, tur başına sıfırlanmaz: pay seçilecek sayı
    bir turda değil seans boyunca görülen en dar boşluktur (Koruma:126-129).
    """

    installed: bool
    checked_moves: int = 0
    rejected_moves: int = 0
    # Hiç ölçüm olmadıysa None: math.inf'i milimetreye çevirip göstermek
    # "sonsuz boşluk var" demek olurdu.
    observed_tightest_mm: Optional[float] = None
    observed_tightest_pair: str = ""


def summary(guard: Optional[Guard]) -> GuardSummary:
    """Korumanın sayaçlarını sunumdan bağımsız bir özete çevirir.

    `koruma is None` → `kurulu=False`. Bu yolun sessiz olmaması ekranın
    işi; burada yalnız gerçek bildirilir.
    """
    if guard is None:
        return GuardSummary(installed=False)
    return GuardSummary(
        installed=True,
        checked_moves=guard.checked_moves,
        rejected_moves=guard.rejected_moves,
        observed_tightest_mm=round(guard.observed_tightest_m * 1000.0, 3)
        if guard.observed_tightest_m < math.inf else None,
        observed_tightest_pair=guard.observed_tightest_pair,
    )


def clearance_report(guard: Optional[Guard]) -> None:
    """Görev yolunda gözlenen en dar boşluk — payın ölçülerek seçilmesi için.

    İmzası ve LOG SATIRI DEĞİŞMEDİ (app/scenario.py:191,
    app/measure_collision.py:962 çağırıyor); sayıları artık `ozet()` üretiyor,
    yani ekrana giden sayı ile loga giden sayı tek yerden çıkıyor.
    """
    if guard is None:
        return
    report = summary(guard)
    log.event(
        _logger,
        "koruma_ozeti",
        checked_moves=report.checked_moves,
        rejected_moves=report.rejected_moves,
        observed_tightest_mm=report.observed_tightest_mm,
        observed_tightest_pair=report.observed_tightest_pair,
    )
