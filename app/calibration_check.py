"""Seans başı kalibrasyon kontrolü — PROJE.md §9.

    "Ayrıca her seans başında 60 saniyelik kalibrasyon kontrol rutini
     çalıştırılır: sabit işaretlere git, sapmayı ekrana yaz. Sapma
     büyümüşse mekanik oynamıştır — yazılımda hata aranmaz."

Bu cümle 2026-08-17'den beri belgede duruyordu ve karşılığı yazılmamıştı
(§10, Faz 11'in dört boşluğundan biri).

**NE ÖLÇÜLÜYOR.** Kalibrasyon gününde kaydedilmiş pozlara gidilir, her pozda
sabit işaret (satranç tahtası) görülür ve zincirden işaretin DÜNYA pozu
hesaplanır:

    işaret_dünyada = taban_dünyada · flanş_tabanda · kamera_flansta · işaret_kamerada
                       (ayar)        (koldan)       (hand_eye.yaml)     (solvePnP)

Bugünkü sonuç, referanstaki aynı poza ait sonuçla karşılaştırılır. Fark
büyümüşse zincirin bir halkası oynamıştır — braket, kamera vidası ya da kolun
kendisi. **Yazılım oynamamıştır**: aynı kod, aynı ayar, aynı çözücü.

**NEDEN KOL TEKRARLANABİLİRLİĞİ DEĞİL.** "Poza git, komutlananla varılanı
karşılaştır" çok daha ucuzdur ve kamera bile gerektirmez; ama braketin
oynamasını GÖREMEZ — kol hedefine gitmeye devam eder, yalnız kamera başka
yere bakar. §9'un yakalamak istediği arıza tam olarak budur.

**NEDEN skills/ ALTINDA DEĞİL.** Satranç tahtası tespiti cv2 işidir ve
yetenek katmanı cv2 bilmez (PROJE.md §4). Kontrol, diğer iki kalibrasyon
aracıyla aynı katmanda ve aynı kalıpta durur.

**EŞİK UYDURULMAZ.** Kalibrasyonun kendi ölçülmüş saçılmasının katıdır
(config/cell.yaml → calibration.check.threshold_factor). Kontrol "iyi mi" demez,
"DEĞİŞTİ Mİ" der; eşiğin dayanağı da o yüzden bir kalite hedefi değil,
ölçümün kendi gürültüsüdür.

**REFERANS YOKSA KONTROL GEÇMEZ.** `config/calib/check_reference.yaml`
bulunamazsa sonuç `no_reference`'tur ve seans HAZIR'a geçmez. Sessizce
"tamam" demek, kalibre edilmemiş bir hücreyi kalibre sanmaktır
(common/calibration.py'nin doktrini).
"""

from __future__ import annotations

import argparse
import logging
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app import calibrate_hand_eye, calibrate_intrinsics  # noqa: E402
from common import (  # noqa: E402
    calibration,
    factory,
    log,  # noqa: E402
    settings,
)
from driver.base import DriverError, Pose, RobotDriver  # noqa: E402
from driver.camera import Camera  # noqa: E402
from kinematics import frames  # noqa: E402
from skills.gate import Decision  # noqa: E402

_logger = logging.getLogger("app.calibration_check")

STATUS_PASSED = "passed"
STATUS_ERROR_GREW = "error_grew"
STATUS_NO_REFERENCE = "no_reference"
STATUS_MARKER_NOT_SEEN = "marker_not_seen"


@dataclass(frozen=True)
class CheckResult:
    """Bir kontrol koşusunun sonucu.

    `gecti` tek başına bakılacak alandır; geri kalanı operatöre NİÇİN
    sorusunun cevabını verir. Sapmalar mm cinsindendir (§3'ün bütün
    tablolarıyla aynı birim).
    """

    state: str
    pose_count: int = 0
    measured_pose: int = 0
    errors_mm: tuple[float, ...] = field(default_factory=tuple)
    mean_mm: Optional[float] = None
    worst_mm: Optional[float] = None
    threshold_mm: Optional[float] = None
    duration_s: float = 0.0
    budget_s: float = 0.0

    @property
    def passed(self) -> bool:
        return self.state == STATUS_PASSED

    def lines(self) -> list[tuple[str, str]]:
        """Operatör paneline çıkacak satırlar (app/screen.py biçimi)."""
        prefix = "" if self.passed else "!"
        lines = [
            (f"{prefix}calibration check", self.state),
            ("  poses seen", f"{self.measured_pose} / {self.pose_count}"),
        ]
        if self.mean_mm is not None:
            lines.append(("  mean shift", f"{self.mean_mm:.3f} mm"))
            lines.append(("  worst shift", f"{self.worst_mm:.3f} mm"))
            lines.append(("  limit", f"{self.threshold_mm:.3f} mm"))
        lines.append(("  duration", f"{self.duration_s:.1f} / {self.budget_s:.0f} s"))
        return lines


def check(
    arm: RobotDriver,
    camera: Camera,
    cell_cfg: dict[str, Any],
    reference: Optional[dict] = None,
    gate: Optional[Any] = None,
) -> CheckResult:
    """Referans pozlara gidip işaretin kaymasını ölçer.

    `referans` verilmezse diskten okunur. Testler açıkça verir: kalibrasyon
    dosyaları makineye özeldir (.gitignore) ve varlığına bağlı bir test temiz
    bir klonda başka sonuç verir.

    `kapi` OPERATÖRÜN DURDURMA YOLUDUR ve 2026-09-21'de eklendi. Bu kontrol
    seans başında, panel penceresi AÇIKKEN koşuyor ve kol altı poza gidiyor;
    o süre boyunca durdurma tuşu ÇALIŞMIYORDU çünkü bekleme
    `while not bitti_mi(): pass` biçimindeydi — `skills/waiting.py` tam bu
    kalıbı kaldırmak için yazılmıştı ama bu kopya gözden kaçmıştı.

    Kapı verilmezse davranış eskisiyle BİREBİR aynıdır: ölçüm araçları ve
    testler kapısız çağırmaya devam eder.
    """
    check_cfg = settings.get(cell_cfg, "calibration.check")
    budget_s = float(settings.get(check_cfg, "budget_s"))

    reference = reference if reference is not None else calibration.read_check_reference()
    if reference is None:
        log.error(
            _logger, "check_reference_missing",
            reason="run app/calibrate_hand_eye.py --write first",
        )
        return CheckResult(STATUS_NO_REFERENCE, budget_s=budget_s)

    camera_in_flange = calibration.read_hand_eye()
    if camera_in_flange is None:
        # El-göz ölçümü yoksa zincirin ortası eksiktir. Tasarım değerine
        # düşmek, ölçülmemiş bir montajı ölçülmüş gibi göstermek olurdu.
        log.error(_logger, "hand_eye_file_missing", reason="the middle of the chain is missing")
        return CheckResult(STATUS_NO_REFERENCE, budget_s=budget_s)

    context = _CheckContext.setup(arm, camera, cell_cfg, camera_in_flange, gate)

    start_s = arm.get_state().timestamp_s
    errors_mm: list[float] = []

    try:
        for record in reference["poses"]:
            measured = context.measure(record["camera_pose_in_world"])
            if measured is None:
                continue
            errors_mm.append(
                1000.0 * measured.position_distance_m(record["marker_pose_in_world"])
            )
    finally:
        # Kontrol düşse de tahta masada bırakılmaz.
        context.remove_marker()

    duration_s = arm.get_state().timestamp_s - start_s
    pose_count = len(reference["poses"])
    minimum_value = int(settings.get(check_cfg, "min_poses"))

    if len(errors_mm) < minimum_value:
        log.error(
            _logger, "check_marker_not_seen",
            seen=len(errors_mm), minimum_value=minimum_value, requested=pose_count,
        )
        return CheckResult(
            STATUS_MARKER_NOT_SEEN, pose_count=pose_count,
            measured_pose=len(errors_mm), duration_s=duration_s, budget_s=budget_s,
        )

    threshold_mm = (
        1000.0 * float(reference["hand_eye_residual_m"])
        * float(settings.get(check_cfg, "threshold_factor"))
    )
    worst = max(errors_mm)
    result = CheckResult(
        state=STATUS_PASSED if worst <= threshold_mm else STATUS_ERROR_GREW,
        pose_count=pose_count,
        measured_pose=len(errors_mm),
        errors_mm=tuple(round(value, 4) for value in errors_mm),
        mean_mm=round(sum(errors_mm) / len(errors_mm), 4),
        worst_mm=round(worst, 4),
        threshold_mm=round(threshold_mm, 4),
        duration_s=round(duration_s, 2),
        budget_s=budget_s,
    )
    log.event(
        _logger, "calibration_check",
        state=result.state, seen=result.measured_pose, requested=pose_count,
        mean_mm=result.mean_mm, worst_mm=result.worst_mm,
        threshold_mm=result.threshold_mm, duration_s=result.duration_s, budget_s=budget_s,
    )
    if result.duration_s > budget_s:
        # Bütçe bir ŞARTTIR (§9: "60 saniyelik rutin"). Aşılırsa kontrol
        # yine de geçerlidir ama şart tutmamıştır ve operatör bunu görmeli.
        log.warning(
            _logger, "check_budget_exceeded", duration_s=result.duration_s, budget_s=budget_s
        )
    return result


# --- ölçüm bağlamı --------------------------------------------------------


class _CheckContext:
    """Bir poza gidip işaretin DÜNYA pozunu ölçen zincir.

    Sınıf olmasının sebebi kapsülleme değil, **referans ile kontrolün aynı
    kodu koşmasını yapısal olarak garanti etmek.** İkisi ayrı yazılsaydı
    aralarındaki en küçük fark (başka bir iç parametre kaynağı, başka bir
    alt piksel penceresi) ilk seansta sahte bir kayma olarak raporlanırdı ve
    operatör olmayan bir arızayı arardı.
    """

    def __init__(self, arm, camera, cell_cfg, intrinsics, inner_corners, object_template,
                 camera_in_flange, base_in_world, target=None, gate=None) -> None:
        self._arm = arm
        self._gate = gate
        self._camera = camera
        self._cell_cfg = cell_cfg
        self._intrinsics = intrinsics
        self._inner_corners = inner_corners
        self._object_template = object_template
        self._camera_in_flange = camera_in_flange
        self._base_in_world = base_in_world
        self._target = target

    @classmethod
    def setup(cls, arm, camera, cell_cfg, camera_in_flange, gate=None) -> "_CheckContext":
        intrinsics, _ = calibrate_hand_eye.select_intrinsics(camera)
        target = factory.make_calibration_target(cell_cfg, arm)
        if target is not None:
            # Simülasyonda tahtayı sahne koyar; gerçek hücrede operatör koymuştur.
            target.place(
                _pose_from_settings(settings.get(cell_cfg, "calibration.intrinsics.pose_in_world"))
            )
        calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")
        return cls(
            arm, camera, cell_cfg, intrinsics,
            tuple(settings.get(calib_cfg, "inner_corners")),
            calibration.object_points(calib_cfg),
            camera_in_flange,
            _pose_from_settings(settings.get(cell_cfg, "cell.robot_base_in_world")),
            target,
            gate,
        )

    def remove_marker(self) -> None:
        """Tahtayı masadan alır.

        GERÇEK HÜCREDE BUNU OPERATÖR YAPAR ve kontrol bittiğinde yapması
        gerekir; simülasyonda kaldıran olmayınca tahta masada kalıyordu ve
        dedektör onu SAHTE LEKE olarak görüyordu (ölçüldü: operatör ekranında
        "modelde olmayan leke 10"). Simülasyonun gerçeği taklit etmesi
        gereken yer tam olarak burası — tahta orada bırakılırsa gerçek
        hücrede olmayan bir bozulma ölçülür.
        """
        if self._target is not None:
            self._target.remove_part()

    def _wait(self) -> bool:
        """Hareket bitene kadar bekler; operatör durdurursa False döner.

        `skills/waiting.hareket_bitene_kadar`ın kalıbı. O fonksiyon `Hucre`
        ister, burada `Hucre` yok — bu bir kalibrasyon aracı, yetenek katmanı
        değil — o yüzden aynı karar burada kuruluyor.

        KOL BURADA DURDURULUR, çağıranda değil: tuşa basma ile kolun durması
        arasına başka bir iş girmemeli.
        """
        while not self._arm.is_done():
            if self._gate is None:
                continue
            if self._gate.poll() is not Decision.CONTINUE:
                self._arm.stop()
                return False
        return True

    def measure(self, camera_pose_in_world: Pose) -> Optional[Pose]:
        """Bir pozdan işaretin dünya pozunu ölçer; görülemezse None."""
        try:
            self._arm.move_to_pose(
                calibrate_intrinsics._tip_pose_in_base(camera_pose_in_world, self._cell_cfg)
            )
        except DriverError:
            return None
        # MEŞGUL DÖNGÜ DEĞİL: `skills/waiting.py` tam bu kalıbı ortadan
        # kaldırmak için yazılmıştı ama bu kopya gözden kaçmıştı. Buradaki
        # önemli: kontrol SEANS BAŞINDA, panel penceresi açıkken koşuyor
        # (app/panel.py) ve kol altı poza giderken operatörün durdurma tuşu
        # ÇALIŞMIYORDU. Kapı yoksa davranış eskisiyle birebir aynı kalır.
        if not self._wait():
            return None

        # Poz ve görüntü AYNI ANDAN alınır; arası açılırsa zincir kayar.
        flange_in_base = self._arm.get_state().flange_pose_in_robot_base
        gray = cv2.cvtColor(self._camera.capture_frame().color, cv2.COLOR_BGR2GRAY)
        was_found, corners = cv2.findChessboardCorners(gray, self._inner_corners, None)
        if not was_found:
            return None

        corners = cv2.cornerSubPix(
            gray, corners, calibrate_intrinsics._SUBPIXEL_WINDOW, (-1, -1),
            calibrate_intrinsics._SUBPIXEL_CRITERIA,
        )
        solution = calibrate_hand_eye.board_pose_in_camera(
            self._object_template, corners, self._intrinsics
        )
        if solution is None:
            return None

        # ZİNCİR: taban(ayar) · flanş(kol) · kamera(hand_eye.yaml) · işaret(solvePnP)
        marker_in_camera = frames.from_matrix(solution[0], np.asarray(solution[1]).ravel())
        flange_in_world = frames.compose(self._base_in_world, flange_in_base)
        camera_in_world = frames.compose(flange_in_world, self._camera_in_flange)
        return frames.compose(camera_in_world, marker_in_camera)


# --- referansın üretilmesi ------------------------------------------------


def check_poses(cell_cfg: dict[str, Any]) -> list[Pose]:
    """Kontrolün kullanacağı kamera pozları — kalibrasyon pozlarının alt kümesi.

    Kalibrasyon listesinden EŞİT ARALIKLA seçilir: baştan N tane alınsaydı
    hepsi aynı azimut/mesafe bölgesinden gelirdi ve kontrol, kolun yalnız bir
    köşesindeki kaymayı görürdü.

    Poz sayısı 60 saniyelik bütçeden gelir (config/cell.yaml
    calibration.check.pose_count) ve o sayı ÖLÇÜLEREK belirlenmiştir.
    """
    calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")
    board_pose = _pose_from_settings(settings.get(calib_cfg, "pose_in_world"))
    all_items = calibrate_intrinsics.camera_poses(calib_cfg, board_pose, cell_cfg)
    requested = int(settings.get(cell_cfg, "calibration.check.pose_count"))
    if requested >= len(all_items):
        return all_items
    step = len(all_items) / requested
    return [all_items[int(order * step)] for order in range(requested)]


def make_reference(
    arm: RobotDriver,
    camera: Camera,
    cell_cfg: dict[str, Any],
    camera_in_flange: Pose,
) -> list[dict]:
    """Kontrolün karşılaştıracağı referansı ölçer — kalibrasyon gününde.

    Kontrolün KENDİ ölçüm zinciriyle (`_Baglam`) üretilir. Bu bir kolaylık
    değil şart: referans başka bir yolla hesaplansaydı, iki yol arasındaki
    fark ilk seansta "kayma" diye raporlanırdı.

    İşaretin görülemediği poz referansa GİRMEZ. Girseydi kontrol her seans
    o pozu deneyip göremeyecek ve "işaret görülmedi" sayısını şişirecekti.
    """
    context = _CheckContext.setup(arm, camera, cell_cfg, camera_in_flange)
    records: list[dict] = []
    try:
        for camera_pose in check_poses(cell_cfg):
            measured = context.measure(camera_pose)
            if measured is None:
                continue
            records.append(
                {"camera_pose_in_world": camera_pose, "marker_pose_in_world": measured}
            )
    finally:
        context.remove_marker()
    log.event(
        _logger, "check_reference_measured",
        requested=int(settings.get(cell_cfg, "calibration.check.pose_count")),
        saved_items=len(records),
    )
    return records


def _pose_from_settings(section: dict[str, Any]) -> Pose:
    return Pose.from_rpy(settings.get(section, "position_m"), settings.get(section, "rpy_rad"))


# --- betik ----------------------------------------------------------------


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Calibration check at the start of a session (§9)"
    )
    parser.add_argument("--gui", action="store_true", help="open a window")
    options = parser.parse_args(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    log.setup(settings.get(cell_cfg, "log"))
    cell_cfg["simulation"]["gui"] = options.gui
    cell_cfg["simulation"]["real_time"] = options.gui

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    try:
        result = check(arm, camera, cell_cfg)
    finally:
        camera.disconnect()
        arm.disconnect()

    return 0 if result.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
