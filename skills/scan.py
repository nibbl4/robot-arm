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

from common import log, settings
from driver.base import DriverError, Pose
from skills import targets as target_selector
from skills import waiting
from skills.cell import Cell
from skills.gate import Decision
from skills.motion import git
from skills.results import (
    REASON_DRIVER_ERROR,
    REASON_INVALID_FIT,
    REASON_NO_DETECTION,
    REASON_NO_TARGET,
    REASON_NOT_REACHED,
    REASON_OK,
    REASON_OPERATOR_STOPPED,
    ScanResult,
)
from vision import matcher
from vision.diagnostics import DiagnosticsProvider

_logger = logging.getLogger(__name__)


def scan_part(cell: Cell, scan_cfg: dict[str, Any]) -> ScanResult:
    """Tarama pozlarını sırayla dener, ilk başarılı sonucu döndürür.

    Birden çok poz denenmesinin sebebi tek bir bakış geometrisine körleşmemek:
    plaka kenara yakın düştüğünde ya da bir delik kolun gölgesinde kaldığında
    başka bir açıdan bakmak çözer. `ilk_basarili_yeter` kapatılırsa hepsi
    denenir ve en çok hedef üreten seçilir (çevrim süresi pahasına).
    """
    pose_names = list(settings.get(scan_cfg, "tarama_pozlari"))
    first_is_enough = bool(settings.if_present(scan_cfg, "ilk_basarili_yeter", True))
    defined = {
        str(settings.get(pose, "ad")): pose
        for pose in settings.get(cell.cell_cfg, "tarama.pozlar")
    }

    start_s = cell.arm.get_state().timestamp_s
    best: ScanResult | None = None
    tried = 0

    for name in pose_names:
        if name not in defined:
            raise DriverError(
                f"senaryoda tanimsiz tarama pozu: {name!r} "
                f"(cell.yaml'da olanlar: {sorted(defined)})"
            )
        tried += 1
        result = _scan_at_one_pose(cell, defined[name], name, tried, start_s)
        if result.success and first_is_enough:
            return result
        if result.reason == REASON_OPERATOR_STOPPED:
            # Sıradaki poz DENENMEZ: operatör durdurduysa başka bir açıdan
            # bakmak da bir harekettir ve o da durdurulmuş sayılır.
            return result
        if best is None or len(result.targets) > len(best.targets):
            best = result

    return best if best is not None else ScanResult(False, REASON_NOT_REACHED)


def _scan_at_one_pose(
    cell: Cell, scan_pose: dict, name: str, tried: int, start_s: float
) -> ScanResult:
    arrival_reason = go_to_scan_pose(cell, scan_pose)
    if arrival_reason != REASON_OK:
        return ScanResult(
            False, arrival_reason, used_scan_pose=name, tried_pose_count=tried
        )

    wait_s = float(settings.get(cell.cell_cfg, "tarama.bekleme_s"))
    if wait_s > 0.0:
        if waiting.wait_duration(cell, wait_s) is not Decision.CONTINUE:
            # Durulum beklemesi kesildi: kare alınmaz. Alınsaydı kol daha
            # titrerken çekilmiş bir kareden hedef üretilirdi.
            return ScanResult(
                False,
                REASON_OPERATOR_STOPPED,
                used_scan_pose=name,
                tried_pose_count=tried,
            )

    # Poz ve kare AYNI ANDA alınır; arası açılırsa dünya koordinatları kayar.
    camera_pose_in_world = cell.camera.get_pose_in_world()
    frame = cell.camera.capture_frame()
    detections, diagnostics = _find(cell, frame, camera_pose_in_world)
    if not detections:
        return ScanResult(
            False, REASON_NO_DETECTION, used_scan_pose=name, tried_pose_count=tried,
            frame=frame, camera_pose_in_world=camera_pose_in_world, diagnostics=diagnostics,
        )

    pose_fit = matcher.fit_pose(detections, cell.model, cell.vision_cfg)
    items_list = target_selector.select(pose_fit, cell.model, cell.vision_cfg)
    duration_s = cell.arm.get_state().timestamp_s - start_s

    if not items_list.valid:
        return ScanResult(
            False,
            REASON_INVALID_FIT,
            used_scan_pose=name,
            tried_pose_count=tried,
            pose_fit=pose_fit,
            duration_s=duration_s,
            frame=frame,
            camera_pose_in_world=camera_pose_in_world,
            diagnostics=diagnostics,
        )

    log.event(
        _logger,
        "tarama_tamam",
        pose=name,
        target=len(items_list.targets),
        skipped=len(items_list.skipped_items),
        residual_mm=round(pose_fit.residual_rms_m * 1000.0, 4),
    )
    return ScanResult(
        success=bool(items_list.targets),
        reason=REASON_OK if items_list.targets else REASON_NO_TARGET,
        targets=items_list.targets,
        skipped_items=items_list.skipped_items,
        used_scan_pose=name,
        tried_pose_count=tried,
        pose_fit=pose_fit,
        duration_s=duration_s,
        frame=frame,
        camera_pose_in_world=camera_pose_in_world,
        diagnostics=diagnostics,
    )


def _find(cell: Cell, frame, camera_pose_in_world: Pose):
    """Tespitleri ve -- dedektör verebiliyorsa -- o karenin tanısını alır.

    Tanı İSTEĞE BAĞLI bir yetenektir ve bu bilinçli: "yüzey parlaklığı" ya
    da "doygunluk oranı" klasik eşiklemeye özgü kavramlardır, öğrenme
    tabanlı bir dedektörde karşılıkları yoktur (vision/diagnostics.py:111-116).
    Zorunlu bir metot onu bu sayıları UYDURMAYA zorlardı. Çağıran soruyor,
    yoksa tanısız çalışıyor.

    `TaniVerebilen` `runtime_checkable` olduğu için `isinstance` yalnız
    metot VARLIĞINA bakar; belgelenen kullanım da bu.

    ÜRETİM DEDEKTÖRÜNDE İKİ YOL AYNI KODDUR: `PlakaDedektoru.bul`
    (plaka_dedektoru.py:137) gövdesi `return self.bul_ve_tani(...)[0]`.
    Yani bu değişiklik §3 rakamlarını kıpırdatamaz ve
    tests/test_detector_synthetic.py:480 iki yolun float eşitliğini zaten
    koruyor. Kıpırdarsa dedektörde bir ayrışma var demektir.
    """
    intrinsics_of = cell.camera.intrinsics_of()
    if isinstance(cell.detector, DiagnosticsProvider):
        detections, diagnostics = cell.detector.find_with_diagnostics(
            frame, intrinsics_of, camera_pose_in_world
        )
        return list(detections), diagnostics
    return cell.detector.find(frame, intrinsics_of, camera_pose_in_world), None


def go_to_scan_pose(cell: Cell, scan_pose: dict) -> str:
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
    return_reason = return_to_start(cell)
    if return_reason != REASON_OK:
        return return_reason
    target = Pose.from_rpy(
        settings.get(scan_pose, "konum_m"), settings.get(scan_pose, "rpy_rad")
    )
    result = git(cell, cell.base_to_world(target))
    return REASON_OK if result.success else result.reason


def return_to_start(cell: Cell) -> str:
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
        target_angles = settings.get(cell.robot_cfg, "robot.baslangic_eklem_acilari_rad")
        while True:
            cell.arm.move_joints(target_angles)
            decision = waiting.wait_for_motion(cell)
            if decision is Decision.CONTINUE:
                break
            # Eklem uzayında gidiliyor: yeniden komutlamak için koruma
            # denetimine gerek yok, çünkü hedef duruş sabit ve bilinen
            # noktadır — git() ile aradaki fark budur.
            if decision is Decision.STOP or cell.gate.wait_to_resume() is Decision.STOP:
                log.warning(_logger, "baslangica_donus_durduruldu")
                return REASON_OPERATOR_STOPPED
    except DriverError as error_of:
        log.warning(
            _logger, "baslangic_durusuna_donulemedi", reason=type(error_of).__name__
        )
        return REASON_DRIVER_ERROR
    return REASON_OK

