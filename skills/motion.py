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

from common import log, settings
from driver.base import DriverError, IKUnsolvable, LimitViolation, Pose, StatusCode
from skills import guard as guard_module
from skills import waiting
from skills.cell import Cell
from skills.gate import Decision
from skills.results import (
    REASON_COLLISION_RISK,
    REASON_COULD_NOT_RETRACT,
    REASON_DRIVER_ERROR,
    REASON_IK_UNSOLVABLE,
    REASON_LIMIT_VIOLATION,
    REASON_NOT_REACHED,
    REASON_OK,
    REASON_OPERATOR_STOPPED,
    REASON_PRESS_BUDGET,
    REASON_TIMEOUT,
    MoveResult,
    TouchResult,
)

_logger = logging.getLogger(__name__)


def git(
    cell: Cell,
    target_pose_in_world: Pose,
    linear: bool = False,
    allowed_hole: Optional["guard_module.AllowedHole"] = None,
) -> MoveResult:
    """Ucu verilen poza götürür ve varışı doğrular.

    dogrusal=True ise uç düz çizgi izler (deliğe iniş gibi yaklaşmalarda).
    İstisna fırlatmaz: sürücünün üç ayrı hata yolu (IK çözümsüz, limit
    ihlali, zaman aşımı) sebebe çevrilir.

    KOMUT VERİLMEDEN ÖNCE YOL TARANIR (Faz 10 adım 3). Riskliyse kol hiç
    kıpırdamaz ve sebep `carpisma_riski` olur. `izinli_delik` yalnız
    `dokun` tarafından verilir: aletin plakaya girmesine izin verilen tek
    yer komutlanan hedef deliktir (skills/guard.py).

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
    target_in_base = cell.world_to_base(target_pose_in_world)
    start_s = cell.arm.get_state().timestamp_s

    while True:
        obstacle = _guard_check(cell, target_in_base, linear, allowed_hole)
        if obstacle is not None:
            log.warning(
                _logger, "koruma_hareketi_reddetti",
                pair=obstacle.pair,
                clearance_mm=round(obstacle.clearance_m * 1000.0, 3),
                waypoint=obstacle.waypoint,
                linear=linear,
            )
            return _failure(cell, REASON_COLLISION_RISK, start_s)

        try:
            if linear:
                cell.arm.move_linear(target_in_base)
            else:
                cell.arm.move_to_pose(target_in_base)
        except IKUnsolvable:
            return _failure(cell, REASON_IK_UNSOLVABLE, start_s)
        except LimitViolation:
            return _failure(cell, REASON_LIMIT_VIOLATION, start_s)
        except DriverError:
            return _failure(cell, REASON_DRIVER_ERROR, start_s)

        try:
            decision = waiting.wait_for_motion(cell)
        except DriverError:
            return _failure(cell, REASON_DRIVER_ERROR, start_s)

        if decision is Decision.CONTINUE:
            break
        if decision is Decision.STOP or cell.gate.wait_to_resume() is Decision.STOP:
            return _failure(cell, REASON_OPERATOR_STOPPED, start_s)

        log.event(_logger, "hareket_yeniden_komutlaniyor", linear=linear)

    state = cell.arm.get_state()
    if state.state is not StatusCode.READY:
        # bitti_mi() "hedefe varıldı" demez, "hareket bitti" der. Zaman aşımı
        # ve IK başarısızlığı da hareketi bitirir; ayrımı durum yapar.
        reason = REASON_TIMEOUT if state.state is StatusCode.ERROR else REASON_NOT_REACHED
        return _failure(cell, reason, start_s)

    return MoveResult(
        success=True,
        reason=REASON_OK,
        reached_pose_in_world=cell.tip_pose_in_world(),
        duration_s=state.timestamp_s - start_s,
    )


def touch(
    cell: Cell, model_name: str, target_pose_in_world: Pose, touch_cfg: dict[str, Any]
) -> TouchResult:
    """Deliğin üstüne gider, iner, temas eder, kalkar.

    Üç aşama: yaklaşma (serbest yol) → iniş (düz çizgi) → kalkış (düz çizgi).
    İniş ve kalkışın düz çizgi olması şart: serbest yolda uç deliğin içinden
    ya da plakanın üstünden geçebilir.

    Herhangi bir aşama başarısız olursa kol **güvenli yüksekliğe çekilir**.
    Bu olmazsa kol deliğin içinde takılı kalır ve sonraki hedef denemesi de
    düşer — tek bir hata bütün çevrimi götürür.
    """
    approach_height_m = float(settings.get(touch_cfg, "yaklasma_yuksekligi_m"))
    descent_depth_m = float(settings.get(touch_cfg, "inis_derinligi_m"))
    contact_dwell_s = float(settings.if_present(touch_cfg, "temas_bekleme_s", 0.0))

    aligned = _align_tip_orientation(cell, target_pose_in_world, touch_cfg)
    approach = _change_height(aligned, approach_height_m)
    descent = _change_height(aligned, -descent_depth_m)
    start_s = cell.arm.get_state().timestamp_s

    # Aletin plakaya girmesine izin verilen TEK yer bu deliktir. Üç hareketin
    # üçüne de verilir: yaklaşırken ve kalkarken de alet plakanın başka bir
    # yerine dalmamalıdır.
    allowed_hole = _allowed_hole(cell, model_name)

    approach_result = git(cell, approach, allowed_hole=allowed_hole)
    if not approach_result.success:
        return _touch_failed(cell, model_name, descent, approach_result.reason, start_s)

    descent_result = git(cell, descent, linear=True, allowed_hole=allowed_hole)
    if not descent_result.success:
        # Kol iniş yolunun ortasında kalmış olabilir; yaklaşmaya geri çekilir.
        _retract_to_safe_height(cell, approach)
        return _touch_failed(cell, model_name, descent, descent_result.reason, start_s)

    # Temas anı: uç aşağıdayken FİİLİ poz okunur. Ölçülen sayı budur.
    tip_pose = cell.tip_pose_in_world()
    error_m = _horizontal_distance_m(tip_pose, descent)
    vertical_error_m = _vertical_difference_m(tip_pose, descent)

    # BASTIRMA BÜTÇESİ. Koruma bunu önceden göremez: bastırma hareket
    # SIRASINDA oluşur ve kolun komutunu aşmasıdır. Ek yoklama maliyeti yok —
    # dikey sapma zaten yukarıda okundu. Aşılırsa dokunuş başarısız sayılır ve
    # kol güvenli yüksekliğe çekilir; bir sonraki deliğe sessizce geçilmez.
    budget_m = _press_budget_m(cell)
    if budget_m is not None and vertical_error_m < -budget_m:
        log.warning(
            _logger, "bastirma_butcesi_asildi",
            hole=model_name,
            press_mm=round(-vertical_error_m * 1000.0, 3),
            budget_mm=round(budget_m * 1000.0, 3),
        )
        _retract_to_safe_height(cell, approach)
        return TouchResult(
            success=False,
            reason=REASON_PRESS_BUDGET,
            model_name=model_name,
            target_pose_in_world=descent,
            tip_pose_in_world=tip_pose,
            error_m=error_m,
            vertical_error_m=vertical_error_m,
            duration_s=cell.arm.get_state().timestamp_s - start_s,
        )

    if contact_dwell_s > 0.0:
        if waiting.wait_duration(cell, contact_dwell_s) is not Decision.CONTINUE:
            # UÇ PLAKANIN İÇİNDEYKEN DURDURULDU. Ölçüm alınmaz ve kol
            # güvenli yüksekliğe ÇEKİLİR: bırakılırsa alet delikte kalır,
            # sonraki tur oradan başlar ve tek durdurma bütün çevrimi
            # götürür (bu fonksiyonun docstring'indeki gerekçe).
            #
            # Çekme hareketi de yoklanır, yani operatör tuşu basılı
            # tutuyorsa o da durur. Doğrusu budur: kolun kıpırdamamasını
            # isteyen operatörün kararı, kurtarma girişiminden önce gelir.
            # Çekilemezse `_guvenli_yukseklige_cek` loga yazar.
            _retract_to_safe_height(cell, approach)
            return _touch_failed(
                cell, model_name, approach, REASON_OPERATOR_STOPPED, start_s
            )

    retract_result = git(cell, approach, linear=True, allowed_hole=allowed_hole)
    if not retract_result.success:
        _retract_to_safe_height(cell, approach)
        return TouchResult(
            success=False,
            reason=REASON_COULD_NOT_RETRACT,
            model_name=model_name,
            target_pose_in_world=descent,
            tip_pose_in_world=tip_pose,
            error_m=error_m,
            vertical_error_m=vertical_error_m,
            duration_s=cell.arm.get_state().timestamp_s - start_s,
        )

    return TouchResult(
        success=True,
        reason=REASON_OK,
        model_name=model_name,
        target_pose_in_world=descent,
        tip_pose_in_world=tip_pose,
        error_m=error_m,
        vertical_error_m=vertical_error_m,
        duration_s=cell.arm.get_state().timestamp_s - start_s,
    )


# --- yardımcılar ---------------------------------------------------------


def _guard_check(
    cell: Cell,
    target_in_base: Pose,
    linear: bool,
    allowed_hole: Optional["guard_module.AllowedHole"],
) -> Optional["guard_module.GuardResult"]:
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
    guard = cell.guard
    if guard is None:
        return None

    state = cell.arm.get_state()
    start_angles = state.joint_angles_rad
    target_angles = guard_module.target_configuration(
        cell.arm, target_in_base, start_angles
    )
    if target_angles is None:
        return None

    if not linear:
        configurations = guard.joint_path(start_angles, target_angles)
    else:
        configurations = _linear_configurations(
            cell, state.tip_pose_in_robot_base, target_in_base, start_angles
        )
        if configurations is None:
            return None

    result = guard.inspect(configurations, allowed_hole)
    return None if result.safe else result


def _linear_configurations(
    cell: Cell,
    start_in_base: Pose,
    target_in_base: Pose,
    seed: Any,
) -> Optional[list[tuple[float, ...]]]:
    """Düz çizginin ara noktalarını eklem duruşlarına çevirir.

    Adım, sürücünün kendi `dogrusal_adim_m`'i ile aynıdır — koruma başka bir
    sıklıkla tararsa, sürücünün geçtiği bir noktayı atlayabilir.

    Bir ara nokta çözülemezse None döner ve koruma susar: hareketi sürücü
    zaten `ik_cozumsuz` ile düşürecektir.
    """
    step_m = float(settings.get(cell.robot_cfg, "hareket.dogrusal_adim_m"))
    start = start_in_base.position_m
    target = target_in_base.position_m
    length_m = math.dist(start, target)
    count = max(2, int(math.ceil(length_m / step_m)) + 1)

    configurations: list[tuple[float, ...]] = []
    previous = seed
    for step in range(count):
        ratio = step / (count - 1)
        intermediate = Pose(
            position_m=tuple(
                b + (h - b) * ratio for b, h in zip(start, target)
            ),
            orientation_quat=target_in_base.orientation_quat,
        )
        solution = guard_module.target_configuration(cell.arm, intermediate, previous)
        if solution is None:
            return None
        configurations.append(solution)
        previous = solution
    return configurations


def _allowed_hole(cell: Cell, model_name: str) -> Optional["guard_module.AllowedHole"]:
    """Hedef deliğin izin silindiri — koruma için.

    Silindiri koruma kendisi kurar ve merkezini OTURTMADAN alır, buradan
    verilen hedeften değil: hedefe göre kurulsaydı muafiyet hedefle birlikte
    kayardı (skills/guard.py, `izinli_delik`).
    """
    if cell.guard is None:
        return None
    collision_cfg = settings.if_present(cell.robot_cfg, "carpisma")
    if collision_cfg is None:
        return None
    return cell.guard.allowed_hole(
        model_name, float(settings.if_present(collision_cfg, "oturtma_payi_m", 0.0))
    )


def _press_budget_m(cell: Cell) -> Optional[float]:
    """Bastırma bütçesi — ayarda yoksa kontrol yapılmaz (None)."""
    collision_cfg = settings.if_present(cell.robot_cfg, "carpisma")
    if collision_cfg is None:
        return None
    budget = settings.if_present(collision_cfg, "bastirma_butcesi_m")
    return float(budget) if budget is not None else None



def tip_orientation(target: Pose, base_in_world: Pose, touch_cfg: dict[str, Any]) -> Pose:
    """Ucun yönelimini belirler: aşağı bakar, yaw kolun uzanma yönünde.

    Roll/pitch ayardan gelir (yatay plakada roll=pi, yani uç dik aşağı).
    Yaw hesaplanır çünkü uç kendi ekseni etrafında simetriktir — o serbestlik
    derecesi ters kinematiği rahatlatmak için kullanılır.

    EĞİK PARÇADA bu yetmez: o zaman roll/pitch delik ekseninden türetilmeli.
    Bugünkü parça yatay, ayar da öyle söylüyor; varsayım ayarda görünür
    durduğu için değiştiği gün burası kod değil ayar değişikliğidir.

    NEDEN AÇIK (alt çizgisiz): bu kural artık çevrimin dışından da soruluyor.
    `app/measure_torque.py` J2 torkunu görev duruşlarında ölçerken kolun o hedefe
    HANGİ duruşla gideceğini bilmek zorunda — kamera braketi alet ekseninin
    70 mm yanında olduğu için yaw, braketin moment kolunu doğrudan döndürür.
    Kuralın ikinci bir kopyası yazılsaydı sessizce ayrışırdı: ölçüm bir duruşu,
    çevrim başkasını kullanırdı ve fark yalnız sayılarda görünürdü.
    """
    roll, pitch = settings.get(touch_cfg, "uc_roll_pitch_rad")
    if not bool(settings.if_present(touch_cfg, "yaw_otomatik", True)):
        return target

    yaw = math.atan2(
        target.position_m[1] - base_in_world.position_m[1],
        target.position_m[0] - base_in_world.position_m[0],
    )
    return Pose.from_rpy(target.position_m, [float(roll), float(pitch), yaw])


def _align_tip_orientation(cell: Cell, target: Pose, touch_cfg: dict[str, Any]) -> Pose:
    return tip_orientation(target, cell.robot_base_in_world(), touch_cfg)


def _change_height(pose: Pose, delta_z_m: float) -> Pose:
    return Pose(
        position_m=(pose.position_m[0], pose.position_m[1], pose.position_m[2] + delta_z_m),
        orientation_quat=pose.orientation_quat,
    )


def _horizontal_distance_m(left_side: Pose, right_side: Pose) -> float:
    """Yalnız x-y. Dikey bileşen buraya KARIŞTIRILMAZ: delik ağzının z'si
    ölçülen değil bilinen bir büyüklüktür (yüzey yüksekliği), o yüzden yatay
    sapma görüntü+kol doğruluğunun ölçüsüdür.

    DİKKAT — bu gerekçe HEDEFİN z'si içindir, kolun VARDIĞI z'nin hatası
    için değil. İkisi ayrı şeylerdir ve ikincisi 2026-09-06'ya kadar hiç
    ölçülmedi. Ölçülünce en derin bastırma 3.124 mm çıktı, yani buradaki
    yatay sayının altı katı. Dikey bileşen artık _dikey_fark_m ile ayrıca
    taşınıyor; bu fonksiyon §3'ün geçmişiyle karşılaştırılabilirlik için
    olduğu gibi bırakıldı."""
    return math.dist(left_side.position_m[:2], right_side.position_m[:2])


def _vertical_difference_m(tip_pose: Pose, target: Pose) -> float:
    """Ucun komutlanan düzleme göre İŞARETLİ dikey konumu.

    negatif = düzlemin altında (bastırma) · pozitif = üstünde (değmemiş).
    İşaret bilerek korunuyor; gerekçesi skills/results.py DokunSonucu.
    """
    return tip_pose.position_m[2] - target.position_m[2]


def _retract_to_safe_height(cell: Cell, safe_pose: Pose) -> None:
    """Hata sonrası kolu deliğin üstüne çeker. Başarısız olursa sessiz kalır.

    Buradaki hata bilerek yutulur: zaten bir hata yönetimi içindeyiz ve
    kurtarma girişiminin kendisi çevrimi düşürmemeli. Loga yazılır.
    """
    try:
        result = git(cell, safe_pose)
        if not result.success:
            log.warning(_logger, "guvenli_yukseklige_cekilemedi", reason=result.reason)
    except DriverError as error_of:
        log.warning(_logger, "guvenli_yukseklige_cekilemedi", reason=type(error_of).__name__)


def _failure(cell: Cell, reason: str, start_s: float) -> MoveResult:
    log.warning(_logger, "git_basarisiz", reason=reason)
    return MoveResult(
        success=False,
        reason=reason,
        reached_pose_in_world=cell.tip_pose_in_world(),
        duration_s=cell.arm.get_state().timestamp_s - start_s,
    )


def _touch_failed(
    cell: Cell, model_name: str, target: Pose, reason: str, start_s: float
) -> TouchResult:
    log.warning(_logger, "dokun_basarisiz", hole=model_name, reason=reason)
    return TouchResult(
        success=False,
        reason=reason,
        model_name=model_name,
        target_pose_in_world=target,
        tip_pose_in_world=cell.tip_pose_in_world(),
        duration_s=cell.arm.get_state().timestamp_s - start_s,
    )
