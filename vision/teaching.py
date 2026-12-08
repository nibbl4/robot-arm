"""Öğretilen parça tarifi — ölçülen tespitlerden model üretir.

Eşleştiricinin TERS yönüdür ve aynı katmanda durur:

    eslestirici → model + tespit  →  kimlik   ("bu leke vida_1_0")
    ogretme     → tespit          →  model    ("bu parçada 6 delik var, şurada")

Bu modülün varlık sebebi PROJE.md §2 madde 8: *"Operatör yeni bir plaka
tipini 10 dakika içinde tanıtabilir."* Bugüne kadar yeni parça tanıtmak
config/parts/*.yaml dosyasını elle düzenlemekti ve delik konumları bir ızgara
üreticisinden geliyordu — gerçek bir plakada delikler ızgarada olmayabilir,
operatörün elinde de o sayılar yoktur.

**Kılavuz ilke: ölçülen ile beyan edilen.**

    ÖLÇÜLEN   delik konumları. Kamera deliğin nerede olduğunu görür.
    BEYAN     plaka boyu, delik çapı, delik tipi. Kamera bunları söyleyemez:
              plaka boyu tespitin ön koşuludur (dedektör alan filtresini
              ondan türetir) ve pim deliği ile vida deliği optik olarak
              AYNIDIR. Operatör kumpasla ölçer ve ürün bilgisinden beyan eder.

Ayrımın karıştığı yerde sistem uydurmaya başlar: ölçemediği bir şeye sayı
verir, o sayı tarife girer, altı ay sonra kimse nereden geldiğini bilemez.

Modül **saf**tır: kol, kamera ve simülatör tanımaz, yalnız tespit listesi
tüketir. Aracın kendisi app/teach.py'dir. Ayrım sayesinde öğretme mantığı
render etmeden, saniyenin altında test edilebilir.
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Any, Optional, Sequence

from driver.base import Pose
from kinematics import frames
from vision.detector import KIND_HOLE, KIND_PART, Detection

# Öğretme neden başarısız — operatör ekranına aynen çıkar.
REASON_OK = "ok"
REASON_NO_PLATE = "no_plate"
REASON_NO_HOLES = "no_holes"
REASON_YAW_OUT_OF_RANGE = "yaw_out_of_range"
REASON_TOO_FEW_ROUNDS = "too_few_rounds"
REASON_SPREAD_TOO_LARGE = "spread_too_large"


@dataclass
class _Cluster:
    """Aynı deliği gösterdiği düşünülen ölçümler ve kümenin çapası."""

    anchor: tuple[float, float]
    members: list[tuple[float, float, float]]


@dataclass(frozen=True)
class MeasuredHole:
    """Bir deliğin öğretme turlarından çıkan ölçüsü.

    merkez_xy_parcada_m: turların ORTALAMASI. Tek kareden okumak gürültülüdür
        (ölçüldü: ham tespit 0.078 mm ort / 0.297 mm en kötü); ortalama bunu
        √n ile düşürür.
    sacilma_m: turların ortalamadan RMS uzaklığı. Tarifin kendisine girmez —
        operatöre "bu öğretme güvenilir mi" sorusunu cevaplar. Saçılma büyükse
        sebep genelde titreşim, kötü aydınlatma ya da kayan parçadır ve
        ortalama almak onu GİZLER; bildirilmezse kimse fark etmez.
    olculen_cap_m: tespit alanından çıkan çap. Tarife GİRMEZ — oraya
        operatörün kumpas değeri yazılır. Çapraz kontroldür: ikisi
        uyuşmuyorsa ya yanlış parça masadadır ya ölçek yanlıştır.
    ad: eşleştirme kimliği. `hole_0`, `hole_1`, ... biçimindedir ve TİPİ
        TAŞIMAZ — elle yazılmış tariflerdeki `vida_0_0` / `pim_0_0` kalıbının
        aksine. Sebebi: ad bir kimliktir, tip ise sonradan beyan edilen ve
        değişebilen bir bilgidir. Ad tipi taşısaydı operatör bir deliği pim
        diye işaretlediğinde adı da değişir, yani kimlik kırılırdı; üstelik
        tipin beyan edildiği bayrak (--kind <ad>=<tip>) o adı kullanıyor.
    """

    name: str
    center_xy_in_part_m: tuple[float, float]
    sightings: int
    spread_m: float
    worst_error_m: float
    measured_diameter_m: float


@dataclass(frozen=True)
class TeachingResult:
    """Bir öğretme koşusunun sonucu.

    Yetenek katmanının kalıbı (skills/results.py): istisna fırlatılmaz,
    sebep döndürülür. Öğretmenin başarısız olması olağan bir olaydır —
    plaka yamuk konmuştur, ışık kötüdür; operatör düzeltir ve tekrarlar.
    """

    valid: bool
    reason: str
    holes: tuple[MeasuredHole, ...] = ()
    round_count: int = 0
    rejected_clusters: int = 0
    max_spread_m: float = 0.0


def to_plate_frame(
    detections: Sequence[Detection],
) -> Optional[tuple[Pose, tuple[tuple[float, float, float], ...]]]:
    """Bir karedeki delikleri plaka çerçevesine indirir.

    Delik konumları dünya çerçevesinde gelir ve parça masada nerede duruyorsa
    ona göre değişir. Tarife girecek olan ise parçaya SABİT bağlı konumdur:
    parça nereye konursa konsun aynı kalan sayı. Dönüşüm plaka tespitinin
    pozuyla yapılır.

    Plaka bulunamazsa None döner — çapa noktası olmadan delik konumları
    hiçbir şey ifade etmez.

    Dönen çapa pozu z'siyle birlikte kullanılmaz; delikler zaten plakanın üst
    yüzeyindedir ve tarif iki boyutludur (x, y). Üçüncü boyut plaka
    kalınlığından türetilir, ölçülmez.
    """
    plates = [detection for detection in detections if detection.kind == KIND_PART]
    if not plates:
        return None
    plate_pose_in_world = plates[0].pose_in_world

    points: list[tuple[float, float, float]] = []
    for detection in detections:
        if detection.kind != KIND_HOLE:
            continue
        local = frames.express_in_frame(detection.pose_in_world, plate_pose_in_world)
        points.append(
            (
                local.position_m[0],
                local.position_m[1],
                float(detection.attributes.get("diameter_m", 0.0)),
            )
        )
    return plate_pose_in_world, tuple(points)


def yaw_accepted(plate_pose_in_world: Pose, yaw_range_rad: Optional[Sequence[float]]) -> bool:
    """Plakanın yönelimi beyan edilen aralıkta mı.

    Öğretme sırasında bu kontrol ŞARTTIR ve eşleştiricidekinden farklı bir iş
    yapar. Dikdörtgen plaka 180° dönme altında kendisiyle örtüşür; dedektör
    yaw'ı yarım tura indirger (vision/plate_detector.py). Öğretme anında
    plaka ters dururken ölçülen delik listesi kendi içinde tutarlı olur ama
    parçanın gerçeğine göre 180° dönüktür — ve bu HİÇBİR YERDE hataya yol
    açmaz, yalnızca her koşuda kimlikler ters atanır.

    Aralık null ise (besleme yönü bilinmiyorsa) kontrol yapılmaz; o durumda
    eşleştirici zaten belirsizliği raporlayacaktır.
    """
    if yaw_range_rad is None:
        return True
    _, _, yaw = _rpy(plate_pose_in_world)
    return float(yaw_range_rad[0]) <= yaw <= float(yaw_range_rad[1])


def is_symmetric(
    holes: Sequence[MeasuredHole], tolerance_m: float
) -> bool:
    """Delik örüntüsü 180° dönme altında kendisiyle örtüşüyor mu.

    NEDEN SORULUYOR: örtüşüyorsa görüntüde parçanın hangi ucunun ileri
    baktığını söyleyen HİÇBİR ŞEY yoktur. Eşleştirici bunu uydurmaz,
    belirsiz diye raporlar (`vision/matcher.py`, `_yaw_kabul`) — ama
    operatör o raporu ancak kol çalışırken görür. Öğretme anında sormak
    bedavadır ve düzeltmesi de bedavadır: besleme yönü yazılır, biter.

    Sorulmasaydı simetrik bir parça öncelsiz öğretilir, kol her turda
    örüntünün 180° dönmüş hâline gidebilir ve **sapma ölçüsünde bu hiç
    görünmez**: her delik bir deliğe oturur, yalnız YANLIŞ olanına.

    Tolerans eşleştiricinin `max_residual_m`'si ile aynı olmalı (3 mm):
    orada "aynı delik" sayılan mesafe budur ve simetri testi daha sıkı
    olsaydı, eşleştiricinin belirsiz bulacağı bir parçayı biz simetrik
    saymazdık.

    Tek delikli ya da boş örüntü simetrik SAYILMAZ: orada zaten yönelim
    çözülemez ve öğretme `min_holes` eşiğinde reddedilir.

    İKİ DELİKLİ ÖRÜNTÜ HER ZAMAN SİMETRİKTİR ve bu matematiksel bir
    gerçektir, kusur değil: iki nokta kendi orta noktasına göre daima
    örtüşür. `matcher.min_detections` 2 olduğu için iki delikli
    bir parça öncelsiz öğretilirse uyarı DAİMA çıkar — doğrusu da budur,
    iki delikten yönelim çözülemez.
    """
    if len(holes) < 2:
        return False

    for reflection in reflected_points(holes):
        nearest = min(
            math.dist(other.center_xy_in_part_m, reflection) for other in holes
        )
        if nearest > tolerance_m:
            return False
    return True


def reflected_points(
    holes: Sequence[MeasuredHole],
) -> tuple[tuple[float, float], ...]:
    """Örüntünün ağırlık merkezine göre 180° döndürülmüş hâli.

    `simetrik_mi` kararını tam olarak bu noktalar üzerinden veriyor ve
    öğretme arayüzü simetri uyarısını ÇİZERKEN de bunları kullanıyor
    (Faz 18 PR 5). Public olmasının tek sebebi bu: ayrı hesaplansaydı
    uyarı "simetrik" derken çizim örtüşmeyen iki küme gösterebilir ve
    operatör hangisine inanacağını bilemezdi.

    Sıra girdiyle AYNI: i'inci yansıma i'inci deliğin karşılığıdır.
    """
    if not holes:
        return ()

    center_x = sum(hole.center_xy_in_part_m[0] for hole in holes) / len(holes)
    center_y = sum(hole.center_xy_in_part_m[1] for hole in holes) / len(holes)
    return tuple(
        (
            2.0 * center_x - hole.center_xy_in_part_m[0],
            2.0 * center_y - hole.center_xy_in_part_m[1],
        )
        for hole in holes
    )


def merge(
    rounds: Sequence[Sequence[tuple[float, float, float]]],
    max_residual_m: float,
    min_sighting_ratio: float,
) -> TeachingResult:
    """Turların delik ölçümlerini kümeleyip tek bir tarif listesine indirger.

    Turlar arası eşleme en yakın komşuyladır ve eşik `max_residual_m`'dir —
    eşleştiricinin kullandığı sayının aynısı (3 mm). Delik yarıçapından (6 mm)
    küçük olduğu için gürültüye rahat, komşu deliğe kapalıdır.

    SINIR: bu tek geçişli bir kümelemedir ve saçılma eşiğin yarısını aşarsa
    sonuç ölçümlerin geliş sırasına bağlı olur — iki ölçüm birbirinden
    eşikten uzaksa hiçbir sıralama onları aynı deliğe koyamaz. Kusur değil,
    yöntemin matematiksel sınırı. Bu yüzden config/vision.yaml'daki
    `teaching.thresholds.max_spread_mm`, `matcher.max_residual_m`'nin
    yarısından küçük tutulur. Ölçülen saçılma 0.084 mm, yani o bölgeye hiç
    girilmiyor (marj ~18 kat).

    `min_sighting_ratio` altında kalan kümeler ATILIR. Sebebi: tek bir
    karede beliren bir yansıma ya da gölge de küme kurar. Gerçek bir delik
    her turda görünür; bir kez görünen şey delik değildir. Bu eleme olmadan
    öğretilen tarife hayalet delik girer ve kol boşluğa iner.

    Delikler plaka çerçevesinde satır satır (önce y, sonra x) dizilir. Sıra
    belirlenimci OLMAK ZORUNDA: ad eşleştirme kimliğidir ve aynı plaka iki
    kez öğretildiğinde aynı adlar çıkmalıdır.

    Ham (y, x) sıralaması bunu SAĞLAMAZ ve ölçüldü: aynı satırdaki altı
    deliğin y'leri gürültü yüzünden birbirine eşit çıkmıyor (-0.040024 /
    -0.039998 / -0.039968 m), dolayısıyla karşılaştırma daha ilk alanda
    biter ve x hiç devreye girmez — sıra deliklerin gerçek dizilişini değil
    gürültünün sırasını yansıtır. y bu yüzden `max_residual_m` genişliğinde
    bir banda yuvarlanır: o eşikten yakın iki delik zaten aynı delik sayılır,
    yani banttan dar bir satır ayrımı hiçbir durumda anlamlı olamaz.
    """
    if not rounds:
        return TeachingResult(False, REASON_TOO_FEW_ROUNDS)

    clusters: list[_Cluster] = []
    for round_points in rounds:
        for point in round_points:
            target = _nearest_cluster(clusters, point, max_residual_m)
            if target is None:
                clusters.append(_Cluster(anchor=(point[0], point[1]), members=[point]))
            else:
                target.members.append(point)

    min_sightings = max(1, math.ceil(len(rounds) * min_sighting_ratio))
    survivors = [cluster for cluster in clusters if len(cluster.members) >= min_sightings]
    rejected = len(clusters) - len(survivors)

    if not survivors:
        return TeachingResult(
            False, REASON_NO_HOLES, round_count=len(rounds), rejected_clusters=rejected
        )

    def _sort_key(cluster: "_Cluster"):
        x, y = _center(cluster.members)
        return (round(y / max_residual_m), x)

    survivors.sort(key=_sort_key)

    holes: list[MeasuredHole] = []
    max_spread = 0.0
    for idx, cluster in enumerate(survivors):
        center = _center(cluster.members)
        errors = [math.dist(center, (point[0], point[1])) for point in cluster.members]
        spread = math.sqrt(sum(deviation**2 for deviation in errors) / len(errors))
        max_spread = max(max_spread, spread)
        holes.append(
            MeasuredHole(
                name=f"hole_{idx}",
                center_xy_in_part_m=center,
                sightings=len(cluster.members),
                spread_m=spread,
                worst_error_m=max(errors),
                measured_diameter_m=statistics.mean(point[2] for point in cluster.members),
            )
        )

    return TeachingResult(
        valid=True,
        reason=REASON_OK,
        holes=tuple(holes),
        round_count=len(rounds),
        rejected_clusters=rejected,
        max_spread_m=max_spread,
    )


def to_recipe(
    name: str,
    result: TeachingResult,
    declaration: dict[str, Any],
    kinds: dict[str, Any],
) -> dict[str, Any]:
    """Ölçüm sonucunu config/parts/*.yaml biçimine çevirir.

    Delikler `extra_holes` listesinde AÇIKÇA durur ve `izgara` null'dır:
    gerçek plakada delikler ızgarada olmak zorunda değildir. Bu biçim mevcut
    hatta değişiklik gerektirmeden geçer — common/part_model.py ızgara
    yoksa boş liste döndürür ve eşleştirici satır/sütun bilgisine hiç bakmaz.

    Üretilen tarifte `simulasyon` bölümü YOKTUR: öğretme gerçek bir parçayı
    ölçer, sahne süslemesi üretmez. Bu tarifle simülasyon koşulacaksa o bölüm
    elle eklenir — ve eklenmesi gerektiği gerçeği tam da parca.* / simulasyon.*
    ayrımının işe yaradığının kanıtıdır.
    """
    return {
        "part": {
            "name": name,
            "body": {"size_m": list(declaration["size_m"])},
            "holes": {
                "diameter_m": declaration["diameter_m"],
                "depth_m": declaration["depth_m"],
                "filled_protrusion_m": declaration["filled_protrusion_m"],
                # Izgara YOK: konumlar ölçüldü, türetilmedi.
                "grid": None,
                "default_kind": declaration["default_kind"],
                "kinds": kinds,
                "special_kinds": [],
                "extra_holes": [
                    {
                        "name": hole.name,
                        "center_in_part_m": [
                            round(hole.center_xy_in_part_m[0], 6),
                            round(hole.center_xy_in_part_m[1], 6),
                        ],
                        "kind": declaration["kind_assignments"].get(
                            hole.name, declaration["default_kind"]
                        ),
                    }
                    for hole in result.holes
                ],
            },
            "orientation_prior": {
                "yaw_range_rad": (
                    list(declaration["yaw_range_rad"])
                    if declaration["yaw_range_rad"] is not None
                    else None
                )
            },
        }
    }


# --- küçük yardımcılar ---------------------------------------------------


def _nearest_cluster(
    clusters: list["_Cluster"],
    point: tuple[float, float, float],
    max_residual_m: float,
) -> Optional["_Cluster"]:
    """Noktanın katılacağı küme — eşik kümenin ÇAPASINA göre uygulanır.

    Çapa kümenin ilk noktasıdır ve sabittir. Kayan ortalamaya göre ölçmek
    caziptir (merkez gerçeğe yakınsar) ama kümenin kabul yarıçapını üyeler
    katıldıkça kaydırır: aynı üç ölçüm farklı sırayla geldiğinde farklı
    kümelenir. Ölçüldü — 0.070 / 0.072 / 0.068 dizisinde ilk ikisi birleşip
    merkezi 0.071'e taşıyor, üçüncüsü tam eşiğe düşüp float yuvarlamasıyla
    dışarıda kalıyor ve tek delik üç kümeye bölünüyor.

    Çapa gürültülü bir ilk ölçümdür, ama pratikte önemsiz: gerçek saçılma
    0.08 mm mertebesinde ölçüldü, eşik ise 3 mm — arada 37 kat marj var.
    Önemli olan davranışın sıradan bağımsız ve açıklanabilir olması.
    """
    best, best_distance = None, max_residual_m
    for cluster in clusters:
        dist_value = math.dist(cluster.anchor, (point[0], point[1]))
        if dist_value <= best_distance:
            best, best_distance = cluster, dist_value
    return best


def _center(cluster: Sequence[tuple[float, float, float]]) -> tuple[float, float]:
    return (
        statistics.mean(point[0] for point in cluster),
        statistics.mean(point[1] for point in cluster),
    )


def _rpy(pose: Pose) -> tuple[float, float, float]:
    """Kuaterniyondan roll-pitch-yaw. Yalnız yaw kullanılıyor."""
    x, y, z, w = pose.orientation_quat
    return (
        math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)),
        math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x)))),
        math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)),
    )
