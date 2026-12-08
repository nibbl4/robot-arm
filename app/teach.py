"""Öğretme modu — operatör yeni bir parça tipini tanıtır.

PROJE.md §2 madde 8: *"Operatör yeni bir plaka tipini 10 dakika içinde
tanıtabilir."* Bu araç o maddenin komut satırı tarafıdır.

**Mantık burada DEĞİL, `skills/teaching.py`'dedir.** Bu dosya yalnız
bayrakları okur, çekirdeği çağırır ve sonucu loglar. Ayrım Faz 17 içindir:
öğretme ekrandan da yapılacak (PROJE.md §10, "Faz 17 neden ayrı bir faz") ve
mantık argparse'a gömülü kalsaydı ikinci sunum onu kopyalamak zorunda
kalırdı. `skills/summary.py`'nin operatör ekranı için yaptığı ayrımın aynısı.

**İş bölümü — ölçülen ile beyan edilen:**

    OPERATÖR BEYAN EDER (kumpasla ölçer, ürün bilgisinden bilir)
      plaka boyu · delik çapı · delik derinliği · vida başı çıkıntısı
      besleme yönü (yaw aralığı) · her deliğin TİPİ

    SİSTEM ÖLÇER (kamera görür)
      her deliğin plaka çerçevesindeki KONUMU

Neden bu ayrım: plaka boyu ve delik çapı tespitin ÖN KOŞULUDUR — dedektör
alan filtrelerini onlardan türetir, bilinmeden hiçbir şey bulunamaz. Delik
tipi ise optik olarak görünmez: pim deliği ile vida deliği aynıdır. Sistemin
ölçemediği bir şeye sayı vermesi, altı ay sonra kimsenin nereden geldiğini
bilemeyeceği bir sayı üretir.

Araç iki ortamda da AYNI kodu koşar (app/calibrate_intrinsics.py'nin kalıbı):
simülasyonda parçayı sim/scene.py koyar, gerçek hücrede operatör masaya
koyar. Değişen tek şey parçanın nereden geldiğidir.

Örnek:

    .venv/bin/python app/teach.py --name plaka_v2 \\
        --size 0.12 0.08 0.006 --diameter 0.012 --depth 0.004 \\
        --kind screw_0=pin --measure

Örnekteki ölçüler HÜCREDEKİ parçanındır (config/cell.yaml, cell.part).
Beyan sahnedeki plakayla uyuşmazsa dedektör yanlış ölçüde bir kontur arar,
alan süzgecini geçemez ve öğretme "plaka_bulunamadi" der.
"""

from __future__ import annotations

import argparse
import logging
import sys
import time
from pathlib import Path
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (
    log,  # noqa: E402
    settings,  # noqa: E402
)
from driver.base import DriverError  # noqa: E402
from skills import teaching as core  # noqa: E402
from skills.cell import Cell  # noqa: E402

_logger = logging.getLogger("app.teach")


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    log.setup(settings.get(cell_cfg, "log"))

    cell_cfg["simulation"]["gui"] = options.gui
    cell_cfg["simulation"]["real_time"] = options.gui

    declaration_dict = _build_declaration(options, vision_cfg)
    declaration = core.Declaration.from_dict(declaration_dict, name=options.name)

    # ÜZERİNE YAZMA KONTROLÜ ÖLÇÜMDEN ÖNCE. Yedi saniye ölçüp sonunda
    # "dosya zaten var" demek, operatörün zamanını harcamanın yanında
    # hatayı ölçüme bağlı sanmasına yol açar. Arayüz aynı kuralı beyan
    # doğrulamasında uyguluyor (ui/teaching_window._beyani_oku).
    try:
        output_path = _output_path(options)
    except core.InvalidNameError as error_of:
        # `--name ../cell` config/parts/../cell.yaml, yani config/cell.yaml
        # demekti. PR 5'in üzerine yazma koruması bunu daralttı ama
        # kapatmadı: `--overwrite` ile birlikte hücre ayarı gerçekten
        # eziliyordu. Kapı artık çekirdekte (Faz 18 PR 6e); burada yalnız
        # yığın izi yerine anlaşılır bir ret yazılıyor.
        log.error(
            _logger, "teaching_not_started", reason="invalid_name", message=str(error_of)
        )
        return 1
    state = core.recipe_status(output_path)
    if state != core.RECIPE_ABSENT and not options.overwrite:
        log.error(
            _logger,
            "teaching_not_started",
            reason="recipe_exists",
            state=state,
            output=str(output_path),
            solution="--overwrite",
        )
        return 1

    start_s = time.monotonic()
    log.event(
        _logger, "teaching_started", name=options.name, **_declaration_summary(declaration_dict)
    )

    # Kurulum arayüzle ORTAK (skills/teaching.hucre_kur): ayrı yazılsalardı
    # biri geçici tarifi ya da parçayı sahneye koymayı atlayabilir ve bu
    # sessizce "plaka bulunamadi" olarak görünürdü.
    try:
        with core.build_cell(declaration, robot_cfg, cell_cfg, vision_cfg) as (
            cell,
            part_scene,
        ):
            result = core.measure(cell, declaration)
    except DriverError as error_of:
        log.error(
            _logger, "teaching_interrupted", reason=type(error_of).__name__, message=str(error_of)
        )
        return 1

    if not result.accepted:
        # Eşik reddini çekirdek `ogretme_reddedildi` diye zaten yazdı; aynı
        # olayı ikinci bir adla tekrarlamak günlüğü yanıltır.
        if not result.rejected_by_threshold:
            log.error(
                _logger,
                "teaching_failed",
                reason=result.reason,
                yaw_range_rad=declaration_dict["yaw_range_rad"],
            )
        return 1

    recipe = core.to_recipe(declaration, result)
    core.write(
        output_path, recipe, result.teaching, overwrite=options.overwrite
    )

    elapsed_s = time.monotonic() - start_s
    log.event(
        _logger,
        "teaching_done",
        name=options.name,
        hole=len(result.holes),
        round_no=result.round_count,
        rejected_clusters=result.teaching.rejected_clusters,
        max_spread_mm=round(result.max_spread_mm, 4),
        # Kumpas beyanı ile ölçülen çapın en büyük farkı — çapraz kontrol.
        max_diameter_difference_mm=round(result.max_diameter_difference_mm(declaration), 4),
        # Simetrik örüntü + besleme yönü beyan edilmemiş: kimlik belirsiz
        # kalır ve kol örüntünün 180° dönmüş hâline gidebilir. Kabulü
        # etkilemez ama tarifle birlikte kayda geçmesi şart.
        symmetry_warning=result.symmetry_warning,
        # §2 madde 8'in kabul testi: "10 dakika" bir iddiadır, ölçülmeden
        # yazılmaz. Bu süre sistemin payıdır; operatörün kumpasla ölçme
        # süresi buna dahil DEĞİLDİR ve asıl darboğaz odur.
        system_duration_s=round(elapsed_s, 2),
        output=str(output_path),
    )

    if options.measure:
        return _measure(result.teaching, part_scene)
    return 0


def _measure(result: Any, part_scene: Any) -> int:
    """Öğretilen konumları simülasyonun GERÇEK değerleriyle karşılaştırır.

    **Arayüze GEÇMEZ, komut satırında kalır.** Simülasyonun bildiği gerçek
    konumu okur ve gerçek hücrede öyle bir sayı yoktur — bilinseydi öğretmeye
    gerek olmazdı. `skills/summary.py`'nin baştan beri uyguladığı kural budur:
    operatörün gördüğü ekranda yalnız gerçek hücrede de elde edilebilen sayı
    durur. Bu bir mühendis aracıdır.
    """
    if part_scene is None:
        log.warning(_logger, "measurement_skipped", reason="no_true_position_on_a_real_cell")
        return 0

    truths = [
        (hole.name, hole.center_pose_in_part.position_m[:2])
        for hole in part_scene.holes()
    ]
    errors_mm: list[float] = []
    unmatched = 0

    for measured in result.holes:
        nearest, nearest_dist = None, float("inf")
        for name, true_xy in truths:
            dist_value = (
                (measured.center_xy_in_part_m[0] - true_xy[0]) ** 2
                + (measured.center_xy_in_part_m[1] - true_xy[1]) ** 2
            ) ** 0.5
            if dist_value < nearest_dist:
                nearest, nearest_dist = name, dist_value
        if nearest is None:
            unmatched += 1
            continue
        errors_mm.append(nearest_dist * 1000.0)

    if not errors_mm:
        log.error(_logger, "teaching_measurement_not_possible")
        return 1

    log.event(
        _logger,
        "teaching_accuracy",
        measured_hole=len(result.holes),
        true_holes=len(truths),
        unmatched=unmatched,
        mean_error_mm=round(sum(errors_mm) / len(errors_mm), 4),
        worst_error_mm=round(max(errors_mm), 4),
        max_spread_mm=round(result.max_spread_m * 1000.0, 4),
    )
    return 0


# --- beyan ---------------------------------------------------------------


def _build_declaration(options: argparse.Namespace, vision_cfg: dict) -> dict[str, Any]:
    """Operatörün beyan ettiği her şey tek sözlükte toplanır.

    Tip atamaları `--kind ad=tip` biçiminde gelir ve BEYANDIR: kamera bir
    deliğin pim mi vida mı olduğunu göremez.
    """
    kind_assignments: dict[str, str] = {}
    for record in options.kind or []:
        if "=" not in record:
            raise SystemExit(f"--kind must be written as 'name=type': {record!r}")
        name, kind = record.split("=", 1)
        kind_assignments[name.strip()] = kind.strip()

    # Katalog ayardan gelir, burada sabit durmaz: arayüz de aynı listeyi
    # gösteriyor ve iki kopya ayrışırsa aynı tip adı bir yerde geçerli, bir
    # yerde tanımsız olur.
    kinds = core.hole_kinds(vision_cfg)
    unknown = set(kind_assignments.values()) - set(kinds)
    if unknown:
        raise SystemExit(f"unknown hole type: {sorted(unknown)}")

    return {
        "size_m": options.size,
        "diameter_m": options.diameter,
        "depth_m": options.depth,
        "filled_protrusion_m": options.filled_protrusion,
        "default_kind": options.default_kind
        or str(settings.get(vision_cfg, "teaching.default_hole_kind")),
        "yaw_range_rad": None if options.no_yaw_range else options.yaw_range,
        "kind_assignments": kind_assignments,
        "kinds": kinds,
    }


def _declaration_summary(declaration: dict) -> dict:
    return {
        "size_m": declaration["size_m"],
        "diameter_m": declaration["diameter_m"],
        "yaw_range_rad": declaration["yaw_range_rad"],
    }


def _output_path(options: argparse.Namespace) -> Path:
    if options.output:
        return Path(options.output)
    return core.output_path(options.name)


# --- çekirdeğe köprü -----------------------------------------------------
#
# Aşağıdaki üç sarmalayıcı çekirdeğin düz sözlük biçimindeki karşılığıdır.
# Komut satırı bayrakları sözlük üretir (`_beyani_kur`); çekirdek ise tipli
# `Beyan` ister. Dönüşümün tek yerde durması için köprü burada.


def _temporary_recipe(declaration: dict[str, Any]) -> dict[str, Any]:
    return core.temporary_recipe(core.Declaration.from_dict(declaration))


def _collect_rounds(
    arm: Any,
    camera: Any,
    detector: Any,
    robot_cfg: dict,
    cell_cfg: dict,
    vision_cfg: dict,
) -> tuple[list[tuple], list]:
    cell = Cell(
        arm=arm,
        camera=camera,
        detector=detector,
        model=None,
        robot_cfg=robot_cfg,
        cell_cfg=cell_cfg,
        vision_cfg=vision_cfg,
    )
    rounds, plate_poses, _reason = core.collect_rounds(cell)
    return rounds, plate_poses


def _write_recipe(
    path: Path, recipe: dict, result: Any, declaration: dict, overwrite: bool = False
) -> None:
    # `beyan` kullanılmıyor: başlıktaki bütün sayılar ölçümden gelir. İmzada
    # duruyor çünkü çağıranların elinde zaten var ve çıkarmak onları bozar.
    core.write(path, recipe, result, overwrite=overwrite)


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Teaching mode: the operator declares the part and the system measures the hole "
            "positions"
        )
    )
    parser.add_argument("--name", required=True, help="name of the new part type")
    parser.add_argument(
        "--size", type=float, nargs=3, required=True, metavar=("X", "Y", "Z"),
        help="full size of the plate in metres (measured with a caliper)",
    )
    parser.add_argument(
        "--diameter", type=float, required=True, help=(
            "hole diameter in metres (measured with a caliper)"
        )
    )
    parser.add_argument(
        "--depth", type=float, required=True, help="hole depth in metres"
    )
    parser.add_argument(
        "--filled-protrusion", type=float, default=0.002,
        help="height of the screw head above the surface in metres",
    )
    parser.add_argument(
        # Varsayılan ayardan gelir: arayüz de aynı değeri kullanıyor ve
        # ayrışsalardı aynı parça iki yoldan farklı öğretilirdi.
        "--default-kind",
        default=None,
        help="type of holes with no type assigned (default: vision.yaml)",
    )
    parser.add_argument(
        "--yaw-range", type=float, nargs=2, default=[-0.5, 0.5], metavar=("LOW", "HIGH"),
        help="expected orientation range of the part on the line, radians",
    )
    parser.add_argument(
        "--no-yaw-range", action="store_true",
        help="feed direction unknown (the matcher reports the ambiguity)",
    )
    parser.add_argument(
        "--kind", action="append", metavar="NAME=TYPE",
        help="declare the type of one hole, e.g. --kind screw_0=pin (repeatable)",
    )
    parser.add_argument("--output", help="path to write the recipe file to")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="overwrite an existing recipe (<name>.yaml.bak is saved first)",
    )
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument(
        "--measure", action="store_true",
        help="compare the taught positions with the true values of the simulation",
    )
    return parser.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
