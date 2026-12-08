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
        --kind vida_0=pim --measure

Örnekteki ölçüler HÜCREDEKİ parçanındır (config/cell.yaml, hucre.parca).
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

    cell_cfg["simulasyon"]["gui"] = options.gui
    cell_cfg["simulasyon"]["gercek_zamanli"] = options.gui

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
            _logger, "ogretme_baslamadi", reason="gecersiz_ad", message=str(error_of)
        )
        return 1
    state = core.recipe_status(output_path)
    if state != core.RECIPE_ABSENT and not options.overwrite:
        log.error(
            _logger,
            "ogretme_baslamadi",
            reason="tarif_zaten_var",
            state=state,
            output=str(output_path),
            solution="--overwrite",
        )
        return 1

    start_s = time.monotonic()
    log.event(
        _logger, "ogretme_basladi", name=options.name, **_declaration_summary(declaration_dict)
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
            _logger, "ogretme_kesildi", reason=type(error_of).__name__, message=str(error_of)
        )
        return 1

    if not result.accepted:
        # Eşik reddini çekirdek `ogretme_reddedildi` diye zaten yazdı; aynı
        # olayı ikinci bir adla tekrarlamak günlüğü yanıltır.
        if not result.rejected_by_threshold:
            log.error(
                _logger,
                "ogretme_basarisiz",
                reason=result.reason,
                yaw_range_rad=declaration_dict["yaw_araligi_rad"],
            )
        return 1

    recipe = core.to_recipe(declaration, result)
    core.write(
        output_path, recipe, result.teaching, overwrite=options.overwrite
    )

    elapsed_s = time.monotonic() - start_s
    log.event(
        _logger,
        "ogretme_bitti",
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
        log.warning(_logger, "olcum_atlandi", reason="gercek_hucrede_gercek_konum_yok")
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
        log.error(_logger, "ogretme_olcumu_yapilamadi")
        return 1

    log.event(
        _logger,
        "ogretme_dogrulugu",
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
            raise SystemExit(f"--kind 'ad=tip' biciminde olmali: {record!r}")
        name, kind = record.split("=", 1)
        kind_assignments[name.strip()] = kind.strip()

    # Katalog ayardan gelir, burada sabit durmaz: arayüz de aynı listeyi
    # gösteriyor ve iki kopya ayrışırsa aynı tip adı bir yerde geçerli, bir
    # yerde tanımsız olur.
    kinds = core.hole_kinds(vision_cfg)
    unknown = set(kind_assignments.values()) - set(kinds)
    if unknown:
        raise SystemExit(f"tanimsiz delik tipi: {sorted(unknown)}")

    return {
        "boyut_m": options.size,
        "cap_m": options.diameter,
        "derinlik_m": options.depth,
        "dolu_cikinti_m": options.filled_protrusion,
        "varsayilan_tip": options.default_kind
        or str(settings.get(vision_cfg, "ogretme.varsayilan_delik_tipi")),
        "yaw_araligi_rad": None if options.no_yaw_range else options.yaw_range,
        "tip_atamalari": kind_assignments,
        "tipler": kinds,
    }


def _declaration_summary(declaration: dict) -> dict:
    return {
        "boyut_m": declaration["boyut_m"],
        "cap_m": declaration["cap_m"],
        "yaw_araligi_rad": declaration["yaw_araligi_rad"],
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
        description="Öğretme modu: operatör beyan eder, sistem delik konumlarını ölçer"
    )
    parser.add_argument("--name", required=True, help="yeni parça tipinin adı")
    parser.add_argument(
        "--size", type=float, nargs=3, required=True, metavar=("X", "Y", "Z"),
        help="plakanın tam boyu, metre (kumpasla ölçülür)",
    )
    parser.add_argument(
        "--diameter", type=float, required=True, help="delik çapı, metre (kumpasla ölçülür)"
    )
    parser.add_argument(
        "--depth", type=float, required=True, help="delik derinliği, metre"
    )
    parser.add_argument(
        "--filled-protrusion", type=float, default=0.002,
        help="vida başının yüzeyden çıkıntısı, metre",
    )
    parser.add_argument(
        # Varsayılan ayardan gelir: arayüz de aynı değeri kullanıyor ve
        # ayrışsalardı aynı parça iki yoldan farklı öğretilirdi.
        "--default-kind",
        default=None,
        help="tip atanmayan deliklerin tipi (varsayilan: vision.yaml)",
    )
    parser.add_argument(
        "--yaw-range", type=float, nargs=2, default=[-0.5, 0.5], metavar=("ALT", "UST"),
        help="parçanın hattaki beklenen yönelim aralığı, radyan",
    )
    parser.add_argument(
        "--no-yaw-range", action="store_true",
        help="besleme yönü bilinmiyor (eşleştirici belirsizliği raporlar)",
    )
    parser.add_argument(
        "--kind", action="append", metavar="AD=TIP",
        help="bir deliğin tipini beyan eder, ör. --kind vida_0=pim (tekrarlanabilir)",
    )
    parser.add_argument("--output", help="tarif dosyasının yazılacağı yol")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="var olan tarifin üstüne yaz (önce <ad>.yaml.yedek alınır)",
    )
    parser.add_argument("--gui", action="store_true", help="pencere aç")
    parser.add_argument(
        "--measure", action="store_true",
        help="öğretilen konumları simülasyonun gerçek değerleriyle karşılaştır",
    )
    return parser.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
