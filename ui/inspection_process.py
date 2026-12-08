"""Denetim ekranının ÇOCUK SÜRECİ: kamera, dedektör ve kalite hükmü burada koşar.

`ui/measurement_process.py`'nin kardeşi ve aynı sebeplerle ayrı süreç: PyBullet
kare render'ı 565 ms sürüyor (PROJE.md §8) ve Qt'nin olay döngüsü ile aynı
süreçte olsa pencere donardı. Çizim de burada yapılır; kuyruktan HAM kare
değil ÇİZİLMİŞ kare geçer.

Kol denetim boyunca HAREKET ETMEZ: oturumun başında bir kez tarama pozuna
gider (kamera kolun ucunda olduğu için), sonra parçalar önüne gelir.
Simülasyonda "parça gelmesi" `ParcaSahnesi.yerlestir()`; gerçek hücrede
operatör parçayı koyar ve o çağrı yoktur (`parca_sahnesi` None).

İSTEK BAŞINA İSTİSNA YAKALANIR, süreç ölmez: bir denetimin patlaması
operatörün bir sonrakini denemesini engellememeli. Kurulum istisnası
ölümcüldür.
"""

from __future__ import annotations

import dataclasses
import time
from typing import Any, Mapping, Optional

import numpy as np

from common import log, settings
from common import part_model as part_model_module
from skills import quality
from skills import scan as scan_skill
from skills import teaching as core
from skills.gate import FlagGate
from skills.inspection import Inspector
from vision import drawing

REQUEST_INSPECT = "inspect"
REQUEST_SHUTDOWN = "shutdown"
# Bağlantıyı koparmadan denetlenen parça tarifini değiştirir (istek[1]: tarif
# yolu, config/ köküne göre, ör. "parts/plate_small.yaml").
REQUEST_RECIPE = "recipe"

MESSAGE_READY = "ready"
MESSAGE_RESULT = "result"
MESSAGE_ERROR = "error"
MESSAGE_RECIPE = "recipe"  # (ad, delik adedi)

_CLASS = {
    quality.FINDING_OK: drawing.CLASS_QUALITY_OK,
    quality.FINDING_UNCERTAIN: drawing.CLASS_QUALITY_UNCERTAIN,
    quality.FINDING_NOT_DRILLED: drawing.CLASS_QUALITY_NONE,
    quality.FINDING_SHIFTED: drawing.CLASS_QUALITY_DEFECT,
    quality.FINDING_BAD_DIAMETER: drawing.CLASS_QUALITY_DEFECT,
    quality.FINDING_WRONG_CONTENT: drawing.CLASS_QUALITY_DEFECT,
}


def drawn_packet(result, cell_cfg: Mapping[str, Any]):
    """Denetim sonucunun paketini, işaretleri çizilmiş kareyle doldurur."""
    # NUMARA = deliğin delik tablosundaki sırası (1'den). İşaretler ve tablo
    # satırları aynı döngüden, aynı sırayla çıkar (`skills/inspection.py:
    # Denetci._isaretler` ve `denetle`, ikisi de `hukum.bulgular`'ı geziyor),
    # yani i. işaret i. bulgudur. Kadrajda yazı yok; ad tabloda okunur.
    marks = [
        drawing.Mark(i.position_in_world, i.label, _CLASS[i.finding], no=order)
        for order, i in enumerate(result.marks, start=1)
    ]
    drawn = drawing.draw_marks(
        result.frame_color, result.intrinsics_of, result.camera_pose_in_world,
        marks, settings.get(cell_cfg, "operator"),
    )
    # `Kare.renk` zaten BGR (driver/camera.py), çizim de BGR: çevirme yok.
    return dataclasses.replace(
        result.packet, annotated_frame_bgr=np.ascontiguousarray(drawn)
    )


def run(
    request_queue,
    reply_queue,
    stop_signal,
    robot_cfg: Mapping[str, Any],
    cell_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    recipe_path: Optional[str] = None,
) -> None:
    """Çocuk süreç: bir kez bağlanır, istekleri sırayla karşılar.

    `tarif_yolu` None ise denetlenen tarif ayardaki `cell.part.definition_file`dır.
    Sahnedeki (masadaki) plaka HER ZAMAN o ayardan gelir: simülasyonda "fiziksel
    parça" ile "denetlenecek tarif" iki ayrı şeydir.
    """
    # Pencere AÇILMAZ (olcum_sureci.kos'taki gerekçe): operatörün baktığı
    # tek yüzey Qt penceresi.
    cell_cfg.setdefault("simulation", {})["gui"] = False
    cell_cfg["simulation"]["real_time"] = False
    log.setup(settings.get(cell_cfg, "log"))

    start = time.monotonic()
    try:
        gate = FlagGate(stop_signal.is_set)
        with core.open_connection(robot_cfg, cell_cfg, vision_cfg, gate) as (
            cell,
            part_scene,
        ):
            _go_to_scan_pose(cell)
            path = recipe_path or settings.get(cell_cfg, "cell.part.definition_file")
            inspector, _name, _quantity = _build_inspector(cell.camera, path, vision_cfg, cell_cfg)

            scenarios: list[str] = []
            if part_scene is not None:
                from sim import defect_scenarios

                scenarios = [s[0] for s in defect_scenarios.SCENARIOS]
            reply_queue.put(
                (MESSAGE_READY, round(time.monotonic() - start, 3), scenarios)
            )
            _serve_requests(
                request_queue, reply_queue, inspector, part_scene, cell_cfg,
                cell.camera, vision_cfg,
            )
    except BaseException as error:  # noqa: BLE001 — gerekçe olcum_sureci.kos
        reply_queue.put((MESSAGE_ERROR, f"{type(error).__name__}: {error}"))


def _go_to_scan_pose(cell) -> None:
    pose = settings.get(cell.cell_cfg, "scan.poses")[0]
    reason = scan_skill.go_to_scan_pose(cell, pose)
    if reason != scan_skill.REASON_OK:
        raise RuntimeError(f"could not move to the scan pose: {reason}")


def _build_inspector(camera, recipe_path, vision_cfg, cell_cfg):
    """Tariften dedektör, model ve denetçiyi kurar. (denetçi, ad, delik adedi)."""
    from common import factory

    part_cfg = settings.load(str(recipe_path))
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    model = part_model_module.load(part_cfg)
    return (
        Inspector(camera, detector, model, vision_cfg, cell_cfg),
        model.name,
        len(model.holes),
    )


def _serve_requests(
    request_queue, reply_queue, inspector, part_scene, cell_cfg, camera, vision_cfg
):
    while True:
        request = request_queue.get()
        if request[0] == REQUEST_SHUTDOWN:
            return
        try:
            if request[0] == REQUEST_RECIPE:
                # Önce yenisini kur, tutarsa değiştir: bozuk tarif eskisini
                # bozmaz (istisna aşağıda MESAJ_HATA olur, denetçi yerinde kalır).
                new, name, quantity = _build_inspector(camera, request[1], vision_cfg, cell_cfg)
                inspector = new
                reply_queue.put((MESSAGE_RECIPE, name, quantity))
                continue
            if request[0] != REQUEST_INSPECT:
                reply_queue.put((MESSAGE_ERROR, f"unknown request: {request[0]}"))
                continue
            _bring_sim_part(part_scene, request[1])
            reply_queue.put((MESSAGE_RESULT, drawn_packet(inspector.inspect(), cell_cfg)))
        except BaseException as error:  # noqa: BLE001
            reply_queue.put((MESSAGE_ERROR, f"{type(error).__name__}: {error}"))


def _bring_sim_part(part_scene, scenario_name) -> None:
    """Simülasyonda parçayı kameranın önüne koyar. Gerçek hücrede çağrılmaz."""
    if part_scene is None:
        return
    from sim import defect_scenarios

    _, filled, defects, _ = defect_scenarios.find(scenario_name or "intact")
    part_scene.set_defects([tuple(d) for d in filled], defects)
    part_scene.place()
