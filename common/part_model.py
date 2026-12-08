"""Parça tarifinin okunmuş hâli — deliklerin kimliği, yeri, tipi.

Bu modül **üretimde bilinen** bilgiyi taşır: parçada hangi delikler vardır,
hangisi ne işe yarar, hangisine gidilir. Bilmediği şey deliğin o anki
durumudur (boş / dolu / hatalı) — onu görüntü söyler.

Bu ayrım projenin belkemiği (PROJE.md §4):

    model   → "burada 12 mm'lik bir vida deliği var, hedeftir"
    dedektör→ "şurada koyu bir leke var, çapı 11.8 mm"
    eşleştirici → "o leke bu delik"

Üç ayrı katman üç ayrı soruyu cevaplar; hiçbiri diğerinin işini yapmaz.

Modül common/ altındadır çünkü üç ayrı yerden okunur: simülasyon sahneyi
kurarken, eşleştirici modeli oturturken, görev katmanı hedefleri seçerken.
Tarif üretimi bu üç yerde ayrı ayrı yazılsaydı biri değişip diğerleri
unutulduğunda ölçüm sessizce anlamsızlaşırdı.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

from common import settings


class PartModelError(Exception):
    """Parça tarifi okunamadı ya da tutarsız."""


@dataclass(frozen=True)
class HoleModel:
    """Modeldeki tek bir delik — parça çerçevesinde, parça nereye konursa aynı.

    ad: eşleştirme kimliği. Benzersizdir; log ve raporlarda bu ad geçer.
    tip: vida | pim | gecis — parça tarifinden gelir.
    hedef: kol bu deliğe gider mi. tipler[tip].hedef'ten çözülür, burada
        hazır durur ki karar tek yerde verilmiş olsun.
    satir/sutun: ızgaradan gelen delikler için doludur, ek delikler için None.

    Burada DURUM (bos/dolu) YOKTUR ve olmamalıdır: hangi deliğin dolu
    olduğu üretimde önceden bilinmez, görüntüden gelir.
    """

    name: str
    row: Optional[int]
    col: Optional[int]
    center_xy_in_part_m: tuple[float, float]
    diameter_m: float
    kind: str
    target: bool


@dataclass(frozen=True)
class PartModel:
    """Bir parça tipinin tam tarifi.

    yaw_araligi_rad: parçanın hattaki beklenen yönelim aralığı. Eşleştirici
        180° simetri belirsizliğini bununla kırar. None ise besleme yönü
        bilinmiyor demektir; eşleştirici o zaman belirsizliği raporlar.
    """

    name: str
    holes: tuple[HoleModel, ...]
    body_size_m: tuple[float, float, float]
    yaw_range_rad: Optional[tuple[float, float]]

    def hole(self, name: str) -> HoleModel:
        for hole in self.holes:
            if hole.name == name:
                return hole
        raise PartModelError(f"modelde boyle bir delik yok: {name}")

    def target_holes(self) -> tuple[HoleModel, ...]:
        """Kolun gitmesi ÖNGÖRÜLEN delikler — durum henüz hesaba katılmamıştır.

        Nihai hedef listesi bunun görüntüden gelen durumla kesişimidir
        (dolu delik hedef olsa da atlanır). O kesişim görev katmanının işi.
        """
        return tuple(hole for hole in self.holes if hole.target)


def load(part_cfg: dict[str, Any]) -> PartModel:
    """Parça tarifi sözlüğünden modeli kurar ve tutarlılığını sınar."""
    default_kind = str(settings.get(part_cfg, "parca.delikler.varsayilan_tip"))
    kinds = settings.get(part_cfg, "parca.delikler.tipler")
    diameter = float(settings.get(part_cfg, "parca.delikler.cap_m"))

    special_kinds = {
        (int(record["satir_sutun"][0]), int(record["satir_sutun"][1])): str(record["tip"])
        for record in settings.if_present(part_cfg, "parca.delikler.ozel_tipler", []) or []
    }

    holes = [
        _build_hole(
            name=f"{special_kinds.get((row, col), default_kind)}_{row}_{col}",
            row=row,
            col=col,
            center=center,
            diameter_m=diameter,
            kind=special_kinds.get((row, col), default_kind),
            kinds=kinds,
        )
        for row, col, center in _grid_centers(part_cfg)
    ]

    for record in settings.if_present(part_cfg, "parca.delikler.ek_delikler", []) or []:
        center = settings.get(record, "merkez_parcada_m")
        holes.append(
            _build_hole(
                name=str(settings.get(record, "ad")),
                row=None,
                col=None,
                center=(float(center[0]), float(center[1])),
                diameter_m=float(settings.if_present(record, "cap_m", diameter)),
                kind=str(settings.if_present(record, "tip", default_kind)),
                kinds=kinds,
            )
        )

    size = settings.get(part_cfg, "parca.govde.boyut_m")
    model = PartModel(
        name=str(settings.get(part_cfg, "parca.ad")),
        holes=tuple(holes),
        body_size_m=(float(size[0]), float(size[1]), float(size[2])),
        yaw_range_rad=_yaw_range(part_cfg),
    )
    _validate(model)
    return model


def _build_hole(
    name: str,
    row: Optional[int],
    col: Optional[int],
    center: tuple[float, float],
    diameter_m: float,
    kind: str,
    kinds: dict[str, Any],
) -> HoleModel:
    if kind not in kinds:
        raise PartModelError(
            f"{name}: tanimsiz delik tipi {kind!r}; "
            f"parca.delikler.tipler icinde yok ({sorted(kinds)})"
        )
    return HoleModel(
        name=name,
        row=row,
        col=col,
        center_xy_in_part_m=(float(center[0]), float(center[1])),
        diameter_m=diameter_m,
        kind=kind,
        target=bool(settings.get(kinds[kind], "hedef")),
    )


def _grid_centers(part_cfg: dict[str, Any]) -> list[tuple[int, int, tuple[float, float]]]:
    """Izgaradaki delik merkezleri, plakanın ortasına göre simetrik.

    Izgara bir ÜRETİCİDİR, tek yol değil: çıktısı kimlikli açık bir listedir.
    Operatörün parça tanıttığı öğretme modu ileride doğrudan açık liste
    üretecek; o gün ızgara bloğu olmayan bir tarif de aynı yoldan geçmeli.
    """
    if settings.if_present(part_cfg, "parca.delikler.izgara") is None:
        return []

    row_count = int(settings.get(part_cfg, "parca.delikler.izgara.satir"))
    col_count = int(settings.get(part_cfg, "parca.delikler.izgara.sutun"))
    row_spacing = float(settings.get(part_cfg, "parca.delikler.izgara.satir_araligi_m"))
    col_spacing = float(settings.get(part_cfg, "parca.delikler.izgara.sutun_araligi_m"))

    # Izgara x yönünde sütunlara, y yönünde satırlara açılır.
    x_start = -(col_count - 1) * col_spacing / 2.0
    y_start = -(row_count - 1) * row_spacing / 2.0

    return [
        (
            row,
            col,
            (x_start + col * col_spacing, y_start + row * row_spacing),
        )
        for row in range(row_count)
        for col in range(col_count)
    ]


def _yaw_range(part_cfg: dict[str, Any]) -> Optional[tuple[float, float]]:
    interval = settings.if_present(part_cfg, "parca.yonelim_onceli.yaw_araligi_rad")
    if interval is None:
        return None
    lower, upper = float(interval[0]), float(interval[1])
    if lower > upper:
        raise PartModelError(
            f"yonelim onceli ters: alt {lower} > ust {upper}"
        )
    return (lower, upper)


def _validate(model: PartModel) -> None:
    """Tarif hataları erken ve okunur biçimde söylenir.

    Üçü de sessiz saatler kaybettirdiği için burada:

      1. **Delik plakaya sığıyor mu** — taşan delik simülasyonda havada duran
         bir silindir olur, dedektör onu bulmaya çalışırken vakit gider.
      2. **Ad benzersiz mi** — ad eşleştirme kimliğidir; iki delik aynı adı
         taşırsa kimlik ataması sessizce yanlış olur.
      3. **En az iki delik var mı** — tek delikten yönelim çözülemez;
         eşleştirici çalışamaz. Erken söylenir.
    """
    if not model.holes:
        raise PartModelError(f"{model.name}: modelde hic delik yok")

    half_x = model.body_size_m[0] / 2.0
    half_y = model.body_size_m[1] / 2.0

    seen: set[str] = set()
    for hole in model.holes:
        x, y = hole.center_xy_in_part_m
        radius = hole.diameter_m / 2.0
        if abs(x) + radius > half_x or abs(y) + radius > half_y:
            raise PartModelError(
                f"delik plakaya sigmiyor: {hole.name} merkez ({x:.3f}, {y:.3f}) m, "
                f"yaricap {radius:.3f} m, plaka "
                f"{model.body_size_m[0]:.3f}x{model.body_size_m[1]:.3f} m"
            )
        if hole.name in seen:
            raise PartModelError(f"delik adi iki kez kullanilmis: {hole.name}")
        seen.add(hole.name)
