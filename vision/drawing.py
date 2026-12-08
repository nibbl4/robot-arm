"""Kare üzerine tespit çizimi — operatör "sistem ne görüyor" sorusunu sorar.

Modül **saf**tır: dizi alır, çizilmiş yeni dizi döndürür. `cv2.imshow`
çağırmaz, pencere açmaz, tuş beklemez. Böylece simülatör açılmadan test
edilebilir ve aynı çizim hem canlı pencerede hem PNG'ye kaydederken kullanılır.

`vision/` altında durmasının sebebi girdisinin bu katmanın veri tipleri
olması: kare, `IcParametreler`, kamera pozu ve dünya koordinatları.
Dünya→piksel dönüşümü `projeksiyon.piksele_dusur` ile yapılır — o
fonksiyonun docstring'i zaten bu kullanımı öngörüyor.

**Katman yönü:** burası yetenek katmanını TANIMAZ. Çizilecek şeyler sade
`Isaret` nesneleri olarak gelir, panel satırları da (etiket, değer) çiftleri
olarak. Çeviriyi uygulama katmanı yapar. Ters yönde bir bağımlılık
(vision → yetenek) katman şemasını bozardı (PROJE.md §4).
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import cv2
import numpy as np

from common import settings
from driver.base import Pose
from driver.camera import Intrinsics
from vision import projection

_logger = logging.getLogger(__name__)

# İşaret sınıfları. Renkleri ayar dosyasından gelir; burada yalnız ad vardır.
CLASS_TARGET = "hedef"
CLASS_SKIPPED = "atlanan"
CLASS_MISSING = "eksik"
CLASS_UNMATCHED = "eslesmeyen"
# Kalite denetimi sınıfları (Faz 20). Üç renk üç cevaptır: sağlam, kusurlu,
# emin değilim. "Yok" (açılmamış delik) çarpıyla çizilir: oraya baktık ve
# delik GÖRMEDİK.
CLASS_QUALITY_OK = "kalite_tamam"
CLASS_QUALITY_DEFECT = "kalite_kusur"
CLASS_QUALITY_UNCERTAIN = "kalite_belirsiz"
CLASS_QUALITY_NONE = "kalite_yok"
# Önizleme sınıfları (Faz 18 PR 4): operatör ölçümden ÖNCE kameranın ne
# gördüğüne bakar. Çevrim ekranındaki sınıflar orada anlamsızdır — daha
# ortada bir model, bir hedef ya da bir atlama sebebi yoktur.
CLASS_PLATE = "plaka"
CLASS_CANDIDATE = "aday"


@dataclass(frozen=True)
class Mark:
    """Kare üzerine çizilecek tek bir işaret.

    konum_dunyada: dünya çerçevesinde 3B nokta. Piksele burada çevrilir —
        çağıran taraf piksel hesabı yapmaz (PROJE.md §4: üst katman görüntüyü
        hiç görmez, koordinatla iş yapar).
    etiket: deliğin kimliği; atlananlarda sebebi de içerir.
    sinif: hangi renkle çizileceğini belirler.
    no: verilirse işaret YAZILI ETİKET yerine deliğin yanında küçük NUMARALI
        bir rozetle çizilir (kalite denetimi ekranı). Sebep ölçülü: komşu
        deliklerin etiketleri (~80 px) delik aralığından (~96 px) uzundu,
        sıralı çizim bile birbirinin üstüne biniyordu. Rozet 20 px; numara
        ekrandaki delik tablosunda aynı satırı gösterir, yani ad tabloda
        okunur, kadrajda yalnız işaret ve numara durur. `None` (varsayılan)
        eski davranıştır — diğer ekranlar etkilenmez.
    """

    position_in_world: tuple[float, float, float]
    label: str
    category: str
    no: Optional[int] = None


@dataclass(frozen=True)
class Polygon:
    """Kare üzerine çizilecek kapalı çokgen — plaka konturu gibi.

    `Isaret` tek bir noktadır ve bir şeyin NEREDE olduğunu söyler; çokgen
    bir şeyin NE BİÇİMDE durduğunu söyler. Plaka için ayrım önemli: dört
    köşe ayrı ayrı dünyaya düşürüldüğü için çizilen dörtgen perspektifi de
    taşır, yani operatör plakanın çarpık durduğunu ya da bir köşesinin
    kadrajdan taştığını GÖREBİLİR. Merkez ve açıdan yeniden kurulan
    kusursuz bir dikdörtgen bu bilgiyi kaybederdi.
    """

    points_in_world: tuple[tuple[float, float, float], ...]
    label: str
    category: str


def draw_marks(
    frame_color: np.ndarray,
    intrinsics_of: Intrinsics,
    camera_pose_in_world: Pose,
    marks: Sequence[Mark],
    drawing_cfg: dict[str, Any],
    polygons: Sequence[Polygon] = (),
) -> np.ndarray:
    """İşaretleri karenin bir KOPYASI üzerine çizer.

    Kaynak kare değiştirilmez: aynı kare hem çizim hem ölçüm için
    kullanılabilsin diye. Yerinde çizmek, sonradan o kareyi işleyen bir
    dedektörün kendi çizgilerini tespit etmesine yol açardı.

    Kameranın arkasına düşen nokta çizilemez ve bu HATA DEĞİLDİR: kol
    hareket hâlindeyken bir delik kadrajın dışında kalabilir. O işaret
    atlanır, ekran çizilmeye devam eder.
    """
    canvas = frame_color.copy()
    radius = int(settings.get(drawing_cfg, "isaret.yaricap_px"))
    thickness_px = int(settings.get(drawing_cfg, "isaret.kalinlik"))
    shift = settings.get(drawing_cfg, "isaret.etiket_kaymasi_px")
    # Yerleşmiş etiket kutuları; yenisi çakışırsa aşağı kaydırılır.
    placed: list[tuple[int, int, int, int]] = []

    # Çokgenler ÖNCE çizilir: plaka konturu bir çerçevedir, işaretler onun
    # içinde durur. Sonra çizilseydi kontur çizgisi delik dairelerinin
    # üstünden geçerdi.
    for polygon in polygons:
        _draw_polygon(
            canvas, intrinsics_of, camera_pose_in_world, polygon,
            _color(drawing_cfg, polygon.category), thickness_px, drawing_cfg, placed, shift,
        )

    for mark in marks:
        try:
            pixel = projection.project_to_pixel(
                intrinsics_of, camera_pose_in_world, mark.position_in_world
            )
        except projection.ProjectionError:
            _logger.debug("isaret kadraj disinda: %s", mark.label)
            continue

        center = (int(round(pixel[0])), int(round(pixel[1])))
        color = _color(drawing_cfg, mark.category)

        if mark.category in (CLASS_MISSING, CLASS_QUALITY_NONE):
            # Modelde var, görüntüde yok: dolu daire yanıltıcı olurdu —
            # oraya bakıp bir şey GÖRMEDİĞİMİZİ göstermek gerekiyor.
            _draw_cross(canvas, center, radius, color, thickness_px)
        else:
            cv2.circle(canvas, center, radius, color, thickness_px, lineType=cv2.LINE_AA)

        if mark.no is not None:
            _draw_number(canvas, center, mark.no, color, radius, drawing_cfg)
            continue
        _draw_label(
            canvas,
            mark.label,
            (center[0] + int(shift[0]), center[1] + int(shift[1])),
            color,
            drawing_cfg,
            placed,
        )

    return canvas


def _draw_number(
    canvas: np.ndarray,
    center: tuple[int, int],
    no: int,
    color: tuple[int, int, int],
    ring_radius: int,
    drawing_cfg: dict[str, Any],
) -> None:
    """Halkanın sağ üstüne, işaretin renginde dolu, numaralı küçük bir rozet.

    Rozetin yazı rengi zemine göre seçilir: sarı gibi açık bir zeminde beyaz
    rakam okunmaz (sarı/beyaz ~1.6:1), koyu rakam okunur. Karar zeminin
    parlaklığından (BT.601) verilir, renk adından değil; ayardaki renk
    değişirse rakam kendiliğinden uyar.
    """
    r = int(settings.get(drawing_cfg, "isaret.numara_yaricap_px"))
    shift = settings.get(drawing_cfg, "isaret.numara_kaymasi_px")
    scale = float(settings.get(drawing_cfg, "isaret.numara_yazi_olcegi"))
    thickness_px = int(settings.get(drawing_cfg, "isaret.numara_yazi_kalinligi"))
    centered = (center[0] + int(shift[0]), center[1] + int(shift[1]))

    cv2.circle(canvas, centered, r, color, -1, lineType=cv2.LINE_AA)
    cv2.circle(canvas, centered, r, _color(drawing_cfg, "numara_cerceve"), 1, lineType=cv2.LINE_AA)

    brightness = 0.114 * color[0] + 0.587 * color[1] + 0.299 * color[2]
    text_color = _color(drawing_cfg, "numara_koyu" if brightness > 150 else "numara_acik")
    text = str(int(no))
    (width, height), base = cv2.getTextSize(
        text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness_px
    )
    cv2.putText(
        canvas, text,
        (centered[0] - width // 2, centered[1] + height // 2),
        cv2.FONT_HERSHEY_SIMPLEX, scale, text_color, thickness_px, cv2.LINE_AA,
    )


def _draw_label(
    canvas: np.ndarray,
    text: str,
    start: tuple[int, int],
    color: tuple[int, int, int],
    drawing_cfg: dict[str, Any],
    placed: list[tuple[int, int, int, int]],
) -> None:
    """Etiketi okunur biçimde yazar: kontrast şeridi üstüne, çakışmadan.

    İki sorun da gerçek koşuda ölçüldü. Delik aralığı 70 mm, ekranda ~90
    piksel; etiket ise ~80 piksel — komşu iki deliğin etiketi neredeyse
    tamamen üst üste biniyor ve ikisi de okunmuyordu. Metnin doğrudan
    görüntünün üstüne yazılması ayrı bir sorundu: plaka açık gri, delikler
    koyu, ikisinin sınırında hiçbir renk okunmuyor.

    Çözüm: metnin arkasına koyu bir şerit, ve yerleşmiş etiketlerle çakışan
    yeni etiketi satır satır aşağı kaydırmak. Operatör ekranında okunmayan
    bir etiket, olmayan etikettir.
    """
    scale = float(settings.get(drawing_cfg, "yazi.olcek"))
    thickness_px = int(settings.get(drawing_cfg, "yazi.kalinlik"))
    line_h = int(settings.get(drawing_cfg, "yazi.satir_yuksekligi_px"))
    padding = int(settings.get(drawing_cfg, "isaret.etiket_dolgusu_px"))

    (width, height), base = cv2.getTextSize(
        text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness_px
    )
    x, y = start

    # Çakışan etiketi aşağı kaydır. Sınırlı deneme: hepsi çakışıyorsa
    # sonuncusu olduğu yere çizilir — etiketi hiç çizmemektense üst üste
    # binmesi yeğdir, operatör en azından bir şey olduğunu görür.
    for _ in range(len(placed) + 1):
        box = (x - padding, y - height - padding, x + width + padding, y + base + padding)
        if not any(_overlaps(box, other) for other in placed):
            break
        y += line_h

    box = (x - padding, y - height - padding, x + width + padding, y + base + padding)
    placed.append(box)

    _write_with_strip(canvas, text, (x, y), box, color, drawing_cfg, scale, thickness_px)


def _write_with_strip(
    canvas: np.ndarray,
    text: str,
    start: tuple[int, int],
    box: tuple[int, int, int, int],
    color: tuple[int, int, int],
    drawing_cfg: dict[str, Any],
    scale: float,
    thickness_px: int,
) -> None:
    """Metni koyu bir şeridin üstüne yazar; şerit kadraj dışına taşmaz."""
    y_size, x_size = canvas.shape[:2]
    x1, y1 = max(0, box[0]), max(0, box[1])
    x2, y2 = min(x_size, box[2]), min(y_size, box[3])
    if x2 <= x1 or y2 <= y1:
        return

    opacity = float(settings.get(drawing_cfg, "isaret.etiket_serit_saydamligi"))
    strip_area = np.full_like(
        canvas[y1:y2, x1:x2],
        np.array(_color(drawing_cfg, "arka_plan"), dtype=np.uint8),
    )
    canvas[y1:y2, x1:x2] = cv2.addWeighted(
        canvas[y1:y2, x1:x2], 1.0 - opacity, strip_area, opacity, 0.0
    )
    cv2.putText(
        canvas, text, start, cv2.FONT_HERSHEY_SIMPLEX,
        scale, color, thickness_px, lineType=cv2.LINE_AA,
    )


def _overlaps(a: tuple[int, int, int, int], b: tuple[int, int, int, int]) -> bool:
    return not (a[2] <= b[0] or b[2] <= a[0] or a[3] <= b[1] or b[3] <= a[1])


def needed_height(
    lines: Sequence[tuple[str, str]], drawing_cfg: dict[str, Any], title_text: str = ""
) -> int:
    """Bütün satırların sığacağı panel yüksekliği.

    panel_ciz() ile AYNI yerleşimi sayar; ikisi ayrışırsa panel ya boşuna
    büyür ya satır gizler. Çağıran bunu görüntü yüksekliğiyle birlikte
    max()'a sokar (app/panel.py).
    """
    clearance = int(settings.get(drawing_cfg, "yazi.kenar_boslugu_px"))
    line_h = int(settings.get(drawing_cfg, "yazi.satir_yuksekligi_px"))
    y = clearance + line_h
    if title_text:
        y += int(line_h * 1.6)
    for label, value in lines:
        y += line_h // 2 if (not label and not value) else line_h
    return y + clearance


def draw_panel(
    height_px: int,
    lines: Sequence[tuple[str, str]],
    drawing_cfg: dict[str, Any],
    title_text: str = "",
) -> np.ndarray:
    """Sayı panelini ayrı bir tuval olarak çizer.

    Satırlar (etiket, değer) çiftidir; hangi sayının ne anlama geldiğini
    uygulama katmanı bilir. Boş değerli satır ayırıcı olarak kullanılır.

    Değeri boş bırakılan ve etiketi ile başlayan satır uyarı sayılır ve
    uyarı renginde çizilir — operatörün gözünün ilk gideceği yer orası olsun.
    """
    width_px = int(settings.get(drawing_cfg, "panel_genisligi_px"))
    clearance = int(settings.get(drawing_cfg, "yazi.kenar_boslugu_px"))
    line_h = int(settings.get(drawing_cfg, "yazi.satir_yuksekligi_px"))
    scale = float(settings.get(drawing_cfg, "yazi.olcek"))
    thickness_px = int(settings.get(drawing_cfg, "yazi.kalinlik"))

    canvas = np.full(
        (height_px, width_px, 3),
        np.array(_color(drawing_cfg, "arka_plan"), dtype=np.uint8),
        dtype=np.uint8,
    )

    y = clearance + line_h
    if title_text:
        cv2.putText(
            canvas, title_text, (clearance, y), cv2.FONT_HERSHEY_SIMPLEX,
            scale * 1.15, _color(drawing_cfg, "baslik"), thickness_px + 1, lineType=cv2.LINE_AA,
        )
        y += int(line_h * 1.6)

    for order, (label, value) in enumerate(lines):
        if y > height_px - clearance:
            # PANEL DOLDU. Eskiden kalan satırlar SESSİZCE düşerdi ve bu,
            # gizlenecek ilk şeyin uyarılar olması demekti: uyarılar
            # listenin SONUNDA duruyor (app/screen.py panel_satirlari).
            # Operatörün görmesi en gerekli satır, görünmeyen ilk satırdı.
            # Çağıran taraf gereken_yukseklik() ile paneli büyütebilir;
            # büyütemiyorsa kaybın kendisi yazılır.
            cv2.putText(
                canvas, f"+{len(lines) - order} satir gizlendi",
                (clearance, height_px - clearance), cv2.FONT_HERSHEY_SIMPLEX,
                scale, _color(drawing_cfg, "uyari"), thickness_px, lineType=cv2.LINE_AA,
            )
            break
        if not label and not value:
            y += line_h // 2
            continue

        warning = label.startswith("!")
        color = _color(drawing_cfg, "uyari" if warning else "yazi")
        cv2.putText(
            canvas, label.lstrip("!"), (clearance, y), cv2.FONT_HERSHEY_SIMPLEX,
            scale, color, thickness_px, lineType=cv2.LINE_AA,
        )
        if value:
            (text_width, _), _ = cv2.getTextSize(
                value, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness_px
            )
            cv2.putText(
                canvas, value, (width_px - clearance - text_width, y),
                cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness_px, lineType=cv2.LINE_AA,
            )
        y += line_h

    return canvas


def side_by_side(left_side: np.ndarray, right_side: np.ndarray) -> np.ndarray:
    """İki tuvali birleştirir; yükseklikleri farklıysa kısa olan altta doldurulur."""
    height = max(left_side.shape[0], right_side.shape[0])
    return np.hstack([_resize_to_height(left_side, height), _resize_to_height(right_side, height)])


def _resize_to_height(canvas: np.ndarray, height: int) -> np.ndarray:
    if canvas.shape[0] == height:
        return canvas
    padding = np.zeros((height - canvas.shape[0], canvas.shape[1], 3), dtype=canvas.dtype)
    return np.vstack([canvas, padding])


def _draw_polygon(
    canvas: np.ndarray,
    intrinsics_of: Intrinsics,
    camera_pose_in_world: Pose,
    polygon: Polygon,
    color,
    thickness_px: int,
    drawing_cfg: dict[str, Any],
    placed: list,
    shift,
) -> None:
    """Çokgeni kapalı olarak çizer; bir köşesi bile düşerse HİÇ çizmez.

    İşaretlerde kadraj dışına düşen nokta sessizce atlanır ve bu doğrudur:
    eksik bir işaret yalnız kendini kaybeder. Çokgende aynı şeyi yapmak
    YANLIŞ olurdu — üç köşeden kurulan bir dörtgen, plakanın gerçekte
    olmadığı bir biçimde durduğunu söyler. Eksik bilgiyi göstermemek,
    yanlış bilgi göstermekten iyidir.
    """
    points = []
    for point in polygon.points_in_world:
        try:
            pixel = projection.project_to_pixel(
                intrinsics_of, camera_pose_in_world, point
            )
        except projection.ProjectionError:
            _logger.debug("cokgen kadraj disinda: %s", polygon.label)
            return
        points.append((int(round(pixel[0])), int(round(pixel[1]))))

    if len(points) < 2:
        return

    cv2.polylines(
        canvas, [np.array(points, dtype=np.int32)], True, color, thickness_px,
        lineType=cv2.LINE_AA,
    )
    if polygon.label:
        # Etiket en ÜST köşeye yazılır: plaka konturunun içi deliklerle
        # dolu, dışarı taşan bir etiket okunaklı kalır.
        to_corner = min(points, key=lambda n: n[1])
        _draw_label(
            canvas, polygon.label,
            (to_corner[0] + int(shift[0]), to_corner[1] - int(shift[1])),
            color, drawing_cfg, placed,
        )


def _draw_cross(
    canvas: np.ndarray, center: tuple[int, int], radius: int, color, thickness_px: int
) -> None:
    x, y = center
    cv2.line(canvas, (x - radius, y - radius), (x + radius, y + radius), color,
             thickness_px, lineType=cv2.LINE_AA)
    cv2.line(canvas, (x - radius, y + radius), (x + radius, y - radius), color,
             thickness_px, lineType=cv2.LINE_AA)


def _color(drawing_cfg: dict[str, Any], name: str) -> tuple[int, int, int]:
    """Ayardaki BGR üçlüsü. Renkler koda gömülmez (PROJE.md §4)."""
    value = settings.get(drawing_cfg, f"renkler.{name}")
    return (int(value[0]), int(value[1]), int(value[2]))
