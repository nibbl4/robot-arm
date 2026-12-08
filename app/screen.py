"""Operatör ekranının ÇİZİMİ — PROJE.md §2 madde 7.

    "Ekranda gösterir: bulunan delik sayısı, işlenen, atlanan ve sebebi,
     ortalama sapma, çevrim süresi."

Solda kameranın gördüğü kare ve üstüne çizilmiş tespitler, sağda sayılar.

**BU DOSYA BİR BETİK DEĞİL, BİR MODÜLDÜR** (Faz 11). Eskiden kendi `main()`'i
vardı ve çevrimi kendisi koşuyordu; operatörün tek kapısı `app/panel.py`
olunca çizim ile akış ayrıldı. Ayrımın kazancı panel değil TEST edilebilirlik:
buradaki her fonksiyon saf — sonuç nesnesi alır, dizi döndürür; pencere
açmaz, kola komut vermez.

Ekrandaki sapma komutlanan hedef ile ucun fiilen vardığı yer arasındaki
farktır (kol bileşeni) ve gerçek kolda da eklem geri beslemesiyle elde edilir.
GERÇEK delik konumlarından hesaplanan toplam sapma burada YOKTUR ve olamaz:
o sayı sim/scene.py'den gelir, gerçek hücrede karşılığı yoktur
(app/scenario.py onu ölçer, ekran değil).

DOSYA ADI NEDEN `operator.py` DEĞİL: bir betik doğrudan çalıştırıldığında
kendi klasörü `sys.path`'in BAŞINA geçer; `app/operator.py` o an standart
kütüphanenin `operator` modülünü gölgeler ve yorumlayıcı daha `argparse`
yüklenirken çöker (`re` → `enum` → `operator` zinciri). Bu dosya artık betik
olmasa da adı korundu: `app/panel.py` onu içe aktarıyor ve panel bir betik.
Ayar dosyasındaki bölüm adı `operator` olarak kaldı, çünkü orada böyle bir
çakışma yok ve PROJE.md §2'nin dili odur.
"""


from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from skills import cycle  # noqa: E402
from skills import summary as summary_module  # noqa: E402
from skills.targets import REASON_NOT_FOUND, hole_pose  # noqa: E402
from vision import drawing  # noqa: E402
from vision.detector import STATE_EMPTY  # noqa: E402

# --- ekran ---------------------------------------------------------------


def draw_screen(
    round_no: cycle.RoundResult,
    summary: summary_module.OperatorSummary,
    model: Any,
    intrinsics_of: Any,
    operator_cfg: dict,
    round_number: int,
    round_count: int,
    extra_lines: Optional[list[tuple[str, str]]] = None,
):
    """Görüntü + panel. Kare yoksa None döner (tarama poza hiç gidemedi).

    `ek_satirlar` panelin BAŞINA konur ve pratikte durum makinesini taşır
    (app/panel.py). En üstte durması bilinçli: §4'ün istediği "durum
    makinesini göster" maddesi, operatörün gözünün ilk gittiği yerde
    olmadıkça karşılanmış sayılmaz.
    """
    scan = scan_to_show(round_no)
    view = draw_frame(scan, model, intrinsics_of, operator_cfg)
    if view is None:
        return None

    lines = list(extra_lines or [])
    if lines:
        lines.append(("", ""))
    lines += panel_lines(summary, scan, round_number, round_count)
    # Panel satır sayısına göre BÜYÜR, satır gizlemez. Görüntü yüksekliğine
    # sabitlenseydi taşan satırlar düşerdi ve düşen ilk şey uyarılar olurdu
    # (listenin sonundalar). yan_yana kısa olan tuvali altta doldurur.
    panel = drawing.draw_panel(
        max(view.shape[0], drawing.needed_height(lines, operator_cfg, model.name)),
        lines, operator_cfg, title_text=model.name,
    )
    return drawing.side_by_side(view, panel)


def scan_to_show(round_no: cycle.RoundResult) -> Any:
    """Operatöre gösterilecek tarama: turu bozan, o yoksa en son başarılı olan.

    Bir SATIR ama bir KARAR, ve ayrı durmasının sebebi ikinci bir tüketicisi
    olması (`ui/cell_process.py`): çevrim ayrı süreçte koşarken kare orada
    çizilir, çünkü pencere o süreçte yoktur. İki yerde ayrı yazılsaydı
    pencerenin gösterdiği kare ile çocuğun çizdiği kare sessizce ayrışabilirdi.
    """
    last = round_no.last_record()
    return round_no.failed_scan or (last.scan if last is not None else None)


def draw_frame(
    scan: Any, model: Any, intrinsics_of: Any, operator_cfg: dict
):
    """Tarama karesine tespitleri çizer. Kare yoksa None döner.

    Kare yokluğu OLAĞAN bir durumdur: kol tarama pozuna hiç gidemediğinde
    (sürücü hatası ya da operatörün o anda durdurması) tarama kare almadan
    biter. Çağıran o zaman yalnız panel çizer.
    """
    if scan is None or scan.frame is None or scan.camera_pose_in_world is None:
        return None
    return drawing.draw_marks(
        scan.frame.color,
        intrinsics_of,
        # Poz, kareyle AYNI ANDA alınmış olandır (skills/scan.py'deki
        # kural). Kameraya şimdi sorulsaydı kol çoktan başka yerde olurdu ve
        # bütün işaretler kayardı.
        scan.camera_pose_in_world,
        marks(scan, model),
        operator_cfg,
    )


def marks(scan: Any, model: Any) -> list[drawing.Mark]:
    """Tarama sonucunu çizilecek işaretlere çevirir.

    Çeviri UYGULAMA katmanında yapılır: vision/drawing.py yetenek tiplerini
    tanımaz, yetenek katmanı da cv2 bilmez. Aradaki köprü burasıdır.
    """
    marks: list[drawing.Mark] = []
    pose_fit = scan.pose_fit

    for target in scan.targets:
        marks.append(
            drawing.Mark(target.pose_in_world.position_m, target.model_name, drawing.CLASS_TARGET)
        )

    if pose_fit is None or pose_fit.part_pose_in_world is None:
        return marks

    top_surface_z = model.body_size_m[2] / 2.0

    for skipped in scan.skipped_items:
        # Bulunamayan delik görüntüde yok; yeri modelden hesaplanır ve
        # "baktık, göremedik" anlamında çarpıyla çizilir.
        matched = pose_fit.hole(skipped.model_name)
        if skipped.reason == REASON_NOT_FOUND or matched is None:
            position = hole_pose(
                pose_fit.part_pose_in_world, model.hole(skipped.model_name), top_surface_z
            ).position_m
            category = drawing.CLASS_MISSING
        else:
            position = matched.detection.pose_in_world.position_m
            category = drawing.CLASS_SKIPPED
        marks.append(
            drawing.Mark(position, f"{skipped.model_name}: {skipped.reason}", category)
        )

    for detection in pose_fit.unmatched_detections:
        state = detection.attributes.get("status", STATE_EMPTY)
        marks.append(
            drawing.Mark(detection.pose_in_world.position_m, f"? {state}", drawing.CLASS_UNMATCHED)
        )

    return marks


def panel_lines(
    summary: summary_module.OperatorSummary, scan: Any, round_number: int, round_count: int
) -> list[tuple[str, str]]:
    """§2 madde 7'nin istediği sayılar, artı kalite göstergeleri.

    Etiketi '!' ile başlayan satır uyarı rengiyle çizilir — operatörün gözü
    ilk oraya gitsin.
    """
    # TARAMA SATIRI `tarama` YOKKEN DE ÇİZİLİR — ölçülmüş bir çökmenin
    # düzeltmesi (2026-10-22). `app/panel.py:_yalniz_panel` buraya bilerek
    # `None` geçiyor (kare üretilemediğinde panel YİNE çizilsin diye, oranın
    # yorumu bunu söylüyor) ama bu satır tarama pozunu koşulsuz okuyordu:
    #
    #     AttributeError: 'NoneType' object has no attribute
    #     'kullanilan_tarama_pozu'
    #
    # Yani kol tarama pozuna giderken durduran operatöre panel, durdurmanın
    # sebebini göstermek yerine traceback veriyordu — kare o turda hiç
    # alınmamış olur. Satır KALDIRILMIYOR, yalnız poz adı düşüyor: süre
    # `ozet`ten geliyor ve kaybolan bir satır operatörün bilgi kaybıdır.
    scan_line = f"{summary.scan_duration_s:.2f} s"
    if scan is not None:
        scan_line += f" · {scan.used_scan_pose}"

    lines: list[tuple[str, str]] = [
        ("round", f"{round_number} / {round_count}"),
        ("bulunan delik", str(summary.found_holes)),
        ("processed", str(summary.processed)),
        ("skipped", str(summary.skipped_count())),
        ("", ""),
        ("ortalama sapma", _mm(summary.mean_error_mm)),
        ("en kotu sapma", _mm(summary.worst_error_mm)),
        ("oturtma artigi", _mm(summary.fit_residual_mm)),
        ("", ""),
        ("cevrim suresi", f"{summary.round_duration_s:.2f} s"),
        ("delik basina", _seconds(summary.time_per_hole_s)),
        ("scan", scan_line),
    ]

    if summary.skipped_items:
        lines.append(("", ""))
        lines.append(("skipped_list", ""))
        lines.extend((f"  {name}", reason) for name, reason in summary.skipped_items)

    # Sebep histogramı. `OperatorOzeti.sebepler` 2026-10-20'ye kadar HİÇ
    # gösterilmiyordu (yalnız app/panel.py:599'da loglanıyordu) — oysa
    # atlanan ve başarısız inişlerin İKİSİNİ birlikte sayan tek alan bu.
    # 6 delikte tek tek liste okunur, 20 delikte okunmaz; histogram
    # "neyin baskın olduğu" sorusunu bir bakışta cevaplar.
    if summary.reasons:
        lines.append(("", ""))
        lines.append(("reasons", ""))
        lines.extend(
            (f"  {reason}", str(count)) for reason, count in _reason_order(summary.reasons)
        )

    # KAMERANIN GÖRDÜĞÜ — tanı satırı. Bu sayılar PR 4'te öğretme
    # penceresine çıkmıştı ama ÇEVRİM ekranına hiç gelmiyordu, çünkü
    # `skills/scan.py` sade `bul()` çağırıyordu ve tanı özete hiç
    # ulaşmıyordu. Operatörün "neden bulamadı" sorusu burada cevaplanıyor.
    #
    # DOYGUNLUK UYARI DEĞİL: eşiği PR 3 ÖLÇECEK. "%" işaretinin yanına
    # uydurulmuş bir sınır koymak, tam da kaçındığımız şey olurdu
    # (config/vision.yaml:103-108: bu blok hiçbir karara girmez).
    if summary.surface_brightness is not None or summary.scale_mm is not None:
        lines.append(("", ""))
        # ASCII, çevredeki bütün etiketlerle TUTARLI olsun diye — cv2'nin
        # sınırı olduğu için değil. "cv2 Türkçe basamaz" gerekçesi ölçülüp
        # yanlışlandı (tests/test_screen.py:test_cv2_TURKCE_BASABILIYOR);
        # etiketleri Türkçeye çevirmek artık yapılabilir ama bütün
        # `--save` görüntülerini oynatır, yani ayrı bir işin konusu.
        lines.append(("kameranin gordugu", ""))
        if summary.surface_brightness is not None:
            lines.append(("  yuzey parlakligi", f"{summary.surface_brightness:.0f}"))
        if summary.saturation_ratio is not None:
            lines.append(("  doygunluk", f"%{summary.saturation_ratio * 100.0:.1f}"))
        if summary.scale_mm is not None:
            lines.append(("  olcek", f"{summary.scale_mm:.3f} mm/piksel"))

    # Eleme hunisi: kontur girer, kapılardan geçer, kabul çıkar. Dört kapı
    # 2026-09-25'e kadar SESSİZDİ (üçü hiç loglanmıyordu, dördüncüsü DEBUG
    # seviyesindeydi); PR 6 onları loga aldı, buraya hiç gelmemişlerdi.
    if summary.hole_filtering:
        lines.append(("", ""))
        lines.append(("delik elemesi", ""))
        lines.extend((f"  {name}", str(count)) for name, count in summary.hole_filtering)

    # Çarpışma koruması — 2026-10-20'ye kadar operatör ekranında "koruma"
    # kelimesi HİÇ geçmiyordu. `carpisma:` bloğu silinmiş ya da adı yanlış
    # yazılmış bir hücrede her hareket korumasız koşuyor ve panel BİREBİR
    # aynı görünüyordu (skills/cell.py:41-44). Sayılar `skills/guard.py`
    # `bosluk_raporu`nun logladıklarının aynısı: tek kaynak.
    if summary.guard is not None and summary.guard.installed:
        lines.append(("", ""))
        # "seans" ETİKETTE: sayaçlar tur başına sıfırlanmıyor, pay seçilecek
        # sayı seans boyunca görülen en dar boşluktur.
        lines.append(
            ("koruma (seans)", f"{summary.guard.checked_moves} denetlendi")
        )
        if summary.guard.observed_tightest_mm is not None:
            lines.append(
                (
                    "  en dar bosluk",
                    f"{summary.guard.observed_tightest_mm:.1f} mm · "
                    f"{summary.guard.observed_tightest_pair}",
                )
            )

    warnings: list[tuple[str, str]] = []
    # Korumanın SESSİZCE kapalı olması, olmamasından kötüdür
    # (tests/test_guard.py:226). Bu yüzden uyarı bloğunun BAŞINDA.
    if summary.guard is not None and not summary.guard.installed:
        warnings.append(("!carpisma korumasi", "KURULU DEGIL"))
    if summary.guard is not None and summary.guard.rejected_moves:
        warnings.append(("!koruma reddetti", str(summary.guard.rejected_moves)))
    if summary.identity_ambiguous:
        # Sapma ölçüsünde HİÇ görünmeyen ama üretimde parçayı bozan hata.
        warnings.append(("!kimlik belirsiz", "rakip cozum var"))
    if summary.failed:
        warnings.append(("!basarisiz inis", str(summary.failed)))
    if summary.missing_holes:
        # ADLARI da basılıyor. Sayı tek başına "hangi delik" sorusunu
        # cevaplamıyordu ve cevabı `ozet.eksik_delikler`de hazır duruyordu;
        # operatör masadaki parçaya bakacaksa hangi deliğe bakacağını
        # bilmesi gerekir. Ad listesi sıralı geliyor (oturtmadan).
        warnings.append(("!bulunamayan delik", str(len(summary.missing_holes))))
        warnings.extend((f"  {name}", "") for name in summary.missing_holes)
    if summary.unmatched_detection_count:
        warnings.append(("!modelde olmayan leke", str(summary.unmatched_detection_count)))
    if not summary.completed:
        warnings.append(("!tur yarim kaldi", summary.reason))

    if warnings:
        lines.append(("", ""))
        lines.extend(warnings)
    return lines


# --- küçük yardımcılar ---------------------------------------------------


def _reason_order(reasons: Any) -> list[tuple[str, int]]:
    """Histogramın satır sırası: ÇOK OLAN ÜSTTE, eşitlikte ada göre.

    Sıra BELİRLENİMCİ olmak zorunda. `Counter.most_common()` eşit sayıları
    ekleme sırasında bırakır; o sıra tarama sonucunun geliş sırasına bağlı
    olduğu için aynı sahne iki koşuda iki farklı ekran üretebilirdi ve
    `--save` görüntüleri ile satır testleri sebepsiz oynardı.
    """
    return sorted(reasons.items(), key=lambda binary: (-binary[1], binary[0]))


def _mm(value: Optional[float]) -> str:
    return "-" if value is None else f"{value:.3f} mm"


def _seconds(value: Optional[float]) -> str:
    return "-" if value is None else f"{value:.2f} s"
