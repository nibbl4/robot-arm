"""Öğretme yeteneği — beyan girer, ölçülmüş delik konumları çıkar.

PROJE.md §2 madde 8'in ölçüm tarafı. `skills/scan.py`'nin yanında durur
çünkü yaptığı iş aynı cinstendir: hücreyi kullanarak kareler toplamak ve
onlardan bir sonuç üretmek.

**Bu modül SUNUM TANIMAZ.** Ne argparse, ne cv2, ne Qt. Sebebi Faz 17:
öğretme bugün 12 bayraklı bir komut satırıdır ve ekrandan yapılacaktır
(PROJE.md §10, "Faz 17 neden ayrı bir faz"). Mantık aracın içinde durduğu
sürece ikinci bir sunum yazmak mantığı kopyalamak demektir. Ayrım
`skills/summary.py`'nin operatör ekranı için baştan yaptığı şeyin aynısıdır.

**Üç adım AYRI çağrılardır ve bu kasıtlıdır:**

    gecici_tarif(beyan)      dedektörün çalışabilmesi için en küçük tarif
    olc(hucre, beyan)        kolu gezdirir, delikleri ölçer, eşikleri uygular
    yaz(yol, tarif, sonuc)   tarifi diske yazar

Komut satırı üçünü peş peşe koşar. Arayüz araya operatörün ONAY ekranını
koyar — Faz 17 kapsamının "ölçülen delik konumlarının onaylanması" maddesi
budur. Tek bir `ogret()` çağrısı olsaydı onay yeri kalmazdı.

**Ölçüm, sonucu YAZMAZ.** Kötü bir öğretmeyi dosyaya yazmak hatayı sonraki
bütün koşulara bulaştırmak demektir: tarif bir kez yazıldıktan sonra referans
olur ve kimse ona şüpheyle bakmaz.
"""

from __future__ import annotations

import contextlib
import logging
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Sequence

import yaml

from common import log, settings
from driver.base import DriverError, Pose
from skills import scan as scan_skill
from skills.cell import Cell
from skills.gate import Decision, OperatorGate
from skills.results import REASON_OK, REASON_OPERATOR_STOPPED
from vision import teaching as teaching_logic
from vision.diagnostics import DiagnosticsProvider

_logger = logging.getLogger("skills.teaching")

# Ölçüm sırasında hangi aşamada olunduğunu bildiren adlar. Arayüz bunları
# ilerleme çubuğunda gösterir; metin koda gömülmesin diye sabit.
STAGE_POSE = "pose"
STAGE_FRAME = "frame"

# ilerleme(asama, tamamlanan, toplam) — saf Python, Qt tanımaz. Ölçüm üç poza
# gidip 12 kare alıyor (~7 s) ve arayüz bu sürede donmamalı; gereken tek
# kanca budur.
Progress = Callable[[str, int, int], None]


@dataclass(frozen=True)
class Observation:
    """Tek bir bakış: kare, o anki poz, bulunanlar ve karenin tanısı.

    `skills/results.py`'deki `TaramaSonucu`'nun kare/kamera_pozu ikilisiyle
    AYNI gerekçe: bunlar sunum verisi değil, kararın GİRDİSİDİR — "sistem
    neye bakarak böyle dedi" sorusunun cevabı.

    `Kare` bütünüyle taşınmıyor, yalnız `renk`: `depth_m` sim kamerada
    (480,640) float32, yani 1.2 MB, ve süreç sınırından geçip arayüze
    gidecek bu nesnenin hiçbir işine yaramıyor.

    tani None olabilir: dedektör tanı vermek zorunda değil (vision/diagnostics.py).
    """

    pose_name: str
    frame_bgr: Any
    intrinsics_of: Any
    camera_pose_in_world: Pose
    detections: tuple
    diagnostics: Optional[Any] = None


# gozlemci(gozlem) — ilerleme kancasının ikizi, aynı gerekçeyle saf Python.
# Ölçüm sırasında görülen kareleri dışarı sızdırır ki ölçüm DÜŞTÜĞÜNDE
# operatöre son kare gösterilebilsin: bugün ekranda yalnız "plaka_yok"
# yazıyor ve kadraj mı ışık mı beyan mı yanlış söylenmiyor.
Observer = Callable[["Observation"], None]


@dataclass(frozen=True)
class Declaration:
    """Operatörün beyan ettiği her şey.

    Ölçülen ile beyan edilenin ayrımı `vision/teaching.py`'de anlatılıyor:
    kamera plaka boyunu ve delik çapını söyleyemez (onlar tespitin ÖN
    KOŞULUDUR), delik tipini de göremez (pim deliği ile vida deliği optik
    olarak aynıdır). Bu sınıfın içindeki her alan operatörün elinden gelir.

    yaw_range_rad None ise besleme yönü bilinmiyor demektir; eşleştirici o
    zaman simetri belirsizliğini raporlar, tahmin etmez (§14, 2026-09-04).
    """

    name: str
    size_m: tuple[float, float, float]
    diameter_m: float
    depth_m: float
    filled_protrusion_m: float
    default_kind: str
    yaw_range_rad: Optional[tuple[float, float]]
    kind_assignments: Mapping[str, str] = field(default_factory=dict)
    kinds: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)

    @classmethod
    def from_dict(cls, mapping: Mapping[str, Any], name: str = "") -> "Declaration":
        """Komut satırının ürettiği düz sözlükten kurar.

        `app/teach.py` bayrakları önce sözlüğe topluyor ve testler o sözlük
        biçimini kullanıyor. Dönüşüm tek yerde dursun diye burada.
        """
        interval = mapping.get("yaw_range_rad")
        return cls(
            name=name,
            size_m=tuple(float(count) for count in mapping["size_m"]),
            diameter_m=float(mapping["diameter_m"]),
            depth_m=float(mapping["depth_m"]),
            filled_protrusion_m=float(mapping["filled_protrusion_m"]),
            default_kind=str(mapping["default_kind"]),
            yaw_range_rad=None if interval is None else tuple(float(s) for s in interval),
            kind_assignments=dict(mapping.get("kind_assignments") or {}),
            kinds=dict(mapping.get("kinds") or {}),
        )


@dataclass(frozen=True)
class DiameterWarning:
    """Ölçülen çap operatörün kumpas değerini tutmuyor.

    REDDETMEZ, uyarır: çap ölçümü alan tabanlıdır ve delik kenarındaki gölge
    onu şişirir (config/vision.yaml'da ölçülmüş: sistematik %11). Tarife yine
    operatörün değeri girer. Ama ikisi çok ayrılıyorsa ya masada yanlış parça
    vardır ya ölçek yanlıştır — operatör bunu görmeli.
    """

    hole: str
    measured_mm: float
    declared_mm: float
    limit_mm: float


@dataclass(frozen=True)
class MeasurementResult:
    """Bir öğretme ölçümünün, yazmadan önceki tam hâli.

    kabul: tarif yazılabilir mi. False ise `sebep` niye olmadığını söyler.
    ogretme: `vision/teaching.py`'nin ham sonucu — delikler, saçılma, elenen
        küme. Arayüz onay tablosunu bundan çizer.
    cap_uyarilari: kabulü ETKİLEMEZ, yalnız gösterilir (bkz. CapUyarisi).
    plaka_pozlari: yaw kontrolünün dayandığı pozlar; testler de bunu okuyor.
    """

    accepted: bool
    reason: str
    teaching: teaching_logic.TeachingResult
    plate_poses: tuple[Pose, ...] = ()
    diameter_warnings: tuple[DiameterWarning, ...] = ()

    # Örüntü 180° dönme altında kendisiyle örtüşüyor ve operatör besleme
    # yönü BEYAN ETMEDİ. Kabulü etkilemez, uyarır — görüntüden çözümü
    # olmayan bir belirsizlik bu (vision/teaching.py, simetrik_mi).
    symmetry_warning: bool = False

    # Reddi bu modül mü LOGLADI. Olay adları operatörün gördüğü sözleşmedir
    # (PROJE.md §4) ve aynı ret iki kez farklı adla düşmemeli: eşik reddini
    # `ogretme_reddedildi` diye burası yazar, daha erken düşen redleri
    # `ogretme_basarisiz` diye çağıran yazar. Bayrak o sınırı taşır.
    rejected_by_threshold: bool = False

    @property
    def holes(self) -> tuple[teaching_logic.MeasuredHole, ...]:
        return self.teaching.holes

    @property
    def round_count(self) -> int:
        return self.teaching.round_count

    @property
    def max_spread_mm(self) -> float:
        return self.teaching.max_spread_m * 1000.0

    def max_diameter_difference_mm(self, declaration: Declaration) -> float:
        """Kumpas beyanı ile ölçülen çapın en büyük farkı — çapraz kontrol."""
        if not self.holes:
            return 0.0
        return max(
            abs(hole.measured_diameter_m - declaration.diameter_m) * 1000.0 for hole in self.holes
        )



# --- plaka boyu çapraz kontrolü (Faz 18 PR 5) ----------------------------
#
# `CapUyarisi`'nin ikizi ve aynı kuralla çalışır: REDDETMEZ, UYARIR. Boşluğu
# `ui/form.py` kendisi yazmıştı — çap için çapraz kontrol var, PLAKA BOYU
# için yoktu ve 0.12 yerine 12 yazılınca dedektör "plaka bulunamadı" deyip
# sebebini söyleyemiyordu.

SIZE_MATCHES = "match"
SIZE_DECIMAL_SLIP = "decimal_slip"
SIZE_MISMATCH = "mismatch"


@dataclass(frozen=True)
class SizeWarning:
    """Beyan edilen plaka boyu ile karede bulunan konturun karşılaştırması.

    durum: üç sabitten biri. `decimal_slip` operatöre ne yaptığını
        söyleyebilen tek teşhistir; `uyuyor` ise beyanı ELEYİP onu doğru
        yere (kadraj, ışık, parçanın düzlüğü) yollar ve en az diğeri kadar
        değerlidir.
    beyan_mm / olculen_mm: (UZUN, KISA) sırasıyla — eksen sırası DEĞİL.
        Gerekçesi `boyut_capraz_kontrol` docstring'inde.
    oran: uzun kenarların oranı (ölçülen / beyan).
    """

    state: str
    declared_mm: tuple[float, float]
    measured_mm: tuple[float, float]
    ratio: float


def cross_check_size(
    declared_size_m: Sequence[float],
    measured_edges_m: Optional[Sequence[float]],
    vision_cfg: Mapping[str, Any],
) -> Optional[SizeWarning]:
    """Beyan edilen plaka boyunu karede bulunan konturla karşılaştırır.

    Girdi `Tani.en_buyuk_aday_kenarlari_m`'dir ve o alan YALNIZ plaka
    bulunamadığında dolar (vision/diagnostics.py) — zaten doğru an budur: plaka
    bulunduysa dedektör beyandan kurulmuş alan süzgecini geçmiş demektir ve
    karşılaştıracak bir uyuşmazlık kalmamıştır.

    KENARLAR SIRALANARAK KARŞILAŞTIRILIR. `cv2.minAreaRect`'in verdiği
    (genişlik, yükseklik) sırası konturun dönüşüne göre değişir; sırayı
    olduğu gibi karşılaştırmak, 120x80'lik bir plakayı doğru ölçüyle ama
    eksenleri ters beyan eden operatöre VAR OLMAYAN bir hata gösterirdi.
    Parçanın hangi kenarının X olduğu ayrı bir sorudur ve onun cevabı
    besleme yönü beyanıdır, bu kontrol değil.

    Ölçek bağımsızlığı bilinçli: oran bakılıyor, fark değil. 10 kat sapma
    ondalık hatasıdır ve 120 mm'lik bir plakada da 12 mm'lik bir plakada da
    aynı ondalık hatasıdır.
    """
    declaration = sorted((float(declared_size_m[0]), float(declared_size_m[1])), reverse=True)
    if measured_edges_m is None or declaration[0] <= 0.0 or declaration[1] <= 0.0:
        return None

    measured = sorted(
        (float(measured_edges_m[0]), float(measured_edges_m[1])), reverse=True
    )
    if measured[0] <= 0.0 or measured[1] <= 0.0:
        return None

    ratios = (measured[0] / declaration[0], measured[1] / declaration[1])
    ratio_tolerance = float(
        settings.get(vision_cfg, "teaching.thresholds.size_ratio_tolerance")
    )
    match_tolerance = float(
        settings.get(vision_cfg, "teaching.thresholds.size_match_tolerance")
    )

    def _close_to(ratio: float, target: float, tolerance: float) -> bool:
        return abs(ratio - target) <= target * tolerance

    # HER İKİ KENAR DA kaymış olmalı. Tek kenarın 10 katı olması ondalık
    # hatası değil, yanlış parça ya da yanlış ölçüm demektir.
    if all(_close_to(ratio, 10.0, ratio_tolerance) for ratio in ratios) or all(
        _close_to(ratio, 0.1, ratio_tolerance) for ratio in ratios
    ):
        state = SIZE_DECIMAL_SLIP
    elif all(_close_to(ratio, 1.0, match_tolerance) for ratio in ratios):
        state = SIZE_MATCHES
    else:
        state = SIZE_MISMATCH

    warning = SizeWarning(
        state=state,
        declared_mm=(round(declaration[0] * 1000.0, 3), round(declaration[1] * 1000.0, 3)),
        measured_mm=(round(measured[0] * 1000.0, 3), round(measured[1] * 1000.0, 3)),
        ratio=round(ratios[0], 4),
    )
    log.warning(
        _logger,
        "plate_size_cross_check",
        state=warning.state,
        declared_mm=list(warning.declared_mm),
        measured_mm=list(warning.measured_mm),
        ratio=warning.ratio,
    )
    return warning


def refresh_detector(cell: Cell, declaration: "Declaration") -> None:
    """Hücrenin dedektörünü beyandan yeniden kurar.

    Uzun ömürlü bir ölçüm süreci (ui/measurement_process.py) kol ve kamera
    bağlantısını AÇIK tutarken beyan değişebilir: operatör ölçüleri düzeltip
    yeniden önizler. Dedektör `gecici_tarif(beyan)`'dan kurulduğu için o
    durumda yenilenmesi ŞART — yenilenmezse önizleme bir önceki beyanın
    aradığı şeyi gösterir ve operatör düzelttiğini sanır.

    Bağlantıyı yeniden kurmak GEREKMİYOR: dedektör yapmak yalnız nesne
    kurmaktır (common/factory.py), kola bağlanmak ise saniyeler alır.
    """
    from common import factory

    cell.detector = factory.make_detector(
        cell.vision_cfg, temporary_recipe(declaration), cell.cell_cfg
    )


@contextlib.contextmanager
def open_connection(
    robot_cfg: Mapping[str, Any],
    cell_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    gate: Optional[OperatorGate] = None,
):
    """Kol, kamera ve parça sahnesini kurar — DEDEKTÖRSÜZ.

    `hucre_kur`'un tabanı. Ayrı durmasının tek sebebi var: uzun ömürlü
    ölçüm süreci beyanı açılışta BİLMEZ (operatör henüz yazmamıştır) ve
    dedektör beyandan kurulur. Bağlantı bir kez kurulur, dedektör istek
    başına `dedektoru_yenile` ile tazelenir.

    EKSİKSİZ KURULUM HÂLÂ TEK ÇAĞRIDIR (`hucre_kur`) ve çağıranların
    tamamı onu kullanır. Bu taban ondan TÜREMİŞTİR, yerine geçmez —
    aksi hâlde `hucre_kur`'un aşağıdaki uyarısı boşa düşerdi.

    `kapi` OPERATÖRÜN DURDURMA YOLUDUR ve İSTEĞE BAĞLIDIR (Faz 18 PR 5).
    Verilmezse `Hucre` `OtomatikKapi` takar (skills/cell.py) ve davranış
    kapı eklenmeden önceki hâliyle BİREBİR aynı kalır: komut satırı,
    senaryo ve testler bu yoldan koşar, §3'ün rakamları kıpırdamaz.
    Verilirse kolu durduran kod YENİDEN YAZILMAZ — skills/waiting.py
    zaten her hareket yoklama döngüsünün içinde `yokla()` çağırıyor.
    """
    from common import factory

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    try:
        camera = factory.make_camera(cell_cfg, arm)
        camera.connect()
        try:
            # Simülasyonda parçayı sahne koyar; gerçek hücrede operatör
            # koymuştur ve bu None döner. Aynı kod iki ortamda da koşar.
            part_scene = factory.make_part_scene(cell_cfg, arm)
            if part_scene is not None:
                # YALNIZ BİR KEZ. `yerlestir()` her çağrıda rastgele
                # diziyi ilerletip parçayı BAŞKA yere koyuyor
                # (sim/scene.py); uzun ömürlü süreçte istek başına
                # çağrılsaydı önizleme ile ölçüm iki ayrı yerleşime
                # bakardı ve §3 rakamları kayardı.
                part_scene.place()

            yield (
                Cell(
                    arm=arm,
                    camera=camera,
                    detector=None,
                    model=None,
                    robot_cfg=dict(robot_cfg),
                    cell_cfg=dict(cell_cfg),
                    vision_cfg=dict(vision_cfg),
                    gate=gate,
                ),
                part_scene,
            )
        finally:
            camera.disconnect()
    finally:
        arm.disconnect()


@contextlib.contextmanager
def build_cell(
    declaration: "Declaration",
    robot_cfg: Mapping[str, Any],
    cell_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    gate: Optional[OperatorGate] = None,
):
    """Öğretme için kol, kamera ve dedektörü kurar; çıkışta kapatır.

    `olc()` bağlantı sahibi DEĞİLDİR ve öyle kalıyor (docstring'ine bakınız):
    komut satırı ile arayüzün ömür yönetimi farklı — arayüzde bütün kurulum
    bir iş parçacığında koşar, çünkü PyBullet'a bağlanmak da saniyeler alır
    ve o sürede pencere donmamalı.

    Kurulumun kendisi ise İKİSİNDE DE AYNI. Ayrı ayrı yazılsaydı arayüz
    dedektöre geçici tarifi vermeyi unutabilir ya da parçayı sahneye koymayı
    atlayabilirdi; ikisi de sessizce "plaka bulunamadı" olarak görünürdü.
    Bu yüzden kurulum tek yerde durur ve çağıran onu AÇIKÇA kullanır.

    Parça sahnesi de verilir: simülasyonda gerçek konumları bilen odur
    (`--measure`), gerçek hücrede None döner ve çağıran bunu varsayar.
    """
    with open_connection(robot_cfg, cell_cfg, vision_cfg, gate) as (
        cell,
        part_scene,
    ):
        refresh_detector(cell, declaration)
        yield (cell, part_scene)


def hole_kinds(vision_cfg: Mapping[str, Any]) -> dict[str, dict[str, Any]]:
    """Yeni parçaya konacak delik tipi kataloğu — ayardan, koddan değil.

    2026-09-09'a kadar `app/teach.py` içinde sabit bir sözlüktü. Arayüzün
    açılır listesi de aynı katalogu göstereceği için ikinci bir kopya
    çıkacaktı; ayrışsalardı aynı tip adı bir yerde geçerli, bir yerde
    tanımsız olurdu.

    'hedef' alanı kolun o deliğe gidip gitmeyeceğini söyler ve bir TARİF
    kararıdır, dedektörün değil: pim deliği ile vida deliği optik olarak
    aynıdır (sim/scene.py ikisini bilerek aynı çiziyor).
    """
    catalog = settings.get(vision_cfg, "teaching.hole_kinds")
    return {str(name): dict(fields) for name, fields in catalog.items()}


def temporary_recipe(declaration: Declaration) -> dict[str, Any]:
    """Dedektörün çalışabilmesi için gereken en küçük tarif.

    Delik listesi BOŞTUR ve bu bilinçlidir: öğretmenin bulacağı şey odur.
    common/part_model.yukle çağrılmaz — o en az iki delik şart koşar ve
    öğretme başlarken elimizde sıfır delik vardır.

    Dedektörün gerçekten okuduğu dört alan burada: plaka boyu (kontur alan
    filtresi), delik çapı (leke alan filtresi ve maske payı), delik derinliği
    ve vida başı çıkıntısı (ışının kesileceği düzlem). Dördü de operatörün
    kumpasla ölçtüğü sayılardır — öğretmenin ön koşulu budur.
    """
    return {
        "part": {
            "name": "teaching_temp",
            "body": {"size_m": list(declaration.size_m)},
            "holes": {
                "diameter_m": declaration.diameter_m,
                "depth_m": declaration.depth_m,
                "filled_protrusion_m": declaration.filled_protrusion_m,
                "grid": None,
                "default_kind": declaration.default_kind,
                "kinds": dict(declaration.kinds),
                "special_kinds": [],
                "extra_holes": [],
            },
            "orientation_prior": {
                "yaw_range_rad": (
                    None
                    if declaration.yaw_range_rad is None
                    else list(declaration.yaw_range_rad)
                )
            },
        }
    }


def look(cell: Cell, pose_name: str = "") -> Observation:
    """Tek kare alır, tespitleri ve tanıyı üretir. KOLU HAREKET ETTİRMEZ.

    Poz ve kare AYNI ANDA alınır; arası açılırsa koordinatlar kayar
    (driver/camera.py'nin `poz_al_dunyada` sözleşmesi). Kural üç ayrı yerde
    tekrarlanıyordu; öğretme yolunda artık tek yerde duruyor.

    Tanı isteğe bağlı bir yetenektir: dedektör veremiyorsa None kalır ve
    çağıran bunu varsayar (vision/diagnostics.py).
    """
    camera_pose_in_world = cell.camera.get_pose_in_world()
    frame = cell.camera.capture_frame()
    intrinsics_of = cell.camera.intrinsics_of()

    if isinstance(cell.detector, DiagnosticsProvider):
        detections, diagnostics = cell.detector.find_with_diagnostics(
            frame, intrinsics_of, camera_pose_in_world
        )
    else:
        detections = cell.detector.find(frame, intrinsics_of, camera_pose_in_world)
        diagnostics = None

    return Observation(
        pose_name=pose_name,
        frame_bgr=frame.color,
        intrinsics_of=intrinsics_of,
        camera_pose_in_world=camera_pose_in_world,
        detections=tuple(detections),
        diagnostics=diagnostics,
    )


def preview_frame(cell: Cell) -> Observation:
    """Kolu BİR tarama pozuna götürüp tek kare alır — ölçümden ÖNCE.

    Ölçüm üç poza gidip 12 kare alıyor ve ~7.2 s sürüyor. Önizleme tek poz,
    tek kare: operatör kadrajı ve ışığı ölçümü başlatmadan görür.

    CANLI GÖRÜNTÜ DEĞİL, İSTEK ÜZERİNE TEK KARE. Simülasyonda 640x480 bir
    kare 565 ms sürüyor (PROJE.md §8, ölçüldü); akış yapmak iş kamerasının
    çözünürlüğünü düşürmeyi gerektirirdi ve o, dedektörün girdisini
    değiştirip §3'ün bütün tablolarını yeniden koşturmak demekti.

    Poz ADIYLA seçilir, "listenin ilki" diye değil: tarama pozlarının
    sırası bir gün değişirse önizleme sessizce başka bir açıdan bakmaya
    başlardı.
    """
    pose_name = str(settings.get(cell.vision_cfg, "teaching.preview_pose"))
    scan_poses = list(settings.get(cell.cell_cfg, "scan.poses"))
    chosen = next(
        (p for p in scan_poses if str(settings.get(p, "name")) == pose_name), None
    )
    if chosen is None:
        # Ayar hatası, çalışma anı durumu değil: tarama pozları yeniden
        # adlandırılmış ve önizleme ayarı güncellenmemiş demektir.
        raise settings.SettingsError(
            f"teaching.preview_pose '{pose_name}' is not in scan.poses"
        )

    reason = scan_skill.go_to_scan_pose(cell, chosen)
    if reason != REASON_OK:
        log.warning(
            _logger, "preview_pose_not_reached", pose=pose_name, reason=reason
        )
        raise DriverError(
            f"could not move to the preview scan pose: {pose_name} ({reason})"
        )

    observation = look(cell, pose_name)
    log.event(
        _logger, "preview_frame_taken",
        pose=pose_name, detection=len(observation.detections),
    )
    return observation


def collect_rounds(
    cell: Cell,
    progress: Optional[Progress] = None,
    observer: Optional[Observer] = None,
) -> tuple[list[tuple], list[Pose], str]:
    """Her tarama pozundan birkaç kare alır, delikleri plaka çerçevesine indirir.

    Birden çok tarama pozu kullanılmasının sebebi tarama yeteneğindekiyle
    aynı: tek bir bakış geometrisine körleşmemek. Öğretmede bu daha da
    önemlidir, çünkü buradan çıkan sayı tarife YAZILIR ve sonraki bütün
    koşuların referansı olur; tek açının sistematik yanlılığı kalıcı olur.

    ÜÇÜNCÜ DÖNÜŞ DEĞERİ SEBEPTİR (Faz 18 PR 5): `tamam` ya da
    `stopped_by_operator`. Operatör durdurduğunda **bütün poz döngüsü kırılır**
    ve bu bir poza gidilememesinden AYRI tutulur: gidilememek bir arızadır ve
    bir sonraki poz denenir, durdurma ise bir karardır — "Durdur"a basan
    operatörün kolun bir sonraki poza gitmesini izlemesi, düğmenin yalan
    söylemesi olurdu.
    """
    frame_count = int(settings.get(cell.vision_cfg, "teaching.frames_per_pose"))
    scan_poses = list(settings.get(cell.cell_cfg, "scan.poses"))

    rounds: list[tuple] = []
    plate_poses: list[Pose] = []

    for pose_number, scan_pose in enumerate(scan_poses, start=1):
        name = str(settings.get(scan_pose, "name"))
        _notify(progress, STAGE_POSE, pose_number, len(scan_poses))

        reason = scan_skill.go_to_scan_pose(cell, scan_pose)
        if reason == REASON_OPERATOR_STOPPED:
            log.event(_logger, "teaching_stopped", pose=name, round_no=len(rounds))
            return rounds, plate_poses, REASON_OPERATOR_STOPPED
        if reason != REASON_OK:
            log.warning(_logger, "scan_pose_not_reached", pose=name, reason=reason)
            continue

        for frame_number in range(1, frame_count + 1):
            # KAPI KARE DÖNGÜSÜNDE DE YOKLANIYOR. `skills/waiting.py` yalnız
            # HAREKET beklemelerinin içinde yokluyor; kare almak hareket
            # değildir ve poz başına dört kare ~2.4 saniye sürüyor. Yoklama
            # burada olmasaydı durdurma ancak bir sonraki poz geçişinde
            # yakalanırdı — ölçüldü: 1.204 s (2026-09-24). Kamera çağrısının
            # ORTASINDA kesilemiyor, o yüzden sınır bir kare (~0.6 s).
            #
            # Kapısız hücrede `OtomatikKapi` daima DEVAM döner: bu satır
            # komut satırı yolunda atıldır ve §3'ün rakamları kıpırdamaz.
            if cell.gate.poll() is not Decision.CONTINUE:
                log.event(
                    _logger, "teaching_stopped",
                    pose=name, frame=frame_number, round_no=len(rounds),
                )
                return rounds, plate_poses, REASON_OPERATOR_STOPPED

            _notify(progress, STAGE_FRAME, frame_number, frame_count)

            observation = look(cell, name)
            if observer is not None:
                observer(observation)
            detections = observation.detections

            reduced = teaching_logic.to_plate_frame(detections)
            if reduced is None:
                log.warning(_logger, "plate_not_found", pose=name)
                continue
            plate_pose_in_world, points = reduced
            plate_poses.append(plate_pose_in_world)
            rounds.append(points)

        log.event(_logger, "teaching_pose_done", pose=name, round_no=len(rounds))

    return rounds, plate_poses, REASON_OK


def measure(
    cell: Cell,
    declaration: Declaration,
    progress: Optional[Progress] = None,
    observer: Optional[Observer] = None,
) -> MeasurementResult:
    """Kolu gezdirir, delikleri ölçer, kabul eşiklerini uygular. YAZMAZ.

    Kol ve kameranın bağlanması/kesilmesi ÇAĞIRANIN işidir: komut satırı ile
    arayüzün ömür yönetimi farklıdır (arayüzde ölçüm bir iş parçacığında
    koşar). Bu modül bağlantı sahibi olsaydı ikisinden biri yanlış olurdu.
    """
    rounds, plate_poses, reason = collect_rounds(cell, progress, observer)

    # DURDURMA, PLAKA YOKLUĞUNDAN ÖNCE KARŞILANIR. İlk pozda durdurulan bir
    # ölçümde hiç plaka pozu toplanmamış olur; sıra ters olsaydı operatöre
    # kendi bastığı düğmenin sonucu "plaka görülemedi" diye gösterilirdi.
    if reason == REASON_OPERATOR_STOPPED:
        return _rejected(REASON_OPERATOR_STOPPED, plate_poses=tuple(plate_poses))

    if not plate_poses:
        return _rejected(teaching_logic.REASON_NO_PLATE)

    # Yaw kontrolü: plaka beyan edilen besleme yönünde mi durmuş.
    interval = declaration.yaw_range_rad
    if not all(teaching_logic.yaw_accepted(pose, interval) for pose in plate_poses):
        return _rejected(
            teaching_logic.REASON_YAW_OUT_OF_RANGE, plate_poses=tuple(plate_poses)
        )

    raw = teaching_logic.merge(
        rounds,
        max_residual_m=float(settings.get(cell.vision_cfg, "matcher.max_residual_m")),
        min_sighting_ratio=float(
            settings.get(cell.vision_cfg, "teaching.min_sighting_ratio")
        ),
    )
    if not raw.valid:
        return _rejected(raw.reason, raw=raw, plate_poses=tuple(plate_poses))

    accepted, reason = _apply_thresholds(raw, cell.vision_cfg)

    # Simetri uyarısı YALNIZ öncel yokken anlamlıdır: besleme yönü
    # beyan edildiyse belirsizlik zaten kırılmıştır.
    symmetry = declaration.yaw_range_rad is None and teaching_logic.is_symmetric(
        raw.holes,
        float(settings.get(cell.vision_cfg, "matcher.max_residual_m")),
    )
    if symmetry:
        log.event(
            _logger, "teaching_symmetry_warning",
            name=declaration.name, hole=len(raw.holes),
        )

    return MeasurementResult(
        accepted=accepted,
        reason=reason,
        teaching=raw,
        plate_poses=tuple(plate_poses),
        diameter_warnings=_diameter_warnings(raw, declaration, cell.vision_cfg),
        rejected_by_threshold=not accepted,
        symmetry_warning=symmetry,
    )


# Üretilen tarifin başlığının İLK SATIRI. Hem yazılırken kullanılıyor hem de
# bir dosyanın öğretmeden mi çıktığını anlamak için okunuyor — iki kopya,
# elle yazılmış bir dosyayı "öğretilmiş" sanan bir tanıma demekti.
GENERATED_MARKER = "# TAUGHT PART RECIPE"

RECIPE_ABSENT = "none"
RECIPE_TAUGHT = "taught"
RECIPE_HAND_WRITTEN = "hand_written"


class OverwriteError(Exception):
    """Var olan bir tarifin üstüne AÇIK izin olmadan yazılmak istendi."""


class InvalidNameError(Exception):
    """Parça adı dosya yoluna güvenle konamaz."""


# Parça adı doğrudan dosya yoluna giriyor (`cikti_yolu`). Nokta ve eğik
# çizgi dışarıda: `--name ../cell` `config/parts/../cell.yaml` üretir, yani
# config/cell.yaml'ın ta kendisi.
#
# KALIP BURADA, SUNUMDA DEĞİL (Faz 18 PR 6e). Formda bir kopyası vardı ve
# yalnız formu koruyordu; komut satırı (`app/teach.py --name`) korumasızdı.
# `yaz()`'ın üzerine yazma koruması bu deliği daralttı ama kapatmadı:
# `--overwrite` ile birlikte hedef dosya gerçekten eziliyordu. Yazan üç
# taraf var (komut satırı, arayüz ve yarın yazılacak üçüncüsü) ve kapı
# hepsinin geçtiği yerde durmalı.
NAME_PATTERN = re.compile(r"^[A-Za-z0-9_-]+$")


def recipe_status(path: Path) -> str:
    """Bu yolda ne var: hiçbir şey, öğretilmiş bir tarif, ya da elle yazılmış.

    Ayrım operatöre gösterilecek uyarının ağırlığını belirler, davranışı
    DEĞİL (yedek her iki durumda da alınır). Elle yazılmış bir dosyanın
    ağır olmasının sebebi somut: `config/parts/plate.yaml` senaryonun
    referansı ve içinde öğretmenin ÜRETMEDİĞİ bir `simulasyon` bölümü var
    (`yaz`'ın başlığı bunu kendisi yazıyor). Üzerine öğretilmiş bir tarif
    yazmak o bölümü sessizce siler ve `app/scenario.py` bir daha koşmaz.

    Okunamayan dosya ELLE YAZILMIŞ sayılır: şüphede ağır olan taraf seçilir.
    """
    path = Path(path)
    if not path.exists():
        return RECIPE_ABSENT
    try:
        first_line = path.read_text(encoding="utf-8").lstrip().splitlines()[0]
    except (OSError, UnicodeDecodeError, IndexError):
        return RECIPE_HAND_WRITTEN
    return RECIPE_TAUGHT if first_line.startswith(GENERATED_MARKER) else RECIPE_HAND_WRITTEN


def backup_path(path: Path) -> Path:
    """Üzerine yazmadan önce eski hâlin konacağı yer: `<ad>.yaml.yedek`."""
    path = Path(path)
    return path.with_name(path.name + ".bak")


def to_recipe(declaration: Declaration, result: MeasurementResult) -> dict[str, Any]:
    """Ölçüm sonucunu parça tarifine çevirir — `vision/teaching.py`'ye devreder."""
    return teaching_logic.to_recipe(
        declaration.name, result.teaching, _logic_declaration(declaration), dict(declaration.kinds)
    )


def write(
    path: Path,
    recipe: dict,
    result: teaching_logic.TeachingResult,
    overwrite: bool = False,
) -> Path:
    """Tarifi diske yazar — hangi sayının nereden geldiği başlıkta durur.

    Altı ay sonra bu dosyaya bakan biri hangi sayıya ne kadar güveneceğini
    bilmelidir. Ölçülen konumların yanında saçılması da yazılır; kumpasla
    girilen değerlerin ise ölçüsü yoktur, operatörün elidir.

    **VAR OLAN DOSYANIN ÜSTÜNE İZİNSİZ YAZILMAZ** (Faz 18 PR 5). Bu fonksiyon
    2026-09-24'e kadar sessizce üzerine yazıyordu ve ad olarak `plaka` yazan
    bir operatör senaryonun referans tarifini geri alınamaz biçimde
    siliyordu. Koruma SUNUMDA değil BURADA: sunuma konsaydı yalnız o yolu
    korurdu, oysa yazan üç taraf var (komut satırı, arayüz ve yarın
    yazılacak üçüncüsü).

    İzin verildiğinde ÖNCE YEDEK alınır (`yedek_yolu`). Öğretilmiş/elle
    yazılmış ayrımı yalnız operatöre gösterilecek uyarının ağırlığını
    değiştirir, buradaki davranışı değil — iki ayrı davranış, ikisinden
    birinin sınanmadan kalması demekti.
    """
    path = Path(path)
    if path.exists():
        if not overwrite:
            raise OverwriteError(
                f"recipe already exists: {path} (status: {recipe_status(path)})"
            )
        backup = backup_path(path)
        backup.write_bytes(path.read_bytes())
        log.warning(
            _logger,
            "recipe_overwritten",
            path=str(path),
            state=recipe_status(path),
            backup=str(backup),
        )
    path.parent.mkdir(parents=True, exist_ok=True)

    body = yaml.safe_dump(
        recipe, allow_unicode=True, sort_keys=False, default_flow_style=False
    )

    spread_lines = "\n".join(
        f"#   {hole.name:<16} spread {hole.spread_m * 1000.0:6.3f} mm · worst "
        f"{hole.worst_error_m * 1000.0:6.3f} mm · seen in {hole.sightings}/{result.round_count} "
        "rounds"
        for hole in result.holes
    )

    title_text = (
        f"{GENERATED_MARKER}: generated by app/teach.py, not written by hand.\n#\n# Where each "
        "number came from "
        "(PROJE.md §2, item 8):\n#\n#   Measured  holes.extra_holes[].center_in_part_m\n"
        f"#             {result.round_count} frames, {len(result.holes)} holes. Each position is "
        "the mean over\n#             the "
        "rounds; a single frame is noisy.\n#\n#   Declared  body.size_m · holes.diameter_m · "
        "depth_m · filled_protrusion_m\n#             holes.extra_holes[].tip · orientation_prior\n"
        "#             Measured with a caliper by the operator or taken from product\n"
        "#             data. The camera cannot provide these: plate size and hole\n#             "
        "diameter are prerequisites of detection, and the hole type is\n#             optically "
        "invisible (a pin hole and a screw hole look alike).\n#\n# Measurement quality. This is "
        f"what the mean hides; check it before trusting:\n{spread_lines}\n#\n#   Discarded "
        f"clusters: {result.rejected_clusters} (blobs "
        "not seen in most rounds; possibly a\n#   reflection or shadow, not a hole).\n#\n# 'grid' "
        "is null: the positions were measured, not derived from a grid. On a\n# real plate the "
        "holes need not lie on one.\n#\n# There is no 'simulation' section: teaching measures a "
        "real part and does\n# not invent scene decoration. Add that section by hand to simulate "
        "it.\n\n"
    )
    path.write_text(title_text + body, encoding="utf-8")
    return path


def output_path(name: str) -> Path:
    """Tarifin varsayılan yeri: config/parts/<ad>.yaml.

    ADI BURADA DOĞRULUYOR — geçit tek olsun diye. Ad dosya yoluna doğrudan
    giriyor ve doğrulanmadığında `../` ile config/ altındaki herhangi bir
    dosyayı hedef gösterebiliyordu.
    """
    if not NAME_PATTERN.match(str(name)):
        raise InvalidNameError(
            f"a part name may contain letters, digits, underscores and hyphens: {name!r}"
        )
    return settings.CONFIG_ROOT / "parts" / f"{name}.yaml"


# --- iç yardımcılar ------------------------------------------------------


def _rejected(
    reason: str,
    raw: Optional[teaching_logic.TeachingResult] = None,
    plate_poses: tuple[Pose, ...] = (),
) -> MeasurementResult:
    return MeasurementResult(
        accepted=False,
        reason=reason,
        teaching=raw
        if raw is not None
        else teaching_logic.TeachingResult(valid=False, reason=reason),
        plate_poses=plate_poses,
    )


def _apply_thresholds(
    raw: teaching_logic.TeachingResult, vision_cfg: dict
) -> tuple[bool, str]:
    """Öğretmenin kabul kontrolleri — geçmezse tarif YAZILMAZ."""
    thresholds = settings.get(vision_cfg, "teaching.thresholds")

    min_holes = int(settings.get(thresholds, "min_holes"))
    if len(raw.holes) < min_holes:
        log.error(
            _logger,
            "teaching_rejected",
            reason=teaching_logic.REASON_NO_HOLES,
            found=len(raw.holes),
            minimum_value=min_holes,
        )
        return False, teaching_logic.REASON_NO_HOLES

    max_spread_mm = float(settings.get(thresholds, "max_spread_mm"))
    measured_spread_mm = raw.max_spread_m * 1000.0
    if measured_spread_mm > max_spread_mm:
        log.error(
            _logger,
            "teaching_rejected",
            reason=teaching_logic.REASON_SPREAD_TOO_LARGE,
            measured_mm=round(measured_spread_mm, 4),
            limit_mm=max_spread_mm,
        )
        return False, teaching_logic.REASON_SPREAD_TOO_LARGE

    return True, REASON_OK


def _diameter_warnings(
    raw: teaching_logic.TeachingResult, declaration: Declaration, vision_cfg: dict
) -> tuple[DiameterWarning, ...]:
    """Çapraz kontrol: ölçülen çap operatörün kumpas değerini tutuyor mu."""
    limit_mm = float(
        settings.get(vision_cfg, "teaching.thresholds.max_diameter_difference_mm")
    )
    warnings: list[DiameterWarning] = []
    for hole in raw.holes:
        difference_mm = abs(hole.measured_diameter_m - declaration.diameter_m) * 1000.0
        if difference_mm > limit_mm:
            warning = DiameterWarning(
                hole=hole.name,
                measured_mm=round(hole.measured_diameter_m * 1000.0, 3),
                declared_mm=round(declaration.diameter_m * 1000.0, 3),
                limit_mm=limit_mm,
            )
            log.warning(
                _logger,
                "diameter_differs_from_declared",
                hole=warning.hole,
                measured_mm=warning.measured_mm,
                declared_mm=warning.declared_mm,
                limit_mm=warning.limit_mm,
            )
            warnings.append(warning)
    return tuple(warnings)


def _logic_declaration(declaration: Declaration) -> dict[str, Any]:
    """`vision/teaching.py`'nin beklediği sözlük biçimi."""
    return {
        "size_m": list(declaration.size_m),
        "diameter_m": declaration.diameter_m,
        "depth_m": declaration.depth_m,
        "filled_protrusion_m": declaration.filled_protrusion_m,
        "default_kind": declaration.default_kind,
        "yaw_range_rad": (
            None if declaration.yaw_range_rad is None else list(declaration.yaw_range_rad)
        ),
        "kind_assignments": dict(declaration.kind_assignments),
        "kinds": dict(declaration.kinds),
    }


def _notify(
    progress: Optional[Progress], stage: str, completed_count: int, total: int
) -> None:
    if progress is not None:
        progress(stage, completed_count, total)
