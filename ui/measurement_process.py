"""Ölçümün AYRI SÜREÇTE koşan yarısı — bu dosyada Qt YOKTUR ve olmamalı.

`multiprocessing` "spawn" ile çocuk süreci başlatırken hedef fonksiyonun
modülünü yeniden import eder. Hedef, Qt import eden bir modülde dursaydı her
ölçümde çocuk süreçte de PySide6 yüklenirdi — 318 MB'lık bir kütüphane,
hiç pencere açmayacak bir süreçte.

NEDEN İŞ PARÇACIĞI DEĞİL SÜREÇ — ölçüldü (2026-09-09):

Ölçüm önce `QThread` içinde koşuyordu ve arayüz yine dondu. Sebep GIL:
PyBullet'ın yazılım oluşturucusu (TinyRenderer) `getCameraImage` boyunca
GIL'i BIRAKMIYOR, dolayısıyla ana iş parçacığı render süresince hiç
çalışamıyor. Olay döngüsünün kalp atışı ölçüldü (hedef 10 ms):

    12 kare x ~545 ms bloklama = 7.2 saniyelik ölçümün 6.56 saniyesi
    en uzun bloklar: 567 · 565 · 550 · 549 · 548 · 547 ... ms

Yani iş parçacığı, yazılma sebebini çözmüyordu. Ayrı süreçte GIL paylaşılmaz.

İKİNCİ KAZANÇ, en az birincisi kadar önemli: ölçüm KESİLEBİLİR hâle geldi.
Koşan bir `QThread`'i güvenle öldürmenin yolu yoktur — PyBullet çağrısının
ortasında kesilen bir iş parçacığı süreci bozar. Süreç ise sonlandırılabilir.

DURDURMA İKİ KADEMELİ (Faz 18 PR 5) ve birinci kademe `terminate()` DEĞİL:

  1. YUMUŞAK — ana süreç bir olayı kurar, çocuk onu `BayrakKapisi` üzerinden
     görür (skills/gate.py). Kolu durduran kod YENİDEN YAZILMADI:
     `skills/waiting.py` Faz 11'den beri her hareket yoklama döngüsünün
     İÇİNDE `hucre.kapi.yokla()` çağırıyor ve `dur()`u orada veriyor.
     Bağlantı YAŞAR, ölçüm `stopped_by_operator` diye sonuçlanır.
  2. ZORLAMA — yumuşak durdurma ayardaki sürede cevap vermezse `terminate()`.
     Kamera render'ının (565 ms) ortası ya da takılmış bir sürücü için.

BU, PR 4'TE BU DOSYADA YAZILAN BİR GEREKÇEYİ DÜZELTİYOR. Orada *"işbirlikçi
iptal ancak poz sınırlarında (~2.5 s gecikmeyle) tutardı ve `skills/`
katmanına iptal kontrolleri serpiştirmeyi gerektirirdi"* yazıyordu. İkisi de
gerçek değildi: kontroller zaten serpiştirilmişti (`skills/waiting.py` tam
bunun için yazılmış) ve gecikme poz sınırı değil bir sürücü adımı.

SÜREÇ UZUN ÖMÜRLÜ (Faz 18 PR 4). Eskiden her ölçümde doğup ölüyordu.
Önizleme eklenince bu kalıp pahalıya geldi: operatör beyanı düzeltip
TEKRAR TEKRAR önizliyor ve her önizleme kurulum bedelini yeniden öderdi
(kol bağlanması + URDF + kamera + sahne). Artık süreç pencere açılınca bir
kez doğuyor, istek kuyruğundan hem önizleme hem tam ölçüm isteklerini
karşılıyor.

PARÇA SAHNEYE YALNIZ AÇILIŞTA KONUR. `yerlestir()` her çağrıda rastgele
diziyi ilerletip parçayı başka yere koyuyor (sim/scene.py); istek başına
çağrılsaydı önizleme ile ölçüm iki ayrı yerleşime bakardı. Gerekçesi ve
kapısı `skills/teaching.baglanti_kur` içinde.

KARENİN SÜREÇ SINIRINDAN GEÇME BEDELİ ÖLÇÜLDÜ (2026-09-23) ve küçültmeye
değmiyor: 640x480x3 = 921 600 bayt, turşulama + çözme **0.05 ms** (20 koşunun
medyanı, en kötüsü de 0.05). Aynı karenin RENDER EDİLMESİ 565 ms sürüyor
(PROJE.md §8), yani taşıma üretimin **%0.01'i**. Paylaşımlı bellek de, JPEG
sıkıştırma da bu sayının yanında çözdüğünden çok sorun getirirdi —
`terminate()` edilen bir çocuk paylaşımlı segmenti sızdırır, JPEG ise
arayüze cv2 sokar ve tanı amaçlı bir görüntüye kayıplı artefakt bindirir.

HAM KARE KUYRUKTAN GEÇMEZ, ÇİZİLMİŞ KARE GEÇER. Çizimi burada yapmak
bilinçli bir karar (PROJE.md §14): cv2 zaten bu süreçte, `vision/drawing.py`
yazılmış ve testli (etiket çakışma çözümü, kontrast şeridi, renkler
ayardan). Aynı çizimi Qt'de yeniden yazmak, bugün ikinci bir tüketicisi
olmayan bir soyutlama üretmek olurdu.
"""

from __future__ import annotations

import time
from typing import Any, Mapping, Optional

from common import log, settings
from skills import teaching as core
from skills.gate import FlagGate
from vision import drawing
from vision.detector import KIND_HOLE, KIND_PART

# --- istekler: ana süreç -> çocuk ----------------------------------------
REQUEST_PREVIEW = "preview_request"
REQUEST_MEASURE = "measure"
REQUEST_SHUTDOWN = "shutdown"

# --- cevaplar: çocuk -> ana süreç ----------------------------------------
MESSAGE_READY = "ready"
MESSAGE_PROGRESS = "progress"
MESSAGE_PREVIEW = "preview"
MESSAGE_RESULT = "result"
MESSAGE_ERROR = "error"


class Preview:
    """Arayüze giden önizleme paketi — TURŞULANABİLİR olmak zorunda.

    `dataclass` değil sade sınıf: `multiprocessing` "spawn" ile çocuk
    sürece geçerken bu nesne turşulanıyor ve içine cv2 nesnesi, lambda ya
    da açık dosya sızarsa süreç SESSİZCE ölür — ana taraf kuyruktan hiçbir
    şey alamaz ve pencere "ölçülüyor" ekranında kalır. Alanlar bu yüzden
    yalnız ndarray, str, float ve None.

    kare_cizilmis_bgr: üzerine plaka konturu ve delik adayları ÇİZİLMİŞ
        kare, (H,W,3) uint8, BGR. Arayüz bunu olduğu gibi gösterir.

    boyut_uyarisi: `skills/teaching.BoyutUyarisi` ya da None. Donmuş bir
        `dataclass` ve yalnız `str`/`float` taşıyor — turşulanabilirlik
        kuralını bozmuyor, `test_onizleme_cevabi_picklanabiliyor` kapsıyor.
    """

    def __init__(
        self,
        annotated_frame_bgr,
        pose_name: str,
        hole_candidates: int,
        surface_brightness: Optional[float],
        saturation_ratio: Optional[float],
        scale_m: Optional[float],
        plate_found: bool,
        largest_candidate_edges_m: Optional[tuple],
        size_warning: Optional[Any] = None,
        setup_s: float = 0.0,
        motion_s: float = 0.0,
        frame_s: float = 0.0,
    ) -> None:
        self.annotated_frame_bgr = annotated_frame_bgr
        self.pose_name = pose_name
        self.hole_candidates = hole_candidates
        self.surface_brightness = surface_brightness
        self.saturation_ratio = saturation_ratio
        self.scale_m = scale_m
        self.plate_found = plate_found
        self.largest_candidate_edges_m = largest_candidate_edges_m
        self.size_warning = size_warning
        self.setup_s = setup_s
        self.motion_s = motion_s
        self.frame_s = frame_s


def make_preview(
    observation: "core.Observation",
    cell_cfg: Mapping[str, Any],
    declaration: Optional["core.Declaration"] = None,
    vision_cfg: Optional[Mapping[str, Any]] = None,
) -> Preview:
    """Gözlemi çizilmiş bir önizleme paketine çevirir. SAF — kol kullanmaz.

    Ayrı durması testler içindir: çizim ve etiket kararları render
    olmadan, süreç açmadan sınanabilsin.

    ETİKETLER KISA. Uzun etiket komşu deliği örtüyor (üretilen PNG'ye
    BAKILARAK bulundu); operatörün önizlemeden alması gereken şey "altı
    delik, iki sıra üç sütun, hepsi bulundu" ve bunu örtülmemiş işaretler
    söylüyor, sayı ise panelde duruyor.

    **"ASCII, çünkü cv2 Türkçe basamaz" GEREKÇESİ YANLIŞTI — ölçüldü
    2026-10-22.** `opencv-python==5.0.0.93` (requirements.txt:8, CI de
    aynısını kuruyor) `cv2.FONT_HERSHEY_SIMPLEX` ile Türkçeyi DOĞRU
    basıyor: "ölçülen sapma: gürültü dışında" ve İıĞğŞşÖöÇç tam çıkıyor.
    Eski OpenCV'lerde Hershey tabloları yalnız ASCII'ydi ve gerekçe o
    günden kalmış.

    Etiketler yine de bugün ASCII: değiştirmek bütün `--save`
    görüntülerini ve satır testlerini oynatır, yani ayrı bir işin konusu.
    Değişen şey YASAK değil, gerekçenin doğrusu — artık bir tercih.
    """
    operator_cfg = settings.get(cell_cfg, "operator")

    marks = []
    polygons = []
    for detection in observation.detections:
        if detection.kind == KIND_PART:
            corners = detection.attributes.get("corners_in_world")
            if corners:
                polygons.append(
                    drawing.Polygon(tuple(corners), "plate", drawing.CLASS_PLATE)
                )
        elif detection.kind == KIND_HOLE:
            marks.append(
                drawing.Mark(
                    tuple(detection.pose_in_world.position_m),
                    detection.state(),
                    drawing.CLASS_CANDIDATE,
                )
            )

    drawn_image = drawing.draw_marks(
        observation.frame_bgr,
        observation.intrinsics_of,
        observation.camera_pose_in_world,
        marks,
        operator_cfg,
        polygons=polygons,
    )

    diagnostics = observation.diagnostics

    # PLAKA BOYU ÇAPRAZ KONTROLÜ burada koşuyor, arayüzde değil: karar
    # çekirdeğin (skills/teaching.boyut_capraz_kontrol) ve Qt tarafına
    # yalnız sonucu geçiyor. Beyan ya da ayar verilmemişse (testlerin
    # çizim yolu) kontrol atlanır ve önizleme yine üretilir.
    size_warning = None
    if declaration is not None and vision_cfg is not None and diagnostics is not None:
        size_warning = core.cross_check_size(
            declaration.size_m, diagnostics.largest_candidate_edges_m, vision_cfg
        )

    return Preview(
        annotated_frame_bgr=drawn_image,
        pose_name=observation.pose_name,
        hole_candidates=len(marks),
        surface_brightness=None if diagnostics is None else diagnostics.surface_brightness,
        saturation_ratio=None if diagnostics is None else diagnostics.saturation_ratio,
        scale_m=None if diagnostics is None else diagnostics.scale_m,
        plate_found=bool(polygons) if diagnostics is None else diagnostics.plate_found,
        largest_candidate_edges_m=(
            None if diagnostics is None else diagnostics.largest_candidate_edges_m
        ),
        size_warning=size_warning,
    )


def run(
    request_queue,
    reply_queue,
    stop_signal,
    robot_cfg: Mapping[str, Any],
    cell_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
) -> None:
    """Çocuk süreç: bir kez bağlanır, istekleri sırayla karşılar.

    `dur_olayi` operatörün "Durdur"udur ve kuyruktan GEÇMEZ: çocuk bir isteği
    işlerken kuyruğu okuyamaz (`olc()` içinde, saniyelerce). Ayrı bir olay,
    hareket döngüsünün içinden yoklanabilen tek kanaldır.

    OLAYI ÇOCUK TEMİZLEMEZ — temizleme ana taraftadır (ui/worker.py, istek
    gönderilirken). Çocuk kendi bayrağını temizleseydi, durdurma isteğiyle
    yarışır ve bazen kaybederdi.

    İSTİSNA DIŞARI SIZMAZ: sızsaydı çocuk süreç sessizce ölür, ana taraf
    kuyruktan hiçbir şey alamaz ve pencere "ölçülüyor" ekranında kalırdı.
    Hata da bir sonuçtur ve kuyruktan geçer.

    İSTEK BAŞINA YAKALANIR, SÜREÇ BAŞINA DEĞİL: bir önizlemenin patlaması
    süreci öldürmemeli — operatör ölçüyü düzeltip yeniden deneyebilmeli.
    Yalnız KURULUM istisnası ölümcüldür; bağlantı yoksa yapılacak iş de
    yoktur.
    """
    # PENCERE AÇILMAZ, ve bu çocuğun KENDİ sınırında zorlanıyor.
    #
    # Ölçülen sızıntı (2026-10-22): `app/panel.py:270-271` `--gui`yi
    # `_hucre_cfg["simulasyon"]`e YAZIYOR ve aynı sözlüğü öğretme
    # penceresine geçiriyor (`:354`). Zincirin hiçbir halkası onu geri
    # çevirmiyordu, yani `panel.py --gui` ile öğretme ölçümü de
    # `pb.GUI` açıyordu: operatörün beklemediği İKİNCİ bir PyBullet
    # penceresi, üstelik kolu göremediği bir süreçte.
    #
    # `app/teach_ui.py:38-39` bağımsız yolda zaten zorluyordu; burası
    # HER iki yolu birden kapatıyor. Çocuk hiçbir koşulda pencere açmamalı:
    # operatörün baktığı yüzey Qt penceresi, görüntü oradan geçiyor.
    #
    # LOG KURULUMUNDAN ÖNCE: pencere açmama bir GÜVENLİK kararı ve bozuk
    # bir `log:` bölümü yüzünden atlanabilir olmamalı.
    # `setdefault`: bölüm yoksa da kapatılmış sayılsın. `ayarlar.al` ile
    # okuyup yazmak, eksik bir `simulasyon:` bölümünde çocuğu ÖLDÜRÜRDÜ --
    # yani pencereyi kapatmak için eklenen satır, sürecin düşme sebebi
    # olurdu. Savunmacı olan şey burada doğru olan.
    cell_cfg.setdefault("simulation", {})["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    # LOG BU SÜREÇTE YENİDEN KURULUR. `spawn` ile doğan çocuk ana sürecin
    # logging durumunu MİRAS ALMAZ: kök logger'da hiç handler olmaz ve
    # Python'un `lastResort`'u devreye girer (seviye WARNING, biçimsiz).
    # Ölçüldü (2026-09-25, taze yorumlayıcı): INFO ve DEBUG geçmiyor,
    # WARNING zaman damgasız ve kaynak adsız çıkıyor. Yani bu satır
    # yazılana kadar ÖLÇÜMÜN BÜTÜN INFO TELEMETRİSİ sessizce düşüyordu --
    # üstelik operatörün fiilen kullandığı yol burası.
    #
    # Ayar zaten elde: `hucre_cfg` parametreyle geliyor, yeni kanal gerekmedi.
    log.setup(settings.get(cell_cfg, "log"))

    start = time.monotonic()
    try:
        gate = FlagGate(stop_signal.is_set)
        with core.open_connection(robot_cfg, cell_cfg, vision_cfg, gate) as (
            cell,
            _part_scene,
        ):
            setup_s = time.monotonic() - start
            reply_queue.put((MESSAGE_READY, round(setup_s, 3)))
            _serve_requests(
                request_queue, reply_queue, cell, cell_cfg, setup_s
            )
    except BaseException as error:  # noqa: BLE001 — gerekçe docstring'de
        reply_queue.put((MESSAGE_ERROR, f"{type(error).__name__}: {error}", None))


def _serve_requests(
    request_queue, reply_queue, cell, cell_cfg, setup_s: float
) -> None:
    while True:
        request = request_queue.get()
        round_no = request[0]
        if round_no == REQUEST_SHUTDOWN:
            return

        try:
            # Beyan HER istekle geliyor ve dedektör her seferinde yenileniyor.
            # "Beyan değişti mi" diye sormuyoruz: durum tutmamak, durum
            # senkronlamamaktır.
            core.refresh_detector(cell, request[1])

            if round_no == REQUEST_PREVIEW:
                _serve_preview(
                    reply_queue, cell, cell_cfg, setup_s, request[1]
                )
            elif round_no == REQUEST_MEASURE:
                _serve_measurement(reply_queue, cell, cell_cfg, request[1])
            else:
                reply_queue.put((MESSAGE_ERROR, f"bilinmeyen istek: {round_no}", None))
        except BaseException as error:  # noqa: BLE001 — gerekçe `kos`ta
            reply_queue.put((MESSAGE_ERROR, f"{type(error).__name__}: {error}", None))


def _serve_preview(
    reply_queue, cell, cell_cfg, setup_s: float, declaration
) -> None:
    motion_start = time.monotonic()
    observation = core.preview_frame(cell)
    elapsed_s = time.monotonic() - motion_start

    preview = make_preview(observation, cell_cfg, declaration, cell.vision_cfg)
    preview.setup_s = round(setup_s, 3)
    # Hareket ve kare ayrı ayrı ölçülemiyor: `onizleme_karesi` ikisini
    # birlikte yapıyor ve arasına zamanlayıcı sokmak, kareyi pozla aynı
    # anda alma kuralını bulandırırdı. Toplam yazılıyor, kare süresi
    # PROJE.md §8'den biliniyor (640x480 -> 565 ms).
    preview.motion_s = round(elapsed_s, 3)
    preview.frame_s = 0.0
    reply_queue.put((MESSAGE_PREVIEW, preview))


def _serve_measurement(reply_queue, cell, cell_cfg, declaration) -> None:
    # Son kare bir yerel değişkende tutulur; her karede kuyruğa yazmak
    # 12 x 0.9 MB'lık gereksiz bir trafik olurdu. Ölçüm DÜŞTÜĞÜNDE
    # operatöre gösterilecek olan budur.
    last = {"observation": None}

    result = core.measure(
        cell,
        declaration,
        lambda stage, order, total: reply_queue.put(
            (MESSAGE_PROGRESS, stage, order, total)
        ),
        observer=lambda observation: last.__setitem__("observation", observation),
    )

    preview = (
        None
        if last["observation"] is None
        else make_preview(last["observation"], cell_cfg, declaration, cell.vision_cfg)
    )
    reply_queue.put((MESSAGE_RESULT, result, preview))
