"""Katman sınırlarının testleri — docstring'de yazan kural, testte duran kural.

PROJE.md §4 üç sınır koyuyor ve üçü de bugüne kadar YALNIZ docstring'de
duruyordu:

    cv2 sunum katmanındadır        app/panel.py:15
    Qt yalnız ui/ altındadır   ui/__init__.py:1
    yetenek katmanı taşıma bilmez  skills/gate.py:155-159

Kaynak metni üzerinden bakılıyor, modül import edilerek değil. Sebebi
`tests/test_screen.py:219-228`'de yazılı ve burada da aynen geçerli: kaçak bir
bağımlılık çalışma anında HATA VERMEZ. cv2 kuruludur, Qt kuruludur, test yeşil
kalır; bedeli gerçek hücrede ya da 318 MB'lık gereksiz bir yüklemede ödenir.

**`from X import Y` DELİĞİ.** Bu dosyanın yazılma sebebi bir ölçüm:
`tests/test_teaching_ui.py`'deki eski kural dolaylı cv2'yi `vision.drawing`
adıyla arıyordu, ama `ui/measurement_process.py:74` `from vision import cizim`
yazıyor ve AST'de modül adı `'vision'` görünüyor — yasak listeye hiç
takılmıyordu. Ölçüldü: `import ui.measurement_process` sonrası `'cv2' in
sys.modules` **True**. Yani kural tesadüfen geçiyordu. `ice_aktarilanlar()`
iki biçimi de aynı ada indiriyor.
"""

from __future__ import annotations

import ast
import pathlib

_REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent

# Üretim paketleri. `tests/` bilerek yok: testler cv2'yi de Qt'yi de serbestçe
# import eder, sınanan şey ÜRETİM kodunun bağımlılıkları.
_PRODUCTION_PACKAGES = ("app", "ui", "skills", "vision", "sim", "driver", "common")

# cv2 PENCERESİ açan dosyalar. İzin listesi ÖLÇÜLEREK kuruldu (2026-10-20):
# `imshow`/`waitKey`/`namedWindow`/`destroyAllWindows` çağıran yalnız bu ikisi.
#
# app/panel.py:15 "cv2 YALNIZ BURADADIR" diyor ve harfiyen okununca YANLIŞ:
# cv2'yi sekiz üretim dosyası import ediyor (üçü vision/ altında, orada
# görüntü işlemek cv2'nin asıl işi). Korunmaya değer olan şey import değil
# PENCERE: operatöre bakan cv2 yüzeyi kaç dosyada duruyor.
_CV2_WINDOW_FILES = {
    "app/panel.py",  # operatör paneli (Faz 11)
    "app/demo.py",   # simülasyon iskeleti gösterimi (§8 adım 1)
    "app/phone_preview.py",  # tripod hizalama önizlemesi (Faz 21)
}

_WINDOW_CALLS = frozenset(
    {"imshow", "waitKey", "namedWindow", "destroyAllWindows", "destroyWindow"}
)

# Çocuk süreç gövdeleri: Qt YOK, cv2 SERBEST. İkisi de bilinçli ve ters yönde.
#
# cv2 serbest, çünkü çizim burada yapılıyor (ui/measurement_process.py:60-65):
# kuyruktan ham kare değil ÇİZİLMİŞ kare geçiyor ve `vision/drawing.py`'nin
# ölçülmüş etiket çakışması mantığı QPainter'da ikinci kez yazılmıyor.
# Bu, yukarıdaki Qt tarafı kuralının İSTİSNASI değil SİMETRİĞİ: pencere
# cv2 görmez, çocuk Qt görmez.
#
# Qt yasak, çünkü "spawn" hedef fonksiyonun modülünü yeniden import eder
# (tests/test_teaching_ui.py:487-495).
_CHILD_PROCESSES = (
    "ui/measurement_process.py",   # öğretme ölçümü (Faz 18 PR 4)
    "ui/cell_process.py",   # çevrim (Faz 19 Q1a)
    "ui/inspection_process.py",  # kalite denetimi (Faz 20)
)

_CV2_IMPORTING_VISION = frozenset(
    {"vision.drawing", "vision.projection", "vision.plate_detector"}
)


# --- yardımcı ------------------------------------------------------------


def imported_names(path: pathlib.Path) -> set[str]:
    """Dosyanın import ettiği modül adları — iki import biçimi tek ada iner.

    `import vision.drawing` ile `from vision import cizim` AYNI modülü yükler
    ama AST'de farklı görünür; ikincisinde `ImportFrom.module` yalnız
    `'vision'`dır. Bu fonksiyon ikinci biçim için `'vision'` ve
    `'vision.drawing'` adlarının İKİSİNİ de üretir, yoksa yasak listesi
    `from X import Y` yazan her satırı kaçırır (modül açıklamasındaki ölçüm).

    Depoda göreli import yok (ölçüldü 2026-10-20), o yüzden `level > 0`
    çözülmüyor — çıkarsa yakalanması gereken bir sürpriz olduğu için
    bilerek sessizce geçilmiyor, adı korunuyor.
    """
    names: set[str] = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            names.update(name.name for name in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            names.add(node.module)
            names.update(f"{node.module}.{name.name}" for name in node.names)
    return names


def _production_files() -> list[pathlib.Path]:
    files: list[pathlib.Path] = []
    for packet in _PRODUCTION_PACKAGES:
        files.extend(sorted((_REPO_ROOT / packet).rglob("*.py")))
    return files


def _relative(path: pathlib.Path) -> str:
    return path.relative_to(_REPO_ROOT).as_posix()


def _qt_side() -> list[pathlib.Path]:
    """`ui/` altında pencereyi kuran dosyalar: paketin tamamı EKSİ çocuklar.

    Elle sayılmıyor, TÜRETİLİYOR. Elle liste yeni eklenen bir Qt dosyasını
    sessizce kapsam dışı bırakırdı ve bu testin bütün değeri kapsamında.
    İstisna küçük ve adı konmuş kalıyor: `_COCUK_SURECLERI`.
    """
    children = {_REPO_ROOT / relative for relative in _CHILD_PROCESSES}
    return [
        path
        for path in sorted((_REPO_ROOT / "ui").rglob("*.py"))
        if path not in children
    ]


def _cv2_importing_app() -> frozenset[str]:
    """cv2'yi yükleyen `app.*` modülleri — ELLE SAYILMIYOR, TÜRETİLİYOR.

    Bu küme Faz 19 Q1a'da gerekli oldu: `ui/cell_process.py` (çocuk)
    `app/screen.py`'yi içe aktarıyor, çünkü kareyi çizen ve panel satırlarını
    üreten saf kod orada duruyor ve ikinci bir kopyası olmamalı. Çocukta cv2
    serbesttir, ama AYNI import'u Qt tarafı yapsaydı pencere sürecine
    PySide6'nın (318 MB) yanına bir de cv2 girerdi.

    Yasak listesinin yalnız `vision.*` olması bu deliği KAÇIRIRDI: adlar
    `app`/`app.screen` görünür ve `_CV2_SOKAN_VISION`'da yoktur, yani test
    yeşil kalırken cv2 fiilen yüklenirdi. Aynı sınıf hata bir kez daha
    ölçülmüştü (modül açıklamasındaki `from X import Y` deliği) ve kuralın
    bir SIÇRAMA daha bakması bu yüzden eklendi.

    Ölçüm (2026-10-22): altı dosya — demo, ekran, kalibrasyon_elgoz,
    kalibrasyon_ic, kalibrasyon_kontrol, panel. Liste türetildiği için yeni
    bir tanesi eklendiğinde kendiliğinden kapsanır.
    """
    importers: set[str] = set()
    for path in sorted((_REPO_ROOT / "app").rglob("*.py")):
        names = imported_names(path)
        if "cv2" in {name.split(".")[0] for name in names} or (names & _CV2_IMPORTING_VISION):
            importers.add(f"app.{path.stem}")
    return frozenset(importers)


def _window_calls(path: pathlib.Path) -> set[str]:
    """Dosyadaki `cv2.<pencere metodu>(...)` çağrıları.

    AST üzerinden, metin aramasıyla DEĞİL: `app/panel.py`'nin docstring'leri
    `cv2.waitKey`i on bir yerde ANLATIYOR ve grep onları çağrı sayıyor.
    """
    found: set[str] = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if not isinstance(node, ast.Call):
            continue
        function = node.func
        if (
            isinstance(function, ast.Attribute)
            and isinstance(function.value, ast.Name)
            and function.value.id == "cv2"
            and function.attr in _WINDOW_CALLS
        ):
            found.add(function.attr)
    return found


# --- cv2 sınırı ----------------------------------------------------------


def test_cv2_window_only_in_allow_list() -> None:
    """cv2 penceresi açan dosyalar kümesi İZİN LİSTESİNİN AYNISI olmalı.

    Eşitlik, kapsama değil: yeni bir yerde `cv2.imshow` açılması kadar,
    listedeki birinin sessizce kaybolması da bilinçli bir karar olmalı
    (Faz 19 sonunda `app/panel.py` başsıza inecek ve o gün bu liste
    ELDEN geçirilecek — testin kırmızıya dönmesi o kararın kanıtıdır).
    """
    found_items = {
        _relative(path) for path in _production_files() if _window_calls(path)
    }
    assert found_items == _CV2_WINDOW_FILES, (
        f"cv2 penceresi listesi degisti: fazla={sorted(found_items - _CV2_WINDOW_FILES)} "
        f"eksik={sorted(_CV2_WINDOW_FILES - found_items)}"
    )


def test_skill_layer_does_not_know_cv2() -> None:
    """`skills/` cv2'yi doğrudan da dolaylı da görmemeli (PROJE.md §4).

    Yetenek katmanı sunum bilmez; kapı sözleşmesi `skills/gate.py`'de soyut
    durur. Buraya sızan bir cv2, yeteneği pencereye bağımlı kılar ve gerçek
    sürücüde (Faz 15) hiçbir pencere yoktur.
    """
    for path in sorted((_REPO_ROOT / "skills").rglob("*.py")):
        names = imported_names(path)
        assert "cv2" not in {name.split(".")[0] for name in names}, (
            f"{_relative(path)} cv2 import ediyor"
        )
        leaks = names & _CV2_IMPORTING_VISION
        assert not leaks, f"{_relative(path)} cv2'yi DOLAYLI sokuyor: {sorted(leaks)}"


def test_qt_side_does_not_know_cv2() -> None:
    """Pencereyi kuran modüller cv2'yi doğrudan da dolaylı da görmemeli.

    Eski hâli `tests/test_teaching_ui.py`'de bütün `ui/`'ü tarıyordu
    ve `from vision import cizim` yüzünden çocuk sürecin cv2'sini KAÇIRIYORDU
    (modül açıklamasındaki ölçüm). Kural buraya, deliği kapalı ve istisnası
    adı konmuş olarak taşındı: pencere cv2 görmez, çocuk Qt görmez.
    """
    paths = _qt_side()
    assert paths, "ui/ altinda Qt tarafi dosya bulunamadi -- test bos kosuyor"
    cv2_importing_app = _cv2_importing_app()
    assert cv2_importing_app, "app/ tarafinda cv2 sokan dosya bulunamadi -- turetme bozuk"
    for path in paths:
        names = imported_names(path)
        assert "cv2" not in {name.split(".")[0] for name in names}, (
            f"{_relative(path)} cv2'yi dogrudan import ediyor"
        )
        leaks = names & (_CV2_IMPORTING_VISION | cv2_importing_app)
        assert not leaks, f"{_relative(path)} cv2'yi DOLAYLI sokuyor: {sorted(leaks)}"


# --- Qt sınırı -----------------------------------------------------------


def test_child_processes_do_not_know_qt() -> None:
    """Çocuk süreç gövdelerinde PySide6 OLMAMALI.

    `multiprocessing` "spawn" hedef fonksiyonun modülünü yeniden import
    eder; Qt buraya sızsaydı her ölçümde 318 MB'lık PySide6 hiç pencere
    açmayacak bir süreçte de yüklenirdi.

    Liste, yeni çocuk süreçler eklendikçe BÜYÜR — kural dosya adına değil
    role bağlı.
    """
    for relative_path in _CHILD_PROCESSES:
        path = _REPO_ROOT / relative_path
        assert path.exists(), f"izin listesinde olmayan dosya: {relative_path}"
        roots = {name.split(".")[0] for name in imported_names(path)}
        assert "PySide6" not in roots, f"{relative_path} Qt import ediyor"


def test_qt_only_under_ui() -> None:
    """PySide6 yalnız `ui/` paketinde ve onu açan giriş noktasında.

    `ui/__init__.py:1`'in kuralı. `app/` tarafında tek meşru yer
    `app/teach_ui.py` ve `app/operator_ui.py` (Faz 20); `app/panel.py`
    Qt'yi TEMBEL import ediyor (`app/panel.py:350`, 318 MB gerekçesi orada) ve
    o da `arayuz.` üzerinden, doğrudan PySide6 değil.
    """
    allowed = {"app/teach_ui.py", "app/operator_ui.py"}
    leaks = {
        _relative(path)
        for path in _production_files()
        if "PySide6" in {name.split(".")[0] for name in imported_names(path)}
        and not _relative(path).startswith("ui/")
    }
    assert leaks <= allowed, f"ui/ disinda Qt import eden: {sorted(leaks - allowed)}"


# --- taşıma teknolojisi sınırı -------------------------------------------


def test_gate_contract_knows_no_transport() -> None:
    """`skills/gate.py` `multiprocessing` import ETMEMELİ.

    Kuralı dosyanın kendisi koyuyor (`skills/gate.py:155-159`): `BayrakKapisi`
    `multiprocessing.Event` değil ÇAĞRILABİLİR alıyor, böylece aynı kapı
    `threading.Event().is_set`, bir ağ yoklaması ya da testte `lambda: True`
    ile çalışıyor.

    Bugün kural tutuyor (ölçüldü 2026-10-20: modül adı yalnız docstring'de
    geçiyor, import yok). Bu test onu KİLİTLİYOR — süreç sınırını geçen
    kapı yazılırken (`KanalKapisi`) buraya bir `multiprocessing` import'u
    sokmak en kolay yanlış adım.
    """
    roots = {name.split(".")[0] for name in imported_names(_REPO_ROOT / "skills" / "gate.py")}
    assert "multiprocessing" not in roots, (
        "skills/gate.py tasima teknolojisi import ediyor"
    )


def test_import_scan_resolves_from_form() -> None:
    """Yardımcının kendi testi — delik kapandı mı.

    Bu test olmadan `ice_aktarilanlar()` sessizce eski davranışa dönebilir
    ve onu koruyan bütün kurallar yeniden tesadüfen geçmeye başlar.
    """
    names = imported_names(_REPO_ROOT / "ui" / "measurement_process.py")
    assert "vision.drawing" in names, "from X import Y cozulmuyor -- delik geri geldi"
    assert "vision" in names
