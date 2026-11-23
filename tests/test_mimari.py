"""Katman sınırlarının testleri — docstring'de yazan kural, testte duran kural.

PROJE.md §4 üç sınır koyuyor ve üçü de bugüne kadar YALNIZ docstring'de
duruyordu:

    cv2 sunum katmanındadır        app/panel.py:15
    Qt yalnız arayuz/ altındadır   arayuz/__init__.py:1
    yetenek katmanı taşıma bilmez  yetenek/kapi.py:155-159

Kaynak metni üzerinden bakılıyor, modül import edilerek değil. Sebebi
`tests/test_ekran.py:219-228`'de yazılı ve burada da aynen geçerli: kaçak bir
bağımlılık çalışma anında HATA VERMEZ. cv2 kuruludur, Qt kuruludur, test yeşil
kalır; bedeli gerçek hücrede ya da 318 MB'lık gereksiz bir yüklemede ödenir.

**`from X import Y` DELİĞİ.** Bu dosyanın yazılma sebebi bir ölçüm:
`tests/test_ogretme_arayuz.py`'deki eski kural dolaylı cv2'yi `vision.cizim`
adıyla arıyordu, ama `arayuz/olcum_sureci.py:74` `from vision import cizim`
yazıyor ve AST'de modül adı `'vision'` görünüyor — yasak listeye hiç
takılmıyordu. Ölçüldü: `import arayuz.olcum_sureci` sonrası `'cv2' in
sys.modules` **True**. Yani kural tesadüfen geçiyordu. `ice_aktarilanlar()`
iki biçimi de aynı ada indiriyor.
"""

from __future__ import annotations

import ast
import pathlib

_DEPO_KOKU = pathlib.Path(__file__).resolve().parent.parent

# Üretim paketleri. `tests/` bilerek yok: testler cv2'yi de Qt'yi de serbestçe
# import eder, sınanan şey ÜRETİM kodunun bağımlılıkları.
_URETIM_PAKETLERI = ("app", "arayuz", "yetenek", "vision", "sim", "driver", "common")

# cv2 PENCERESİ açan dosyalar. İzin listesi ÖLÇÜLEREK kuruldu (2026-10-20):
# `imshow`/`waitKey`/`namedWindow`/`destroyAllWindows` çağıran yalnız bu ikisi.
#
# app/panel.py:15 "cv2 YALNIZ BURADADIR" diyor ve harfiyen okununca YANLIŞ:
# cv2'yi sekiz üretim dosyası import ediyor (üçü vision/ altında, orada
# görüntü işlemek cv2'nin asıl işi). Korunmaya değer olan şey import değil
# PENCERE: operatöre bakan cv2 yüzeyi kaç dosyada duruyor.
_CV2_PENCERESI = {
    "app/panel.py",  # operatör paneli (Faz 11)
    "app/demo.py",   # simülasyon iskeleti gösterimi (§8 adım 1)
    "app/telefon_onizleme.py",  # tripod hizalama önizlemesi (Faz 21)
}

_PENCERE_CAGRILARI = frozenset(
    {"imshow", "waitKey", "namedWindow", "destroyAllWindows", "destroyWindow"}
)

# Çocuk süreç gövdeleri: Qt YOK, cv2 SERBEST. İkisi de bilinçli ve ters yönde.
#
# cv2 serbest, çünkü çizim burada yapılıyor (arayuz/olcum_sureci.py:60-65):
# kuyruktan ham kare değil ÇİZİLMİŞ kare geçiyor ve `vision/cizim.py`'nin
# ölçülmüş etiket çakışması mantığı QPainter'da ikinci kez yazılmıyor.
# Bu, yukarıdaki Qt tarafı kuralının İSTİSNASI değil SİMETRİĞİ: pencere
# cv2 görmez, çocuk Qt görmez.
#
# Qt yasak, çünkü "spawn" hedef fonksiyonun modülünü yeniden import eder
# (tests/test_ogretme_arayuz.py:487-495).
_COCUK_SURECLERI = (
    "arayuz/olcum_sureci.py",   # öğretme ölçümü (Faz 18 PR 4)
    "arayuz/hucre_sureci.py",   # çevrim (Faz 19 Q1a)
    "arayuz/denetim_sureci.py",  # kalite denetimi (Faz 20)
)

_CV2_SOKAN_VISION = frozenset(
    {"vision.cizim", "vision.projeksiyon", "vision.plaka_dedektoru"}
)


# --- yardımcı ------------------------------------------------------------


def ice_aktarilanlar(yol: pathlib.Path) -> set[str]:
    """Dosyanın import ettiği modül adları — iki import biçimi tek ada iner.

    `import vision.cizim` ile `from vision import cizim` AYNI modülü yükler
    ama AST'de farklı görünür; ikincisinde `ImportFrom.module` yalnız
    `'vision'`dır. Bu fonksiyon ikinci biçim için `'vision'` ve
    `'vision.cizim'` adlarının İKİSİNİ de üretir, yoksa yasak listesi
    `from X import Y` yazan her satırı kaçırır (modül açıklamasındaki ölçüm).

    Depoda göreli import yok (ölçüldü 2026-10-20), o yüzden `level > 0`
    çözülmüyor — çıkarsa yakalanması gereken bir sürpriz olduğu için
    bilerek sessizce geçilmiyor, adı korunuyor.
    """
    adlar: set[str] = set()
    for dugum in ast.walk(ast.parse(yol.read_text(encoding="utf-8"))):
        if isinstance(dugum, ast.Import):
            adlar.update(ad.name for ad in dugum.names)
        elif isinstance(dugum, ast.ImportFrom) and dugum.module:
            adlar.add(dugum.module)
            adlar.update(f"{dugum.module}.{ad.name}" for ad in dugum.names)
    return adlar


def _uretim_dosyalari() -> list[pathlib.Path]:
    dosyalar: list[pathlib.Path] = []
    for paket in _URETIM_PAKETLERI:
        dosyalar.extend(sorted((_DEPO_KOKU / paket).rglob("*.py")))
    return dosyalar


def _bagil(yol: pathlib.Path) -> str:
    return yol.relative_to(_DEPO_KOKU).as_posix()


def _qt_tarafi() -> list[pathlib.Path]:
    """`arayuz/` altında pencereyi kuran dosyalar: paketin tamamı EKSİ çocuklar.

    Elle sayılmıyor, TÜRETİLİYOR. Elle liste yeni eklenen bir Qt dosyasını
    sessizce kapsam dışı bırakırdı ve bu testin bütün değeri kapsamında.
    İstisna küçük ve adı konmuş kalıyor: `_COCUK_SURECLERI`.
    """
    cocuklar = {_DEPO_KOKU / bagil for bagil in _COCUK_SURECLERI}
    return [
        yol
        for yol in sorted((_DEPO_KOKU / "arayuz").rglob("*.py"))
        if yol not in cocuklar
    ]


def _cv2_sokan_app() -> frozenset[str]:
    """cv2'yi yükleyen `app.*` modülleri — ELLE SAYILMIYOR, TÜRETİLİYOR.

    Bu küme Faz 19 Q1a'da gerekli oldu: `arayuz/hucre_sureci.py` (çocuk)
    `app/ekran.py`'yi içe aktarıyor, çünkü kareyi çizen ve panel satırlarını
    üreten saf kod orada duruyor ve ikinci bir kopyası olmamalı. Çocukta cv2
    serbesttir, ama AYNI import'u Qt tarafı yapsaydı pencere sürecine
    PySide6'nın (318 MB) yanına bir de cv2 girerdi.

    Yasak listesinin yalnız `vision.*` olması bu deliği KAÇIRIRDI: adlar
    `app`/`app.ekran` görünür ve `_CV2_SOKAN_VISION`'da yoktur, yani test
    yeşil kalırken cv2 fiilen yüklenirdi. Aynı sınıf hata bir kez daha
    ölçülmüştü (modül açıklamasındaki `from X import Y` deliği) ve kuralın
    bir SIÇRAMA daha bakması bu yüzden eklendi.

    Ölçüm (2026-10-22): altı dosya — demo, ekran, kalibrasyon_elgoz,
    kalibrasyon_ic, kalibrasyon_kontrol, panel. Liste türetildiği için yeni
    bir tanesi eklendiğinde kendiliğinden kapsanır.
    """
    sokanlar: set[str] = set()
    for yol in sorted((_DEPO_KOKU / "app").rglob("*.py")):
        adlar = ice_aktarilanlar(yol)
        if "cv2" in {ad.split(".")[0] for ad in adlar} or (adlar & _CV2_SOKAN_VISION):
            sokanlar.add(f"app.{yol.stem}")
    return frozenset(sokanlar)


def _pencere_cagrilari(yol: pathlib.Path) -> set[str]:
    """Dosyadaki `cv2.<pencere metodu>(...)` çağrıları.

    AST üzerinden, metin aramasıyla DEĞİL: `app/panel.py`'nin docstring'leri
    `cv2.waitKey`i on bir yerde ANLATIYOR ve grep onları çağrı sayıyor.
    """
    bulunan: set[str] = set()
    for dugum in ast.walk(ast.parse(yol.read_text(encoding="utf-8"))):
        if not isinstance(dugum, ast.Call):
            continue
        islev = dugum.func
        if (
            isinstance(islev, ast.Attribute)
            and isinstance(islev.value, ast.Name)
            and islev.value.id == "cv2"
            and islev.attr in _PENCERE_CAGRILARI
        ):
            bulunan.add(islev.attr)
    return bulunan


# --- cv2 sınırı ----------------------------------------------------------


def test_cv2_penceresi_yalniz_izin_listesinde() -> None:
    """cv2 penceresi açan dosyalar kümesi İZİN LİSTESİNİN AYNISI olmalı.

    Eşitlik, kapsama değil: yeni bir yerde `cv2.imshow` açılması kadar,
    listedeki birinin sessizce kaybolması da bilinçli bir karar olmalı
    (Faz 19 sonunda `app/panel.py` başsıza inecek ve o gün bu liste
    ELDEN geçirilecek — testin kırmızıya dönmesi o kararın kanıtıdır).
    """
    bulunanlar = {
        _bagil(yol) for yol in _uretim_dosyalari() if _pencere_cagrilari(yol)
    }
    assert bulunanlar == _CV2_PENCERESI, (
        f"cv2 penceresi listesi degisti: fazla={sorted(bulunanlar - _CV2_PENCERESI)} "
        f"eksik={sorted(_CV2_PENCERESI - bulunanlar)}"
    )


def test_yetenek_katmani_cv2_tanimaz() -> None:
    """`yetenek/` cv2'yi doğrudan da dolaylı da görmemeli (PROJE.md §4).

    Yetenek katmanı sunum bilmez; kapı sözleşmesi `yetenek/kapi.py`'de soyut
    durur. Buraya sızan bir cv2, yeteneği pencereye bağımlı kılar ve gerçek
    sürücüde (Faz 15) hiçbir pencere yoktur.
    """
    for yol in sorted((_DEPO_KOKU / "yetenek").rglob("*.py")):
        adlar = ice_aktarilanlar(yol)
        assert "cv2" not in {ad.split(".")[0] for ad in adlar}, (
            f"{_bagil(yol)} cv2 import ediyor"
        )
        kacaklar = adlar & _CV2_SOKAN_VISION
        assert not kacaklar, f"{_bagil(yol)} cv2'yi DOLAYLI sokuyor: {sorted(kacaklar)}"


def test_qt_tarafi_cv2_tanimaz() -> None:
    """Pencereyi kuran modüller cv2'yi doğrudan da dolaylı da görmemeli.

    Eski hâli `tests/test_ogretme_arayuz.py`'de bütün `arayuz/`'ü tarıyordu
    ve `from vision import cizim` yüzünden çocuk sürecin cv2'sini KAÇIRIYORDU
    (modül açıklamasındaki ölçüm). Kural buraya, deliği kapalı ve istisnası
    adı konmuş olarak taşındı: pencere cv2 görmez, çocuk Qt görmez.
    """
    yollar = _qt_tarafi()
    assert yollar, "arayuz/ altinda Qt tarafi dosya bulunamadi -- test bos kosuyor"
    cv2_sokan_app = _cv2_sokan_app()
    assert cv2_sokan_app, "app/ tarafinda cv2 sokan dosya bulunamadi -- turetme bozuk"
    for yol in yollar:
        adlar = ice_aktarilanlar(yol)
        assert "cv2" not in {ad.split(".")[0] for ad in adlar}, (
            f"{_bagil(yol)} cv2'yi dogrudan import ediyor"
        )
        kacaklar = adlar & (_CV2_SOKAN_VISION | cv2_sokan_app)
        assert not kacaklar, f"{_bagil(yol)} cv2'yi DOLAYLI sokuyor: {sorted(kacaklar)}"


# --- Qt sınırı -----------------------------------------------------------


def test_cocuk_surecleri_qt_tanimaz() -> None:
    """Çocuk süreç gövdelerinde PySide6 OLMAMALI.

    `multiprocessing` "spawn" hedef fonksiyonun modülünü yeniden import
    eder; Qt buraya sızsaydı her ölçümde 318 MB'lık PySide6 hiç pencere
    açmayacak bir süreçte de yüklenirdi.

    Liste, yeni çocuk süreçler eklendikçe BÜYÜR — kural dosya adına değil
    role bağlı.
    """
    for bagil_yol in _COCUK_SURECLERI:
        yol = _DEPO_KOKU / bagil_yol
        assert yol.exists(), f"izin listesinde olmayan dosya: {bagil_yol}"
        kokler = {ad.split(".")[0] for ad in ice_aktarilanlar(yol)}
        assert "PySide6" not in kokler, f"{bagil_yol} Qt import ediyor"


def test_qt_yalniz_arayuz_altinda() -> None:
    """PySide6 yalnız `arayuz/` paketinde ve onu açan giriş noktasında.

    `arayuz/__init__.py:1`'in kuralı. `app/` tarafında tek meşru yer
    `app/ogretme_arayuz.py` ve `app/operator_arayuz.py` (Faz 20); `app/panel.py`
    Qt'yi TEMBEL import ediyor (`app/panel.py:350`, 318 MB gerekçesi orada) ve
    o da `arayuz.` üzerinden, doğrudan PySide6 değil.
    """
    izinli = {"app/ogretme_arayuz.py", "app/operator_arayuz.py"}
    kacaklar = {
        _bagil(yol)
        for yol in _uretim_dosyalari()
        if "PySide6" in {ad.split(".")[0] for ad in ice_aktarilanlar(yol)}
        and not _bagil(yol).startswith("arayuz/")
    }
    assert kacaklar <= izinli, f"arayuz/ disinda Qt import eden: {sorted(kacaklar - izinli)}"


# --- taşıma teknolojisi sınırı -------------------------------------------


def test_kapi_sozlesmesi_tasima_bilmez() -> None:
    """`yetenek/kapi.py` `multiprocessing` import ETMEMELİ.

    Kuralı dosyanın kendisi koyuyor (`yetenek/kapi.py:155-159`): `BayrakKapisi`
    `multiprocessing.Event` değil ÇAĞRILABİLİR alıyor, böylece aynı kapı
    `threading.Event().is_set`, bir ağ yoklaması ya da testte `lambda: True`
    ile çalışıyor.

    Bugün kural tutuyor (ölçüldü 2026-10-20: modül adı yalnız docstring'de
    geçiyor, import yok). Bu test onu KİLİTLİYOR — süreç sınırını geçen
    kapı yazılırken (`KanalKapisi`) buraya bir `multiprocessing` import'u
    sokmak en kolay yanlış adım.
    """
    kokler = {ad.split(".")[0] for ad in ice_aktarilanlar(_DEPO_KOKU / "yetenek" / "kapi.py")}
    assert "multiprocessing" not in kokler, (
        "yetenek/kapi.py tasima teknolojisi import ediyor"
    )


def test_ice_aktarilanlar_from_bicimini_cozuyor() -> None:
    """Yardımcının kendi testi — delik kapandı mı.

    Bu test olmadan `ice_aktarilanlar()` sessizce eski davranışa dönebilir
    ve onu koruyan bütün kurallar yeniden tesadüfen geçmeye başlar.
    """
    adlar = ice_aktarilanlar(_DEPO_KOKU / "arayuz" / "olcum_sureci.py")
    assert "vision.cizim" in adlar, "from X import Y cozulmuyor -- delik geri geldi"
    assert "vision" in adlar
