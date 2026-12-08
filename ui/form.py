"""Öğretme formunun SAF hâli: metin kutularından `Beyan`a — Qt tanımaz.

`skills/summary.py` ile `app/screen.py` arasındaki ayrımın aynısı. Sınanan şey
pencerenin çizimi değil KARARIDIR: hangi alan eksik, hangi sayı geçersiz,
beyan kurulabildi mi. Bu dosya import edildiğinde PySide6 yüklü olmak zorunda
değildir, dolayısıyla testleri pencere açmadan koşar
(`tests/test_panel.py`'nin kalıbı).

BİRİM: EKRANDA MİLİMETRE VE DERECE, ÇEKİRDEKTE METRE VE RADYAN.

docs/CODING_RULES.md "birimler metre ve radyan" der ve bu KOD ile AYAR için geçerlidir;
burası sunum katmanıdır ve çevirinin yapılacağı tek yer burasıdır. Sebebi
uygulamaya dair: operatör kumpasa bakıyor ve kumpas **12.0 mm** yazıyor.
Ondan "0.012" yazmasını istemek, §2 madde 8'in "programcılık bilmeyen
operatör" şartına konan gereksiz bir engeldir — ve ondalık kayması 10 kat
hatadır.

Çap için çapraz kontrol (`max_diameter_difference_mm`) bunu baştan beri yakalıyordu;
PLAKA BOYU için bir kontrol YOKTU ve bu dosya 2026-09-09'dan beri şunu
yazıyordu: *"0.12 yerine 12 yazılırsa dedektör alan süzgecini geçemez ve
öğretme 'plaka bulunamadı' der; sebebi operatöre hiç anlatılmaz."*

O boşluk Faz 18 PR 5'te kapandı: `skills/teaching.boyut_capraz_kontrol`
beyanı karede bulunan en büyük konturla karşılaştırıyor ve önizleme ekranı
ondalık kaymasını ADIYLA söylüyor. Kontrol burada DEĞİL çekirdekte, çünkü
karşılaştırılan şey formun metni değil ölçülen bir kontur; bu dosya hâlâ
yalnız "metin sayıya çevrilebiliyor mu" sorusuna bakar.

VARSAYILAN DEĞER YOK — bilerek. Komut satırında `--filled-protrusion` 0.002 ile
geliyor. Ölçülmesi gereken bir sayıyı hazır yazmak, operatörün ona bakmadan
geçmesini davet eder ve yanlış çıkıntı dolu deliklerin konumunu SESSİZCE
kaydırır (ışın vida başının üst düzlemiyle kesilir —
vision/plate_detector.py). Boş alan hata verir, hazır sayı vermez.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Optional

from skills import teaching as core

# Alan anahtarları — ekran, hata sözlüğü ve testler aynı sabiti kullanır.
NAME = "name"
SIZE_X = "size_x"
SIZE_Y = "size_y"
SIZE_Z = "size_z"
DIAMETER = "diameter"
DEPTH = "depth"
FILLED_PROTRUSION = "filled_protrusion"
YAW_MIN = "yaw_min"
YAW_MAX = "yaw_max"

# Parça adı doğrudan dosya yoluna giriyor (`skills/teaching.cikti_yolu`).
# Nokta ve eğik çizgi dışarıda: "../../cell" diye bir ad hücre ayarının
# üstüne yazardı.
#
# KALIP ÇEKİRDEKTEN GELİYOR, burada KOPYASI TUTULMUYOR (Faz 18 PR 6e).
# İki kopya ayrışsaydı bir ad formda geçerli, komut satırında geçersiz
# olurdu. Buradaki kontrol yine de duruyor: form hatayı ALANIN YANINDA
# göstermek zorunda, istisna yakalamak o mesajı üretmez.
_NAME_PATTERN = core.NAME_PATTERN


@dataclass(frozen=True)
class FieldSpec:
    """Formdaki bir giriş kutusu.

    birim: ekranda görünen ve girilen birim.
    carpan: girilen sayı bununla çarpılınca çekirdeğin birimine döner.
    """

    key: str
    label: str
    unit: str
    factor: float
    positive: bool = True


# Sıra ekranda görünen sıradır: önce plakanın kendisi, sonra delik, sonra
# besleme yönü.
DIMENSION_FIELDS: tuple[FieldSpec, ...] = (
    FieldSpec(SIZE_X, "Plate size X", "mm", 0.001),
    FieldSpec(SIZE_Y, "Plate size Y", "mm", 0.001),
    FieldSpec(SIZE_Z, "Plate thickness", "mm", 0.001),
    FieldSpec(DIAMETER, "Hole diameter", "mm", 0.001),
    FieldSpec(DEPTH, "Hole depth", "mm", 0.001),
    FieldSpec(FILLED_PROTRUSION, "Screw head height", "mm", 0.001),
)

YAW_FIELDS: tuple[FieldSpec, ...] = (
    FieldSpec(YAW_MIN, "Feed direction min", "degrees", math.pi / 180.0, positive=False),
    FieldSpec(YAW_MAX, "Feed direction max", "degrees", math.pi / 180.0, positive=False),
)

ERROR_EMPTY = "cannot be empty"
ERROR_NOT_NUMBER = "not a number"
ERROR_NOT_POSITIVE = "must be greater than zero"
ERROR_NAME_FORMAT = "only letters, digits, _ and - are allowed"
ERROR_YAW_ORDER = "the lower bound must be smaller than the upper bound"


def build_declaration(
    texts: Mapping[str, str],
    kinds: Mapping[str, Mapping[str, Any]],
    default_kind: str,
    yaw_known: bool,
) -> tuple[Optional[core.Declaration], dict[str, str]]:
    """Form metinlerini `Beyan`a çevirir; olmuyorsa alan başına hata döner.

    Hatalar alan anahtarıyla eşlenir ki pencere KUTUYU işaretleyebilsin —
    tek satırlık genel bir "geçersiz giriş" mesajı, altı alanlı bir formda
    operatörü hangi kutuya bakacağını bilmeden bırakır.

    Beyan kurulamadıysa `None` döner ve ölçüm HİÇ başlamaz: kol yedi saniye
    boyunca gezip sonunda "boyut yanlış" demez.
    """
    errors: dict[str, str] = {}

    name = str(texts.get(NAME, "")).strip()
    if not name:
        errors[NAME] = ERROR_EMPTY
    elif not _NAME_PATTERN.match(name):
        errors[NAME] = ERROR_NAME_FORMAT

    values: dict[str, float] = {}
    fields = list(DIMENSION_FIELDS) + (list(YAW_FIELDS) if yaw_known else [])
    for spec in fields:
        value, error = _read_number(texts.get(spec.key, ""), spec)
        if error:
            errors[spec.key] = error
        else:
            values[spec.key] = value

    if yaw_known and YAW_MIN in values and YAW_MAX in values:
        if values[YAW_MIN] >= values[YAW_MAX]:
            errors[YAW_MIN] = ERROR_YAW_ORDER

    if errors:
        return None, errors

    yaw = (
        (values[YAW_MIN], values[YAW_MAX])
        if yaw_known
        else None
    )
    declaration = core.Declaration(
        name=name,
        size_m=(values[SIZE_X], values[SIZE_Y], values[SIZE_Z]),
        diameter_m=values[DIAMETER],
        depth_m=values[DEPTH],
        filled_protrusion_m=values[FILLED_PROTRUSION],
        default_kind=default_kind,
        yaw_range_rad=yaw,
        kind_assignments={},
        kinds={name_: dict(fields_) for name_, fields_ in kinds.items()},
    )
    return declaration, {}


def assign_kinds(
    declaration: core.Declaration, choices: Mapping[str, str]
) -> core.Declaration:
    """Onay ekranında seçilen delik tiplerini beyana işler.

    Tip ÖLÇÜLMEZ, BEYAN EDİLİR: kamera pim deliği ile vida deliğini
    ayıramaz. Bu yüzden seçim ölçümden SONRA, delik adları belli olunca
    yapılır — komut satırında `--kind hole_0=pim` ile önceden bilinmesi
    gerekiyordu, yani operatörün delik adlarını tahmin etmesi.
    """
    import dataclasses

    valid = {name: kind for name, kind in choices.items() if kind in declaration.kinds}
    return dataclasses.replace(declaration, kind_assignments=valid)


def _read_number(text: str, spec: FieldSpec) -> tuple[float, str]:
    raw = str(text).strip().replace(",", ".")
    if not raw:
        return 0.0, ERROR_EMPTY
    try:
        value = float(raw)
    except ValueError:
        return 0.0, ERROR_NOT_NUMBER
    if not math.isfinite(value):
        return 0.0, ERROR_NOT_NUMBER
    if spec.positive and value <= 0.0:
        return 0.0, ERROR_NOT_POSITIVE
    return value * spec.factor, ""
