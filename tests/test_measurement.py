"""§3'ün ölçüm aracı gerçekten koşuyor mu — `app/measure_detection.py`.

NEDEN BU DOSYA VAR: 2026-09-21'e kadar bu araç **hiçbir testten geçmiyordu**
ve §3'ün birincil tablosundaki sayıları üreten araç budur. Yani "ham tespit
sapması 0.047 mm" cümlesinin dayanağı yalnız docs/PROJE.md'deki bir kayıttı;
aracın hâlâ koştuğunu, hâlâ o mertebede sayı ürettiğini hiçbir şey
doğrulamıyordu. Araç sessizce bozulsaydı bunu ancak elle koşan biri görürdü.

KISA KOŞU YETİYOR ve sebebi ÖLÇÜLDÜ (2026-09-21): tespit belirlenimcidir.
Aynı yerleşimde beş tekrarın farkı 4e-8 mm (float gürültüsü), ayrı SÜREÇTE
koşulduğunda 17 anlamlı basamağın tamamı aynı çıkıyor; yerleşim üreteci de
ayardan tohumlanıyor (`sim/scene.py`, `random.Random`). Dolayısıyla 100 tur
ile 3 tur aynı şeyi söyler — 100 tur yalnız KUYRUĞU daha iyi örnekler.
Maliyet: 3 tur ~2.2 s, 100 tur ~30 s.

BU KISA KOŞU §3 RAKAMI ÜRETMEZ. Ölçüm günlüğüne yazılacak sayı her zaman tam
koşudan gelir; buradaki işi bozulmayı yakalamaktır. Kalıp `tests/test_scenario.py`
çevrim süresi testinin aynısıdır.
"""

from __future__ import annotations

from common import settings

# Kısa koşunun tur sayısı. Üç tarama pozu var ve `_tur_payi` turları pozlara
# böldüğü için 3'ten küçük bir sayı bazı pozları hiç denemez.
_SHORT_ROUNDS = 3


def test_measurement_tool_runs_and_meets_target() -> None:
    """Araç uçtan uca koşar ve §3 hedeflerini tutar; çıkış kodu kapıdır.

    `main()` çıkış kodu `_hedefi_degerlendir`'den gelir ve yalnız sapma
    eşiklerine bakmaz: kaçırılan delik, yanlış sınıflandırma, geçersiz ya da
    belirsiz oturtma, %100 olmayan kimlik doğruluğu ve hatalı hedef listesi
    de sıfır olmak zorunda. Yani bu tek assert, görüntü hattının tamamını
    kapsayan bir kapıdır.

    Kırmızıya döndüğünde sorulacak soru "eşiği gevşetelim mi" değildir:
    hangi ölçüt düştü ve neden. Cevap `olcum_bitti` log satırındadır.
    """
    from app import measure_detection as measurement_tool

    assert measurement_tool.main(["--rounds", str(_SHORT_ROUNDS)]) == 0


def test_measurement_targets_live_in_config() -> None:
    """Hedefler kodda değil `vision.yaml`'da; araç onları okuyor (docs/CODING_RULES.md)."""
    vision_cfg = settings.load("vision.yaml")
    mean_value = float(settings.get(vision_cfg, "measurement.target_mean_error_mm"))
    worst = float(settings.get(vision_cfg, "measurement.target_worst_error_mm"))

    assert 0.0 < mean_value <= worst, "targets are inconsistent"


def test_without_round_flag_config_value_used() -> None:
    """`--rounds` verilmezse tur sayısı AYARDAN gelir — bayrak bir varsayılan değil.

    Bayrağın varsayılanı olsaydı §3'ün tam koşusu sessizce kısalırdı ve
    tablodaki sayı artık 100 turu temsil etmezdi.
    """
    from app import measure_detection as measurement_tool

    options = measurement_tool._read_options([])
    assert options.rounds is None

    options = measurement_tool._read_options(["--rounds", "5"])
    assert options.rounds == 5
