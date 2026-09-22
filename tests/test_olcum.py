"""§3'ün ölçüm aracı gerçekten koşuyor mu — `app/olcum.py`.

NEDEN BU DOSYA VAR: 2026-09-21'e kadar bu araç **hiçbir testten geçmiyordu**
ve §3'ün birincil tablosundaki sayıları üreten araç budur. Yani "ham tespit
sapması 0.047 mm" cümlesinin dayanağı yalnız docs/PROJE.md'deki bir kayıttı;
aracın hâlâ koştuğunu, hâlâ o mertebede sayı ürettiğini hiçbir şey
doğrulamıyordu. Araç sessizce bozulsaydı bunu ancak elle koşan biri görürdü.

KISA KOŞU YETİYOR ve sebebi ÖLÇÜLDÜ (2026-09-21): tespit belirlenimcidir.
Aynı yerleşimde beş tekrarın farkı 4e-8 mm (float gürültüsü), ayrı SÜREÇTE
koşulduğunda 17 anlamlı basamağın tamamı aynı çıkıyor; yerleşim üreteci de
ayardan tohumlanıyor (`sim/sahne.py`, `random.Random`). Dolayısıyla 100 tur
ile 3 tur aynı şeyi söyler — 100 tur yalnız KUYRUĞU daha iyi örnekler.
Maliyet: 3 tur ~2.2 s, 100 tur ~30 s.

BU KISA KOŞU §3 RAKAMI ÜRETMEZ. Ölçüm günlüğüne yazılacak sayı her zaman tam
koşudan gelir; buradaki işi bozulmayı yakalamaktır. Kalıp `tests/test_senaryo.py`
çevrim süresi testinin aynısıdır.
"""

from __future__ import annotations

from common import ayarlar

# Kısa koşunun tur sayısı. Üç tarama pozu var ve `_tur_payi` turları pozlara
# böldüğü için 3'ten küçük bir sayı bazı pozları hiç denemez.
_KISA_TUR = 3


def test_olcum_araci_kosuyor_ve_hedefi_tutuyor() -> None:
    """Araç uçtan uca koşar ve §3 hedeflerini tutar; çıkış kodu kapıdır.

    `main()` çıkış kodu `_hedefi_degerlendir`'den gelir ve yalnız sapma
    eşiklerine bakmaz: kaçırılan delik, yanlış sınıflandırma, geçersiz ya da
    belirsiz oturtma, %100 olmayan kimlik doğruluğu ve hatalı hedef listesi
    de sıfır olmak zorunda. Yani bu tek assert, görüntü hattının tamamını
    kapsayan bir kapıdır.

    Kırmızıya döndüğünde sorulacak soru "eşiği gevşetelim mi" değildir:
    hangi ölçüt düştü ve neden. Cevap `olcum_bitti` log satırındadır.
    """
    from app import olcum as olcum_araci

    assert olcum_araci.main(["--tur", str(_KISA_TUR)]) == 0


def test_olcum_hedefleri_ayarda_duruyor() -> None:
    """Hedefler kodda değil `vision.yaml`'da; araç onları okuyor (docs/CODING_RULES.md)."""
    vision_cfg = ayarlar.yukle("vision.yaml")
    ortalama = float(ayarlar.al(vision_cfg, "olcum.hedef_ortalama_sapma_mm"))
    en_kotu = float(ayarlar.al(vision_cfg, "olcum.hedef_en_kotu_sapma_mm"))

    assert 0.0 < ortalama <= en_kotu, "hedefler tutarsiz"


def test_tur_bayragi_ayari_ezmeyince_ayardaki_deger_kullaniliyor() -> None:
    """`--tur` verilmezse tur sayısı AYARDAN gelir — bayrak bir varsayılan değil.

    Bayrağın varsayılanı olsaydı §3'ün tam koşusu sessizce kısalırdı ve
    tablodaki sayı artık 100 turu temsil etmezdi.
    """
    from app import olcum as olcum_araci

    secenekler = olcum_araci._secenekleri_oku([])
    assert secenekler.tur is None

    secenekler = olcum_araci._secenekleri_oku(["--tur", "5"])
    assert secenekler.tur == 5
