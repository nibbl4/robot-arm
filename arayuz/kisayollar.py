"""Qt panelinin KISAYOLLARI: ayardaki tuşlar → Qt dizileri — Qt tanımaz.

`app/panel.py`'nin `_OZEL_TUSLAR` tablosunun ikizi. Orada tuş adları OpenCV
kodlarına çevriliyor (`{"esc": 27, "bosluk": 32}`), burada Qt'nin anladığı
dizilere. Tek ayar (`operator.tuslar`), iki sunum: aynı tuş iki arayüzde aynı
işi yapıyor ve operatörün ezberi bozulmuyor.

ÜÇ ŞEY KAZANDIRIYOR ve üçü de cv2 panelinde EKSİK:

1. **Ekranda görünen tuş cetveli** (`eylem_tablosu`). cv2 paneli hangi tuşun
   ne yaptığını hiçbir yerde göstermiyor; operatörün onu bilmesinin tek yolu
   `config/cell.yaml` okumak — yani §2 madde 8'in "programcılık bilmeyen
   operatör" şartının tam tersi.

2. **Çakışmanın REDDİ** (`cakisanlar`). Aynı tuş iki eyleme bağlandığında
   davranış kontrol SIRASINA bağlı kalır ve ayara bakan biri bunu göremez.
   `tests/test_panel.py:test_operator_tuslari_cakismiyor` bunu cv2 tarafı için
   zaten kilitliyor; burada aynı kural Qt tarafında ve tek meşru çift aynı:
   `("duraklat", "devam")`.

3. **BOŞLUK sorununun durumla çözülmesi** (`bosluk_eylemi`). Ayar boşluğu
   hem `duraklat` hem `devam` listesine koyuyor — bir aç/kapa niyeti ve
   gerekçesi `config/cell.yaml`'da yazılı. cv2 tarafında ayrımı
   `_tusu_karara_cevir`'in `kol_durmus` parametresi yapıyor
   (`app/panel.py:167-200`): kol yürürken boşluk "duraklat", durmuşken
   "devam". Aynı ayrım burada da yapılıyor, ama artık GÖZLENEBİLİR panel
   durumuna dayalı.

QT'DE AYRIM GÖRSEL OLARAK DA İFADE EDİLİR: bağlama göre etiketi değişen TEK
büyük birincil hedef ("DURAKLAT"/"DEVAM") ve DAİMA ayrı, farklı renkli bir
DURDUR. `config/cell.yaml` duraklat ile durdur'un neden tek tuşa
bağlanmaması gerektiğini uzun uzun savunuyor ("biraz bakayım" ile "bu işi
iptal et" arasında seçim); aynı gerekçe tek düğmeyi de yasaklıyor.
"""

from __future__ import annotations

from typing import Any, Mapping

from common import ayarlar

# Ayardaki tuş adı -> Qt'nin `QKeySequence` metni. `app/panel.py:53`'ün
# OpenCV tablosunun karşılığı. Tek harfli adlar çevrilmez: Qt onları olduğu
# gibi anlar ("s", "d", "q"), tabloya koymak gereksiz ikinci bir doğru olurdu.
AD_QT = {
    "bosluk": "Space",
    "esc": "Esc",
}

# Eylem adı -> ekranda görünecek etiket. Metin SUNUM katmanında duruyor,
# ayarda değil: ayar tuşu söyler, ne yaptığını arayüz anlatır.
ETIKETLER = {
    "baslat": "Baslat",
    "duraklat": "Duraklat",
    "durdur": "Durdur",
    "devam": "Devam",
    "cik": "Cik",
    "ogret": "Yeni parca tanit",
}

# Aynı tuşu paylaşması MEŞRU olan tek çift. `tests/test_panel.py`'nin
# `beklenen_cakisma` beyaz listesini aynalıyor; orada da tek giriş var.
MESRU_CAKISMALAR = frozenset({frozenset({"duraklat", "devam"})})

EYLEM_DURAKLAT = "duraklat"
EYLEM_DEVAM = "devam"


def qt_dizisi(tus_adi: str) -> str:
    """Ayardaki tuş adını Qt dizisine çevirir."""
    return AD_QT.get(tus_adi, tus_adi)


def kisayollar(tuslar_cfg: Mapping[str, Any]) -> dict[str, tuple[str, ...]]:
    """Eylem adı -> o eyleme bağlı Qt tuş dizileri.

    Ayardaki sıra KORUNUYOR: ilk tuş, arayüzün etiketinde göstereceği olandır
    (`eylem_tablosu`). Küme kullanılsaydı sıra kaybolur ve ekranda görünen
    tuş her koşuda değişebilirdi.
    """
    tablo: dict[str, tuple[str, ...]] = {}
    for ad in ETIKETLER:
        tablo[ad] = tuple(qt_dizisi(str(tus)) for tus in ayarlar.al(tuslar_cfg, ad))
    return tablo


def cakisanlar(tuslar_cfg: Mapping[str, Any]) -> list[tuple[str, str, str]]:
    """Birden fazla eyleme bağlı tuşlar — `(eylem, eylem, tus)` üçlüleri.

    MEŞRU ÇİFT DIŞARIDA BIRAKILIR, yok sayılmaz: dönen liste "kazara
    çakışma" listesidir ve boş olmak zorundadır. Kontrolü çağıran yapar
    (pencere kurulurken ve testte), çünkü burada fırlatmak saf bir çeviri
    fonksiyonunu ayar doğrulayıcısına çevirirdi.
    """
    tablo = kisayollar(tuslar_cfg)
    bulunan: list[tuple[str, str, str]] = []
    adlar = sorted(tablo)
    for sira, ad in enumerate(adlar):
        for oteki in adlar[sira + 1 :]:
            if frozenset({ad, oteki}) in MESRU_CAKISMALAR:
                continue
            for tus in sorted(set(tablo[ad]) & set(tablo[oteki])):
                bulunan.append((ad, oteki, tus))
    return bulunan


def eylem_tablosu(tuslar_cfg: Mapping[str, Any]) -> list[tuple[str, str]]:
    """Ekranda gösterilecek tuş cetveli: `(etiket, tuslar)` satırları.

    `app/ekran.py`'nin satır biçimiyle aynı (`list[tuple[str, str]]`), çünkü
    aynı yere gidiyor: operatörün okuduğu panel. Birden fazla tuş varsa
    hepsi gösteriliyor — ayar boşluğu `devam`a da bağlıyken ekranda yalnız
    "c" yazması, çalışan bir tuşu saklamak olurdu.
    """
    tablo = kisayollar(tuslar_cfg)
    return [
        (ETIKETLER[ad], " / ".join(tablo[ad]))
        for ad in ETIKETLER
        if tablo[ad]
    ]


def bosluk_eylemi(tuslar_cfg: Mapping[str, Any], kol_durmus: bool) -> str:
    """Paylaşılan tuşun bu DURUMDAKİ anlamı: duraklat mı, devam mı.

    `app/panel.py:167-200`'ün `kol_durmus` ayrımının aynısı ve aynı
    sebeple: bağlam olmasaydı kontrol sırası birini daima yutardı — nitekim
    yutuyordu, `devam` listesindeki boşluk hiç görülmüyordu (Faz 18'de
    ölçülüp düzeltildi).

    Qt'de bu fonksiyonun ikinci bir işi var: birincil düğmenin ETİKETİNİ de
    o seçiyor, yani operatör tuşun o an ne yapacağını okuyabiliyor. cv2
    panelinde bu bilgi hiç görünmüyordu.
    """
    return EYLEM_DEVAM if kol_durmus else EYLEM_DURAKLAT


def birincil_etiket(tuslar_cfg: Mapping[str, Any], kol_durmus: bool) -> str:
    """Birincil düğmenin o anki etiketi — BÜYÜK harf, tek hedef.

    DURDUR buraya girmez: o daima ayrı ve farklı renkli bir hedef. Tek
    düğmeye indirmek, `config/cell.yaml`'ın "biraz bakayım" ile "bu işi
    iptal et" ayrımını savunan gerekçesini çiğnemek olurdu.
    """
    return ETIKETLER[bosluk_eylemi(tuslar_cfg, kol_durmus)].upper()
