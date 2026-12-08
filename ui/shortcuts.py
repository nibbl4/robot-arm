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

from common import settings

# Ayardaki tuş adı -> Qt'nin `QKeySequence` metni. `app/panel.py:53`'ün
# OpenCV tablosunun karşılığı. Tek harfli adlar çevrilmez: Qt onları olduğu
# gibi anlar ("s", "d", "q"), tabloya koymak gereksiz ikinci bir doğru olurdu.
QT_NAMES = {
    "bosluk": "Space",
    "esc": "Esc",
}

# Eylem adı -> ekranda görünecek etiket. Metin SUNUM katmanında duruyor,
# ayarda değil: ayar tuşu söyler, ne yaptığını arayüz anlatır.
LABELS = {
    "baslat": "Baslat",
    "duraklat": "Duraklat",
    "durdur": "Durdur",
    "devam": "Devam",
    "cik": "Cik",
    "ogret": "Yeni parca tanit",
}

# Aynı tuşu paylaşması MEŞRU olan tek çift. `tests/test_panel.py`'nin
# `beklenen_cakisma` beyaz listesini aynalıyor; orada da tek giriş var.
ALLOWED_OVERLAPS = frozenset({frozenset({"duraklat", "devam"})})

ACTION_PAUSE = "duraklat"
ACTION_RESUME = "devam"


def qt_sequence(key_name: str) -> str:
    """Ayardaki tuş adını Qt dizisine çevirir."""
    return QT_NAMES.get(key_name, key_name)


def shortcuts(keys_cfg: Mapping[str, Any]) -> dict[str, tuple[str, ...]]:
    """Eylem adı -> o eyleme bağlı Qt tuş dizileri.

    Ayardaki sıra KORUNUYOR: ilk tuş, arayüzün etiketinde göstereceği olandır
    (`eylem_tablosu`). Küme kullanılsaydı sıra kaybolur ve ekranda görünen
    tuş her koşuda değişebilirdi.
    """
    table: dict[str, tuple[str, ...]] = {}
    for name in LABELS:
        table[name] = tuple(qt_sequence(str(button)) for button in settings.get(keys_cfg, name))
    return table


def conflicts(keys_cfg: Mapping[str, Any]) -> list[tuple[str, str, str]]:
    """Birden fazla eyleme bağlı tuşlar — `(eylem, eylem, tus)` üçlüleri.

    MEŞRU ÇİFT DIŞARIDA BIRAKILIR, yok sayılmaz: dönen liste "kazara
    çakışma" listesidir ve boş olmak zorundadır. Kontrolü çağıran yapar
    (pencere kurulurken ve testte), çünkü burada fırlatmak saf bir çeviri
    fonksiyonunu ayar doğrulayıcısına çevirirdi.
    """
    table = shortcuts(keys_cfg)
    found: list[tuple[str, str, str]] = []
    names = sorted(table)
    for order, name in enumerate(names):
        for other in names[order + 1 :]:
            if frozenset({name, other}) in ALLOWED_OVERLAPS:
                continue
            for button in sorted(set(table[name]) & set(table[other])):
                found.append((name, other, button))
    return found


def action_table(keys_cfg: Mapping[str, Any]) -> list[tuple[str, str]]:
    """Ekranda gösterilecek tuş cetveli: `(etiket, tuslar)` satırları.

    `app/screen.py`'nin satır biçimiyle aynı (`list[tuple[str, str]]`), çünkü
    aynı yere gidiyor: operatörün okuduğu panel. Birden fazla tuş varsa
    hepsi gösteriliyor — ayar boşluğu `devam`a da bağlıyken ekranda yalnız
    "c" yazması, çalışan bir tuşu saklamak olurdu.
    """
    table = shortcuts(keys_cfg)
    return [
        (LABELS[name], " / ".join(table[name]))
        for name in LABELS
        if table[name]
    ]


def space_action(keys_cfg: Mapping[str, Any], arm_stopped: bool) -> str:
    """Paylaşılan tuşun bu DURUMDAKİ anlamı: duraklat mı, devam mı.

    `app/panel.py:167-200`'ün `kol_durmus` ayrımının aynısı ve aynı
    sebeple: bağlam olmasaydı kontrol sırası birini daima yutardı — nitekim
    yutuyordu, `devam` listesindeki boşluk hiç görülmüyordu (Faz 18'de
    ölçülüp düzeltildi).

    Qt'de bu fonksiyonun ikinci bir işi var: birincil düğmenin ETİKETİNİ de
    o seçiyor, yani operatör tuşun o an ne yapacağını okuyabiliyor. cv2
    panelinde bu bilgi hiç görünmüyordu.
    """
    return ACTION_RESUME if arm_stopped else ACTION_PAUSE


def primary_label(keys_cfg: Mapping[str, Any], arm_stopped: bool) -> str:
    """Birincil düğmenin o anki etiketi — BÜYÜK harf, tek hedef.

    DURDUR buraya girmez: o daima ayrı ve farklı renkli bir hedef. Tek
    düğmeye indirmek, `config/cell.yaml`'ın "biraz bakayım" ile "bu işi
    iptal et" ayrımını savunan gerekçesini çiğnemek olurdu.
    """
    return LABELS[space_action(keys_cfg, arm_stopped)].upper()
