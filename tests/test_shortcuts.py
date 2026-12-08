"""Qt kısayollarının testleri (Faz 19 Q3) — PySide6 KURULU OLMADAN KOŞAR.

Sınanan şey tuşun basılması değil ÇEVİRİ ve KARAR: ayardaki ad Qt dizisine
doğru çevriliyor mu, aynı tuş iki eyleme bağlanmış mı, paylaşılan boşluk o
durumda hangi eylemi gösteriyor.

cv2 tarafının karşılığı `tests/test_panel.py` ve iki dosyanın ortak noktası
bir beyaz liste: tek meşru çakışma `("duraklat", "devam")`. İki yerde ayrı
ayrı yazıldığı için ayrışabilir — bu yüzden aşağıda kaynak dosyalar
karşılaştırılıyor.
"""

from __future__ import annotations

import copy

import pytest

from common import settings
from ui import shortcuts


@pytest.fixture(scope="module")
def keys_cfg() -> dict:
    return settings.get(settings.load("cell.yaml"), "operator.tuslar")


# --- çeviri ---------------------------------------------------------------


def test_special_names_converted_to_qt_sequence() -> None:
    """`app/panel.py:_OZEL_TUSLAR`'ın ikizi: orada OpenCV kodu, burada Qt
    metni. Tek ayar, iki sunum — operatörün ezberi bozulmuyor."""
    assert shortcuts.qt_sequence("bosluk") == "Space"
    assert shortcuts.qt_sequence("esc") == "Esc"


def test_single_letter_names_pass_through() -> None:
    """Qt onları zaten anlıyor; tabloya koymak ikinci bir doğru olurdu."""
    assert shortcuts.qt_sequence("s") == "s"
    assert shortcuts.qt_sequence("q") == "q"


def test_all_configured_actions_converted(keys_cfg) -> None:
    table = shortcuts.shortcuts(keys_cfg)
    assert set(table) == set(shortcuts.LABELS)
    assert all(table[name] for name in table), f"tusu olmayan eylem: {table}"


def test_configured_order_preserved(keys_cfg) -> None:
    """İlk tuş, arayüzün etiketinde göstereceği olandır. Küme kullanılsaydı
    ekranda görünen tuş her koşuda değişebilirdi."""
    cfg = copy.deepcopy(dict(keys_cfg))
    cfg["devam"] = ["c", "bosluk"]
    assert shortcuts.shortcuts(cfg)["devam"] == ("c", "Space")

    cfg["devam"] = ["bosluk", "c"]
    assert shortcuts.shortcuts(cfg)["devam"] == ("Space", "c")


# --- çakışma reddi --------------------------------------------------------


def test_repo_config_has_no_accidental_conflict(keys_cfg) -> None:
    """Çakışsaydı davranış kontrol SIRASINA bağlı kalırdı ve ayara bakan
    biri bunu göremezdi (`tests/test_panel.py`'nin aynı gerekçesi)."""
    assert shortcuts.conflicts(keys_cfg) == []


def test_allowed_pair_not_counted_as_conflict(keys_cfg) -> None:
    """Boşluk hem duraklat hem devam listesinde ve bu KASITLI — bir aç/kapa
    niyeti, gerekçesi config/cell.yaml'da yazılı."""
    table = shortcuts.shortcuts(keys_cfg)
    assert set(table["duraklat"]) & set(table["devam"]), (
        "ayar artik boslugu paylasmiyor -- bu testin dayanagi degismis"
    )
    assert shortcuts.conflicts(keys_cfg) == []


def test_new_conflict_caught(keys_cfg) -> None:
    cfg = copy.deepcopy(dict(keys_cfg))
    cfg["ogret"] = ["d"]  # 'durdur' ile aynı tuş
    found = shortcuts.conflicts(cfg)
    assert ("durdur", "ogret", "d") in found


def test_quit_and_stop_conflict_caught(keys_cfg) -> None:
    """İkisi cv2 tarafında aynı karara (DURDUR) çıkıyor ama AYNI DEĞİL:
    çıkış seansı kapatıyor, durdurma kolu durduruyor. Tuşları paylaşmaları
    operatörün "dur" demek isterken programı kapatması olurdu."""
    cfg = copy.deepcopy(dict(keys_cfg))
    cfg["cik"] = ["d", "esc"]
    assert ("cik", "durdur", "d") in shortcuts.conflicts(cfg)


def test_allowed_overlap_list_matches_cv2_side() -> None:
    """İki beyaz liste ayrı dosyada yazılı; ayrışırlarsa bir tuş bir
    arayüzde meşru, diğerinde çakışma sayılır.

    Kaynak metinden bakılıyor, import ile değil: `tests/test_panel.py`'nin
    listesi bir testin GÖVDESİNDE duruyor ve dışarıdan okunamıyor.
    """
    import pathlib

    source = (
        pathlib.Path(__file__).resolve().parent / "test_panel.py"
    ).read_text(encoding="utf-8")

    assert 'expected_overlap = {frozenset({"devam", "duraklat"})}' in source, (
        "cv2 tarafinin beyaz listesi degismis -- iki taraf ayristi"
    )
    assert shortcuts.ALLOWED_OVERLAPS == frozenset(
        {frozenset({"duraklat", "devam"})}
    )


# --- BOŞLUK: tahmin değil DURUM ------------------------------------------


def test_space_pauses_while_arm_moves(keys_cfg) -> None:
    assert (
        shortcuts.space_action(keys_cfg, arm_stopped=False)
        == shortcuts.ACTION_PAUSE
    )


def test_space_resumes_while_arm_stopped(keys_cfg) -> None:
    """`app/panel.py:167-200`'ün ayrımının aynısı. Bağlam olmasaydı kontrol
    sırası birini daima yutardı — nitekim yutuyordu: `devam` listesindeki
    boşluk hiç görülmüyordu (Faz 18'de ölçülüp düzeltildi)."""
    assert (
        shortcuts.space_action(keys_cfg, arm_stopped=True)
        == shortcuts.ACTION_RESUME
    )


def test_primary_label_follows_state(keys_cfg) -> None:
    """Operatör tuşun o an NE YAPACAĞINI okuyabiliyor; cv2 panelinde bu
    bilgi hiç görünmüyordu."""
    while_moving = shortcuts.primary_label(keys_cfg, arm_stopped=False)
    while_stopped = shortcuts.primary_label(keys_cfg, arm_stopped=True)

    assert while_moving == "DURAKLAT"
    assert while_stopped == "DEVAM"
    assert while_moving != while_stopped


def test_primary_label_never_says_stop(keys_cfg) -> None:
    """DURDUR daima ayrı ve farklı renkli bir hedef. Tek düğmeye indirmek,
    config/cell.yaml'ın "biraz bakayım" ile "bu işi iptal et" ayrımını
    savunan gerekçesini çiğnemek olurdu."""
    for arm_stopped in (True, False):
        assert "DURDUR" not in shortcuts.primary_label(keys_cfg, arm_stopped)


# --- ekranda görünen tuş cetveli -----------------------------------------


def test_action_table_shows_all_actions(keys_cfg) -> None:
    """cv2 paneli hangi tuşun ne yaptığını HİÇBİR yerde göstermiyordu;
    operatörün onu bilmesinin tek yolu YAML okumaktı."""
    lines = shortcuts.action_table(keys_cfg)
    labels = [label for label, _ in lines]

    assert len(lines) == len(shortcuts.LABELS)
    assert "Durdur" in labels
    assert "Yeni parca tanit" in labels


def test_action_table_uses_panel_row_format(keys_cfg) -> None:
    """`app/screen.py`'nin satır biçimiyle aynı: aynı yere, operatörün
    okuduğu panele gidiyor."""
    for row in shortcuts.action_table(keys_cfg):
        assert isinstance(row, tuple) and len(row) == 2
        assert all(isinstance(part, str) for part in row)


def test_multiple_keys_all_shown(keys_cfg) -> None:
    """Boşluk `devam`a da bağlıyken ekranda yalnız "c" yazması, çalışan bir
    tuşu saklamak olurdu."""
    lines = dict(shortcuts.action_table(keys_cfg))
    assert lines["Devam"] == "c / Space"


# --- katman sınırı --------------------------------------------------------


def test_pure_modules_do_not_import_qt() -> None:
    """İkisi de PySide6 yüklü olmadan import edilebilmeli — yoksa testleri
    hızlı kümeden düşer ve `ui/__init__.py`'nin kuralı kaybolur."""
    import pathlib
    import sys

    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
    from test_architecture import imported_names

    root = pathlib.Path(__file__).resolve().parent.parent / "ui"
    for file in ("formatting.py", "shortcuts.py"):
        roots = {name.split(".")[0] for name in imported_names(root / file)}
        assert "PySide6" not in roots, f"ui/{file} Qt import ediyor"
        assert "cv2" not in roots, f"ui/{file} cv2 import ediyor"
