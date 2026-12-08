"""Bütün testlerin paylaştığı kurulum.

Faz 18 PR 6g'ye kadar depoda conftest YOKTU ve sonucu görünüyordu: hücre
ayarını "penceresiz, gerçek zamansız" hâle getiren blok dokuz test
dosyasında on bir kez kopyalanmıştı.
"""

from __future__ import annotations

import copy

import pytest

from common import log, settings


@pytest.fixture(scope="module")
def robot_cfg() -> dict:
    return settings.load("robot.yaml")


@pytest.fixture(scope="module")
def cell_setting():
    """Çağrıldıkça TAZE bir hücre ayarı üreten fabrika.

    Varyant isteyen dosyalar (`test_dedektor.py` uçta kamera,
    `test_projeksiyon.py` sabit kamera) bunu çağırıp kendi kopyalarını
    değiştirir; ortak fixture'ın örneğini ezmezler.

    `deepcopy` gerekiyor mu? Bugün `ayarlar.yukle` her çağrıda dosyayı
    yeniden okuyor, yani teknik olarak gerekmiyor. Yine de duruyor:
    `test_carpisma.py` ve `test_koruma.py` kopyalamadan değiştiriyordu ve
    bir gün `yukle`'ye önbellek eklenirse o iki dosya diğer testlerin
    ayarını sessizce kirletirdi.
    """

    def generate() -> dict:
        cfg = copy.deepcopy(settings.load("cell.yaml"))
        # Pencere açılmaz, gerçek zaman beklenmez: yüz turu duvar saatine
        # yaslanarak beklemenin testte anlamı yok.
        cfg["simulasyon"]["gui"] = False
        cfg["simulasyon"]["gercek_zamanli"] = False
        return cfg

    return generate


@pytest.fixture(scope="module")
def cell_cfg(cell_setting) -> dict:
    """Penceresiz, gerçek zamansız hücre ayarı — dokuz dosyanın ortak hâli."""
    return cell_setting()


@pytest.fixture(scope="session", autouse=True)
def log_isolation(tmp_path_factory):
    """Test koşusu DEPOYA log yazmaz.

    `common/log.kur` artık dosyaya da yazıyor (Faz 18 PR 6f) ve üç test
    gerçek giriş noktalarını çağırıyor (`tests/test_measurement.py`,
    `test_ekran.py`, `test_senaryo.py` -> `main()`). Bu fixture olmasaydı
    her test koşusu depo kökünde `logs/` üretirdi.

    OTURUM KAPSAMI ŞART: modül kapsamlı fixture'lar fonksiyon kapsamlı
    olanlardan ÖNCE kurulur, yani fonksiyon kapsamlı bir yama geç kalabilir.
    Oturum kapsamı her şeyden önce yerine oturur.
    """
    old_root = log.LOG_ROOT
    log.LOG_ROOT = tmp_path_factory.mktemp("log")
    yield
    log.LOG_ROOT = old_root
