"""Bütün testlerin paylaştığı kurulum.

Faz 18 PR 6g'ye kadar depoda conftest YOKTU ve sonucu görünüyordu: hücre
ayarını "penceresiz, gerçek zamansız" hâle getiren blok dokuz test
dosyasında on bir kez kopyalanmıştı.
"""

from __future__ import annotations

import copy

import pytest

from common import ayarlar
from common import log as loglama


@pytest.fixture(scope="module")
def robot_cfg() -> dict:
    return ayarlar.yukle("robot.yaml")


@pytest.fixture(scope="module")
def hucre_ayari():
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

    def uret() -> dict:
        cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
        # Pencere açılmaz, gerçek zaman beklenmez: yüz turu duvar saatine
        # yaslanarak beklemenin testte anlamı yok.
        cfg["simulasyon"]["gui"] = False
        cfg["simulasyon"]["gercek_zamanli"] = False
        return cfg

    return uret


@pytest.fixture(scope="module")
def hucre_cfg(hucre_ayari) -> dict:
    """Penceresiz, gerçek zamansız hücre ayarı — dokuz dosyanın ortak hâli."""
    return hucre_ayari()


@pytest.fixture(scope="session", autouse=True)
def log_izolasyonu(tmp_path_factory):
    """Test koşusu DEPOYA log yazmaz.

    `common/log.kur` artık dosyaya da yazıyor (Faz 18 PR 6f) ve üç test
    gerçek giriş noktalarını çağırıyor (`tests/test_olcum.py`,
    `test_ekran.py`, `test_senaryo.py` -> `main()`). Bu fixture olmasaydı
    her test koşusu depo kökünde `logs/` üretirdi.

    OTURUM KAPSAMI ŞART: modül kapsamlı fixture'lar fonksiyon kapsamlı
    olanlardan ÖNCE kurulur, yani fonksiyon kapsamlı bir yama geç kalabilir.
    Oturum kapsamı her şeyden önce yerine oturur.
    """
    eski_kok = loglama.LOG_KOKU
    loglama.LOG_KOKU = tmp_path_factory.mktemp("log")
    yield
    loglama.LOG_KOKU = eski_kok
