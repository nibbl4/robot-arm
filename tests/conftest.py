"""Bütün testlerin paylaştığı kurulum.

Faz 18 PR 6g'ye kadar depoda conftest YOKTU ve sonucu görünüyordu: hücre
ayarını "penceresiz, gerçek zamansız" hâle getiren blok dokuz test
dosyasında on bir kez kopyalanmıştı.
"""

from __future__ import annotations

import pytest

from common import log as loglama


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
