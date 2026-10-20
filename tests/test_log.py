"""common/log.py testleri.

Bu modül Faz 18 PR 6f'e kadar HİÇ test edilmemişti: `kur()` yalnız stderr'e
yazdığı sürece sınanacak bir kalıcı sonuç yoktu. Dosyaya yazmaya başladığı
anda "dün gecenin kaydı duruyor mu" sorusu ölçülebilir bir iddia oldu.
"""

from __future__ import annotations

import logging
import os
import time
from pathlib import Path

import pytest

from common import log as loglama


def _log_cfg(dizin: Path, acik: bool = True, saklama_gun: int = 30) -> dict:
    return {
        "seviye": "INFO",
        "bicim": "%(asctime)s %(levelname)s pid=%(process)d %(name)s %(message)s",
        "zaman_bicimi": "%Y-%m-%d %H:%M:%S",
        "dosya": {
            "acik": acik,
            "dizin": str(dizin),
            "ad_bicimi": "%Y-%m-%d",
            "saklama_gun": saklama_gun,
        },
    }


@pytest.fixture(autouse=True)
def _log_durumunu_geri_al():
    """Her test kök logger'ı bulduğu gibi bırakır.

    `kur()` `force=True` ile kök logger'ı eziyor; temizlenmeseydi bu
    dosyanın açtığı dosya handler'ı sonraki testlerin loglarını da
    toplardı (ve dosya tanımlayıcısı açık kalırdı).
    """
    kok = logging.getLogger()
    eski_isleyiciler, eski_seviye = kok.handlers[:], kok.level
    yield
    for isleyici in kok.handlers[:]:
        isleyici.close()
    kok.handlers[:] = eski_isleyiciler
    kok.level = eski_seviye


def test_gunluk_dosya_acilir_ve_satir_dosyaya_dusuyor(tmp_path):
    loglama.kur(_log_cfg(tmp_path))
    loglama.olay(logging.getLogger("test.kaynak"), "delik_elemesi", kontur=37)

    dosyalar = sorted(tmp_path.glob("*.log"))
    assert len(dosyalar) == 1, "gunluk TEK dosya bekleniyordu"
    assert dosyalar[0].name == time.strftime("%Y-%m-%d") + ".log"
    assert "delik_elemesi kontur=37" in dosyalar[0].read_text(encoding="utf-8")


def test_satirda_pid_duruyor(tmp_path):
    """İki süreç aynı dosyaya yazıyor; hangi satır kimin, ancak pid söyler."""
    loglama.kur(_log_cfg(tmp_path))
    loglama.olay(logging.getLogger("test.kaynak"), "olay")

    icerik = next(iter(tmp_path.glob("*.log"))).read_text(encoding="utf-8")
    assert f"pid={os.getpid()}" in icerik


def test_dizin_depo_kokune_gore_cozulur(tmp_path, monkeypatch):
    """Göreli `dizin` LOG_KOKU altında açılır — çalışma dizinine göre DEĞİL."""
    monkeypatch.setattr(loglama, "LOG_KOKU", tmp_path)
    loglama.kur(_log_cfg(Path("kayitlar")))

    assert (tmp_path / "kayitlar").is_dir()
    assert list((tmp_path / "kayitlar").glob("*.log"))


def test_kapaliyken_hicbir_dosya_yazilmaz(tmp_path):
    """`acik: false` ölçüm koşularının kapısı: log altyapısı devre dışı."""
    loglama.kur(_log_cfg(tmp_path, acik=False))
    loglama.olay(logging.getLogger("test.kaynak"), "olay")

    assert list(tmp_path.glob("*.log")) == []


def test_saklama_suresini_asan_dosya_siliniyor(tmp_path):
    eski = tmp_path / "2020-01-01.log"
    eski.write_text("eski kayit\n", encoding="utf-8")
    os.utime(eski, (time.time() - 31 * 86400, time.time() - 31 * 86400))
    taze = tmp_path / "2020-01-02.log"
    taze.write_text("taze kayit\n", encoding="utf-8")

    loglama.kur(_log_cfg(tmp_path, saklama_gun=30))

    assert not eski.exists()
    assert taze.exists(), "saklama suresi icindeki dosya durmali"


def test_saklama_yalniz_log_uzantisina_dokunuyor(tmp_path):
    """Dizin yanlışlıkla dolu bir klasöre çevrilirse temizlik onu götürmemeli."""
    yabanci = tmp_path / "tarif.yaml"
    yabanci.write_text("govde: {}\n", encoding="utf-8")
    os.utime(yabanci, (time.time() - 400 * 86400, time.time() - 400 * 86400))

    loglama.kur(_log_cfg(tmp_path, saklama_gun=1))

    assert yabanci.exists()


def test_saklama_sifir_gunde_hicbir_sey_silmez(tmp_path):
    """0 "sınırsız sakla" demektir; bugünün dosyasını silmeye kalkmamalı."""
    eski = tmp_path / "2020-01-01.log"
    eski.write_text("eski kayit\n", encoding="utf-8")
    os.utime(eski, (time.time() - 999 * 86400, time.time() - 999 * 86400))

    loglama.kur(_log_cfg(tmp_path, saklama_gun=0))

    assert eski.exists()


def test_silinemeyen_dosya_kurulumu_dusurmez(tmp_path, monkeypatch, capsys):
    """Log altyapısı, işi DURDURAN şey olamaz.

    Saha hücresinde dolu bir diskin ya da izin sorununun bedeli ölçümün hiç
    koşmaması değil, bir uyarı satırıdır.

    `caplog` DEĞİL `capsys` kullanılıyor ve sebebi buraya yazılmalı: `kur()`
    `basicConfig(force=True)` çağırıyor, o da kök logger'daki BÜTÜN
    handler'ları söküyor — pytest'in caplog handler'ı dahil. Yani `kur()`
    sırasında yazılan hiçbir satır caplog'a düşmez; stderr'e düşer.
    """
    eski = tmp_path / "2020-01-01.log"
    eski.write_text("eski kayit\n", encoding="utf-8")
    os.utime(eski, (time.time() - 99 * 86400, time.time() - 99 * 86400))

    def _patlayan_unlink(self, *args, **kwargs):
        raise OSError("izin yok")

    monkeypatch.setattr(Path, "unlink", _patlayan_unlink)

    loglama.kur(_log_cfg(tmp_path, saklama_gun=30))

    assert "log_dosyasi_silinemedi" in capsys.readouterr().err
    assert eski.exists()


def test_ayni_dosyaya_iki_kez_kurulum_satirlari_eklemeye_devam_eder(tmp_path):
    """İki süreç aynı dosyayı açıyor: ikinci açılış birinciyi EZMEMELİ."""
    kayitci = logging.getLogger("test.kaynak")
    loglama.kur(_log_cfg(tmp_path))
    loglama.olay(kayitci, "birinci_surec")
    loglama.kur(_log_cfg(tmp_path))
    loglama.olay(kayitci, "ikinci_surec")

    icerik = next(iter(tmp_path.glob("*.log"))).read_text(encoding="utf-8")
    assert "birinci_surec" in icerik and "ikinci_surec" in icerik


def test_olcum_sureci_kendi_logunu_kuruyor(tmp_path):
    """ÇOCUK SÜREÇ LOG KURAR — 6f'in asıl bulgusu.

    `arayuz/olcum_sureci.kos` `spawn` ile doğan ayrı bir süreçte koşuyor ve
    o süreç ana sürecin logging durumunu MİRAS ALMAZ. Kurulum satırı
    silinirse bu test, öğretme penceresinden koşan ölçümün bütün INFO
    telemetrisinin sessizce düştüğü günlere geri dönüldüğünü söyler.

    Bağlantı bilerek kurulamıyor (boş `robot_cfg`): `kos` istisnayı
    kuyruğa koyup çıkıyor, ama log kurulumu ondan ÖNCE yapılıyor.
    """
    from arayuz import olcum_sureci

    class _Kuyruk:
        def __init__(self) -> None:
            self.mesajlar = []

        def put(self, mesaj) -> None:
            self.mesajlar.append(mesaj)

    class _Olay:
        def is_set(self) -> bool:
            return False

    cevap = _Kuyruk()
    hucre_cfg = {"log": _log_cfg(tmp_path)}
    olcum_sureci.kos(_Kuyruk(), cevap, _Olay(), {}, hucre_cfg, {})

    assert list(tmp_path.glob("*.log")), "cocuk surec log dosyasi acmadi"
    assert cevap.mesajlar and cevap.mesajlar[0][0] == olcum_sureci.MESAJ_HATA
