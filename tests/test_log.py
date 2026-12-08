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

from common import log


def _log_cfg(directory: Path, enabled: bool = True, retention_days: int = 30) -> dict:
    return {
        "level": "INFO",
        "format": "%(asctime)s %(levelname)s pid=%(process)d %(name)s %(message)s",
        "time_format": "%Y-%m-%d %H:%M:%S",
        "file": {
            "enabled": enabled,
            "directory": str(directory),
            "name_format": "%Y-%m-%d",
            "retention_days": retention_days,
        },
    }


@pytest.fixture(autouse=True)
def _restore_log_state():
    """Her test kök logger'ı bulduğu gibi bırakır.

    `kur()` `force=True` ile kök logger'ı eziyor; temizlenmeseydi bu
    dosyanın açtığı dosya handler'ı sonraki testlerin loglarını da
    toplardı (ve dosya tanımlayıcısı açık kalırdı).
    """
    root = logging.getLogger()
    old_handlers, old_level = root.handlers[:], root.level
    yield
    for handler in root.handlers[:]:
        handler.close()
    root.handlers[:] = old_handlers
    root.level = old_level


def test_daily_file_opened_and_line_written(tmp_path):
    log.setup(_log_cfg(tmp_path))
    log.event(logging.getLogger("test.source"), "hole_filtering", contour=37)

    files = sorted(tmp_path.glob("*.log"))
    assert len(files) == 1, "expected a single daily file"
    assert files[0].name == time.strftime("%Y-%m-%d") + ".log"
    assert "hole_filtering contour=37" in files[0].read_text(encoding="utf-8")


def test_line_carries_pid(tmp_path):
    """İki süreç aynı dosyaya yazıyor; hangi satır kimin, ancak pid söyler."""
    log.setup(_log_cfg(tmp_path))
    log.event(logging.getLogger("test.source"), "event")

    content = next(iter(tmp_path.glob("*.log"))).read_text(encoding="utf-8")
    assert f"pid={os.getpid()}" in content


def test_directory_resolved_from_repo_root(tmp_path, monkeypatch):
    """Göreli `dizin` LOG_KOKU altında açılır — çalışma dizinine göre DEĞİL."""
    monkeypatch.setattr(log, "LOG_ROOT", tmp_path)
    log.setup(_log_cfg(Path("records")))

    assert (tmp_path / "records").is_dir()
    assert list((tmp_path / "records").glob("*.log"))


def test_disabled_writes_no_file(tmp_path):
    """`acik: false` ölçüm koşularının kapısı: log altyapısı devre dışı."""
    log.setup(_log_cfg(tmp_path, enabled=False))
    log.event(logging.getLogger("test.source"), "event")

    assert list(tmp_path.glob("*.log")) == []


def test_expired_file_deleted(tmp_path):
    old = tmp_path / "2020-01-01.log"
    old.write_text("old record\n", encoding="utf-8")
    os.utime(old, (time.time() - 31 * 86400, time.time() - 31 * 86400))
    fresh = tmp_path / "2020-01-02.log"
    fresh.write_text("fresh record\n", encoding="utf-8")

    log.setup(_log_cfg(tmp_path, retention_days=30))

    assert not old.exists()
    assert fresh.exists(), "a file within the retention period must stay"


def test_retention_touches_only_log_files(tmp_path):
    """Dizin yanlışlıkla dolu bir klasöre çevrilirse temizlik onu götürmemeli."""
    foreign = tmp_path / "recipe.yaml"
    foreign.write_text("body: {}\n", encoding="utf-8")
    os.utime(foreign, (time.time() - 400 * 86400, time.time() - 400 * 86400))

    log.setup(_log_cfg(tmp_path, retention_days=1))

    assert foreign.exists()


def test_zero_retention_deletes_nothing(tmp_path):
    """0 "sınırsız sakla" demektir; bugünün dosyasını silmeye kalkmamalı."""
    old = tmp_path / "2020-01-01.log"
    old.write_text("old record\n", encoding="utf-8")
    os.utime(old, (time.time() - 999 * 86400, time.time() - 999 * 86400))

    log.setup(_log_cfg(tmp_path, retention_days=0))

    assert old.exists()


def test_undeletable_file_does_not_break_setup(tmp_path, monkeypatch, capsys):
    """Log altyapısı, işi DURDURAN şey olamaz.

    Saha hücresinde dolu bir diskin ya da izin sorununun bedeli ölçümün hiç
    koşmaması değil, bir uyarı satırıdır.

    `caplog` DEĞİL `capsys` kullanılıyor ve sebebi buraya yazılmalı: `kur()`
    `basicConfig(force=True)` çağırıyor, o da kök logger'daki BÜTÜN
    handler'ları söküyor — pytest'in caplog handler'ı dahil. Yani `kur()`
    sırasında yazılan hiçbir satır caplog'a düşmez; stderr'e düşer.
    """
    old = tmp_path / "2020-01-01.log"
    old.write_text("old record\n", encoding="utf-8")
    os.utime(old, (time.time() - 99 * 86400, time.time() - 99 * 86400))

    def _failing_unlink(self, *args, **kwargs):
        raise OSError("permission denied")

    monkeypatch.setattr(Path, "unlink", _failing_unlink)

    log.setup(_log_cfg(tmp_path, retention_days=30))

    assert "log_file_delete_failed" in capsys.readouterr().err
    assert old.exists()


def test_second_setup_keeps_appending_to_same_file(tmp_path):
    """İki süreç aynı dosyayı açıyor: ikinci açılış birinciyi EZMEMELİ."""
    logger = logging.getLogger("test.source")
    log.setup(_log_cfg(tmp_path))
    log.event(logger, "first_process")
    log.setup(_log_cfg(tmp_path))
    log.event(logger, "second_process")

    content = next(iter(tmp_path.glob("*.log"))).read_text(encoding="utf-8")
    assert "first_process" in content and "second_process" in content


def test_measurement_process_sets_up_own_log(tmp_path):
    """ÇOCUK SÜREÇ LOG KURAR — 6f'in asıl bulgusu.

    `ui/measurement_process.kos` `spawn` ile doğan ayrı bir süreçte koşuyor ve
    o süreç ana sürecin logging durumunu MİRAS ALMAZ. Kurulum satırı
    silinirse bu test, öğretme penceresinden koşan ölçümün bütün INFO
    telemetrisinin sessizce düştüğü günlere geri dönüldüğünü söyler.

    Bağlantı bilerek kurulamıyor (boş `robot_cfg`): `kos` istisnayı
    kuyruğa koyup çıkıyor, ama log kurulumu ondan ÖNCE yapılıyor.
    """
    from ui import measurement_process

    class _Queue:
        def __init__(self) -> None:
            self.messages = []

        def put(self, message) -> None:
            self.messages.append(message)

    class _Signal:
        def is_set(self) -> bool:
            return False

    answer = _Queue()
    cell_cfg = {"log": _log_cfg(tmp_path)}
    measurement_process.run(_Queue(), answer, _Signal(), {}, cell_cfg, {})

    assert list(tmp_path.glob("*.log")), "the child process opened no log file"
    assert answer.messages and answer.messages[0][0] == measurement_process.MESSAGE_ERROR
