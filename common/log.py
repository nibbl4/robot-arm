"""Yapılandırılmış log. print kullanılmaz (PROJE.md §12).

Her satır: zaman damgası, seviye, süreç kimliği, kaynak, olay tipi ve
anahtar=deger alanları. Bu biçim sonradan makine tarafından ayrıştırılabilir;
çevrim numarası, sapma ölçümü gibi veriler alan olarak yazılır, cümlenin
içine gömülmez.

DOSYAYA DA YAZILIR (Faz 18 PR 6f). Terminal kapanınca "dün gece hangi delik
neden atlandı" sorusunun cevabı kaybolmaz; endüstriyel hücrede kalıcı
denetim izi zorunludur.

DÜZEN: GÜNLÜK TEK DOSYA — `logs/2026-09-25.log`. Gerekçesi süreç sayısıdır:
öğretme penceresi ölçümü AYRI BİR SÜREÇTE koşturuyor (ui/measurement_process.py)
ve iki süreç aynı anda log yazıyor.

  - Dosya adı TARİHTEN türer, rotasyondan DEĞİL. Döndürülen bir dosyada
    (`RotatingFileHandler`) iki süreç aynı anda döndürmeye kalkar ve
    satırlar kaybolur; tarihten türeyen adda döndürülecek bir şey yoktur.
  - İki süreç aynı dosyayı `O_APPEND` ile açar. POSIX'te PIPE_BUF (4096
    bayt) altındaki append yazımları atomiktir ve log satırları bunun çok
    altında kalır, yani satırlar birbirine girmez.
  - Satırda `pid=` durur: hangi satırı hangi sürecin yazdığı okunur.

REDDEDİLEN İKİ ALTERNATİF:

  SÜREÇ BAŞINA DOSYA — sahipliği nettir ama bir olayı incelemek için iki
  dosyayı zaman damgasından birleştirmek gerekir. Saha incelemesinin ilk
  hareketi "dün geceye bak" olduğu için tek dosya seçildi.
  KUYRUKLA TEK YAZICI — çocuk logları cevap kuyruğundan ana sürece gider.
  En temiz dosyayı üretir ama yeni mesaj tipi, pompada dağıtım ve "pompa
  ölürse çocuğun logu susar" şartı getirir; bugünkü ihtiyacın çok üstünde.
"""

from __future__ import annotations

import logging
import time
from pathlib import Path
from typing import Any

from common import settings

# Dosya dizininin çözüleceği kök. `ayarlar.CONFIG_KOKU` kalıbının ikizi ve
# aynı sebeple modül sabiti: testler onu `monkeypatch.setattr` ile geçici
# bir dizine çeviriyor (tests/conftest.py), yani test koşusu depoya log
# yazmıyor.
LOG_ROOT = settings.REPO_ROOT

# Log dosyalarının uzantısı. Saklama temizliği YALNIZ bu uzantıya dokunur.
_EXTENSION = ".log"

_logger = logging.getLogger("common.log")


def setup(log_cfg: dict[str, Any]) -> None:
    """Kök logger'ı ayar dosyasındaki seviye, biçim ve dosya düzeniyle kurar.

    İmza Faz 18 PR 6'da DEĞİŞMEDİ: on dört giriş noktası
    `loglama.kur(ayarlar.al(cell_cfg, "log"))` diye çağırıyor ve dosya
    düzeni ayardan geldiği için hiçbiri ellenmedi.

    ÇOCUK SÜREÇ DE ÇAĞIRIR. `spawn` ile doğan süreç ana sürecin logging
    durumunu MİRAS ALMAZ; kurulum yapılmazsa kök logger'da hiç handler
    olmaz ve Python'un `lastResort`'u devreye girer (seviye WARNING,
    biçimsiz). Ölçüldü (2026-09-25, taze yorumlayıcı):

        kok handlers= []  kok seviye= 30 (WARNING)
        INFO gecer mi= False | DEBUG= False | WARNING= True

    Yani kurulumsuz çocukta bütün INFO telemetrisi sessizce düşer.
    """
    handlers: list[logging.Handler] = [logging.StreamHandler()]
    file_cfg = settings.get(log_cfg, "file")
    directory = None
    if bool(settings.get(file_cfg, "light")):
        directory = _directory(file_cfg)
        handlers.append(
            logging.FileHandler(_daily_file(directory, file_cfg), encoding="utf-8")
        )

    logging.basicConfig(
        level=getattr(logging, str(settings.get(log_cfg, "level")).upper()),
        format=settings.get(log_cfg, "format"),
        datefmt=settings.get(log_cfg, "time_format"),
        handlers=handlers,
        force=True,
    )

    # SAKLAMA TEMİZLİĞİ KURULUMDAN SONRA: silme sırasında bir şey ters
    # giderse bunun kendisi de loglanabilsin.
    if directory is not None:
        _delete_old(directory, int(settings.get(file_cfg, "retention_days")))


def event(logger: logging.Logger, event_kind: str, /, **veri: Any) -> None:
    """Bir olayı INFO seviyesinde alan=deger biçiminde yazar.

    Örnek çıktı::

        2026-08-07 15:12:03 INFO pid=31245 app.demo poz_basladi ad=above_table
    """
    _write(logger, logging.INFO, event_kind, veri)


def warning(logger: logging.Logger, event_kind: str, /, **veri: Any) -> None:
    """olay() ile aynı biçim, WARNING seviyesinde."""
    _write(logger, logging.WARNING, event_kind, veri)


def error(logger: logging.Logger, event_kind: str, /, **veri: Any) -> None:
    """olay() ile aynı biçim, ERROR seviyesinde."""
    _write(logger, logging.ERROR, event_kind, veri)


def _write(logger: logging.Logger, level: int, event_kind: str, veri: dict[str, Any]) -> None:
    fields = " ".join(f"{name}={_format_fields(value)}" for name, value in veri.items())
    logger.log(level, "%s %s", event_kind, fields)


def _format_fields(value: Any) -> str:
    """Sayıları okunur, dizileri tek parça hâlde yazar (alan ayracı bozulmasın)."""
    if isinstance(value, float):
        return f"{value:.6g}"
    if isinstance(value, (list, tuple)):
        return "[" + ",".join(_format_fields(item) for item in value) + "]"
    text = str(value)
    return text.replace(" ", "_") if " " in text else text


# --- dosya ----------------------------------------------------------------


def _directory(file_cfg: dict[str, Any]) -> Path:
    directory = Path(str(settings.get(file_cfg, "directory")))
    if not directory.is_absolute():
        directory = LOG_ROOT / directory
    directory.mkdir(parents=True, exist_ok=True)
    return directory


def _daily_file(directory: Path, file_cfg: dict[str, Any]) -> Path:
    """Bugünün dosyası. Ad ayardaki biçimden gelir, kodda sabit yok."""
    name = time.strftime(str(settings.get(file_cfg, "name_format")))
    return directory / f"{name}{_EXTENSION}"


def _delete_old(directory: Path, retention_days: int) -> None:
    """Saklama süresini aşmış log dosyalarını siler.

    YAŞ DOSYA ADINDAN DEĞİL `mtime`'DAN okunur: ad biçimi ayardan geliyor ve
    bir gün değişirse eski adlar ayrıştırılamaz hâle gelir — o dosyalar
    sonsuza kadar birikirdi. Son yazma zamanı ise adın biçiminden bağımsız.

    YALNIZ `*.log` silinir: `dizin` yanlışlıkla dolu bir klasöre
    çevrilirse temizlik alakasız dosyaları götürmemeli.

    HATA UYGULAMAYI DÜŞÜRMEZ. Log altyapısı, işi durduran şey olamaz:
    saha hücresinde dolu bir diskin ya da izin sorununun bedeli, ölçümün
    hiç koşmaması değil bir uyarı satırıdır.
    """
    if retention_days <= 0:
        return
    limit_s = time.time() - retention_days * 86400.0
    try:
        old_files = [
            file
            for file in directory.glob(f"*{_EXTENSION}")
            if file.is_file() and file.stat().st_mtime < limit_s
        ]
    except OSError as reason:
        warning(_logger, "log_temizligi_yapilamadi", directory=str(directory), reason=str(reason))
        return

    for file in old_files:
        try:
            file.unlink()
        except OSError as reason:
            warning(_logger, "log_dosyasi_silinemedi", file=str(file), reason=str(reason))
            continue
        event(_logger, "eski_log_silindi", file=file.name, retention_days=retention_days)

