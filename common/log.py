"""Yapılandırılmış log. print kullanılmaz (PROJE.md §12).

Her satır: zaman damgası, seviye, süreç kimliği, kaynak, olay tipi ve
anahtar=deger alanları. Bu biçim sonradan makine tarafından ayrıştırılabilir;
çevrim numarası, sapma ölçümü gibi veriler alan olarak yazılır, cümlenin
içine gömülmez.

DOSYAYA DA YAZILIR (Faz 18 PR 6f). Terminal kapanınca "dün gece hangi delik
neden atlandı" sorusunun cevabı kaybolmaz; endüstriyel hücrede kalıcı
denetim izi zorunludur.

DÜZEN: GÜNLÜK TEK DOSYA — `logs/2026-09-25.log`. Gerekçesi süreç sayısıdır:
öğretme penceresi ölçümü AYRI BİR SÜREÇTE koşturuyor (arayuz/olcum_sureci.py)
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

from common import ayarlar

# Dosya dizininin çözüleceği kök. `ayarlar.CONFIG_KOKU` kalıbının ikizi ve
# aynı sebeple modül sabiti: testler onu `monkeypatch.setattr` ile geçici
# bir dizine çeviriyor (tests/conftest.py), yani test koşusu depoya log
# yazmıyor.
LOG_KOKU = ayarlar.DEPO_KOKU

# Log dosyalarının uzantısı. Saklama temizliği YALNIZ bu uzantıya dokunur.
_UZANTI = ".log"

_kayitci = logging.getLogger("common.log")


def kur(log_cfg: dict[str, Any]) -> None:
    """Kök logger'ı ayar dosyasındaki seviye, biçim ve dosya düzeniyle kurar.

    İmza Faz 18 PR 6'da DEĞİŞMEDİ: on dört giriş noktası
    `loglama.kur(ayarlar.al(hucre_cfg, "log"))` diye çağırıyor ve dosya
    düzeni ayardan geldiği için hiçbiri ellenmedi.

    ÇOCUK SÜREÇ DE ÇAĞIRIR. `spawn` ile doğan süreç ana sürecin logging
    durumunu MİRAS ALMAZ; kurulum yapılmazsa kök logger'da hiç handler
    olmaz ve Python'un `lastResort`'u devreye girer (seviye WARNING,
    biçimsiz). Ölçüldü (2026-09-25, taze yorumlayıcı):

        kok handlers= []  kok seviye= 30 (WARNING)
        INFO gecer mi= False | DEBUG= False | WARNING= True

    Yani kurulumsuz çocukta bütün INFO telemetrisi sessizce düşer.
    """
    isleyiciler: list[logging.Handler] = [logging.StreamHandler()]
    dosya_cfg = ayarlar.al(log_cfg, "dosya")
    dizin = None
    if bool(ayarlar.al(dosya_cfg, "acik")):
        dizin = _dizin(dosya_cfg)
        isleyiciler.append(
            logging.FileHandler(_gunluk_dosya(dizin, dosya_cfg), encoding="utf-8")
        )

    logging.basicConfig(
        level=getattr(logging, str(ayarlar.al(log_cfg, "seviye")).upper()),
        format=ayarlar.al(log_cfg, "bicim"),
        datefmt=ayarlar.al(log_cfg, "zaman_bicimi"),
        handlers=isleyiciler,
        force=True,
    )

    # SAKLAMA TEMİZLİĞİ KURULUMDAN SONRA: silme sırasında bir şey ters
    # giderse bunun kendisi de loglanabilsin.
    if dizin is not None:
        _eskileri_sil(dizin, int(ayarlar.al(dosya_cfg, "saklama_gun")))


def olay(kayitci: logging.Logger, olay_tipi: str, /, **veri: Any) -> None:
    """Bir olayı INFO seviyesinde alan=deger biçiminde yazar.

    Örnek çıktı::

        2026-08-07 15:12:03 INFO pid=31245 app.demo poz_basladi ad=masa_ustu
    """
    _yaz(kayitci, logging.INFO, olay_tipi, veri)


def uyari(kayitci: logging.Logger, olay_tipi: str, /, **veri: Any) -> None:
    """olay() ile aynı biçim, WARNING seviyesinde."""
    _yaz(kayitci, logging.WARNING, olay_tipi, veri)


def hata(kayitci: logging.Logger, olay_tipi: str, /, **veri: Any) -> None:
    """olay() ile aynı biçim, ERROR seviyesinde."""
    _yaz(kayitci, logging.ERROR, olay_tipi, veri)


def _yaz(kayitci: logging.Logger, seviye: int, olay_tipi: str, veri: dict[str, Any]) -> None:
    alanlar = " ".join(f"{ad}={_bicimle(deger)}" for ad, deger in veri.items())
    kayitci.log(seviye, "%s %s", olay_tipi, alanlar)


def _bicimle(deger: Any) -> str:
    """Sayıları okunur, dizileri tek parça hâlde yazar (alan ayracı bozulmasın)."""
    if isinstance(deger, float):
        return f"{deger:.6g}"
    if isinstance(deger, (list, tuple)):
        return "[" + ",".join(_bicimle(oge) for oge in deger) + "]"
    metin = str(deger)
    return metin.replace(" ", "_") if " " in metin else metin


# --- dosya ----------------------------------------------------------------


def _dizin(dosya_cfg: dict[str, Any]) -> Path:
    dizin = Path(str(ayarlar.al(dosya_cfg, "dizin")))
    if not dizin.is_absolute():
        dizin = LOG_KOKU / dizin
    dizin.mkdir(parents=True, exist_ok=True)
    return dizin


def _gunluk_dosya(dizin: Path, dosya_cfg: dict[str, Any]) -> Path:
    """Bugünün dosyası. Ad ayardaki biçimden gelir, kodda sabit yok."""
    ad = time.strftime(str(ayarlar.al(dosya_cfg, "ad_bicimi")))
    return dizin / f"{ad}{_UZANTI}"


def _eskileri_sil(dizin: Path, saklama_gun: int) -> None:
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
    if saklama_gun <= 0:
        return
    sinir_s = time.time() - saklama_gun * 86400.0
    try:
        eskiler = [
            dosya
            for dosya in dizin.glob(f"*{_UZANTI}")
            if dosya.is_file() and dosya.stat().st_mtime < sinir_s
        ]
    except OSError as sebep:
        uyari(_kayitci, "log_temizligi_yapilamadi", dizin=str(dizin), sebep=str(sebep))
        return

    for dosya in eskiler:
        try:
            dosya.unlink()
        except OSError as sebep:
            uyari(_kayitci, "log_dosyasi_silinemedi", dosya=str(dosya), sebep=str(sebep))
            continue
        olay(_kayitci, "eski_log_silindi", dosya=dosya.name, saklama_gun=saklama_gun)

