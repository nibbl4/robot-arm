"""Çevrim sürecini süren ve cevaplarını Qt sinyaline çeviren köprü.

`arayuz/isci.py`'nin KARDEŞİ: o öğretme ölçümünü sürer, bu çevrimi. İşi yapan
ayrı bir SÜREÇTİR ve gerekçesi ölçümüyle `arayuz/hucre_sureci.py`'de duruyor.
Buradaki `QThread` yalnızca çocuğun cevap kuyruğunu boşaltır: kendisi hiç iş
yapmadığı için GIL'i tutmaz ve arayüz akıcı kalır.

ÜÇ YERDE `isci.py`'DEN BİLİNÇLİ AYRILIR:

1. **İSTEK BAŞINA TOPLAM SON TARİH YOK.** `arayuz/isci.py:343-372` her isteğe
   toplam son tarih koyuyor ve bu öğretme ölçümü için doğru: operatör düğmeye
   basıyor, ölçüm 7.2 saniye sürüyor, 60 saniyede bitmezse takılmıştır.
   Çevrimde böyle bir sayı YOKTUR ve uydurulmayacak:

   - `ISTEK_TURLAR(n)` meşru biçimde dakikalar sürer; n'yi operatör seçiyor.
   - `devam_bekle()` yalnız kol DURMUŞKEN çağrılıyor (`yetenek/kapi.py:72-78`)
     ve operatör kola bakarken geçen süre bir arıza değil. Son tarih koymak
     "N saniyede karar ver, yoksa kol kendiliğinden devam etsin / iş iptal
     olsun" demek olurdu; iki yön de güvensiz ve o N kimsenin ölçmediği bir
     sayı olurdu.

   Boşluğu dolduran şey TAHMİN değil, iki GERÇEK sinyal: çocuk sürecin ölüp
   ölmediği (`is_alive`) ve yumuşak durdurmanın cevaplanıp cevaplanmadığı
   (ölçülmüş bütçe, `operator.azami_durdurma_suresi_s`). İkisi de
   gözlenebilir; "ne kadar sürmeliydi" sorusuna cevap vermeye çalışmıyorlar.

   HAREKETSİZLİK BEKÇİSİ DE YOK ve sebebi aynı: bütçesi bir turun meşru en
   uzun süresinden büyük olmak zorunda, o süre gerçek hücrede ölçülmedi, ve
   simülasyondaki 1.67 saniyeden türetilen bir sayı gerçek kolda yanlış
   olurdu. Operatörün elinde her an "Durdur" var; cevapsız kalırsa zorlamaya
   yükseliyor. Sessiz ölüm ise `is_alive` ile yakalanıyor — pencerenin
   sonsuza kadar "koşuyor" demesi bu ikisiyle kapanıyor.

2. **AYRI MODÜL.** `isci.py` 388 satır ve 75 Qt testinin altında geçiyor;
   öğretme yolu çalışıyor ve bu taşıma onu kırmamalı. Zaman semantiği de
   zaten ayrışıyor (yukarıdaki madde): üçüncü bir semantiği aynı pompaya
   sokmak, Faz 18 PR 6b'nin kapattığı hata sınıfını geri getirirdi.

3. **PAYLAŞILAN POMPA SOYUTLAMASI ÇIKARILMIYOR.** `olcum_sureci.py:60-65`'in
   ev kuralı: bugün ikinci tüketicisi olmayan soyutlama üretilmez. İki pompa
   var olup tekrarı GÖRÜNÜR olunca, kabul ölçütü "sayılar birebir aynı" olan
   ayrı bir turda çıkarılır.

İSTEKLER QT ANA İŞ PARÇACIĞINDAN GÖNDERİLİR ve bu güvenlidir:
`multiprocessing.Queue.put` bloke etmez (kuyruğun kendi besleyici iş
parçacığı vardır), yani olay döngüsü donmaz.
"""

from __future__ import annotations

import logging
import multiprocessing
import queue
import time
from typing import Any, Mapping, Optional

from PySide6.QtCore import QThread, Signal

from arayuz import hucre_sureci
from common import ayarlar
from common import log as loglama

_kayitci = logging.getLogger("arayuz.hucre_iscisi")

# Kuyruğu bu aralıkla yoklarız. Bir eşik DEĞİL, yalnız çocuğun ölüp ölmediğine
# ne sıklıkla bakılacağı; mesajlar beklemeden gelir (`isci.py:43-46` ile aynı
# gerekçe ve aynı sayı).
_YOKLAMA_S = 0.1

IPTAL_MESAJI = "cevrim iptal edildi"
# Yumuşak durdurma cevapsız kaldı ve süreç zorla sonlandırıldı. İPTALDEN AYRI
# bir metin: operatör "Durdur"a bastı ve kol durdu sanıyor olabilir — zorlama
# bağlantıyı da öldürdüğü için bir sonraki istek kurulumu yeniden öder ve
# bunun ekranda görünmesi gerekir.
ZORLA_DURDURULDU_MESAJI = "cevrim zorla sonlandirildi (durdurma cevapsiz kaldi)"


class HucreIscisi(QThread):
    """Çevrim sürecini sürer, cevaplarını Qt sinyaline çevirir.

    Çekirdek Qt tanımaz: çocuğa yalnız turşulanabilir veri gider, geri
    yalnız turşulanabilir veri gelir. Sınır burasıdır — çekirdeğe Qt
    sızsaydı aynı çevrim komut satırından koşamaz hâle gelirdi.

    DURDURMA İKİ KADEMELİ (`isci.py:70-83`'ün kalıbı):

      `durdur()`   YUMUŞAK. Bir olay kurulur, çocuk onu `KanalKapisi` ile
                   hareket döngüsünün içinden görür ve kolu orada durdurur
                   (`yetenek/bekleme.py`). **Bağlantı yaşar**, süreç yaşar,
                   tur `operator_durdurdu` sebebiyle kapanır ve bir sonraki
                   istek kurulum bedelini YENİDEN ÖDEMEZ.
      `iptal_et()` ZORLAMA. Süreci `terminate()` eder; bağlantı da ölür.
                   Yalnız yumuşak durdurma `operator.azami_durdurma_suresi_s`
                   içinde cevap vermezse devreye girer.

    OPERATÖRÜN GÖRDÜĞÜ DÜĞME BİRDİR. Kademeyi sistem seçer; iki düğme,
    operatöre kendi bilemeyeceği bir soruyu sormak olurdu.
    """

    hazir = Signal(float)
    kalibrasyon = Signal(bool, str, object)
    tur_bitti = Signal(object)
    # `tuple` Qt sinyalinde tip olarak geçmiyor; seçenekler `object` taşınır.
    bekliyor = Signal(int, object)
    soruldu = Signal(int, str, str, object)
    cevaplandi = Signal(int, str)
    bitti = Signal()
    basarisiz = Signal(str)

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        hucre_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        senaryo_cfg: Mapping[str, Any],
        parca_cfg: Mapping[str, Any],
        parent: Optional[Any] = None,
    ) -> None:
        super().__init__(parent)
        self._robot_cfg = robot_cfg
        self._hucre_cfg = hucre_cfg
        self._vision_cfg = vision_cfg
        self._senaryo_cfg = senaryo_cfg
        self._parca_cfg = parca_cfg
        self._azami_durdurma_s = float(
            ayarlar.al(hucre_cfg, "operator.azami_durdurma_suresi_s")
        )

        self._surec: Optional[Any] = None
        self._iptal = False
        self._durdurma_baslangici_s: Optional[float] = None
        # DÜZGÜN KAPANIŞ İLE SESSİZ ÖLÜM AYRI ŞEYLER ve pompa ikisini
        # karıştırmamalı. Bu bayrak olmadan `kapat()`tan sonra çıkan çocuk,
        # ekrana "beklenmedik sekilde sonlandi" diye düşerdi — `isci.py`'de
        # bugün aynı yapı var (`:257-266`) ve orada görünmüyor çünkü pencere
        # o anda kapanıyor, yani hatayı kimse okumuyor. Kopyalanmadı.
        self._kapanis_istendi = False

        baglam = multiprocessing.get_context("spawn")
        self._baglam = baglam
        self._istek_kuyrugu = baglam.Queue()
        # CEVAPLAR AYRI KUYRUKTA. Gerekçe `hucre_sureci.py`'nin modül
        # açıklamasında: `ISTEK_TURLAR` sırasında çocuk dakikalarca
        # `bir_tur_kos` içinde ve `istek_kuyrugu.get()`'e hiç varmıyor.
        self._kapi_kuyrugu = baglam.Queue()
        # Durdurma ve duraklatma KUYRUKTAN GEÇMEZ: `yokla()` tur başına ~1370
        # kez çağrılıyor ve kuyruğa dokunmamalı (`yetenek/kapi.py:233`).
        self._dur_olayi = baglam.Event()
        self._duraklat_olayi = baglam.Event()

        # SÜREÇ BURADA DOĞMAZ, `run()` içinde doğar (`isci.py:129-135`
        # kalıbı, ölçülerek doğrulandı). Doğsaydı işçiyi kuran her Qt testi
        # bir PyBullet süreci açar ve bütün panel takımı 13 saniyelik hızlı
        # kümeden düşerdi.

    # --- istekler ---------------------------------------------------------

    def kalibrasyonu_kontrol_et(self) -> None:
        """§9'un seans başı rutinini çocuğa ısmarlar."""
        self._istek_gonder((hucre_sureci.ISTEK_KALIBRASYON,))

    def turlari_kos(self, tur_sayisi: int) -> None:
        self._istek_gonder((hucre_sureci.ISTEK_TURLAR, int(tur_sayisi)))

    def _istek_gonder(self, istek: tuple) -> None:
        # BAYAT DURDURMA SONRAKİ İSTEĞİ ZEHİRLEMEZ. Olay kurulu kalsaydı yeni
        # çevrim ilk hareket yoklamasında anında durur ve operatör "Başlat"a
        # bastığı hâlde hiçbir şey olmadığını görürdü (`isci.py:146-148`).
        self._dur_olayi.clear()
        self._durdurma_baslangici_s = None
        self._istek_kuyrugu.put(istek)

    def cevapla(self, jeton: int, secim: str) -> None:
        """Operatörün kararını çocuğa iletir — KAPI KUYRUĞUNA.

        İstek kuyruğuna yazılsaydı cevap, turun bitmesini beklerdi: çocuk
        `devam_bekle()` içinde ve istek kuyruğunu okumuyor. Oysa turu
        sürdüren şey tam olarak bu cevap.
        """
        self._kapi_kuyrugu.put((hucre_sureci.ISTEK_CEVAP, int(jeton), str(secim)))

    def duraklat(self) -> None:
        self._duraklat_olayi.set()

    def devam(self) -> None:
        self._duraklat_olayi.clear()

    def durdur(self) -> None:
        """Operatörün "Durdur"u — KADEMENİN BİRİNCİ BASAMAĞI.

        Olayı kurar ve döner; bloklamaz. Çocuk onu hareket yoklama
        döngüsünün içinde görür, kolu orada durdurur ve turu
        `operator_durdurdu` sebebiyle bitirir — **bağlantı yaşar**.
        """
        loglama.olay(_kayitci, "cevrim_durduruluyor")
        # SON TARİH MONOTONİK SAATTEN. Durdurma bütçesi düğmeye basıldığı
        # andan itibaren GERÇEK süredir ve gelen mesajlar onu uzatamaz —
        # uzatsaydı mesaj üreten takılmış bir çevrim zorlamaya hiç
        # yükselmezdi (Faz 18 PR 6b'nin dersi).
        self._durdurma_baslangici_s = time.monotonic()
        self._dur_olayi.set()

    def kapat(self) -> None:
        """Süreci düzgünce kapatır — iptal DEĞİL.

        SIRA ÖNEMLİ VE TERSİ KİLİTLENİR: önce durdurma olayı kurulur, sonra
        KAPAN konur. Çocuk bir tur koşuyorsa ya da `devam_bekle()` içinde
        operatörün cevabını bekliyorsa `istek_kuyrugu`'nu OKUMUYOR; tek
        başına KAPAN koymak, pencere kapanırken hiç okunmayacak bir mesaj
        bırakmak olurdu. Durdurma olayı kapıyı ve hareket döngüsünü çözer,
        tur kapanır, çocuk istek kuyruğuna döner ve KAPAN'ı orada görür:
        bağlam yöneticisinden çıkıp kol ile kamerayı KENDİ kapatır.
        `terminate()` bunu yapmaz — gerçek hücrede kolun enerjili
        bırakılmaması demek budur.
        """
        self._kapanis_istendi = True
        self._dur_olayi.set()
        try:
            self._istek_kuyrugu.put((hucre_sureci.ISTEK_KAPAN,))
        except (ValueError, OSError):
            # Kuyruk zaten kapanmış; kapatılacak bir şey de kalmamış.
            pass

    def iptal_et(self) -> None:
        """Süreci ZORLA sonlandırır — kademenin ikinci basamağı.

        Koşan bir iş parçacığını güvenle öldürmenin yolu yoktur; PyBullet
        çağrısının ortasında kesilmiş bir iş parçacığı süreci bozar. Ayrı
        süreç sonlandırılabilir ve kolun bağlantısı onunla birlikte kapanır.

        BEDELİ AÇIK: bağlantı da ölür, yani bir sonraki istek kurulum
        bedelini yeniden öder. Bu yüzden ÖNCE `durdur()` denenir.
        """
        self._iptal = True
        surec = self._surec
        if surec is not None and surec.is_alive():
            surec.terminate()

    # --- pompa ------------------------------------------------------------

    def run(self) -> None:
        cevap_kuyrugu = self._baglam.Queue()
        # daemon: pencere kapatılırsa çevrim süreci arkada kalmaz.
        self._surec = self._baglam.Process(
            target=hucre_sureci.kos,
            args=(
                self._istek_kuyrugu,
                self._kapi_kuyrugu,
                cevap_kuyrugu,
                self._dur_olayi,
                self._duraklat_olayi,
                dict(self._robot_cfg),
                dict(self._hucre_cfg),
                dict(self._vision_cfg),
                dict(self._senaryo_cfg),
                dict(self._parca_cfg),
            ),
            daemon=True,
        )
        self._surec.start()
        try:
            self._kuyrugu_bosalt(cevap_kuyrugu)
        finally:
            self._surec.join(timeout=_YOKLAMA_S * 10)
            if self._surec.is_alive():
                self._surec.kill()
            # Kuyruklar kapatılmazsa işletim sistemi semaforları sızar ve
            # besleyici iş parçacıkları kapanmış borulara yazıp sahipsiz
            # `BrokenPipeError` izleri basar (ölçüldü, Faz 19 Q1a).
            for kuyruk in (cevap_kuyrugu, self._istek_kuyrugu, self._kapi_kuyrugu):
                kuyruk.cancel_join_thread()
                kuyruk.close()
                kuyruk.join_thread()

    def _kuyrugu_bosalt(self, kuyruk) -> None:
        while True:
            try:
                mesaj = kuyruk.get(timeout=_YOKLAMA_S)
            except queue.Empty:
                if self._iptal:
                    self.basarisiz.emit(IPTAL_MESAJI)
                    return
                if not self._surec.is_alive():
                    if self._kapanis_istendi:
                        # İSTENEN kapanış: çocuk KAPAN'ı gördü, bağlam
                        # yöneticisinden çıktı ve kol ile kamerayı kendi
                        # kapattı. Bu bir hata değil, planlanan son.
                        loglama.olay(_kayitci, "cevrim_sureci_kapandi")
                        return
                    # Süreç mesaj bırakmadan öldü: bellek, sinyal ya da
                    # çökme. Sessiz kalınsaydı pencere sonsuza kadar
                    # "koşuyor" derdi.
                    self.basarisiz.emit(
                        f"cevrim sureci beklenmedik sekilde sonlandi "
                        f"(cikis {self._surec.exitcode})"
                    )
                    return
                if self._durdurmayi_zorlamali():
                    loglama.uyari(
                        _kayitci,
                        "cevrim_durdurma_zorlandi",
                        azami_durdurma_s=self._azami_durdurma_s,
                    )
                    self.iptal_et()
                    self.basarisiz.emit(ZORLA_DURDURULDU_MESAJI)
                    return
                continue

            if self._dagit(mesaj):
                return

    def _dagit(self, mesaj) -> bool:
        """Mesajı doğru sinyale yollar. True dönerse pompa biter."""
        tur = mesaj[0]

        if tur == hucre_sureci.MESAJ_TUR:
            self._durdurmayi_birak()
            self.tur_bitti.emit(mesaj[1])
            return False

        if tur == hucre_sureci.MESAJ_HAZIR:
            loglama.olay(_kayitci, "cevrim_sureci_hazir", kurulus_s=mesaj[1])
            self.hazir.emit(float(mesaj[1]))
            return False

        if tur == hucre_sureci.MESAJ_KALIBRASYON:
            self._durdurmayi_birak()
            loglama.olay(
                _kayitci, "kalibrasyon_kontrolu", gecti=mesaj[1], durum=mesaj[2]
            )
            self.kalibrasyon.emit(bool(mesaj[1]), str(mesaj[2]), mesaj[3])
            return False

        if tur == hucre_sureci.MESAJ_BEKLIYOR:
            self.bekliyor.emit(int(mesaj[1]), mesaj[2])
            return False

        if tur == hucre_sureci.MESAJ_SORU:
            loglama.olay(
                _kayitci, "operatore_soruldu", sebep=str(mesaj[2]), delik=str(mesaj[3])
            )
            self.soruldu.emit(int(mesaj[1]), str(mesaj[2]), str(mesaj[3]), mesaj[4])
            return False

        if tur == hucre_sureci.MESAJ_CEVAPLANDI:
            self.cevaplandi.emit(int(mesaj[1]), str(mesaj[2]))
            return False

        if tur == hucre_sureci.MESAJ_BITTI:
            self._durdurmayi_birak()
            self.bitti.emit()
            return False

        if tur == hucre_sureci.MESAJ_HATA:
            self._durdurmayi_birak()
            loglama.hata(
                _kayitci, "cevrim_kesildi", sebep="hucre_sureci", mesaj=str(mesaj[1])
            )
            self.basarisiz.emit(str(mesaj[1]))
            return False

        # Bilinmeyen mesaj tipi POMPAYI DÜŞÜRMEZ. Eskiden `isci.py`'de burası
        # "ne gelirse hata" diyen bir `else` dalıydı ve yeni bir mesaj tipi
        # eklenip dağıtımı unutulursa çevrimi SESSİZCE hata sayıp
        # sonlandırırdı. Sorun kendi adıyla loglanıyor, pompa ayakta kalıyor.
        loglama.uyari(_kayitci, "bilinmeyen_cevrim_mesaji", tur=str(tur))
        return False

    def _durdurmayi_zorlamali(self) -> bool:
        """Yumuşak durdurma bütçesini aştı mı."""
        baslangic_s = self._durdurma_baslangici_s
        if baslangic_s is None:
            return False
        return time.monotonic() - baslangic_s > self._azami_durdurma_s

    def _durdurmayi_birak(self) -> None:
        """Çocuktan nihai bir cevap geldi: durdurma bütçesi kalkar.

        Tur paketi, kalibrasyon sonucu, bitti ya da hata — hepsi "durdurma
        yerine oturdu ya da iş zaten bitti" demektir. `MESAJ_BEKLIYOR` ve
        `MESAJ_SORU` BU LİSTEDE YOK ve bu bilinçli: onlar çocuğun operatörü
        beklediğini söyler, durdurmanın tuttuğunu söylemez. Durdurulmuş bir
        kol için kapı zaten bir sonraki yoklamada DURDUR dönecek.
        """
        self._durdurma_baslangici_s = None
