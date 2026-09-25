"""Uzun ömürlü ölçüm sürecini sürüp cevaplarını Qt sinyaline çeviren köprü.

Ölçüm kolu üç tarama pozuna götürüp 12 kare alıyor ve **7.2 saniye** sürüyor
(ölçüldü). O süre boyunca pencerenin yanıt vermesi gerekir; yoksa macOS
uygulamayı "yanıt vermiyor" sayar ve operatör programın çöktüğünü sanıp
kapatır.

İşi yapan ayrı bir SÜREÇTİR, iş parçacığı değil — gerekçesi ve ölçümü
`arayuz/olcum_sureci.py`'de. Buradaki `QThread` yalnızca çocuk sürecin
kuyruğunu boşaltır: kendisi hiç iş yapmadığı için GIL'i tutmaz ve arayüz
akıcı kalır.

SÜREÇ ARTIK TEK ATIMLIK DEĞİL (Faz 18 PR 4). Eskiden `run()` bir ölçüm
koşturup süreci öldürüyordu. Önizleme eklenince bu pahalıya geldi:
operatör beyanı düzeltip tekrar tekrar önizliyor ve her önizleme kurulum
bedelini (kol bağlanması + URDF + kamera + sahne) yeniden öderdi. Şimdi
`run()` bir POMPADIR: süreç bir kez doğar, istek kuyruğundan beslenir.

İSTEKLER QT ANA İŞ PARÇACIĞINDAN GÖNDERİLİR ve bu güvenlidir:
`multiprocessing.Queue.put` bloke etmez (kuyruğun kendi besleyici iş
parçacığı vardır), yani olay döngüsü donmaz. Plan buna bel bağlıyor ve
`tests/test_ogretme_arayuz.py` bunu sabitliyor.
"""

from __future__ import annotations

import logging
import multiprocessing
import queue
import threading
import time
from typing import Any, Mapping, Optional

from PySide6.QtCore import QThread, Signal

from common import ayarlar
from common import log as loglama
from yetenek import ogretme as cekirdek

from arayuz import olcum_sureci

_kayitci = logging.getLogger("arayuz.isci")

# Kuyruğu bu aralıkla yoklarız. Sayı bir eşik değil, yalnız çocuk sürecin
# ölüp ölmediğine ne sıklıkla bakılacağıdır; ilerleme mesajları beklemeden
# gelir.
_YOKLAMA_S = 0.1

IPTAL_MESAJI = "olcum iptal edildi"
# Yumuşak durdurma cevapsız kaldı ve süreç zorla sonlandırıldı. İPTALDEN AYRI
# bir metin: operatör "Durdur"a bastı ve kol durdu sanıyor olabilir — zorlama
# bağlantıyı da öldürdüğü için bir sonraki istek kurulumu yeniden öder ve
# bunun ekranda görünmesi gerekir.
ZORLA_DURDURULDU_MESAJI = "olcum zorla sonlandirildi (durdurma cevapsiz kaldi)"

# Hangi isteğin cevabı bekleniyor. Zaman aşımı bütçesi buna göre seçilir:
# ölçüm üç poz gezip 12 kare alıyor, önizleme tek poz tek kare. 60 saniyelik
# bir önizleme beklemek takılmayı görünmez kılardı.
BEKLEYEN_YOK = None
BEKLEYEN_ONIZLEME = "onizleme"
BEKLEYEN_OLCUM = "olcum"


class OlcumIscisi(QThread):
    """Ölçüm sürecini sürer, cevaplarını Qt sinyaline çevirir.

    Çekirdek Qt tanımaz: ona `Ilerleme` ve `Gozlemci` diye sade geri
    çağrılar verilir. Sınır burasıdır — çekirdeğe Qt sızsaydı aynı ölçüm
    komut satırından koşamaz hâle gelirdi.

    DURDURMA İKİ KADEMELİ (Faz 18 PR 5):

      `durdur()`   YUMUŞAK. Bir olay kurulur, çocuk onu `BayrakKapisi` ile
                   hareket döngüsünün içinden görür ve kolu orada durdurur
                   (yetenek/bekleme.py). **Bağlantı yaşar**, süreç yaşar,
                   ölçüm `operator_durdurdu` sonucuyla döner ve bir sonraki
                   istek kurulum bedelini YENİDEN ÖDEMEZ.
      `iptal_et()` ZORLAMA. Süreci `terminate()` eder; bağlantı da ölür ve
                   pencere bir sonraki istekte yeni bir işçi kurar. Yalnız
                   yumuşak durdurma cevap vermezse devreye girer — kamera
                   render'ının (565 ms) ortası ya da takılmış bir sürücü.

    OPERATÖRÜN GÖRDÜĞÜ DÜĞME BİRDİR. Kademeyi sistem seçer; iki düğme,
    operatöre kendi bilemeyeceği bir soruyu sormak olurdu.

    BU, PR 4'TE BURADA YAZILAN BİR GEREKÇEYİ DÜZELTİYOR. Orada *"işbirlikçi
    iptal ancak poz sınırlarında (~2.5 s gecikmeyle) tutardı ve `yetenek/`
    katmanına iptal kontrolleri serpiştirmeyi gerektirirdi"* yazıyordu.
    İkisi de gerçek değildi: `yetenek/bekleme.py` Faz 11'de tam bunun için
    yazılmış ve `yokla()` her yoklama döngüsünün İÇİNDE çağrılıyor.
    """

    hazir = Signal(float)
    ilerledi = Signal(str, int, int)
    onizleme_hazir = Signal(object)
    tamamlandi = Signal(object, object)
    basarisiz = Signal(str, object)

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        hucre_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        parent: Optional[Any] = None,
    ) -> None:
        super().__init__(parent)
        self._robot_cfg = robot_cfg
        self._hucre_cfg = hucre_cfg
        self._vision_cfg = vision_cfg
        self._azami_olcum_s = float(
            ayarlar.al(vision_cfg, "ogretme.azami_olcum_suresi_s")
        )
        self._azami_onizleme_s = float(
            ayarlar.al(vision_cfg, "ogretme.azami_onizleme_suresi_s")
        )
        self._azami_durdurma_s = float(
            ayarlar.al(vision_cfg, "ogretme.azami_durdurma_suresi_s")
        )
        self._surec: Optional[Any] = None
        self._iptal = False
        # `_bekleyen` iki iş parçacığından görülüyor: istek Qt ana iş
        # parçacığından yazılır, cevap pompadan silinir. Kilit olmadan
        # zaman aşımı sayacı yanlış anda işleyebilirdi.
        self._kilit = threading.Lock()
        self._bekleyen: Optional[str] = BEKLEYEN_YOK
        # İsteğin TOPLAM son tarihi, monotonik saatten (Faz 18 PR 6b).
        # `_bekleyen` ile aynı kilit altında tutuluyor: ikisi birlikte
        # yazılıyor ve birlikte siliniyor.
        self._son_tarih_s: Optional[float] = None
        baglam = multiprocessing.get_context("spawn")
        self._istek_kuyrugu = baglam.Queue()
        # Durdurma KUYRUKTAN GEÇMEZ: çocuk bir isteği işlerken kuyruğu
        # okuyamaz. Olay, hareket döngüsünün içinden yoklanabilen tek kanal.
        self._dur_olayi = baglam.Event()
        self._durdurma_baslangici_s: Optional[float] = None
        self._baglam = baglam

    # --- istekler ---------------------------------------------------------

    def onizle(self, beyan: "cekirdek.Beyan") -> None:
        self._istek_gonder(olcum_sureci.ISTEK_ONIZLE, beyan, BEKLEYEN_ONIZLEME)

    def olc(self, beyan: "cekirdek.Beyan") -> None:
        self._istek_gonder(olcum_sureci.ISTEK_OLC, beyan, BEKLEYEN_OLCUM)

    def _istek_gonder(self, tur: str, beyan: "cekirdek.Beyan", bekleyen: str) -> None:
        # BAYAT DURDURMA SONRAKİ İSTEĞİ ZEHİRLEMEZ. Olay kurulu kalsaydı yeni
        # ölçüm ilk hareket yoklamasında anında durur ve operatör "Ölç"e
        # basmasına rağmen hiçbir şey olmadığını görürdü.
        self._dur_olayi.clear()
        self._durdurma_baslangici_s = None
        with self._kilit:
            self._bekleyen = bekleyen
            # SON TARİH BURADA BAŞLAR, ilk cevapta değil: ayar "ölçüm bu
            # sürede bitmezse" diyor ve ölçüm operatör düğmeye bastığında
            # başlıyor. Kurulum bedeli de bu bütçenin içindedir.
            self._son_tarih_s = time.monotonic() + self._azami_s(bekleyen)
        self._istek_kuyrugu.put((tur, beyan))

    def kapat(self) -> None:
        """Süreci düzgünce kapatır — iptal DEĞİL.

        Pencere kapanırken çağrılır. İstek kuyruğuna KAPAN konur, çocuk
        bağlam yöneticisinden çıkar ve kol/kamera bağlantısını kendi
        kapatır. `terminate()` bunu yapmaz.
        """
        try:
            self._istek_kuyrugu.put((olcum_sureci.ISTEK_KAPAN,))
        except (ValueError, OSError):
            # Kuyruk zaten kapanmış; kapatılacak bir şey de kalmamış.
            pass

    def durdur(self) -> None:
        """Operatörün "Durdur"u — KADEMENİN BİRİNCİ BASAMAĞI.

        Olayı kurar ve döner; bloklamaz. Çocuk onu hareket yoklama
        döngüsünün içinde görür, kolu orada durdurur ve ölçümü
        `operator_durdurdu` sonucuyla bitirir — **bağlantı yaşar**.

        Cevap `azami_durdurma_suresi_s` içinde gelmezse pompa `iptal_et()`'e
        yükselir. Yükselme sistemin işidir, operatörün değil.
        """
        loglama.olay(_kayitci, "olcum_durduruluyor", bekleyen=str(self._bekleyen))
        # SON TARİH MONOTONİK SAATTEN. Durdurma bütçesi düğmeye basıldığı
        # andan itibaren GERÇEK süredir ve ilerleme mesajları onu uzatamaz
        # — uzatsaydı ilerleme üreten takılmış bir ölçüm zorlamaya hiç
        # yükselmezdi.
        #
        # PR 6b'YE KADAR BU DOSYADA İKİ AYRI ZAMAN SEMANTİĞİ VARDI: burada
        # gerçek süre, ölçüm zaman aşımında ise mesaj başına sıfırlanan bir
        # tik sayacı. İkincisi düzeltildi (`_suresi_doldu`), artık ikisi de
        # aynı şeyi ölçüyor.
        self._durdurma_baslangici_s = time.monotonic()
        self._dur_olayi.set()

    def iptal_et(self) -> None:
        """Süreci ZORLA sonlandırır — kademenin ikinci basamağı.

        Koşan bir iş parçacığını güvenle öldürmenin yolu yoktur; PyBullet
        çağrısının ortasında kesilmiş bir iş parçacığı süreci bozar. Ayrı
        süreç sonlandırılabilir ve kolun bağlantısı onunla birlikte kapanır.

        BEDELİ AÇIK: bağlantı da ölür, yani bir sonraki istek kurulum
        bedelini yeniden öder. Pencere yeni bir işçi kurar. Bu yüzden ÖNCE
        `durdur()` denenir; burası yalnız o cevapsız kalırsa çağrılır
        (ve pencere kapanırken, `kapat()` zamanında çıkmazsa).
        """
        self._iptal = True
        surec = self._surec
        if surec is not None and surec.is_alive():
            surec.terminate()

    # --- pompa ------------------------------------------------------------

    def run(self) -> None:
        kuyruk = self._baglam.Queue()
        # daemon: pencere kapatılırsa ölçüm süreci arkada kalmaz.
        self._surec = self._baglam.Process(
            target=olcum_sureci.kos,
            args=(
                self._istek_kuyrugu,
                kuyruk,
                self._dur_olayi,
                dict(self._robot_cfg),
                dict(self._hucre_cfg),
                dict(self._vision_cfg),
            ),
            daemon=True,
        )
        self._surec.start()
        try:
            self._kuyrugu_bosalt(kuyruk)
        finally:
            self._surec.join(timeout=_YOKLAMA_S * 10)
            if self._surec.is_alive():
                self._surec.kill()
            # Kuyruk kapatılmazsa işletim sistemi semaforları sızar ve
            # Python kapanışta uyarı basar; her ölçümde bir tane birikirdi.
            kuyruk.close()
            kuyruk.join_thread()
            self._istek_kuyrugu.close()
            self._istek_kuyrugu.join_thread()

    def _azami_s(self, bekleyen: Optional[str]) -> float:
        """Bu istek türünün zaman bütçesi."""
        if bekleyen == BEKLEYEN_ONIZLEME:
            return self._azami_onizleme_s
        return self._azami_olcum_s

    def _kuyrugu_bosalt(self, kuyruk) -> None:
        while True:
            try:
                mesaj = kuyruk.get(timeout=_YOKLAMA_S)
            except queue.Empty:
                if self._iptal:
                    self.basarisiz.emit(IPTAL_MESAJI, None)
                    return
                if not self._surec.is_alive():
                    # Süreç mesaj bırakmadan öldü: bellek, sinyal ya da
                    # çökme. Sessiz kalınsaydı pencere sonsuza kadar
                    # "ölçülüyor" derdi.
                    self.basarisiz.emit(
                        f"olcum sureci beklenmedik sekilde sonlandi "
                        f"(cikis {self._surec.exitcode})",
                        None,
                    )
                    return

                if self._durdurmayi_zorlamali():
                    loglama.uyari(
                        _kayitci,
                        "ogretme_durdurma_zorlandi",
                        bekleyen=str(self._bekleyen),
                        azami_durdurma_s=self._azami_durdurma_s,
                    )
                    self.iptal_et()
                    self.basarisiz.emit(ZORLA_DURDURULDU_MESAJI, None)
                    return

                if self._suresi_doldu():
                    return
                continue

            if self._dagit(mesaj):
                return

            # SON TARİH MESAJ GELDİĞİNDE DE YOKLANIR. Yalnız boş kuyruk
            # dalında bakılsaydı, ilerleme mesajı üreten ama bitmeyen bir
            # ölçüm sınıra HİÇ ÇARPMAZDI: mesajlar `_YOKLAMA_S`'ten sık
            # gelirse o dala girilmez. 6b'nin asıl kapanışı budur.
            if self._suresi_doldu():
                return

    def _dagit(self, mesaj) -> bool:
        """Mesajı doğru sinyale yollar. True dönerse pompa biter."""
        tur = mesaj[0]

        if tur == olcum_sureci.MESAJ_ILERLEME:
            self.ilerledi.emit(mesaj[1], mesaj[2], mesaj[3])
            return False

        if tur == olcum_sureci.MESAJ_HAZIR:
            loglama.olay(_kayitci, "olcum_sureci_hazir", kurulus_s=mesaj[1])
            self.hazir.emit(float(mesaj[1]))
            return False

        if tur == olcum_sureci.MESAJ_ONIZLEME:
            self._bekleyeni_temizle()
            onizleme = mesaj[1]
            loglama.olay(
                _kayitci, "onizleme_hazir",
                poz=onizleme.poz_adi,
                plaka=onizleme.plaka_bulundu,
                delik_adayi=onizleme.delik_adayi,
                kurulus_s=onizleme.kurulus_s,
                hareket_s=onizleme.hareket_s,
            )
            self.onizleme_hazir.emit(onizleme)
            return False

        if tur == olcum_sureci.MESAJ_SONUC:
            self._bekleyeni_temizle()
            self.tamamlandi.emit(mesaj[1], mesaj[2])
            return False

        if tur == olcum_sureci.MESAJ_HATA:
            self._bekleyeni_temizle()
            loglama.hata(
                _kayitci,
                "ogretme_arayuz_olcum_kesildi",
                sebep="olcum_sureci",
                mesaj=str(mesaj[1]),
            )
            self.basarisiz.emit(str(mesaj[1]), mesaj[2])
            return False

        # Bilinmeyen mesaj tipi. Eskiden burası "ne gelirse hata" diyen bir
        # `else` dalıydı ve yeni bir mesaj tipi eklenip dağıtımı unutulursa
        # ölçümü SESSİZCE hata sayıp sonlandırırdı. Artık pompa ayakta
        # kalıyor ve sorun kendi adıyla loglanıyor.
        loglama.uyari(_kayitci, "bilinmeyen_olcum_mesaji", tur=str(tur))
        return False

    def _suresi_doldu(self) -> bool:
        """Bekleyen isteğin TOPLAM süresi doldu mu — dolduysa vazgeç.

        SINIR TOPLAM SÜREDİR, mesajlar arası boşluk DEĞİL (Faz 18 PR 6b).
        2026-09-25'e kadar sayaç her mesajda sıfırlanıyordu; ayar dosyası
        "ölçüm bu sürede bitmezse" diyordu ama kod "iki mesaj arasında bu
        kadar sessizlik olursa" yapıyordu. 12 ilerleme mesajıyla gerçek
        tavan ~720 saniyeydi. Belgelenen sözleşme ile davranış ayrıştığında
        güvenilen şey belgedir; düzeltilen taraf kod oldu.

        Kalıp yeni değil: durdurma bütçesi (`_durdurmayi_zorlamali`) PR
        5'ten beri aynı şekilde monotonik saatten ölçülüyor.
        """
        with self._kilit:
            son_tarih_s = self._son_tarih_s
            bekleyen = self._bekleyen
        # Bekleyen yokken saymak, hiç istek gelmeyen bir pencereyi 60
        # saniye sonra "ölçüm bitmedi" diye hata verdirirdi.
        if son_tarih_s is None or time.monotonic() <= son_tarih_s:
            return False

        azami_s = self._azami_s(bekleyen)
        loglama.uyari(
            _kayitci, "olcum_suresi_doldu", bekleyen=str(bekleyen), azami_s=azami_s
        )
        self.iptal_et()
        self.basarisiz.emit(
            f"{bekleyen} toplam {azami_s:.0f} saniyede bitmedi", None
        )
        return True

    def _durdurmayi_zorlamali(self) -> bool:
        """Yumuşak durdurma bütçesini aştı mı."""
        baslangic_s = self._durdurma_baslangici_s
        if baslangic_s is None:
            return False
        return time.monotonic() - baslangic_s > self._azami_durdurma_s

    def _bekleyeni_temizle(self) -> None:
        # Durdurma son tarihi de burada kalkar: çocuktan NİHAİ bir cevap
        # geldi (sonuç, önizleme ya da hata) demek, durdurmanın yerine
        # oturduğu ya da işin zaten bittiği demektir.
        self._durdurma_baslangici_s = None
        with self._kilit:
            self._bekleyen = BEKLEYEN_YOK
            self._son_tarih_s = None
