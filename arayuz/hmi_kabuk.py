"""Operatör ekranının KABUĞU: üst bant, sayfa alanı, alt gezinti.

Pencere artık "tek parça" değil: kabuk sabit durur, içine SAYFALAR takılır.
Bugün iki sayfa var (Denetim, Olaylar); yeni sayfa eklemek kabuğa dokunmaz:
`Sayfa`dan bir sınıf yazılır, `operator.hmi.sayfalar` listesine adı eklenir,
alt gezintide düğmesi kendiliğinden çıkar. Çalışmayan sayfa için düğme
KONMAZ (sahte ekran yok).

Bu dosya KARAR VERMEZ ve proses mantığı bilmez: metinleri, sayıları ve tonları
dışarıdan alır. Renk ve ölçü `operator.hmi` ayarından (`arayuz/bicim.py:
hmi_qss`); burada hiçbir sabit renk yok. cv2 görmez.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from PySide6.QtCore import QSize, Qt, Signal
from PySide6.QtGui import QColor, QIcon, QPainter, QPixmap
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import (
    QAbstractButton,
    QButtonGroup,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QStackedWidget,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from common import ayarlar

#: İkon dosyalarının yeri (depo kökünden `assets/ikon`). Qt'nin göreli yol
#: tuzağına (arayuz/yazi.py) düşmemek için mutlak yola çevrilir.
IKON_DIZINI = Path(__file__).resolve().parent.parent / "assets" / "ikon"


def ikon_pixmap(ad: str, renk: str, px: int) -> QPixmap:
    """`assets/ikon/<ad>.svg` dosyasını verilen renkle çizer.

    Çizgi ikonlar `currentColor` ile yazılı; rengi YÜKLERKEN yazıyoruz, böylece
    ikon rengi de temadan gelir ve koyu/açık temada ayrı dosya gerekmez.
    Dosya yoksa ya da bozuksa ses çıkmadan boş ikon yerine HATA verir:
    gezinti düğmesinin ikonsuz kalması sessiz bir bozulma olurdu.
    """
    yol = IKON_DIZINI / f"{ad}.svg"
    if not yol.is_file():
        raise FileNotFoundError(f"ikon yok: {yol}")
    svg = yol.read_text(encoding="utf-8").replace("currentColor", QColor(renk).name())
    cizici = QSvgRenderer(svg.encode("utf-8"))
    if not cizici.isValid():
        raise ValueError(f"ikon dosyasi bozuk: {yol}")
    olcek = 2  # yüksek çözünürlüklü ekranda keskin kalsın
    pm = QPixmap(px * olcek, px * olcek)
    pm.fill(Qt.transparent)
    boya = QPainter(pm)
    cizici.render(boya)
    boya.end()
    pm.setDevicePixelRatio(olcek)
    return pm


def ton_ver(parca: QWidget, ton: str) -> None:
    """`ton` özelliğini yazıp parçayı VE çocuklarını yeniden boyar.

    Yalnız kök parçayı `unpolish/polish` etmek yetmiyor: üst parçanın tonuna
    göre renklenen çocuk etiketler eski renkte kalıyordu (ölçüldü: "KALDI"
    kırmızı zeminde gri yazıyla çıktı).
    """
    parca.setProperty("ton", ton)
    for w in (parca, *parca.findChildren(QWidget)):
        st = w.style()
        st.unpolish(w)
        st.polish(w)
        w.update()


class Gosterge(QWidget):
    """Düz renkli küçük kare: kamera/bağlantı lambası."""

    def __init__(self, kenar_px: int, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFixedSize(kenar_px, kenar_px)
        self._renk = QColor("#808080")

    def renk_ver(self, renk: str) -> None:
        self._renk = QColor(renk)
        self.update()

    def paintEvent(self, olay) -> None:  # noqa: N802 — Qt adı
        boya = QPainter(self)
        boya.fillRect(self.rect(), self._renk)


def panel_yap(
    hmi_cfg: Mapping[str, Any], baslik: str, kamera: bool = False
) -> tuple[QFrame, QVBoxLayout, QLabel]:
    """Başlık satırlı bir bölme: (çerçeve, gövde yerleşimi, meta etiketi).

    Üstte ince MAVİ çizgi (`olcu.panel_cizgi_px`), başlık normal harfle; gölge,
    gradyan ve büyük köşe yok. Gövdeye yerleşim üzerinden widget eklenir.
    """
    cerceve = QFrame()
    cerceve.setObjectName("kameraPanel" if kamera else "panel")
    dikey = QVBoxLayout(cerceve)
    dikey.setContentsMargins(0, 0, 0, 0)
    dikey.setSpacing(0)
    kutu = QFrame()
    kutu.setObjectName("kameraBaslik" if kamera else "panelBaslik")
    kutu.setFixedHeight(int(ayarlar.al(hmi_cfg, "olcu.panel_baslik_px")))
    h = QHBoxLayout(kutu)
    h.setContentsMargins(12, 0, 12, 0)
    h.addWidget(QLabel(baslik))
    h.addStretch(1)
    meta = QLabel("")
    meta.setObjectName("panelMeta")
    meta.setProperty("mono", True)
    h.addWidget(meta)
    dikey.addWidget(kutu)
    return cerceve, dikey, meta


class Sayfa(QWidget):
    """Kabuğa takılan bir sayfa.

    `anahtar`: ayardaki ad ve gezinti kimliği. `baslik`: gezinti etiketi.
    `ikon`: `assets/ikon/<ikon>.svg`. `eylemler`: sayfa açıkken alt çubuğun
    sağındaki eylem bölgesinde görünen düğmeler (yoksa bölge boş kalır).
    """

    def __init__(
        self,
        anahtar: str,
        baslik: str,
        ikon: str,
        eylemler: Sequence[QAbstractButton] = (),
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.anahtar = anahtar
        self.baslik = baslik
        self.ikon = ikon
        self.eylemler = tuple(eylemler)

    def goruldu(self) -> None:
        """Sayfa öne geldiğinde çağrılır (listeyi tazele gibi işler için)."""


class AlarmSayaci(QPushButton):
    """Üst banttaki küçük sayaç: ikon + sayı. Tıklanınca `acildi` yayılır."""

    def __init__(self, ikon_adi: str, ton: str, etiket: str, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.setObjectName("alarmSayac")
        self.setProperty("ton", ton)
        self.setFlat(True)
        self.setCursor(Qt.PointingHandCursor)
        self.setFocusPolicy(Qt.NoFocus)
        self.setAccessibleName(etiket)
        self.setToolTip(f"{etiket} — olay kaydını aç")
        self.ikon_adi = ikon_adi
        self.setProperty("mono", True)
        self.deger_ver(0)

    def deger_ver(self, adet: int) -> None:
        self.setText(str(adet))
        self.setProperty("bos", adet == 0)
        st = self.style()
        st.unpolish(self)
        st.polish(self)

    def ikon_boya(self, renk: str, px: int) -> None:
        self.setIcon(QIcon(ikon_pixmap(self.ikon_adi, renk, px)))
        self.setIconSize(QSize(px, px))


class UstBant(QFrame):
    """Üst bant: makine durumu karosu, hücre kimliği, mesaj alanı, kamera
    lambası, alarm sayaçları, saat. Karoyu `ton_ver(durum_alani, ton)` boyar."""

    alarm_istendi = Signal()

    def __init__(
        self, hmi_cfg: Mapping[str, Any], hucre_adi: str, mod_adi: str,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.setObjectName("bant")
        olcu = lambda ad: int(ayarlar.al(hmi_cfg, f"olcu.{ad}"))  # noqa: E731
        self.setFixedHeight(olcu("bant_px"))
        h = QHBoxLayout(self)
        h.setContentsMargins(0, 0, 16, 0)
        h.setSpacing(0)

        def etiket(metin: str, nesne: str, mono: bool = False) -> QLabel:
            e = QLabel(metin)
            e.setObjectName(nesne)
            if mono:
                e.setProperty("mono", True)
            return e

        # Makine durumu: bandın en sol, en belirgin yeri.
        self.durum_alani = QFrame()
        self.durum_alani.setObjectName("durumAlani")
        self.durum_alani.setFixedWidth(olcu("durum_alani_px"))
        d = QVBoxLayout(self.durum_alani)
        d.setContentsMargins(18, 0, 12, 0)
        d.setSpacing(1)
        d.addStretch(1)
        self.makine_kelime = etiket("", "durumKelime")
        self.makine_kelime.setAccessibleName("Makine durumu")
        self.makine_alt = etiket("", "durumAlt")
        d.addWidget(self.makine_kelime)
        d.addWidget(self.makine_alt)
        d.addStretch(1)
        h.addWidget(self.durum_alani)

        kimlik = QVBoxLayout()
        kimlik.setSpacing(1)
        kimlik.addStretch(1)
        kimlik.addWidget(etiket(hucre_adi, "bantBaslik"))
        self.mod_etiketi = etiket(mod_adi, "bantIkincil")
        kimlik.addWidget(self.mod_etiketi)
        kimlik.addStretch(1)
        kimlik_kutu = QWidget()
        kimlik_kutu.setLayout(kimlik)
        h.addSpacing(18)
        h.addWidget(kimlik_kutu)
        h.addSpacing(18)

        # Mesaj alanı: üst bandın ortasında, beyaz alan (referanstaki "görev"
        # kutusu gibi). Ayrı bir şerit değil, bandın parçası.
        self.mesaj_kutusu = QFrame()
        self.mesaj_kutusu.setObjectName("mesaj")
        self.mesaj_kutusu.setFixedHeight(olcu("bant_px") - 20)
        mh = QHBoxLayout(self.mesaj_kutusu)
        mh.setContentsMargins(14, 0, 14, 0)
        self.mesaj_metin = etiket("", "mesajMetin")
        self.mesaj_metin.setAccessibleName("Durum mesajı")
        self.mesaj_metin.setWordWrap(True)
        mh.addWidget(self.mesaj_metin, 1)
        h.addWidget(self.mesaj_kutusu, 1)
        h.addSpacing(18)

        self.kamera_lambasi = Gosterge(olcu("lamba_px"))
        h.addWidget(self.kamera_lambasi)
        h.addSpacing(8)
        h.addWidget(etiket("Kamera", "bantDeger"))
        h.addSpacing(16)
        h.addWidget(self._ayirici(olcu("bant_px")))
        h.addSpacing(10)

        # Alarm sayaçları: olay kaydındaki gerçek sayılar.
        self.alarm_kotu = AlarmSayaci("hata", "kotu", "Kusur ve hata")
        self.alarm_dikkat = AlarmSayaci("uyari", "dikkat", "Tekrar bakılacak")
        self.alarm_bilgi = AlarmSayaci("bilgi", "bilgi", "Bilgi")
        for s in (self.alarm_kotu, self.alarm_dikkat, self.alarm_bilgi):
            s.clicked.connect(self.alarm_istendi)
            h.addWidget(s)
        h.addSpacing(10)
        h.addWidget(self._ayirici(olcu("bant_px")))
        h.addSpacing(16)

        # Saat iki satır: saat ve tarih (tek satır bandı şişiriyordu).
        zaman = QVBoxLayout()
        zaman.setSpacing(1)
        zaman.addStretch(1)
        self.saat = etiket("", "bantDeger", mono=True)
        self.saat.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.tarih = etiket("", "bantIkincil", mono=True)
        self.tarih.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        zaman.addWidget(self.saat)
        zaman.addWidget(self.tarih)
        zaman.addStretch(1)
        zaman_kutu = QWidget()
        zaman_kutu.setLayout(zaman)
        h.addWidget(zaman_kutu)

    @staticmethod
    def _ayirici(bant_px: int) -> QFrame:
        a = QFrame()
        a.setObjectName("bantAyirici")
        a.setFixedSize(1, bant_px - 28)
        return a

    def alarm_goster(self, kotu: int, dikkat: int, bilgi: int) -> None:
        self.alarm_kotu.deger_ver(kotu)
        self.alarm_dikkat.deger_ver(dikkat)
        self.alarm_bilgi.deger_ver(bilgi)


class AltGezinti(QFrame):
    """Alt çubuk: solda sayfa düğmeleri (ikon + etiket), sağda eylem bölgesi.

    Seçili sayfanın düğmesi açık mavi zeminli ve mavi alt çizgili. Eylem
    bölgesine sayfaların kendi düğmeleri konur (`Sayfa.eylemler`); yalnız
    açık sayfanınkiler görünür.
    """

    secildi = Signal(str)

    def __init__(self, hmi_cfg: Mapping[str, Any], parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setObjectName("gezinti")
        self.setFixedHeight(int(ayarlar.al(hmi_cfg, "olcu.gezinti_px")))
        self._h = QHBoxLayout(self)
        self._h.setContentsMargins(8, 0, 12, 0)
        self._h.setSpacing(2)
        self._grup = QButtonGroup(self)
        self._grup.setExclusive(True)
        self._tuslar: dict[str, QToolButton] = {}
        self._eylemler: dict[str, tuple[QAbstractButton, ...]] = {}
        self._h.addStretch(1)

        self.eylem_bolgesi = QFrame()
        self.eylem_bolgesi.setObjectName("eylemBolgesi")
        eh = QHBoxLayout(self.eylem_bolgesi)
        eh.setContentsMargins(0, 0, 0, 0)
        eh.setSpacing(10)
        self._eylem_yerlesimi = eh
        self._h.addWidget(self.eylem_bolgesi)
        self._tus_sirasi = 0

    def sayfa_ekle(self, sayfa: Sayfa, normal_renk: str, secili_renk: str, ikon_px: int) -> None:
        tus = QToolButton()
        tus.setObjectName("gezintiTus")
        tus.setText(sayfa.baslik)
        tus.setCheckable(True)
        tus.setToolButtonStyle(Qt.ToolButtonTextUnderIcon)
        tus.setFocusPolicy(Qt.NoFocus)
        tus.setAccessibleName(f"{sayfa.baslik} sayfası")
        ikon = QIcon()
        ikon.addPixmap(ikon_pixmap(sayfa.ikon, normal_renk, ikon_px), QIcon.Normal, QIcon.Off)
        ikon.addPixmap(ikon_pixmap(sayfa.ikon, secili_renk, ikon_px), QIcon.Normal, QIcon.On)
        tus.setIcon(ikon)
        tus.setIconSize(QSize(ikon_px, ikon_px))
        tus.setMinimumWidth(104)
        tus.setFixedHeight(self.height())
        tus.clicked.connect(lambda _=False, a=sayfa.anahtar: self.secildi.emit(a))
        self._grup.addButton(tus)
        # Düğmeler eylem bölgesinden ÖNCE, soldan sağa sırayla: iki ucu
        # (germe + bölge) sonda bırakmak için araya eklenir.
        self._h.insertWidget(self._tus_sirasi, tus)
        self._tus_sirasi += 1
        self._tuslar[sayfa.anahtar] = tus
        self._eylemler[sayfa.anahtar] = sayfa.eylemler
        for e in sayfa.eylemler:
            self._eylem_yerlesimi.addWidget(e)
            e.hide()

    def sec(self, anahtar: str) -> None:
        for ad, tus in self._tuslar.items():
            tus.setChecked(ad == anahtar)
        for ad, eylemler in self._eylemler.items():
            for e in eylemler:
                e.setVisible(ad == anahtar)
        self.eylem_bolgesi.setVisible(bool(self._eylemler.get(anahtar)))

    def anahtarlar(self) -> list[str]:
        return list(self._tuslar)

    def tus(self, anahtar: str) -> QToolButton:
        return self._tuslar[anahtar]


class SayfaYigini(QStackedWidget):
    """Sayfaları anahtarla tutar; gizli sayfa yeniden çizilmez (Qt yığını)."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._sayfalar: dict[str, Sayfa] = {}

    def ekle(self, sayfa: Sayfa) -> None:
        if sayfa.anahtar in self._sayfalar:
            raise ValueError(f"sayfa iki kez eklendi: {sayfa.anahtar}")
        self._sayfalar[sayfa.anahtar] = sayfa
        self.addWidget(sayfa)

    def sec(self, anahtar: str) -> Sayfa:
        sayfa = self._sayfalar[anahtar]
        self.setCurrentWidget(sayfa)
        sayfa.goruldu()
        return sayfa

    def sayfa(self, anahtar: str) -> Sayfa:
        return self._sayfalar[anahtar]

    def acik(self) -> Optional[str]:
        w = self.currentWidget()
        return w.anahtar if isinstance(w, Sayfa) else None
