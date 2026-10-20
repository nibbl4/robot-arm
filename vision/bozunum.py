"""Sentetik görüntü bozunumları — dedektörün nerede koptuğunu ÖLÇMEK için.

**BU MODÜL ÜRETİM YOLUNDA KOŞMAZ.** `app/dayaniklilik_olcum.py` dışında
kimse çağırmaz; dedektör ve yetenek katmanı varlığından habersizdir. Burada
durmasının sebebi test edilebilir olması: fonksiyonlar saf, girdi bir dizi
çıktı bir dizi, simülatör gerekmiyor.

NEDEN GEREKLİ (PROJE.md §3, Faz 15): bugünkü bütün eşikler PyBullet'ın
gürültüsüz, gölgesiz, tek parçalı sahnesine göre ayarlı. Gerçek kamera
geldiğinde hangi sürprizin çıkacağını **önceden** bilmek, o gün "kalibrasyon
mu yanlış, mercek mi kötü, kod mu eksik" sorusunu aynı anda sormaktan
ucuzdur.

BOZUNUMLAR DÜZELTİLMEZ, ÖLÇÜLÜR. Hangisinin düzeltileceği ayrı ve sonraki
bir karardır; ölçmeden düzeltmek, simülasyonda kazanıp gerçekte kaybetmektir.
"""

from __future__ import annotations

import numpy as np

# Bozunum adları — ayar dosyası, ölçüm çıktısı ve testler aynı sabiti kullanır.
PARLAKLIK_GRADYANI = "parlaklik_gradyani"
# Gamanın iki yönü AYRI süpürülür: tek listede karışsalardı "ilk kopmada
# dur" mantığı anlamını yitirirdi — karartma dayanırken aydınlatma
# kopuyor ve tek bir kopma noktası ikisini birden anlatamaz (ölçüldü).
GAMA_KARARTMA = "gama_karartma"
GAMA_AYDINLATMA = "gama_aydinlatma"
PARLAMA = "parlama"
GAUSS_GURULTUSU = "gauss_gurultusu"
ORTUSME = "ortusme"
KADRAJ_KAYMASI = "kadraj_kaymasi"

# Görüntü alanında uygulananlar. Kadraj kayması BURADA YOKTUR ve olmamalı:
# o, parçanın dünyadaki yerini değiştirir, pikselleri değil (aşağıdaki nota
# bakınız).
GORUNTU_BOZUNUMLARI = (
    PARLAKLIK_GRADYANI,
    GAMA_KARARTMA,
    GAMA_AYDINLATMA,
    PARLAMA,
    GAUSS_GURULTUSU,
    ORTUSME,
)


def uygula(goruntu: np.ndarray, ad: str, siddet: float) -> np.ndarray:
    """Kareye bir bozunum uygular ve YENİ dizi döndürür.

    Girdiyi yerinde değiştirmemek kasıtlı: aynı kare birden çok şiddette
    denenecek ve bozunum birikirse süpürme anlamını yitirir.
    """
    if ad == PARLAKLIK_GRADYANI:
        return parlaklik_gradyani(goruntu, siddet)
    if ad in (GAMA_KARARTMA, GAMA_AYDINLATMA):
        return gama(goruntu, siddet)
    if ad == PARLAMA:
        return parlama(goruntu, siddet)
    if ad == GAUSS_GURULTUSU:
        return gauss_gurultusu(goruntu, siddet)
    if ad == ORTUSME:
        return ortusme(goruntu, siddet)
    raise ValueError(f"bilinmeyen bozunum: {ad}")


def parlaklik_gradyani(goruntu: np.ndarray, siddet: float) -> np.ndarray:
    """Tek yönlü aydınlatma: soldan sağa doğrusal olarak kararan kare.

    siddet: en karanlık kenarda kalan parlaklık ORANI kadar düşüş
            (0.0 = değişiklik yok, 0.6 = sağ kenar %60 karanlık).

    BUGÜNKÜ SAVUNMA YOK ve sebebi ölçülebilir: dedektör yüzey parlaklığını
    maskenin TAMAMINDAN tek bir sayı olarak alıyor (75. persentil,
    `_yuzey_parlakligi`). Plakanın karanlık ucu o tek eşiğin altına düşerse
    topluca "leke" olur; aydınlık ucundaki gerçek delik ise eşiğin üstünde
    kalıp kaybolur.
    """
    yukseklik, genislik = goruntu.shape[:2]
    ramp = 1.0 - siddet * (np.arange(genislik, dtype=np.float32) / max(genislik - 1, 1))
    carpan = np.repeat(ramp[np.newaxis, :], yukseklik, axis=0)
    if goruntu.ndim == 3:
        carpan = carpan[:, :, np.newaxis]
    return np.clip(goruntu.astype(np.float32) * carpan, 0, 255).astype(np.uint8)


def gama(goruntu: np.ndarray, siddet: float) -> np.ndarray:
    """Ortam ışığı değişimi. siddet = gama üssü (1.0 = değişiklik yok).

    >1 kareyi karartır, <1 aydınlatır. Dedektörün eşikleri ORANSAL olduğu
    için (leke_esik_orani, bos_parlaklik_orani) buna dayanması BEKLENİYORDU.

    ÖLÇÜM BEKLENTİYİ YALANLADI ve asimetrik çıktı (§3 dayanıklılık
    tablosu): karartma 4.0'a kadar kopmuyor, AYDINLATMA 0.6'da kopuyor.
    PR 2'den sonra belirti değişti — delik kaybolmuyor, doygunlukta yanlış
    leke çıkıyor (2026-09-22). Gerçek hücrede "ışığı biraz artırdık" en
    olası müdahale olduğu için kopan yön tam da pahalı olan yön.
    """
    if siddet <= 0.0:
        raise ValueError("gama sifirdan buyuk olmali")
    olcekli = goruntu.astype(np.float32) / 255.0
    return np.clip((olcekli ** siddet) * 255.0, 0, 255).astype(np.uint8)


def parlama(goruntu: np.ndarray, siddet: float) -> np.ndarray:
    """Metal yüzeyden yansıyan parlak leke (specular).

    siddet: tepe noktasında eklenen parlaklık (gri seviye).

    Kare merkezine konur çünkü orası plakanın durduğu yerdir; kenara
    konsaydı ölçüm çoğu turda hiçbir şeye denk gelmezdi. Yarıçap görüntü
    yüksekliğinin altıda biri — delik çapının birkaç katı, yani bir deliği
    yutacak ama plakayı yutmayacak büyüklük.
    """
    yukseklik, genislik = goruntu.shape[:2]
    yaricap = yukseklik / 6.0
    ys, xs = np.mgrid[0:yukseklik, 0:genislik]
    uzaklik_kare = (xs - genislik / 2.0) ** 2 + (ys - yukseklik / 2.0) ** 2
    leke = siddet * np.exp(-uzaklik_kare / (2.0 * yaricap * yaricap))
    leke = leke.astype(np.float32)
    if goruntu.ndim == 3:
        leke = leke[:, :, np.newaxis]
    return np.clip(goruntu.astype(np.float32) + leke, 0, 255).astype(np.uint8)


def gauss_gurultusu(goruntu: np.ndarray, siddet: float, tohum: int = 0) -> np.ndarray:
    """Sensör gürültüsü. siddet = standart sapma (gri seviye).

    Tohum SABİT: aynı şiddet aynı gürültüyü üretsin ki süpürme
    tekrarlanabilir olsun. Rastgele tohum, kopma noktasını koşudan koşuya
    oynatır ve sayı karşılaştırılamaz hâle gelir.

    Dedektörde hiçbir ön işleme YOK — `GaussianBlur` ya da `morphologyEx`
    aramak sıfır sonuç veriyor. Yani gürültüye karşı tek savunma alan ve
    solidity süzgeçleridir.
    """
    uretec = np.random.default_rng(tohum)
    gurultu = uretec.normal(0.0, siddet, size=goruntu.shape).astype(np.float32)
    return np.clip(goruntu.astype(np.float32) + gurultu, 0, 255).astype(np.uint8)


def ortusme(goruntu: np.ndarray, siddet: float) -> np.ndarray:
    """Kolun gölgesi ya da üstünden geçen bir nesne: koyu dikdörtgen.

    siddet: karenin KISA kenarının bu oranı kadar kenarı olan kare bir
            örtü (0.0 = yok, 0.5 = kısa kenarın yarısı).

    Merkezin biraz solunda durur: tam merkezde olsaydı simetrik plakada
    her deliği eşit örter ve "hangi delik kayboldu" sorusu anlamsızlaşırdı.
    """
    if siddet <= 0.0:
        return goruntu.copy()
    yukseklik, genislik = goruntu.shape[:2]
    kenar = int(round(min(yukseklik, genislik) * siddet))
    if kenar <= 0:
        return goruntu.copy()
    merkez_x = int(genislik * 0.40)
    merkez_y = yukseklik // 2
    sol = max(0, merkez_x - kenar // 2)
    ust = max(0, merkez_y - kenar // 2)
    bozuk = goruntu.copy()
    bozuk[ust : ust + kenar, sol : sol + kenar] = 0
    return bozuk
