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

import cv2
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
# Gerçek kameranın üç tipik kusuru (Faz 20). İlk üçü simülasyonda hiç yoktu:
# PyBullet keskin, sıkıştırmasız ve bükülmesiz görüntü verir.
BULANIKLIK = "bulaniklik"
JPEG_SIKISTIRMA = "jpeg_sikistirma"
# Mercek bükülmesi İKİ AYRI soru: (1) bükülme var ve dedektör bilmiyor =
# kalibrasyon yapılmamış ya da bozulmuş; (2) bükülme var ve kalibrasyon onu
# biliyor = olağan çalışma. Görüntü ikisinde de aynı, fark dedektöre verilen
# iç parametrelerde (app/dayaniklilik_olcum.py).
MERCEK_BUKULMESI = "mercek_bukulmesi"
MERCEK_BUKULMESI_KALIBRELI = "mercek_bukulmesi_kalibreli"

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
    BULANIKLIK,
    JPEG_SIKISTIRMA,
    MERCEK_BUKULMESI,
    MERCEK_BUKULMESI_KALIBRELI,
)


def uygula(
    goruntu: np.ndarray, ad: str, siddet: float, ic_parametreler=None
) -> np.ndarray:
    """Kareye bir bozunum uygular ve YENİ dizi döndürür.

    ic_parametreler yalnız mercek bükülmesi için kullanılır: bükülme, kameranın
    odak uzaklığına göre tanımlıdır.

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
    if ad == BULANIKLIK:
        return bulaniklik(goruntu, siddet)
    if ad == JPEG_SIKISTIRMA:
        return jpeg_sikistirma(goruntu, siddet)
    if ad in (MERCEK_BUKULMESI, MERCEK_BUKULMESI_KALIBRELI):
        return mercek_bukulmesi(goruntu, siddet, ic_parametreler)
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


def bulaniklik(goruntu: np.ndarray, siddet: float) -> np.ndarray:
    """Odak kayması / hareket yumuşaması. siddet = Gauss çekirdeğinin sigması (piksel).

    0 = değişiklik yok. Delik kenarlarını yumuşatır; leke eşiği kenar
    pikselleri üzerinde kurulu olduğu için ölçülen çap ve merkez oynayabilir.
    """
    if siddet <= 0.0:
        return goruntu.copy()
    return cv2.GaussianBlur(goruntu, (0, 0), float(siddet))


def jpeg_sikistirma(goruntu: np.ndarray, siddet: float) -> np.ndarray:
    """Telefonun JPEG sıkıştırması. siddet = kalite kaybı (0-95); kalite = 100 - siddet.

    0 = değişiklik yok (JPEG'e hiç girmez). Yüksek kayıpta 8x8 blok izleri ve
    kenar çevresinde halka kalıntısı çıkar.
    """
    if siddet <= 0.0:
        return goruntu.copy()
    kalite = int(round(100.0 - min(siddet, 95.0)))
    tamam, kodlu = cv2.imencode(".jpg", goruntu, [cv2.IMWRITE_JPEG_QUALITY, kalite])
    if not tamam:
        raise ValueError("jpeg kodlanamadi")
    return cv2.imdecode(kodlu, cv2.IMREAD_UNCHANGED)


def mercek_bukulmesi(goruntu: np.ndarray, siddet: float, ic_parametreler=None) -> np.ndarray:
    """Fıçı (barrel) tipi radyal bükülme. siddet = -k1 (OpenCV modelinde k1 negatif).

    0 = değişiklik yok. Telefon kameralarında tipik değerler 0.05-0.3
    arasındadır. Çıktının her pikseli için bükülmüş koordinattan İDEAL görüntüye
    bakılır (cv2.undistortPoints), yani sonuç OpenCV'nin projeksiyon modeliyle
    BİREBİR tutarlıdır: aynı k1 dedektöre verilirse bükülme tam geri alınır.
    """
    if siddet == 0.0:
        return goruntu.copy()
    yukseklik, genislik = goruntu.shape[:2]
    if ic_parametreler is not None:
        matris = ic_parametreler.matris()
    else:
        odak = float(genislik)
        matris = np.array(
            [[odak, 0.0, genislik / 2.0], [0.0, odak, yukseklik / 2.0], [0.0, 0.0, 1.0]]
        )
    katsayilar = np.array([-float(siddet), 0.0, 0.0, 0.0, 0.0])
    xs, ys = np.meshgrid(np.arange(genislik), np.arange(yukseklik))
    bozuk = np.stack([xs, ys], axis=-1).reshape(-1, 1, 2).astype(np.float64)
    ideal = cv2.undistortPoints(bozuk, matris, katsayilar, P=matris)
    harita = ideal.reshape(yukseklik, genislik, 2).astype(np.float32)
    return cv2.remap(
        goruntu, harita[..., 0], harita[..., 1], cv2.INTER_LINEAR,
        # Fıçı bükülmesinde köşeler kareden DIŞARIDAKİ içeriğe bakar. Siyah
        # doldurmak (ilk deneme) köşede koyu bir leke üretiyor ve dedektör onu
        # delik sanıyordu — gerçek bir kamerada o köşe zaten sensörün
        # gördüğü içeriktir, siyah değil. Kenar pikselini uzatmak daha dürüst.
        borderMode=cv2.BORDER_REPLICATE,
    )
