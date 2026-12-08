"""Sentetik görüntü bozunumları — dedektörün nerede koptuğunu ÖLÇMEK için.

**BU MODÜL ÜRETİM YOLUNDA KOŞMAZ.** `app/measure_robustness.py` dışında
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
BRIGHTNESS_GRADIENT = "brightness_gradient"
# Gamanın iki yönü AYRI süpürülür: tek listede karışsalardı "ilk kopmada
# dur" mantığı anlamını yitirirdi — karartma dayanırken aydınlatma
# kopuyor ve tek bir kopma noktası ikisini birden anlatamaz (ölçüldü).
GAMMA_DARKEN = "gamma_darken"
GAMMA_BRIGHTEN = "gamma_brighten"
GLARE = "glare"
GAUSSIAN_NOISE = "gaussian_noise"
OCCLUSION = "occlusion"
FRAMING_SHIFT = "framing_shift"
# Gerçek kameranın üç tipik kusuru (Faz 20). İlk üçü simülasyonda hiç yoktu:
# PyBullet keskin, sıkıştırmasız ve bükülmesiz görüntü verir.
BLUR = "blur"
JPEG_COMPRESSION = "jpeg_compression"
# Mercek bükülmesi İKİ AYRI soru: (1) bükülme var ve dedektör bilmiyor =
# kalibrasyon yapılmamış ya da bozulmuş; (2) bükülme var ve kalibrasyon onu
# biliyor = olağan çalışma. Görüntü ikisinde de aynı, fark dedektöre verilen
# iç parametrelerde (app/measure_robustness.py).
LENS_DISTORTION = "lens_distortion"
LENS_DISTORTION_CALIBRATED = "lens_distortion_calibrated"

# Görüntü alanında uygulananlar. Kadraj kayması BURADA YOKTUR ve olmamalı:
# o, parçanın dünyadaki yerini değiştirir, pikselleri değil (aşağıdaki nota
# bakınız).
IMAGE_DEGRADATIONS = (
    BRIGHTNESS_GRADIENT,
    GAMMA_DARKEN,
    GAMMA_BRIGHTEN,
    GLARE,
    GAUSSIAN_NOISE,
    OCCLUSION,
    BLUR,
    JPEG_COMPRESSION,
    LENS_DISTORTION,
    LENS_DISTORTION_CALIBRATED,
)


def apply(
    image: np.ndarray, name: str, severity: float, intrinsics_of=None
) -> np.ndarray:
    """Kareye bir bozunum uygular ve YENİ dizi döndürür.

    ic_parametreler yalnız mercek bükülmesi için kullanılır: bükülme, kameranın
    odak uzaklığına göre tanımlıdır.

    Girdiyi yerinde değiştirmemek kasıtlı: aynı kare birden çok şiddette
    denenecek ve bozunum birikirse süpürme anlamını yitirir.
    """
    if name == BRIGHTNESS_GRADIENT:
        return brightness_gradient(image, severity)
    if name in (GAMMA_DARKEN, GAMMA_BRIGHTEN):
        return gamma(image, severity)
    if name == GLARE:
        return glare(image, severity)
    if name == GAUSSIAN_NOISE:
        return gaussian_noise(image, severity)
    if name == OCCLUSION:
        return occlusion(image, severity)
    if name == BLUR:
        return blur(image, severity)
    if name == JPEG_COMPRESSION:
        return jpeg_compression(image, severity)
    if name in (LENS_DISTORTION, LENS_DISTORTION_CALIBRATED):
        return lens_distortion(image, severity, intrinsics_of)
    raise ValueError(f"unknown degradation: {name}")


def brightness_gradient(image: np.ndarray, severity: float) -> np.ndarray:
    """Tek yönlü aydınlatma: soldan sağa doğrusal olarak kararan kare.

    siddet: en karanlık kenarda kalan parlaklık ORANI kadar düşüş
            (0.0 = değişiklik yok, 0.6 = sağ kenar %60 karanlık).

    BUGÜNKÜ SAVUNMA YOK ve sebebi ölçülebilir: dedektör yüzey parlaklığını
    maskenin TAMAMINDAN tek bir sayı olarak alıyor (75. persentil,
    `_yuzey_parlakligi`). Plakanın karanlık ucu o tek eşiğin altına düşerse
    topluca "leke" olur; aydınlık ucundaki gerçek delik ise eşiğin üstünde
    kalıp kaybolur.
    """
    height, width = image.shape[:2]
    ramp = 1.0 - severity * (np.arange(width, dtype=np.float32) / max(width - 1, 1))
    factor = np.repeat(ramp[np.newaxis, :], height, axis=0)
    if image.ndim == 3:
        factor = factor[:, :, np.newaxis]
    return np.clip(image.astype(np.float32) * factor, 0, 255).astype(np.uint8)


def gamma(image: np.ndarray, severity: float) -> np.ndarray:
    """Ortam ışığı değişimi. siddet = gama üssü (1.0 = değişiklik yok).

    >1 kareyi karartır, <1 aydınlatır. Dedektörün eşikleri ORANSAL olduğu
    için (blob_threshold_ratio, empty_brightness_ratio) buna dayanması BEKLENİYORDU.

    ÖLÇÜM BEKLENTİYİ YALANLADI ve asimetrik çıktı (§3 dayanıklılık
    tablosu): karartma 4.0'a kadar kopmuyor, AYDINLATMA 0.6'da kopuyor.
    PR 2'den sonra belirti değişti — delik kaybolmuyor, doygunlukta yanlış
    leke çıkıyor (2026-09-22). Gerçek hücrede "ışığı biraz artırdık" en
    olası müdahale olduğu için kopan yön tam da pahalı olan yön.
    """
    if severity <= 0.0:
        raise ValueError("gamma must be greater than zero")
    scaled_image = image.astype(np.float32) / 255.0
    return np.clip((scaled_image ** severity) * 255.0, 0, 255).astype(np.uint8)


def glare(image: np.ndarray, severity: float) -> np.ndarray:
    """Metal yüzeyden yansıyan parlak leke (specular).

    siddet: tepe noktasında eklenen parlaklık (gri seviye).

    Kare merkezine konur çünkü orası plakanın durduğu yerdir; kenara
    konsaydı ölçüm çoğu turda hiçbir şeye denk gelmezdi. Yarıçap görüntü
    yüksekliğinin altıda biri — delik çapının birkaç katı, yani bir deliği
    yutacak ama plakayı yutmayacak büyüklük.
    """
    height, width = image.shape[:2]
    radius = height / 6.0
    ys, xs = np.mgrid[0:height, 0:width]
    distance_sq = (xs - width / 2.0) ** 2 + (ys - height / 2.0) ** 2
    blob = severity * np.exp(-distance_sq / (2.0 * radius * radius))
    blob = blob.astype(np.float32)
    if image.ndim == 3:
        blob = blob[:, :, np.newaxis]
    return np.clip(image.astype(np.float32) + blob, 0, 255).astype(np.uint8)


def gaussian_noise(image: np.ndarray, severity: float, seed: int = 0) -> np.ndarray:
    """Sensör gürültüsü. siddet = standart sapma (gri seviye).

    Tohum SABİT: aynı şiddet aynı gürültüyü üretsin ki süpürme
    tekrarlanabilir olsun. Rastgele tohum, kopma noktasını koşudan koşuya
    oynatır ve sayı karşılaştırılamaz hâle gelir.

    Dedektörde hiçbir ön işleme YOK — `GaussianBlur` ya da `morphologyEx`
    aramak sıfır sonuç veriyor. Yani gürültüye karşı tek savunma alan ve
    solidity süzgeçleridir.
    """
    generator = np.random.default_rng(seed)
    noise = generator.normal(0.0, severity, size=image.shape).astype(np.float32)
    return np.clip(image.astype(np.float32) + noise, 0, 255).astype(np.uint8)


def occlusion(image: np.ndarray, severity: float) -> np.ndarray:
    """Kolun gölgesi ya da üstünden geçen bir nesne: koyu dikdörtgen.

    siddet: karenin KISA kenarının bu oranı kadar kenarı olan kare bir
            örtü (0.0 = yok, 0.5 = kısa kenarın yarısı).

    Merkezin biraz solunda durur: tam merkezde olsaydı simetrik plakada
    her deliği eşit örter ve "hangi delik kayboldu" sorusu anlamsızlaşırdı.
    """
    if severity <= 0.0:
        return image.copy()
    height, width = image.shape[:2]
    edge = int(round(min(height, width) * severity))
    if edge <= 0:
        return image.copy()
    center_x = int(width * 0.40)
    center_y = height // 2
    left_side = max(0, center_x - edge // 2)
    upper = max(0, center_y - edge // 2)
    distorted = image.copy()
    distorted[upper : upper + edge, left_side : left_side + edge] = 0
    return distorted


def blur(image: np.ndarray, severity: float) -> np.ndarray:
    """Odak kayması / hareket yumuşaması. siddet = Gauss çekirdeğinin sigması (piksel).

    0 = değişiklik yok. Delik kenarlarını yumuşatır; leke eşiği kenar
    pikselleri üzerinde kurulu olduğu için ölçülen çap ve merkez oynayabilir.
    """
    if severity <= 0.0:
        return image.copy()
    return cv2.GaussianBlur(image, (0, 0), float(severity))


def jpeg_compression(image: np.ndarray, severity: float) -> np.ndarray:
    """Telefonun JPEG sıkıştırması. siddet = kalite kaybı (0-95); kalite = 100 - siddet.

    0 = değişiklik yok (JPEG'e hiç girmez). Yüksek kayıpta 8x8 blok izleri ve
    kenar çevresinde halka kalıntısı çıkar.
    """
    if severity <= 0.0:
        return image.copy()
    quality = int(round(100.0 - min(severity, 95.0)))
    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise ValueError("jpeg encoding failed")
    return cv2.imdecode(encoded, cv2.IMREAD_UNCHANGED)


def lens_distortion(image: np.ndarray, severity: float, intrinsics_of=None) -> np.ndarray:
    """Fıçı (barrel) tipi radyal bükülme. siddet = -k1 (OpenCV modelinde k1 negatif).

    0 = değişiklik yok. Telefon kameralarında tipik değerler 0.05-0.3
    arasındadır. Çıktının her pikseli için bükülmüş koordinattan İDEAL görüntüye
    bakılır (cv2.undistortPoints), yani sonuç OpenCV'nin projeksiyon modeliyle
    BİREBİR tutarlıdır: aynı k1 dedektöre verilirse bükülme tam geri alınır.
    """
    if severity == 0.0:
        return image.copy()
    height, width = image.shape[:2]
    if intrinsics_of is not None:
        matrix = intrinsics_of.matrix()
    else:
        focal = float(width)
        matrix = np.array(
            [[focal, 0.0, width / 2.0], [0.0, focal, height / 2.0], [0.0, 0.0, 1.0]]
        )
    coefficients = np.array([-float(severity), 0.0, 0.0, 0.0, 0.0])
    xs, ys = np.meshgrid(np.arange(width), np.arange(height))
    distorted = np.stack([xs, ys], axis=-1).reshape(-1, 1, 2).astype(np.float64)
    ideal = cv2.undistortPoints(distorted, matrix, coefficients, P=matrix)
    remap_table = ideal.reshape(height, width, 2).astype(np.float32)
    return cv2.remap(
        image, remap_table[..., 0], remap_table[..., 1], cv2.INTER_LINEAR,
        # Fıçı bükülmesinde köşeler kareden DIŞARIDAKİ içeriğe bakar. Siyah
        # doldurmak (ilk deneme) köşede koyu bir leke üretiyor ve dedektör onu
        # delik sanıyordu — gerçek bir kamerada o köşe zaten sensörün
        # gördüğü içeriktir, siyah değil. Kenar pikselini uzatmak daha dürüst.
        borderMode=cv2.BORDER_REPLICATE,
    )
