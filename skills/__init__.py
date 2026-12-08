"""Yetenek katmanı — uygulama ile kinematik arasındaki kelime dağarcığı.

PROJE.md §4'teki katman şemasının ortasıdır:

    Uygulama mantığı (senaryo tarifleri)
             ↓
    >>> Yetenek katmanı (git, tara, dokun) <<<
             ↓
    Kinematik ve planlama
             ↓
    ───── donanım bağımsızlık sınırı ─────

Uygulama kodu bu katmandan sonra sürücüyü HİÇ görmez. "Poza git, bekle,
durumu yokla, hata varsa ne yap" döngüsü buraya kapanır; senaryo yalnız
"tara, sonra her hedefe dokun" der.

**Her yetenek kendi hata yönetimini barındırır** (§4). Hiçbiri istisna
fırlatmaz; sonuç nesnesi döner. Sebebi budur: tek bir deliğin başarısızlığı
bütün çevrimi düşürmemeli — sanayide olağan olan şey, deliği atlayıp saymak
ve devam etmektir.
"""
