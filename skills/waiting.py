"""Hareketin bitmesini bekleyen tek yer.

Bu modül Faz 11'in ilk adımıdır ve tek işi bir AYRIM'dır: aynı iki bekleme
kalıbı depoda dört ayrı yerde kopyalanmıştı —

    skills/motion.py  git() içindeki yoklama döngüsü
    skills/motion.py  _bekle (temas beklemesi)
    skills/scan.py   baslangic_durusuna_don() içindeki yoklama döngüsü
    skills/scan.py   _bekle (poz sonrası duruluma beklemesi)

Dördü de `while not kol.bitti_mi(): pass` biçimindeydi. Operatörün durdurma
tuşunun çalışması için yoklamanın bu döngülerin İÇİNE girmesi gerekiyor
(PROJE.md §10, Faz 11); dört kopyaya dört kez girseydi biri unutulduğunda kol
o hareketin ortasında durdurulamaz olurdu ve bunu hiçbir test yakalamazdı.

Kapı (skills/gate.py) buraya TEK NOKTADAN takılıdır. Kapısız hücrede
`OtomatikKapi` daima DEVAM döner; o yolda davranış kapı eklenmeden önceki
hâliyle birebir aynıdır.

Bekleme neden sürücünün zaman tabanında: simülasyon gerçek zamansız koşabilir,
`time.sleep()` orada ya saatlerce beklemek ya hiç beklememek olurdu.
"""

from __future__ import annotations

from skills.cell import Cell
from skills.gate import Decision


def wait_for_motion(cell: Cell) -> Decision:
    """Son verilen hareket komutu bitene kadar yoklar.

    DÖNÜŞ DEĞERİ hareketin nasıl bittiğini söyler:

        DEVAM    hareket kendiliğinden bitti (varıldı, zaman aşımı ya da hata)
        DURAKLA  operatör duraklattı — **kol durduruldu**, hareket yarıda
        DURDUR   operatör durdurdu    — **kol durduruldu**, hareket yarıda

    `bitti_mi()` "hedefe varıldı" demez, "hareket bitti" der; varılıp
    varılmadığını çağıran taraf `durum_al()` ile ayırt eder (driver/base.py).
    Bu fonksiyon o ayrımı YAPMAZ, yalnız bekler.

    KOLU BURADA DURDURUYORUZ, çağıranda değil: operatör tuşa bastığında kolun
    durması ile çağıranın kararı arasına hiçbir gecikme girmemeli. Kalan yolun
    ne olacağı (yeniden komutlanacak mı, hata mı sayılacak) çağıranın işidir.

    SurucuHatasi yutulmaz: çağıranların üçü de onu ayrı ayrı karşılıyor ve
    farklı şeyler yapıyor (biri sebep döndürüyor, biri uyarı yazıp False
    dönüyor). Burada yakalamak o farkı silerdi.
    """
    while not cell.arm.is_done():
        decision = cell.gate.poll()
        if decision is not Decision.CONTINUE:
            cell.arm.stop()
            return decision
    return Decision.CONTINUE


def wait_duration(cell: Cell, duration_s: float) -> Decision:
    """Sürücünün kendi zaman tabanında verilen kadar bekler.

    Dönüş değeri `hareket_bitene_kadar` ile aynı anlamdadır. Beklemenin
    kesilebilmesi şart: temas beklemesi sırasında uç plakanın içindedir ve
    operatörün o anı beklemek zorunda kalması, durdurma tuşunun anlamını
    kaybettiği tek an olurdu.

    `bitti_mi()` çağrısı bu döngüde bir yoklama değil, simülasyonu ilerleten
    şeydir: çağrılmazsa sim zamanı hiç akmaz ve döngü sonsuza kadar döner.
    Gerçek sürücüde zararsızdır (hareket yoksa derhâl True döner).
    """
    start_s = cell.arm.get_state().timestamp_s
    while cell.arm.get_state().timestamp_s - start_s < duration_s:
        cell.arm.is_done()
        decision = cell.gate.poll()
        if decision is not Decision.CONTINUE:
            cell.arm.stop()
            return decision
    return Decision.CONTINUE
