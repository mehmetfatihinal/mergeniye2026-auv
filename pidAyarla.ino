//PID çıkışını ±sinir aralığında tutar (kütüphanedeki limit parametresi yalnızca integrali sınırlıyor)
int pidCikisSinirla(int deger, int sinir)
{
  if(deger > sinir)  return sinir;
  if(deger < -sinir) return -sinir;
  return deger;
}

void pidAyarla()
{
  //EULER VERİLERİNİN ALINMASI
  X_Acisi = Veri_Kontrol.Euler_X(); //Yunuslama Verisi - Pitch
  Y_Acisi = Veri_Kontrol.Euler_Y(); //Yatış Verisi - Roll

  //PUSULA FİLTRESİ (ayarlar MERGENIYE.ino'da): ham yön, üstel kayan ortalamadan geçirilir —
  //derinlik kalibrasyonundaki çok-örnek ortalamanın akış hâli. Fark, Koord_A_Data ile EN KISA
  //AÇI üzerinden alınır ki 0↔360 sarmalamasında (örn. 359°→1°) düz ortalama gibi 180'e
  //savrulmasın. Sonuç Z_Acisi'ye yazılır: AB/görev pusula sıfırlaması (sifirlama = Z_Acisi)
  //dahil tüm tüketiciler filtreli değeri kullanır, referans tutarlı kalır.
  float ham_pusula = Veri_Kontrol.Euler_Z(); //Pusula Verisi - Heading
  Z_Acisi_ham = ham_pusula; //teşhis için saklanır (ekrandaGoster): filtre gecikmesi = ham - Z_Acisi
  if(pusula_filtreli < 0)
  {
    pusula_filtreli = ham_pusula; //ilk örnek: filtre ham değerle başlatılır
  }
  else
  {
    float pusula_fark = Veri_Kontrol.Koord_A_Data(pusula_filtreli, ham_pusula);
    pusula_filtreli += pusula_filtre_katsayi * pusula_fark;
    while(pusula_filtreli >= 360) pusula_filtreli -= 360;
    while(pusula_filtreli < 0)   pusula_filtreli += 360;
  }
  Z_Acisi = pusula_filtreli;

  //GYRO VERİLERİNİN ALINMASI
  Gyro_X = Veri_Kontrol.GYRO_X();      //Yatış Verisi - Roll
  Gyro_Y = Veri_Kontrol.GYRO_Y() * -1; //Yunuslama Verisi - Pitch
  Gyro_Z = Veri_Kontrol.GYRO_Z() * -1; //Sapma Verisi - Yaw

  PID_yunuslama = (hedef_yunuslama - X_Acisi) * 8;
  PID_yatis     = (hedef_yatis     - Y_Acisi) * 8;

  //MANUEL DİKEY MOD (gamepad/H+/H-): elle dalış-çıkış sırasında derinlik hedefi ölçülen derinliği izler;
  //böylece derinlik PID'i harekete direnmez, komut bitince araç o anki derinlikte sabitlenir (depth hold)
  //Alt sınır 0: yüzeyde/dalga arasında sensör eksi okuyabilir; eksi hedef donarsa batış motorları
  //araç yüzeydeyken durmaksızın yukarı iterdi
  if(yukari_komut != 0 || asagi_komut != 0)
  {
    hedef_derinlik = (kalibre_derinlik > 0) ? kalibre_derinlik : 0;
  }

  PID_derinlik  = hedef_derinlik;

  //PUSULA: sifirlama (AB komutu anındaki yön) ham açıdan düşülür, sonuç 0-360'a sarmalanır.
  //Böylece AB verildiği andaki yön 0° kabul edilir; hedef_pusula da bu referansa göredir.
  PID_pusula = Z_Acisi - sifirlama; //PID_pusula --> aracın güncel (sıfırlanmış) yönü

  if(PID_pusula >= 360)
  {
    PID_pusula -= 360;
  }
  else if(PID_pusula < 0)
  {
    PID_pusula += 360;
  }

  //GAMEPAD DÖNÜŞ MODU: stick ile dönerken pusula hedefi güncel yönü izler; böylece pusula PID'i
  //dönüşe direnmez, stick bırakılınca araç o anki yönünde sabitlenir (heading hold)
  if(don_komut != 0)
  {
    hedef_pusula = PID_pusula;
  }
  else if(don_komut_onceki != 0)
  {
    //BIRAKMA KENARI: hedef, FİLTRELİ değil HAM yönden kilitlenir.
    //
    //ARIZA: Z_Acisi bir EMA çıkışıdır (katsayı 0.2). Sabit dönüş hızında kalıcı gecikmesi
    //  gecikme = omega × dongu_periyodu × (1-k)/k ≈ omega × 0,16 sn
    //olur; ~25 Hz döngüde tam stickte (~150°/s) bu ~24°'dir. Hedef her döngüde bu GECİKMİŞ
    //değerden yazıldığı için, stick bırakıldığı anda araç gerçekte 90°'deyken hedefe ~66°
    //donuyordu. Filtre gerçek yöne yetişince aradaki fark PID'e "hata" gibi görünüyor ve
    //araç kendi kendine geri dönüyordu: 90° döndürülen araç ~60°'de sabitleniyordu.
    //Geri kaçış miktarı savrulmadan (su sürtünmesinden) BAĞIMSIZDIR — sürtünme 10 kat
    //değiştirilse bile kaçış aynı kalır, çünkü kaynağı filtre gecikmesidir.
    //Doğrulama: teshis_pusula_kilit.py (donanımsız, firmware zincirinin birebir kopyası).
    //
    //ÇÖZÜM: bırakma anında hedefi gecikmesiz ham örnekten al. Aynı yol AS ve G failsafe
    //zaman aşımı için de doğrudur (ikisi de don_komut'u sıfırlar): araç dönerken kesilse
    //bile hedef, bulunduğu gerçek yön olur.
    float kilit_yon = ham_pusula - sifirlama;
    while(kilit_yon >= 360) kilit_yon -= 360;
    while(kilit_yon < 0)    kilit_yon += 360;

    //Ham veri dönüşte sıçramalı gelebildiğinden (filtrenin eklenme sebebi) tek örneğe körü
    //körüne güvenilmez: telafi makul aralığı aşarsa sıçrama sayılır ve eski (filtreli)
    //davranışa düşülür. En kötü durumda bugünkü davranış olur, daha kötüsü olmaz.
    if(abs(Veri_Kontrol.Koord_A_Data(PID_pusula, kilit_yon)) <= pusula_kilit_max_telafi)
      hedef_pusula = kilit_yon;
    else
      hedef_pusula = PID_pusula;
  }
  don_komut_onceki = don_komut;

  kalan_aci = Veri_Kontrol.Koord_A_Data(PID_pusula, hedef_pusula); //güncel yön ile hedef arasındaki en kısa dönüş açısı
  //açı hesabını yapan fonksiyon, fonksiyonun nasıl çalıştığını öğrenmek için ALACAKART.h hütüphanesine bakınız (BAKILACAK)

  if (millis() - frekans >= 10) //100Hz
  {
    //PUSULA KOŞULLU İNTEGRAL (anti-windup): integralin görevi düz seyirde motor/pervane
    //asimetrisinin yarattığı küçük kalıcı hatayı silmektir. Büyük komutlu dönüşlerde
    //(örn. T 90) ise 90°'lik hata integrali ~0.2 sn'de tavanına (±50) dolduruyor ve araç
    //hedefe vardığında bu birikim itmeye devam ettiğinden hedef AŞILIYORDU. Çözüm:
    //hata büyükken (>15°) Ki=0 geçilir — kütüphane birikimi BÜYÜTMEZ ama KORUR
    //(Ii += 0×hata), yani düz seyir trimi dönüşte kaybolmaz; hedefe yaklaşınca (≤15°)
    //integral normal çalışmaya devam eder.
    float ki_etkin = (abs(kalan_aci) <= 15) ? Ki_pusula : 0.0;

    yunuslama = Veri_Kontrol.PID_1(PID_yunuslama - Gyro_Y, Kp_yunuslama, Ki_yunuslama, Kd_yunuslama, 50);
    yatis     = Veri_Kontrol.PID_2(PID_yatis - Gyro_X, Kp_yatis, Ki_yatis, Kd_yatis, 50);
    derinlik  = Veri_Kontrol.PID_3(PID_derinlik - kalibre_derinlik, Kp_derinlik, Ki_derinlik, Kd_derinlik, 50);
    pusula    = -1*Veri_Kontrol.PID_4(kalan_aci, Kp_pusula, ki_etkin, Kd_pusula, 50);

    //Çıkışlar sınırlanır: tek bir eksenin düzeltmesi manuel sürüş komutunu tamamen bastıramaz
    yunuslama = pidCikisSinirla(yunuslama, pid_sinir_aci);
    yatis     = pidCikisSinirla(yatis,     pid_sinir_aci);
    derinlik  = pidCikisSinirla(derinlik,  pid_sinir_derinlik);
    pusula    = pidCikisSinirla(pusula,    pid_sinir_aci);

    //KÜÇÜK SAPMA TABANI (histerezisli; açıklama MERGENIYE.ino'daki tanımlarda):
    //- Öteleme itkisi varken taban KAPALIDIR: motorlar zaten ölü bandın dışında olduğundan
    //  küçük PID farkları etkilidir; taban burada düz seyri zikzaka çeviriyordu.
    //  (Eşik 60 PWM: bunun altındaki itki hâlâ ölü banda yakındır, taban gerekli olabilir.)
    //- İtki yokken: sapma pusula_taban_giris'i (4°) aşınca taban devreye girer, hata
    //  pusula_olu_aci'nin (1°) altına inene kadar sürer — tek eşiğin aç/kapa sallanması olmaz.
    //Düzeltme yönü kalan_aci geometrisinden alınır (çıkış -1* ile ters çevrildiğinden
    //kalan_aci > 0 → eksi çıkış). Gamepad dönüş modunda (don_komut != 0) hedef güncel yönü
    //izlediğinden kalan_aci ≈ 0 kalır ve taban devreye girmez.
    bool oteleme_itkisi = (abs(ileri_komut - geri_komut) > 60) || (abs(sag_komut - sol_komut) > 60);

    if(oteleme_itkisi || abs(kalan_aci) <= pusula_olu_aci) pusula_taban_aktif = false;
    else if(abs(kalan_aci) > pusula_taban_giris)           pusula_taban_aktif = true;
    //aradaki bölgede (1°-4°) mevcut durum korunur: histerezis

    if(pusula_taban_aktif && abs(pusula) < pusula_min_cikis)
    {
      pusula = (kalan_aci > 0) ? -pusula_min_cikis : pusula_min_cikis;
    }

    frekans   = millis();
  }
}
