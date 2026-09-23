//Aynı satırı her iki seri porta da yazar (debug çıktıları iki ekrandan da izlenebilsin)
void ciftYaz(String satir)
{
  Serial.println(satir);
  Serial1.println(satir);
}

/*
   TLM — 10 Hz KOMPAKT ARAYÜZ TELEMETRİSİ (rov_gcs parser'ı için)

   Biçim (13 alan, sıra SÖZLEŞMEDİR):
     TLM <pitch> <roll> <yon> <derinlik_cm> <m1> <m2> ... <m8> <motor_aktif>

   - pitch = X_Acisi, roll = Y_Acisi  → "IMU >" satırıyla AYNI sıra ve aynı kaynak
   - yon   = Z_Acisi (FİLTRELİ MUTLAK pusula, 0-360). DİKKAT: bu, "Pusula> guncel:"
     satırındaki PID_pusula DEĞİLDİR — o, AB anına göre sıfırlanmış GÖRELİ yöndür.
     Arayüzün pusula göstergesi mutlak yön beklediği için Z_Acisi gönderilir.
   - m1..m8: motorAyarla()'nın o döngüde kanallara YAZDIĞI değerler. loop() sırası
     motorAyarla() → ekrandaGoster() olduğundan değerler tazedir. Araç kapalıyken
     motorAyarla() bu değişkenleri de orta_PWM'e (1500) eşitler, yani TLM gerçeği yansıtır.
   - motor_aktif: 1/0 — arayüz bağlanınca aracın ARM durumunu BURADAN öğrenir ve
     hiçbir komut göndermeden benimser. Böylece araç suda asılıyken yeniden
     bağlanmak AB (ve onun tetiklediği derinlik kalibrasyonu) gerektirmez.

   ALAN SAYISI SÖZLEŞMEDİR ve ARAÇ KİMLİĞİDİR: bu araç 13 alan yazar, 6 motorlu
   MINIROV 11 alan yazar. Arayüz alan sayısından hangi araca bağlı olduğunu
   doğrular; uyuşmazlıkta uyarı verir. Alan ekleyip çıkarmadan önce arayüz
   oturumuna haber verilmelidir.

   HAT YÜKÜ: satır ~72 bayt, 10 Hz → ~720 B/sn. Serial1 (57600 baud ≈ 5760 B/sn)
   için ~%13; AD debug da açıkken toplam ~%22. Serial (USB CDC) baud sınırlı değildir.
*/
void ekrandaGoster()
{
  if(millis() - tlm_zaman >= 100) //10 Hz
  {
    ciftYaz("TLM " + String(X_Acisi, 1) + " " + String(Y_Acisi, 1) + " "
          + String(Z_Acisi, 1) + " " + String(kalibre_derinlik, 1) + " "
          + String(motor_1) + " " + String(motor_2) + " "
          + String(motor_3) + " " + String(motor_4) + " "
          + String(motor_5) + " " + String(motor_6) + " "
          + String(motor_7) + " " + String(motor_8) + " "
          + String(motor_aktif ? 1 : 0));
    tlm_zaman = millis();
  }

  if(millis() - ekran_zaman >= 1000) //1Hz (saniyede bir)
  {
    //DERİNLİK GÖSTERİMİ (cm)
    Serial.print("Derinlik (cm) > ");  Serial.println(kalibre_derinlik);
    Serial1.print("Derinlik (cm) > "); Serial1.println(kalibre_derinlik);

    //DETAYLI DEBUG (AD komutuyla aç/kapat)
    if(debug_aktif)
    {
      ciftYaz("--- DEBUG ---");
      ciftYaz("Durum > motor_aktif:" + String(motor_aktif ? "EVET" : "HAYIR") + " hareket:" + String(hareket_durum ? "EVET" : "HAYIR") + " test:" + String(test_modu ? "EVET" : "HAYIR"));
      ciftYaz("Itis  > M1:" + String(motor_1) + " M2:" + String(motor_2) + " M3:" + String(motor_3) + " M4:" + String(motor_4));
      ciftYaz("Batis > M5:" + String(motor_5) + " M6:" + String(motor_6) + " M7:" + String(motor_7) + " M8:" + String(motor_8));
      ciftYaz("Komut > ileri:" + String(ileri_komut) + " geri:" + String(geri_komut) + " sag:" + String(sag_komut) + " sol:" + String(sol_komut) + " yukari:" + String(yukari_komut) + " asagi:" + String(asagi_komut) + " don:" + String(don_komut));
      ciftYaz("PID   > yun:" + String(yunuslama) + " yat:" + String(yatis) + " der:" + String(derinlik) + " pus:" + String(pusula));
      ciftYaz("Pusula> guncel:" + String(PID_pusula, 1) + " hedef:" + String(hedef_pusula, 1) + " kalan_aci:" + String(kalan_aci));
      //ham_yon = filtre ÖNCESİ, yon = EMA sonrası. Aradaki fark doğrudan filtre gecikmesidir:
      //dönerken bu fark büyür, araç durunca 0'a iner. (Eski satır "ham_yon" etiketiyle filtreli
      //Z_Acisi'yi basıyordu; gecikmeyi görmek imkânsızdı — bkz. pidAyarla bırakma kenarı notu.)
      ciftYaz("IMU   > pitch:" + String(X_Acisi, 1) + " roll:" + String(Y_Acisi, 1) + " ham_yon:" + String(Z_Acisi_ham, 1) + " yon:" + String(Z_Acisi, 1) + " gecikme:" + String(Veri_Kontrol.Koord_A_Data(Z_Acisi, Z_Acisi_ham)));
      ciftYaz("Hedef > derinlik:" + String(hedef_derinlik, 1) + " olculen:" + String(kalibre_derinlik, 1));
      ciftYaz("-------------");
    }

    ekran_zaman = millis();

    /*
    Serial.print("motor_1 > "); Serial.println(motor_1);
    Serial.print("motor_2 > "); Serial.println(motor_2);
    Serial.print("motor_3 > "); Serial.println(motor_3);
    Serial.print("motor_4 > "); Serial.println(motor_4);
    Serial.println(" ");

    Serial.print("motor_5 > "); Serial.println(motor_5);
    Serial.print("motor_6 > "); Serial.println(motor_6);
    Serial.print("motor_7 > "); Serial.println(motor_7);
    Serial.print("motor_8 > "); Serial.println(motor_8);
    Serial.println(" ");

    Serial.print("PID_yunuslama > "); Serial.println(PID_yunuslama);
    Serial.print("PID_yatis > ");     Serial.println(PID_yatis);
    Serial.print("PID_derinlik > ");  Serial.println(PID_derinlik);
    Serial.print("PID_pusula > ");    Serial.println(PID_pusula);
    Serial.print("hedef_pusula > ");  Serial.println(hedef_pusula);
    
    Serial.print("Gyro_X > "); Serial.println(Gyro_X);
    Serial.print("Gyro_Y > "); Serial.println(Gyro_Y);
    Serial.print("Gyro_Z > "); Serial.println(Gyro_Z);

    Serial.print("X_Acisi > "); Serial.println(X_Acisi);
    Serial.print("Y_Acisi > "); Serial.println(Y_Acisi);
    Serial.print("Z_Acisi > "); Serial.println(Z_Acisi);

    Serial.print("Yunuslama > "); Serial.println(yunuslama);
    Serial.print("Yatış > ");     Serial.println(yatis);
    Serial.print("Sapma > ");     Serial.println(sapma);
    Serial.print("Derinlik > ");  Serial.println(derinlik);
    Serial.print("Pusula > ");    Serial.println(pusula);

    Serial.print("Kalan Açı > ");     Serial.println(kalan_aci);
    Serial.print("PID_kalan_aci > "); Serial.println(PID_kalan_aci);
    ekran_zaman = millis();
    */
  }
}
