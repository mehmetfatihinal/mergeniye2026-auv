//PWM değerini güvenli aralıkta (min_PWM - max_PWM) tutar
int pwmSinirla(int deger)
{
  if(deger > max_PWM) return max_PWM;
  if(deger < min_PWM) return min_PWM;
  return deger;
}

//LED PWM değerini güvenli aralıkta (led_kapali_PWM - led_tam_PWM) tutar.
//pwmSinirla'nın LED karşılığı; üst sınır ayrıca PCA9685'in 12 bit OFF sayacını korur:
//4096'ya ulaşan bir değer FULL_OFF bitine taşıp LED'i tümüyle söndürürdü.


void motorAyarla()
{


  //MOTOR TEST MODU: seçilen kanal test_pwm ile, kalan 7 kanal 1500 ile sürülür; PID/karışım tamamen devre dışı
  if(test_modu)
  {
    motor_1 = (test_kanal == 1) ? test_pwm : orta_PWM;
    motor_2 = (test_kanal == 2) ? test_pwm : orta_PWM;
    motor_3 = (test_kanal == 3) ? test_pwm : orta_PWM;
    motor_4 = (test_kanal == 4) ? test_pwm : orta_PWM;
    motor_5 = (test_kanal == 5) ? test_pwm : orta_PWM;
    motor_6 = (test_kanal == 6) ? test_pwm : orta_PWM;
    motor_7 = (test_kanal == 7) ? test_pwm : orta_PWM;
    motor_8 = (test_kanal == 8) ? test_pwm : orta_PWM;

    Ext_Servo_Kontrol.Ext_Servo(0, motor_1);
    Ext_Servo_Kontrol.Ext_Servo(1, motor_2);
    Ext_Servo_Kontrol.Ext_Servo(2, motor_3);
    Ext_Servo_Kontrol.Ext_Servo(3, motor_4);
    Ext_Servo_Kontrol.Ext_Servo(4, motor_5);
    Ext_Servo_Kontrol.Ext_Servo(5, motor_6);
    Ext_Servo_Kontrol.Ext_Servo(6, motor_7);
    Ext_Servo_Kontrol.Ext_Servo(7, motor_8);
    return;
  }

  //HAREKET BİLEŞENLERİ
  int surus   = ileri_komut - geri_komut;               //+ : ileri, - : geri
  int oteleme = sag_komut - sol_komut;                  //+ : sağa yan gitme (öteleme), - : sola
  int donus   = pusula + don_komut;                     //+ : sağa dönüş (pusula PID çıkışı + gamepad dönüş komutu)
  int dikey   = derinlik + asagi_komut - yukari_komut;  //+ : dalış (derinlik PID + manuel dikey komutlar)

  /*
     İTİŞ MOTORLARI (45° vektörlü X düzeni)
     Motor 1: ön-sağ (CW) | Motor 2: ön-sol (CW) | Motor 3: arka-sağ (CCW) | Motor 4: arka-sol (CCW)

     Karışım (mixing) tablosu:            İleri  Sağa Öteleme  Sağa Dönüş
       Motor 1 (ön-sağ)                     +         -            -
       Motor 2 (ön-sol)                     +         +            +
       Motor 3 (arka-sağ)                   +         +            -
       Motor 4 (arka-sol)                   +         -            +

     İleri: dördü öne iter, yan bileşenler sıfırlanır.
     Öteleme: çapraz çiftler zıt çalışır, ileri bileşenler sıfırlanır.
     Dönüş: sol taraf ileri, sağ taraf geri iter.
  */
  motor_1 = pwmSinirla(orta_PWM + motor_yon[0] * (surus - oteleme - donus));
  motor_2 = pwmSinirla(orta_PWM + motor_yon[1] * (surus + oteleme + donus));
  motor_3 = pwmSinirla(orta_PWM + motor_yon[2] * (surus + oteleme - donus));
  motor_4 = pwmSinirla(orta_PWM + motor_yon[3] * (surus - oteleme + donus));

  /*
     BATIŞ MOTORLARI
     Motor 5: ön-sağ | Motor 6: ön-sol | Motor 7: arka-sağ | Motor 8: arka-sol

     Karışım tablosu:                    Dalış  Yunuslama(burun yukarı)  Yatış(sağa)
       Motor 5 (ön-sağ)                    +              +                  -
       Motor 6 (ön-sol)                    +              +                  +
       Motor 7 (arka-sağ)                  +              -                  -
       Motor 8 (arka-sol)                  +              -                  +

     Dalış: dördü aynı yönde iner/çıkar.
     Yunuslama: ön çift ile arka çift zıt çalışır.
     Yatış: sağ çift ile sol çift zıt çalışır.
  */
  motor_5 = pwmSinirla(orta_PWM + motor_yon[4] * (dikey + yunuslama - yatis));
  motor_6 = pwmSinirla(orta_PWM + motor_yon[5] * (dikey + yunuslama + yatis));
  motor_7 = pwmSinirla(orta_PWM + motor_yon[6] * (dikey - yunuslama - yatis));
  motor_8 = pwmSinirla(orta_PWM + motor_yon[7] * (dikey - yunuslama + yatis));

  if(motor_aktif == true)
  {
    //İTİŞ
    Ext_Servo_Kontrol.Ext_Servo(0, motor_1);  //PWM çoğaltıcıda 0'ıncı PWM çıkışından başlayarak bağlanır
    Ext_Servo_Kontrol.Ext_Servo(1, motor_2);  //fonksiyon 2 parametre alıyor ilk değer çıkış verilecek motor ikinci değer verilecek PWM değeri
    Ext_Servo_Kontrol.Ext_Servo(2, motor_3);
    Ext_Servo_Kontrol.Ext_Servo(3, motor_4);
    //BATIŞ
    Ext_Servo_Kontrol.Ext_Servo(4, motor_5);
    Ext_Servo_Kontrol.Ext_Servo(5, motor_6);
    Ext_Servo_Kontrol.Ext_Servo(6, motor_7);
    Ext_Servo_Kontrol.Ext_Servo(7, motor_8);
  }
  else
  {
    //Araç kapalıyken motor_1..8 değişkenleri de gerçek çıkışa eşitlenir;
    //yoksa debug ekranı hiçbir yere yazılmayan PID karışım değerlerini gösterip yanıltır
    motor_1 = orta_PWM;
    motor_2 = orta_PWM;
    motor_3 = orta_PWM;
    motor_4 = orta_PWM;
    motor_5 = orta_PWM;
    motor_6 = orta_PWM;
    motor_7 = orta_PWM;
    motor_8 = orta_PWM;

    //İTİŞ
    Ext_Servo_Kontrol.Ext_Servo(0, motor_1);
    Ext_Servo_Kontrol.Ext_Servo(1, motor_2);
    Ext_Servo_Kontrol.Ext_Servo(2, motor_3);
    Ext_Servo_Kontrol.Ext_Servo(3, motor_4);
    //BATIŞ
    Ext_Servo_Kontrol.Ext_Servo(4, motor_5);
    Ext_Servo_Kontrol.Ext_Servo(5, motor_6);
    Ext_Servo_Kontrol.Ext_Servo(6, motor_7);
    Ext_Servo_Kontrol.Ext_Servo(7, motor_8);
  }
}
