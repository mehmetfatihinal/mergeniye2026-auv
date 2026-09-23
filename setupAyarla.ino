void setupAyarla()
{
  //SERİ EKRAN BAŞLATMA
  Serial.begin(57600);
  Serial1.begin(57600);
  //Serial1.print("deneme");

  Veri_Kontrol.Sensor_begin(); //Kartın içerisinde bulunan Dahili IMU ve Basınç Sensörlerini aktif eder
  Veri_Kontrol.LED_begin(); //Kart içerisinde gömülü olarak buluna ledi aktif eder
  Ext_Servo_Kontrol.begin(); //Harici Servo Kullanımını Aktifleştirme
  Ext_Servo_Kontrol.Ext_Servo_Fr(60); //Harici Servo için Çalışma Frekans Belirleme

  //KALİBRASYON DEĞERİ
  Ext_Servo_Kontrol.Ext_Servo(0, orta_PWM);
  Ext_Servo_Kontrol.Ext_Servo(1, orta_PWM);
  Ext_Servo_Kontrol.Ext_Servo(2, orta_PWM);
  Ext_Servo_Kontrol.Ext_Servo(3, orta_PWM);
  Ext_Servo_Kontrol.Ext_Servo(4, orta_PWM);
  Ext_Servo_Kontrol.Ext_Servo(5, orta_PWM);
  Ext_Servo_Kontrol.Ext_Servo(6, orta_PWM);
  Ext_Servo_Kontrol.Ext_Servo(7, orta_PWM);
  Ext_Servo_Kontrol.Ext_Servo(8, orta_PWM);
  



  //PID FONKSİYONLARI:
  Veri_Kontrol.setup_PID_1();
  Veri_Kontrol.setup_PID_2();
  Veri_Kontrol.setup_PID_3();
  Veri_Kontrol.setup_PID_4();

  //DERİNLİK AYARLAMA
  derinlikSetup();

  //ARAÇ HAZIR SİNYALİ
  digitalWrite(LED_R, 1);
  digitalWrite(LED_G, 0);
  digitalWrite(LED_B, 0);
  Serial1.println("Sistem Başlatılıyor");
  Serial.println("Sistem Başlatılıyor");

  //Gömülü görev otomatı kaldırıldığından güç verilince kendiliğinden başlayan bir
  //hareket YOKTUR: araç komut bekler. Motorlar "AB" gelene kadar 1500'de durur.
}
