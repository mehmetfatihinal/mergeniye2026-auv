/*
   YÜZEY BASINCI YÖNTEMİ:
   sensor.depth() içindeki sabit 101300 Pa (1 atm) yerine, dalmadan önce
   yüzeyde gerçek basıncı ölçüp referans olarak kullanıyoruz. Böylece
   farklı atmosfer/rakıqm koşullarında da derinlik doğru çıkar.
   --> derinlik_offset artık YÜZEY BASINCINI (Pascal) tutar.
*/

const float SU_YOGUNLUGU  = 1029; // Tatlı su: 997 | Deniz suyu: 1029 (kg/m^3)
const byte  KALIBRE_ORNEK = 50;    // Yüzey kalibrasyonunda alınacak örnek sayısı

void derinlikSetup()
{
  while(!sensor.init())
  {
    Serial.println("Sensör Hatası!");
    Serial.println("Bağlantıları Kontrol Ediniz...");
    delay(2000);
  }

  //Sensörün 30Bar olduğunu net şekilde açıklanır, açık olması zorunlu değildir.
  sensor.setModel(MS5837::MS5837_30BA);
  sensor.setFluidDensity(SU_YOGUNLUGU);
  /*
     Sıvı Yoğunluk Ayarı:
     Tatlı su (freshwater) : 997 kg/m^3
     Deniz suyu (seawater) : 1029 kg/m^3
  */

  //Kalibrasyon yapılana kadar varsayılan yüzey basıncı 1 atm
  derinlik_offset = 101300; //derinlik_offset --> Yüzey basıncı (Pa)
}

void derinlikHesapla()
{
  //KALİBRASYON: AB (araç başlat) veya DK komutuyla derinlik_kalibre = true olur.
  //Araç YÜZEYDEYKEN çağrılmalıdır; birçok okumanın ortalamasıyla stabil referans alınır.
  if(derinlik_kalibre == true) //derinlik_kalibre --> Derinlik_Kabl
  {
    //GÜVENLİK: kalibrasyon ~1-3 sn boyunca ana döngüyü DURDURUR; bu süre boyunca komut
    //işlenemez ve failsafe çalışamaz. Motorlar son yazılan PWM'de kilitli kalmasın diye
    //kalibrasyona girmeden tüm manuel komutlar sıfırlanır ve 8 kanal nötrlenir.
    //(İtki altındaki hareket/dinamik basınç yüzey ortalamasını bozacağından ölçüm isabeti de artar.)
    hareketiSifirla();
    for(byte i = 0; i < 8; i++) Ext_Servo_Kontrol.Ext_Servo(i, orta_PWM);

    float toplam = 0;
    for(byte i = 0; i < KALIBRE_ORNEK; i++)
    {
      sensor.read();
      toplam += sensor.pressure(MS5837::Pa); //Pascal cinsinden
      delay(20);
    }
    derinlik_offset = toplam / KALIBRE_ORNEK; //Yüzey basıncı (Pa) referans alınır
    derinlik_kalibre = false;
  }

  //GERÇEK DERİNLİK = (anlık basınç - yüzey basıncı) / (yoğunluk * g)
  sensor.read();
  arac_derinlik = (sensor.pressure(MS5837::Pa) - derinlik_offset)
                  / (SU_YOGUNLUGU * 9.80665); //arac_derinlik --> metre

  kalibre_derinlik = arac_derinlik * 100.0; //kalibre_derinlik --> CM
}

void derinlikAyarlama() //gelen komutlarla derinlik ayarlaması yapılır
{
  String gecici_veri = ""; //gecici_veri isimli değişken bir matematiksel değer değil, kelimeleri ve harfleri tutan bir metin kutusudur
  byte sayici_2 = 2;

  while(sayici_2 < komut_sayisi)
  {
    if(gelenKomutlar[sayici_2] == ' ')      // sayici_2 boşluk değerini bulana kadar index index birleştirir
    {
      hedef_derinlik = gecici_veri.toInt(); //hedef_derinlik --> Ref_Der / String olan gecici_veri toInt() fonksiyonuyla integer değerine çevrilir ve hedef_derinlike atanır. '150' String 150 integere çevrilir
      break;
      //Serial.println(gecici_veri);
    }
    else gecici_veri += gelenKomutlar[sayici_2]; //gecici_veri String olduğu için verilen değer uc uca eklenerek hedef derinilk yazılmış olur. Bu işleme Concatenation (Uç uca ekleme/Birleştirme) denir
    sayici_2++;                                  //Örneğin girilen 'D 150 ' komutunda sayici_2 değeri 2 indexten işlemeye başlar. '1' += '5' += '0' --> '150' Stringi oluşur
  }
  if(hedef_derinlik < 0) hedef_derinlik = 0; //eksi hedef anlamsız: yüzeyde sürekli yukarı itmeye yol açar
  //Serial.println(hedef_derinlik); //DERİNLİK VERİSİ
}
