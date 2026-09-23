//Tüm manuel eksen komutlarını ve hareket zamanlayıcısını sıfırlar (AS'nin özü; AK, AB,
//failsafe zaman aşımı ve derinlik kalibrasyonu öncesi güvenlik de bunu kullanır)
void hareketiSifirla()
{
  ileri_komut = 0;
  geri_komut = 0;
  sag_komut = 0;
  sol_komut = 0;
  yukari_komut = 0;
  asagi_komut = 0;
  don_komut = 0;
  hareket_durum = false;
}

//ARAÇ KAPAT (AK): mutlak durdurma — motorlar beklemeden 1500'e çekilir
void aracKapat()
{
  motor_aktif = false;
  test_modu = false; //motor test modu da kapatılır; AK her durumda mutlak durdurmadır

  //Motorlar beklemeden durdurulur; döngünün geri kalanının sağlığına bağımlı kalınmaz
  for(byte i = 0; i < 8; i++) Ext_Servo_Kontrol.Ext_Servo(i, orta_PWM);

  //Harici LED'ler de motorlarla aynı anda, beklemeden söndürülür (aynı yol: PWM çoğaltıcı)


  hareketiSifirla();
}

void komutIsleme()
{
  komut_sayisi = 0;
  bool komut_gelme_durumu = false;

  //GELEN VERİ SIFIRLAMA İŞLEMİ (buffer'ın tamamı temizlenir, eski komut kalıntısı kalmaz)
  for(int i = 0; i < 101; i++) gelenKomutlar[i] = '\0';

  while(Serial.available() && komut_sayisi < 99)
  {
    char gelen = (char)Serial.read();                //Serial.read()'den okunan char değerleri gelenKomutlar[]'a yazılır
    if(gelen == '\r' || gelen == '\n') gelen = ' ';  //Enter (satır sonu) karakterleri boşluk sayılır; komut sonuna boşluk eklemek gerekmez
    gelenKomutlar[komut_sayisi] = gelen;
    komut_sayisi++;                                  //her gelen karakterde komut_sayisi arttırılarak üst üste yazma engellenir
    delayMicroseconds(200);
    komut_gelme_durumu = true;
  }
  //Serial1 ekranında da işleyebilmek için
  while(Serial1.available() && komut_sayisi < 99)
  {
    char gelen = (char)Serial1.read();
    if(gelen == '\r' || gelen == '\n') gelen = ' ';
    gelenKomutlar[komut_sayisi] = gelen;
    komut_sayisi++;
    delayMicroseconds(200);
    komut_gelme_durumu = true;
  }

  if(komut_gelme_durumu == true)
  {
    int sentetik_bosluk = -1; //akış ortasında kesilen pencereyi tespit etmek için (bkz. G parse)
    if(komut_sayisi > 0 && gelenKomutlar[komut_sayisi - 1] != ' ')
    {
      gelenKomutlar[komut_sayisi] = ' ';
      sentetik_bosluk = komut_sayisi;
      komut_sayisi++;
    }
    gelenKomutlar[komut_sayisi] = '\0';

    //Gelen komutlar ekrana yazdırılır (yüksek frekanslı G komutu hariç; ekranı boğmasın)
    if(gelenKomutlar[0] != 'G')
    {
      for(int i = 0; i < komut_sayisi; i++) Serial.print(gelenKomutlar[i]);
      Serial.println();
    }

    //ACİL DURDURMA TARAMASI: pencere başına tek komut işlendiğinden, bir G/H komutunun
    //arkasına aynı okuma penceresinde düşen AK/AS normalde yutulurdu (acil durdurma kaybı!).
    //Bu yüzden buffer'ın TAMAMI belirteç sınırlarına dikkat ederek taranır: AK varsa mutlak
    //durdurma hemen uygulanır, yalnız AS varsa manuel hareket durdurulur; iki durumda da
    //pencerenin diğer komutları yok sayılır (durdurma her zaman önceliklidir).
    char acil = 0;
    for(int i = 0; i + 1 < komut_sayisi; i++)
    {
      if(i > 0 && gelenKomutlar[i - 1] != ' ') continue;      //belirteç başında değiliz
      if(gelenKomutlar[i] != 'A') continue;
      char sonraki = gelenKomutlar[i + 2];                    //gelenKomutlar[komut_sayisi]='\0'; taşma yok
      if(sonraki != ' ' && sonraki != '\0') continue;         //belirteç sonunda değiliz
      if(gelenKomutlar[i + 1] == 'K') { acil = 'K'; break; }  //AK en yüksek öncelik: aramayı bitir
      if(gelenKomutlar[i + 1] == 'S') acil = 'S';             //AS bulundu; yine de AK aramaya devam et
    }

    //İŞLEM YORUMLAMA
    if(acil == 'K') //ARAÇ KAPAT: tüm motorlar durur (pencerenin neresinde olursa olsun)
    {
      aracKapat();
    }
    else if(acil == 'S') //ARAÇ STOP: manuel hareketler durur, derinlik/pusula PID çalışmaya devam eder
    {
      hareketiSifirla();
    }
    else if(gelenKomutlar[0] == 'A' && gelenKomutlar[1] == 'B') //ARAÇ BAŞLAT
    {
      motor_aktif = true;
      derinlik_kalibre = true;
      sifirlama = Z_Acisi; //o anki yön "sıfır" kabul edilir

      hedef_pusula = 0;   //önceki T komutlarından kalan hedef temizlenir; yeni referans o anki yöndür
      hedef_derinlik = 0; //bayat derinlik hedefi temizlenir; yoksa önceki dalışın "D <cm>" hedefi
                          //kalibrasyon biter bitmez komutsuz tam-yetkili dalış başlatıyordu
      hareketiSifirla();  //disarm'dayken işlenmiş manuel komut kalıntıları temizlenir
      test_modu = false;  //tezgahta unutulmuş motor testi arm ile sürmesin

      don_komut_onceki = 0; //bekleyen "stick bırakma kenarı" iptal: yoksa araç dönerken AB
                            //verilseydi pidAyarla hemen sıfırlanan hedef_pusula'yı ezerdi

      Veri_Kontrol.PID_1_RST(); //integral/türev geçmişi temiz başlasın
      Veri_Kontrol.PID_2_RST();
      Veri_Kontrol.PID_3_RST();
      Veri_Kontrol.PID_4_RST();

      //Harici LED'ler motor_aktif'e bağlı olduğundan bir sonraki motorAyarla()'da tam güçte yanar
    }
    else if(gelenKomutlar[0] == 'A' && gelenKomutlar[1] == 'D') //ARAÇ DEBUG: saniyelik detaylı çıktıyı aç/kapat
    {
      debug_aktif = !debug_aktif;
      Serial.print("Debug: ");  Serial.println(debug_aktif ? "ACIK" : "KAPALI");
      Serial1.print("Debug: "); Serial1.println(debug_aktif ? "ACIK" : "KAPALI");
    }
    else if(gelenKomutlar[0] == 'M') //MOTOR TEST: "M <kanal 1-8> <pwm>" tek kanalı doğrudan sürer, "M 0 0" testi kapatır
    {
      String komut = String(gelenKomutlar);
      int bosluk_1 = komut.indexOf(' ');
      int bosluk_2 = komut.indexOf(' ', bosluk_1 + 1);
      int kanal = komut.substring(bosluk_1 + 1, bosluk_2).toInt();
      int pwm   = komut.substring(bosluk_2 + 1).toInt();

      if(kanal >= 1 && kanal <= 8 && pwm >= min_PWM && pwm <= max_PWM)
      {
        test_modu = true;
        test_kanal = kanal;
        test_pwm = pwm;
        Serial.print("Motor Test > kanal:");  Serial.print(kanal);  Serial.print(" pwm:");  Serial.println(pwm);
        Serial1.print("Motor Test > kanal:"); Serial1.print(kanal); Serial1.print(" pwm:"); Serial1.println(pwm);
      }
      else
      {
        test_modu = false;
        Serial.println("Motor Test KAPALI");
        Serial1.println("Motor Test KAPALI");
      }
    }
    else if(gelenKomutlar[0] == 'P') //PID KATSAYI GÜNCELLEME
    {
      pidGuncelle();
    }
    else if(gelenKomutlar[0] == 'D') //DERİNLİK KOMUTLARI
    {
      if(gelenKomutlar[1] == 'K') derinlik_kalibre = true; //DK: yüzey basıncı kalibrasyonu (araç yüzeydeyken)
      else derinlikAyarlama();                             //D <cm>: hedef derinlik
    }
    else if(gelenKomutlar[0] == 'T') //HEDEF PUSULAYA DERECE EKLEME
    {
      String komut = String(gelenKomutlar);
      int bosluk = komut.indexOf(' ');
      if(bosluk >= 0) hedef_pusula += komut.substring(bosluk + 1).toInt();

      while(hedef_pusula >= 360) hedef_pusula -= 360;
      while(hedef_pusula < 0)    hedef_pusula += 360;
    }
    else if(gelenKomutlar[0] == 'H') //HAREKET KOMUTLARI: GÜÇ(%) ve ZAMAN(ms) İŞLEME
    {
      String gecici_veri = "";
      byte sayici_2 = 3; //"HX güç süre" formatında güç verisi 3. indexten başlar
      byte sayici_3 = 0;
      veri[0] = 0;
      veri[1] = 0;

      while(sayici_2 < komut_sayisi && sayici_3 < 2) //buffer sınırı aşılmaz
      {
        if(gelenKomutlar[sayici_2] == ' ')
        {
          veri[sayici_3] = gecici_veri.toInt();
          sayici_3++;

          if(sayici_3 == 2) break;

          gecici_veri = "";
        }
        else
        {
          gecici_veri += gelenKomutlar[sayici_2];
        }
        sayici_2++;
      }

      //DOĞRULAMA: negatif süre (unsigned long) dönüşümüyle ~49,7 günlük zaman aşımına dönüşüp
      //hareketi süresiz bırakıyordu; negatif güç ise ekseni ters çeviriyordu. Aralık dışı komut yok sayılır.
      if(veri[0] < 0 || veri[0] > 100 || veri[1] < 0 || veri[1] > 60000)
      {
        Serial.println("Hatali H komutu (guc 0-100, sure 0-60000 ms olmali)");
        Serial1.println("Hatali H komutu (guc 0-100, sure 0-60000 ms olmali)");
      }
      else
      {
        int guc = (veri[0] * 300) / 100; // %100 => 300 PWM offseti
        hareket_sure = veri[1];          // süre ayrı değişkende tutulur; sonraki komutlar veri[]'yi ezse de zamanlama bozulmaz

        Serial.print("Motor Güc: ");
        Serial.println(veri[0]); //MOTOR GÜÇ VERİSİ
        Serial.print("Zaman: ");
        Serial.println(veri[1]); //ZAMANLAMA VERİSİ
        Serial1.print("Motor Güc: ");
        Serial1.println(veri[0]);
        Serial1.print("Zaman: ");
        Serial1.println(veri[1]);

        if     (gelenKomutlar[1] == 'F') ileri_komut  = guc; //İLERİ
        else if(gelenKomutlar[1] == 'B') geri_komut   = guc; //GERİ
        else if(gelenKomutlar[1] == 'L') sol_komut    = guc; //SOLA ÖTELEME
        else if(gelenKomutlar[1] == 'R') sag_komut    = guc; //SAĞA ÖTELEME
        else if(gelenKomutlar[1] == '+') yukari_komut = guc; //YUKARI (yüzeye doğru)
        else if(gelenKomutlar[1] == '-') asagi_komut  = guc; //AŞAĞI (dibe doğru)

        hareket_zaman = millis();
        hareket_durum = true;
      }
    }
    else if(gelenKomutlar[0] == 'G' && gelenKomutlar[1] == ' ') //GAMEPAD: "G <ileri> <sag> <dikey> <don>" — 4 eksen tek komutta, değerler -100..100
    {
      //İşaret kuralları (mixing ile aynı): +ileri = ileri, +sag = sağa öteleme, +dikey = dalış, +don = sağa dönüş
      int g_veri[4] = {0, 0, 0, 0};
      byte g_alan = 0;
      bool g_gecerli = true;
      String gecici_veri = "";

      byte sayici = 2; //"G " sonrası ilk alan 2. indexten başlar
      while(sayici < komut_sayisi && g_alan < 4)
      {
        char g_gelen = gelenKomutlar[sayici];
        if(g_gelen == ' ')
        {
          if(gecici_veri.length() > 0)
          {
            if(gecici_veri == "-") //rakamsız alan: bozuk komut
            {
              g_gecerli = false;
              break;
            }
            //4. alanı pencere kesiği (sentetik boşluk) kapattıysa çerçeve yarım kesilmiştir:
            //"G 0 0 0 -10|0" gibi kesilen bir değer -100 yerine -10 olarak işlenirdi — reddedilir
            if(g_alan == 3 && (int)sayici == sentetik_bosluk)
            {
              g_gecerli = false;
              break;
            }
            g_veri[g_alan] = gecici_veri.toInt();
            g_alan++;
            gecici_veri = "";
          }
        }
        else if(g_gelen == '-')
        {
          if(gecici_veri.length() > 0) //'-' yalnızca alanın başında olabilir ("1-0" gibi bozuk alanlar reddedilir)
          {
            g_gecerli = false;
            break;
          }
          gecici_veri += g_gelen;
        }
        else if(g_gelen >= '0' && g_gelen <= '9')
        {
          gecici_veri += g_gelen;
        }
        else //beklenmeyen karakter: bozuk/karışmış komut, tümüyle yok sayılır (eksenler eski değerinde kalır, failsafe zaten durdurur)
        {
          g_gecerli = false;
          break;
        }
        sayici++;
      }

      if(g_alan != 4) g_gecerli = false; //4 eksenin dördü de gelmeden komut işlenmez
      for(byte i = 0; i < 4; i++)
      {
        if(g_veri[i] < -100 || g_veri[i] > 100) g_gecerli = false; //aralık dışı değer = bozuk komut
      }

      if(g_gecerli)
      {
        //%100 => 300 PWM offseti (HF/HB komutlarıyla aynı ölçek)
        //G EKSENI -> PWM OFSETI. Olcek SABIT DEGIL, aracin kendi basligindan turetilir.
        //
        //Neden en KUCUK baslik: motor_yon dizisi karisik isaretlidir, yani ayni
        //komut bazi motorlari PWM'de YUKARI bazilarini ASAGI surer. Kirpmadan
        //gidilebilecek en buyuk ofset, iki yondeki basligin kucugudur.
        //
        //  BUYUK ROV notr 1500 -> min(400,400) = 400 -> tam ileride 1100 / 1900
        //  MINIROV   notr 1430 -> min(470,330) = 330 -> tam ileride 1100 / 1760
        //
        //MINIROV 1900'e ULASAMAZ ve bu bir eksiklik degil, notrunun 1100-1900
        //araliginin ORTASINDA olmamasinin sonucudur. Zorlanirsa (olcek 470) ters
        //isaretli motor 1100'de kirpilir, digeri itmeye devam eder ve arac yana
        //kacar. Olcegi elle buyutme.
        //
        //orta_PWM ileride degisirse burasi kendiliginden dogru kalir.
        const int g_olcek = min(max_PWM - orta_PWM, orta_PWM - min_PWM);
        ileri_komut  = (g_veri[0] > 0) ?  g_veri[0] * g_olcek / 100 : 0;
        geri_komut   = (g_veri[0] < 0) ? -g_veri[0] * g_olcek / 100 : 0;
        sag_komut    = (g_veri[1] > 0) ?  g_veri[1] * g_olcek / 100 : 0;
        sol_komut    = (g_veri[1] < 0) ? -g_veri[1] * g_olcek / 100 : 0;
        asagi_komut  = (g_veri[2] > 0) ?  g_veri[2] * g_olcek / 100 : 0;
        yukari_komut = (g_veri[2] < 0) ? -g_veri[2] * g_olcek / 100 : 0;
        don_komut    =  g_veri[3] * g_olcek / 100;

        //FAILSAFE: G akışı kesilirse (kablo/bağlantı kopması) aşağıdaki zamanlama bloğu
        //G_ZAMANASIMI ms sonra tüm eksenleri sıfırlar; derinlik/pusula sabitleme çalışmaya devam eder
        hareket_sure = G_ZAMANASIMI;
        hareket_zaman = millis();
        hareket_durum = true;
      }
    }
  }

  //*************ZAMANLAMA****************
  //Hareket komutunun süresi (hareket_sure ms) dolunca hareket otomatik durdurulur
  //Aynı mekanizma G (gamepad) akışı için failsafe görevi görür: akış kesilirse eksenler sıfırlanır
  if(hareket_durum == true && millis() - hareket_zaman >= (unsigned long)hareket_sure)
  {
    hareketiSifirla();
  }
}
