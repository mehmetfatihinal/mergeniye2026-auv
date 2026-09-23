void pidGuncelle()
{
  // HAREKET KOMUTLARI YORUMLARI
  String gecici_veri = "";
  byte sayici_2 = 5;
  byte sayici_3 = 0;

  float PID_veri[3] = {0, 0, 0};
  //Serial.println("PID Test");

  while(sayici_2 < komut_sayisi && sayici_3 < 3)
  {
    if(gelenKomutlar[sayici_2] == ' ')
    {
      PID_veri[sayici_3] = gecici_veri.toFloat() / 10; //10^4 hassasiyetinde
      sayici_3++;

      if(sayici_3 == 3) break;
      //Serial.println(gecici_veri);
      
      gecici_veri = "";
    }
    else gecici_veri += gelenKomutlar[sayici_2];
    sayici_2++;
  }
  if(sayici_3 > 0)
  {
    if(gelenKomutlar[3] == '1')
    {
      Kp_yunuslama = PID_veri[0];
    }
    else if(gelenKomutlar[3] == '2')
    {
      Kp_yatis = PID_veri[0];
    }
    else if(gelenKomutlar[3] == '3')
    {
      Kp_derinlik = PID_veri[0];
    }
    else if(gelenKomutlar[3] == '4')
    {
      Kp_pusula = PID_veri[0];
    }
  }
  Serial.print("YUNUSLAMA Kp_yunuslama> "); Serial.println(Kp_yunuslama);
  Serial1.print("YUNUSLAMA Kp_yunuslama> "); Serial1.println(Kp_yunuslama);

  Serial.print("YATIŞ Kp_yatis> "); Serial.println(Kp_yatis);
  Serial1.print("YATIŞ Kp_yatis> "); Serial1.println(Kp_yatis);

  Serial.print("DERİNLİK Kp_derinlik> "); Serial.println(Kp_derinlik);
  Serial1.print("DERİNLİK Kp_derinlik> "); Serial1.println(Kp_derinlik);

  Serial.print("PUSULA Kp_pusula> "); Serial.println(Kp_pusula);
  Serial1.print("PUSULA Kp_pusula> "); Serial1.println(Kp_pusula);
}
