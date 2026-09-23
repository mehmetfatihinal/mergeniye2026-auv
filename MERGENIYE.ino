#include "ALACAKART.h"
ALACA_KART Veri_Kontrol;

//PWM ÇOĞALTICI
#include "Servo_Ext_ALC.h"
Servo_Ext Ext_Servo_Kontrol;

//BASINÇ SENSÖRÜ
#include "MS5837.h"
#include <Wire.h>
MS5837 sensor;

//MİLLİS KONTROL
unsigned long frekans, hareket_zaman, ekran_zaman;
unsigned long tlm_zaman = 0; //10 Hz arayüz telemetrisi zamanlayıcısı (bkz. ekrandaGoster)

//VERİ İŞLEME
char gelenKomutlar[101];
int komut_sayisi = 0, veri[5];
int tam_deger = 360;
float sifirlama = 0; //AB komutu anındaki pusula açısı; güncel yön bu değere göre sıfırlanır
int hareket_sure = 0; //Hareket komutunun süresi (ms); süre dolunca hareket otomatik durur
bool hareket_durum = false; //Aracın istenilen eksenlerde hareketini kontrol etmek için kullanılır. Komutlar geldikçe (HF, HB, HR...) hareket durum = true olur. Bkz. komutIsleme()

//İTKİ
int ileri_komut = 0, geri_komut = 0, sol_komut = 0, sag_komut = 0, yukari_komut = 0, asagi_komut = 0;
int don_komut = 0; //Gamepad (G komutu) doğrudan dönüş itkisi (+ : sağa); motorAyarla()'da pusula PID çıkışına eklenir
int don_komut_onceki = 0; //bir önceki döngünün don_komut'u: stick BIRAKMA KENARINI yakalamak için (bkz. pidAyarla)

//PUSULA HEDEF KİLİTLEME TELAFİ SINIRI (derece): stick bırakıldığında hedef, filtrenin gecikmiş
//değerinden değil HAM yönden kilitlenir (bkz. pidAyarla). Ham veri dönüş sırasında sıçramalı
//gelebildiği için (filtrenin var oluş sebebi) tek örneğe körü körüne güvenilmez: ham ile filtreli
//arasındaki fark bu sınırı aşarsa sıçrama sayılıp eski (filtreli) davranışa düşülür.
//60°, ~375°/s'lik gerçekçi olmayan bir dönüş hızının gecikmesine karşılık gelir; normal
//kullanımda (≤210°/s → ≤34°) asla devreye girmez, yalnız bozuk örneği eler.
int pusula_kilit_max_telafi = 60;

//GAMEPAD FAILSAFE: "G <ileri> <sag> <dikey> <don>" akışı bu süre (ms) boyunca kesilirse
//tüm eksen komutları otomatik sıfırlanır (mevcut hareket_sure/hareket_zaman mekanizması kullanılır)
const int G_ZAMANASIMI = 600;

//DERİNLİK
float arac_derinlik, derinlik_offset, kalibre_derinlik;
bool derinlik_kalibre = false;

//SINIR DEĞERLER
int orta_PWM = 1500; //Stop PWM orta_PWM --> Motor_Hiz
int max_PWM = 1900;
int min_PWM = 1100;

//PID ÇIKIŞ SINIRLARI (PWM offseti): PID düzeltmesi manuel komutu (maks 300) tamamen ezemesin diye sınırlanır.
//Kütüphanedeki PID fonksiyonlarının son parametresi (50) yalnızca integral terimini sınırlar, toplam çıkışı sınırlamaz.
int pid_sinir_aci      = 150; //yunuslama, yatış, pusula için
int pid_sinir_derinlik = 250; //derinlik için (su altında daha fazla yetki gerekir)

//PUSULA KÜÇÜK SAPMA TABANI: birkaç derecelik yön hatasında P çıkışı (örn. 3° × 3 ≈ 9 PWM)
//ESC ölü bandında (~1500±25 tepkisiz) kaybolup aracı HİÇ döndüremiyordu; sapma motorlar
//çalıştıkça büyüyordu. Taban, pusula düzeltmesinin büyüklüğünü en az pusula_min_cikis yapar.
//İKİ KORUMA (zikzak önleme — bkz. pidAyarla()):
//1) Taban yalnızca ÖTELEME İTKİSİ YOKKEN uygulanır: itki altında motorlar zaten ölü bandın
//   dışında çalıştığından küçük PID farkları etkilidir; taban orada çıkışı -30/+30 kare
//   dalgaya çevirip aracı düz seyirde ZİKZAK sürüyordu.
//2) HİSTEREZİS: taban |kalan_aci| > pusula_taban_giris'te devreye girer ve hata
//   pusula_olu_aci'nin ALTINA inene kadar sürer. Tek eşikli hâli, eşiğin iki yanında
//   sürekli aç/kapa yapıp duran araçta sallanma (limit döngüsü) üretiyordu.
int  pusula_taban_giris = 2;     //derece; sapma bunu aşarsa taban devreye girer
int  pusula_olu_aci     = 1;     //derece; taban, sapma bunun altına inene kadar çalışır (bırakma eşiği)
int  pusula_min_cikis   = 30;    //PWM; ESC ölü bandını yeni aşan en küçük düzeltme (yavaş dönüş)
bool pusula_taban_aktif = false; //histerezis durumu (pidAyarla() yönetir)

//PUSULA FİLTRESİ: ham yön verisi dönüş sırasında sıçramalı/tutarsız geliyordu. Derinlik
//kalibrasyonundaki çok-örnek ortalama yaklaşımının akış hâli uygulanır: üstel kayan ortalama
//(EMA). Katsayı = yeni örneğin ağırlığı; 1.0 = filtresiz, küçüldükçe daha yumuşak ama daha
//gecikmeli (~25 Hz döngüde gecikme ≈ 1/(katsayı×25) sn; 0.2 → ~0.2 sn). Fark 0↔360
//sarmalamasına dayanıklı biçimde Koord_A_Data (en kısa açı) ile alınır. Bkz. pidAyarla()
float pusula_filtre_katsayi = 0.2;
float pusula_filtreli = -1; //-1: ilk örnek henüz alınmadı (ilk okumada ham değerle başlatılır)

//DEBUG: AD komutuyla açılıp kapatılır; saniyede bir motor/PID/komut değerlerini yazdırır. Bkz. ekrandaGoster()
bool debug_aktif = false;

//MOTOR TEST MODU: "M <kanal 1-8> <pwm>" komutuyla tek kanal doğrudan sürülür, kalanlar 1500'de tutulur.
//PID ve karışım devre dışı kalır; nötr (gerçek stop) PWM değerini bulmak ve motor yönlerini doğrulamak için.
//"M 0 0" veya AK ile kapanır. Bkz. komutIsleme(), motorAyarla()
bool test_modu = false;
int test_kanal = 1;    //1-8
int test_pwm = 1500;

//NOT: Gömülü otonom gösterim görevi (gorevIsleme.ino — kare rota + daire) kaldırıldı.
//Otonom seyir artık araç dışından, Jetson/bilgisayar üzerinde koşan görüntü işleme
//tarafından yürütülüyor (bkz. Desktop/mergen_gorus): havuz kulvar şeridi kameradan
//takip edilip düzeltme "T" ve "G" komutlarıyla gönderiliyor. Bu kart yalnız komutları
//uygular; PID'ler, mixing ve failsafe değişmedi.

//MOTORLAR
int motor_1, motor_2, motor_3, motor_4; // İtiş Motorları: 1 ön-sağ (CW), 2 ön-sol (CW), 3 arka-sağ (CCW), 4 arka-sol (CCW) — 45° vektörlü X düzeni
int motor_5, motor_6, motor_7, motor_8; // Batış Motorları: 5 ön-sağ, 6 ön-sol, 7 arka-sağ, 8 arka-sol
int motor_yon[8] = {-1, -1, -1, -1, 1, -1, 1, -1}; //Yön düzeltme: kuru testte ters yönde iten motorun değeri -1 yapılır
bool motor_aktif = false; //Motor komutIsleme() modülündeki AB, AK komutlarına göre kontrol edilir. Bkz. komutIsleme()

//PID
float hedef_yunuslama = 0, hedef_yatis = 0, hedef_derinlik = 0, hedef_pusula = 0;   //Ref_Yun = 0, Ref_Yat = 0, Ref_Der = 0, Ref_Pus = 0;
float PID_yunuslama, PID_yatis, PID_sapma, PID_derinlik, PID_pusula, PID_kalan_aci; //PID_Yun_Ref, PID_Yat_Ref, PID_Sap_Ref, PID_Der_Ref, PID_Pus_Ref, PID_kalan_aci;
float X_Acisi, Y_Acisi, Z_Acisi, Gyro_X, Gyro_Y, Gyro_Z;
float Z_Acisi_ham; //filtre ÖNCESİ ham pusula (yalnız debug/teşhis; PID filtreli Z_Acisi'yi kullanır)
int yunuslama, yatis, sapma, derinlik, pusula, kalan_aci;

//YUNUSLAMA / PITCH PID KATSAYILARI: 100Hz
float Kp_yunuslama = 3.0;
float Ki_yunuslama = 0.000;
float Kd_yunuslama = 0.5;

//YATIŞ PID / ROLL KATSAYILARI: 100Hz
float Kp_yatis = 1.5;
float Ki_yatis = 0.001;
float Kd_yatis = 0.004;

//DERİNLİK PID / 100Hz
float Kp_derinlik = 8.0;
float Ki_derinlik = 0.000;
float Kd_derinlik = 0.000;

//PUSULA PID / YAW KATSAYILARI: 100Hz
float Kp_pusula = 5;
float Ki_pusula = 0.1; //Motor/pervane asimetrisinin yarattığı kalıcı yön hatasını sıfırlar:
                        //yalnız-P denetleyici sabit bozucuda ~5-10° hatayla dengeleniyordu (HF'de
                        //sağa çapraz gidiş). Integral katkısı kütüphanede ±50 PWM ile sınırlı
                        //(pidAyarla'daki son parametre); ~25 Hz döngüde 7°'lik hata ~3-4 sn'de silinir.
                        //KOŞULLU çalışır: |kalan_aci| > 15° iken integral dondurulur (pidAyarla.ino,
                        //anti-windup) — aksi halde T 90 gibi dönüşlerde birikim hedefi aşırtıyordu.
                        //0.1 denendi: taşmayı büyüttü; 0.05 + koşullu integral dengeli.
                        //AB ve dönüş modu (don_komut) integral birikimini zaten sıfır tutar.
float Kd_pusula = 0.000;


void setup()
{
  setupAyarla();
}

void loop()
{
  komutIsleme();
  derinlikHesapla();
  pidAyarla();
  motorAyarla();
  ekrandaGoster();
}
