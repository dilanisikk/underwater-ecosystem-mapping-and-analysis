/* -------------------------------------------------------------
   UNDERWATER ECOSYSTEM MAPPER — main.c  
 Haritalama sistemi
     - current_location (X ekseni, buton ile artırılır)
     - depth_layer      (Y ekseni, 10cm bloklara ayrılır)
     - Eğim filtresi    (tilt ±15° dışıysa data reliability=0)
     - sd_log_map_data  (harita odaklı CSV)
     - Auto-location    (MPU hareket algılamayla location artırma)
---------------------------------------------------------------- */
#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <math.h>

/* 
   UART — 9600 baud
 */
#define BAUD     9600UL // saniyede 9600 bit hızında iletişim
#define UBRR_VAL ((F_CPU / (16UL * BAUD)) - 1)
void uart_init(void){
    UBRR0H=(uint8_t)(UBRR_VAL>>8);UBRR0L=(uint8_t)UBRR_VAL;
    UCSR0B=(1<<TXEN0)|(1<<RXEN0);UCSR0C=(1<<UCSZ01)|(1<<UCSZ00);}
void uart_putchar(char c){while(!(UCSR0A&(1<<UDRE0)));UDR0=c;}
void uart_puts(const char *s){while(*s)uart_putchar(*s++);}
void uart_printf(const char *fmt,...){
    char buf[120];va_list a;va_start(a,fmt);
    vsnprintf(buf,sizeof(buf),fmt,a);va_end(a);uart_puts(buf);}

/* 
   SPI + SD CARD
 */
#define SPI_DDR  DDRB
#define SPI_PORT PORTB
#define SPI_SCK  PB1
#define SPI_MOSI PB2
#define SPI_MISO PB3
#define SD_CS    PB0
#define SD_CS_LOW()  (SPI_PORT&=~(1<<SD_CS)) // Spi Protokolü , SD kartla iletişim için CS pininin LOW yapma
#define SD_CS_HIGH() (SPI_PORT|= (1<<SD_CS)) // SD kartla iletişim bitirmek için CS pinini HIGH yapma

    void spi_init_slow(void){
        SPI_DDR|=(1<<SD_CS)|(1<<SPI_SCK)|(1<<SPI_MOSI); // Pinleri output yapma (CS,SCK,MOSI)
        SPI_DDR&=~(1<<SPI_MISO); // MISO pini input, veri SD karttan geliyor
        SPI_PORT|=(1<<SD_CS)|(1<<SPI_MISO);
        SPCR=(1<<SPE)|(1<<MSTR)|(1<<SPR1)|(1<<SPR0);
        SPSR&=~(1<<SPI2X);// SPI control register- SPCR
    } 

    void spi_fast(void){ 
        SPCR=(1<<SPE)|(1<<MSTR);SPSR|=(1<<SPI2X);
    } //SPI önce düşük hızda başlatılır, verim için hızlandırılır
    uint8_t spi_transfer(uint8_t d){
        SPDR=d;
        while(!(SPSR&(1<<SPIF)));
        return SPDR;
    }

typedef enum{SD_OK=0,SD_ERR_INIT=1,SD_ERR_CMD=2,SD_ERR_RW=3}sd_err_t; // Bu 4 durumdan biri olabilir
static uint8_t sd_sdhc=0;
static void sd_dummy(uint8_t n){while(n--)spi_transfer(0xFF);} // SD karta boş clock pulse gönderiyor
static uint8_t sd_cmd(uint8_t cmd,uint32_t arg,uint8_t crc){
    SD_CS_LOW();spi_transfer(cmd|0x40);
    spi_transfer((uint8_t)(arg>>24));spi_transfer((uint8_t)(arg>>16));
    spi_transfer((uint8_t)(arg>>8)); spi_transfer((uint8_t)(arg));
    spi_transfer(crc|0x01);
    uint8_t r=0xFF;// bu deger sd karttan gelen cevabın gelip gelmedigini temsil eder
    for(uint8_t i=0;i<8;i++){r=spi_transfer(0xFF);if(!(r&0x80))break;}
    return r;}
static void sd_deselect(void){SD_CS_HIGH();spi_transfer(0xFF);} //iletişimi sonlandırma

sd_err_t sd_init(void){   // initialization state machine,  SD kartı SPI üzerinden çalışır hale gelir
    spi_init_slow();SD_CS_HIGH();sd_dummy(10);
    uint8_t r;
    for(uint8_t i=0;i<10;i++){r=sd_cmd(0,0,0x95);sd_deselect(); // kartın cevap vermesi için CMD0 gönderilir, kart yanıt verene kadar 10 deneme yapılır
        if(r==0x01)break;if(i==9)return SD_ERR_INIT;}
    r=sd_cmd(8,0x000001AA,0x87);
    if(r==0x01){uint8_t b[4];for(uint8_t i=0;i<4;i++)b[i]=spi_transfer(0xFF);
        sd_deselect();if(b[3]!=0xAA)return SD_ERR_INIT;}
    else{sd_deselect();}
    uint16_t to=2000;
    do{sd_cmd(55,0,0xFF);sd_deselect();r=sd_cmd(41,0x40000000,0xFF);sd_deselect();_delay_ms(1);} // kart hazır olana kadar beklenir (r=0x00)
    while(r!=0x00&&--to);if(!to)return SD_ERR_INIT;
    r=sd_cmd(58,0,0xFF); // kartın kapasite türünü öğrenmek için CMD58 gönderilir
    if(r==0x00){uint8_t o[4];for(uint8_t i=0;i<4;i++)o[i]=spi_transfer(0xFF);
        sd_deselect();sd_sdhc=(o[0]&0x40)?1:0;}else{sd_deselect();}
    spi_fast();return SD_OK;}

sd_err_t sd_write_sector(uint32_t sec,const uint8_t *buf){
    uint32_t addr=sd_sdhc?sec:sec*512UL; // SDHC kartlarda adresleme sektör bazlı
    uint8_t r=sd_cmd(24,addr,0xFF); //bu sektöre yazacağımızı belirtmek için CMD24 gönderilir
    if(r!=0x00){sd_deselect();return SD_ERR_RW;}
    spi_transfer(0xFF);spi_transfer(0xFE);
    for(uint16_t i=0;i<512;i++)spi_transfer(buf[i]);
    spi_transfer(0xFF);spi_transfer(0xFF);
    r=spi_transfer(0xFF);sd_deselect();
    if((r&0x1F)!=0x05)return SD_ERR_RW;
    uint16_t t=5000;SD_CS_LOW();
    while(spi_transfer(0xFF)==0x00&&--t)_delay_us(100);
    SD_CS_HIGH();spi_transfer(0xFF);
    return(t==0)?SD_ERR_RW:SD_OK;}

/* ================================================================
   SD LOGGER — iki ayrı dosya mantığı, tek sektör bloğu
    | alan       | başlangıç sector |
    | ---------- | ---------------- |
    | MAP verisi | 2048             |
    | ECO verisi | 3048             |

================================================================ */
#define SD_MAP_START  2048UL // Map verisi
#define SD_ECO_START  3048UL // Eco verisi, kartın içinde bölge ayırma
#define SD_SEC_SZ     512

/* Map logger state */
static uint32_t map_sector=SD_MAP_START+1; // +1 çünkü ilk sektör header olabilir
static uint16_t map_off=0;
static uint8_t  map_buf[SD_SEC_SZ];

/* Eco logger state */
static uint32_t eco_sector=SD_ECO_START+1;// +1 çünkü ilk sektör header olabilir
static uint16_t eco_off=0;
static uint8_t  eco_buf[SD_SEC_SZ];

static uint8_t  sd_ready=0;
static uint32_t map_rows=0; // kaç kayıt yapıldıgını tutmak icin
static uint32_t eco_rows=0;

/*  1. veri gelir
    2. RAM buffer’a yazılır
    3. dolarsa SD karta flush edilir
    4. yeni sector açılır */
static sd_err_t buf_append(uint8_t *sbuf, uint16_t *off, uint32_t *sec, // sd logger akışı 
                           const char *row, uint8_t rlen){
    if(*off+rlen>=SD_SEC_SZ){ // Veriyi RAM’de biriktir → dolunca SD karta yaz → yeni sektöre ge
        if(sd_write_sector(*sec,sbuf)!=SD_OK)return SD_ERR_RW; // buffer dolduysa SDye yaz
        (*sec)++;*off=0;memset(sbuf,0,SD_SEC_SZ);} // sec++ yeni sektöre geçme
    memcpy(sbuf+*off,row,rlen);*off+=rlen;return SD_OK;} //satır ram buffera yazılır

void sd_logger_init(void){
    if(sd_init()!=SD_OK){uart_puts("[SD] HATA\r\n");sd_ready=0;return;}
    uart_printf("[SD] OK SDHC=%d\r\n",sd_sdhc);

    memset(map_buf,0,SD_SEC_SZ);
    const char *mhdr="tick,loc_id,depth_cm,"
                     "temp_x10,ldr,current_cms,zone,reliable\r\n";  //Map header: Excel'de X=loc_id, Y=depth_cm ısı haritası için
    memcpy(map_buf,mhdr,strlen(mhdr));
    sd_write_sector(SD_MAP_START,map_buf); // sd'ye ilk blok yazılır
    memset(map_buf,0,SD_SEC_SZ);

    /* ECO header: tam ekosistem logu */
    memset(eco_buf,0,SD_SEC_SZ);
    const char *ehdr="tick,loc_id,temp_x10,ldr,"
                     "depth_cm,tilt_deg,current_cms,zone,bdi\r\n";
    memcpy(eco_buf,ehdr,strlen(ehdr));
    sd_write_sector(SD_ECO_START,eco_buf);
    memset(eco_buf,0,SD_SEC_SZ);

    sd_ready=1;uart_puts("[SD] Logger hazir (MAP+ECO)\r\n");}

/* ── Harita verisi ──────────────────────────── */
sd_err_t sd_log_map_data(uint32_t tick, uint8_t loc,
                         uint16_t depth_cm, int16_t temp_x10,
                         uint16_t ldr, int16_t current_cms,
                         uint8_t zone, uint8_t reliable){
    if(!sd_ready)return SD_ERR_INIT;
    char row[80];
    uint8_t rlen=(uint8_t)snprintf(row,sizeof(row),
        "%lu,%u,%u,%d,%u,%d,%u,%u\r\n",
        tick,loc,depth_cm,temp_x10,ldr,current_cms,zone,reliable);
    if(buf_append(map_buf,&map_off,&map_sector,row,rlen)==SD_OK) //Bu satırı Ram buffer’a koy
        {map_rows++;return SD_OK;} // map rows sayacını artır, yeni sektör açılır
    return SD_ERR_RW;} // veri kaydı başarılı değilse

/* ── Ekosistem verisi (tam log) ─────────────────────────────── */
sd_err_t sd_log_eco_data(uint32_t tick, uint8_t loc,
                         int16_t temp_x10,
                         uint16_t ldr, uint16_t depth_cm,
                         int16_t tilt, int16_t current_x10,
                         uint8_t zone, uint8_t bdi){
    if(!sd_ready)return SD_ERR_INIT;
    char row[96];
    uint8_t rlen=(uint8_t)snprintf(row,sizeof(row),
        "%lu,%u,%d,%u,%u,%d,%d.%d,%u,%u\r\n",
        tick,loc,temp_x10,ldr,depth_cm,
        tilt,current_x10/10,current_x10%10,zone,bdi);
    if(buf_append(eco_buf,&eco_off,&eco_sector,row,rlen)==SD_OK)
        {eco_rows++;return SD_OK;}
    return SD_ERR_RW;}

sd_err_t sd_flush_all(void){
    sd_err_t r=SD_OK;
    if(sd_ready&&map_off>0) r=sd_write_sector(map_sector,map_buf);
    if(sd_ready&&eco_off>0) r=sd_write_sector(eco_sector,eco_buf);
    return r;}

/* 
   I2C (TWI) — 100 kHz -- iki kablolu haberleşme protokolü
 */
#define TWBR_VAL ((F_CPU/100000UL-16)/2) // clock 100khz ayarlanır
void i2c_init(void){TWSR=0;TWBR=TWBR_VAL;TWCR=(1<<TWEN);}
static void i2c_start(void){TWCR=(1<<TWINT)|(1<<TWSTA)|(1<<TWEN);while(!(TWCR&(1<<TWINT)));}
static void i2c_stop(void) {TWCR=(1<<TWINT)|(1<<TWSTO)|(1<<TWEN);while(TWCR&(1<<TWSTO));}
static void i2c_write(uint8_t d){TWDR=d;TWCR=(1<<TWINT)|(1<<TWEN);while(!(TWCR&(1<<TWINT)));}
static uint8_t i2c_read_ack(void) {TWCR=(1<<TWINT)|(1<<TWEN)|(1<<TWEA);while(!(TWCR&(1<<TWINT)));return TWDR;}
static uint8_t i2c_read_nack(void){TWCR=(1<<TWINT)|(1<<TWEN);         while(!(TWCR&(1<<TWINT)));return TWDR;}
void i2c_write_reg(uint8_t addr,uint8_t reg,uint8_t val){ // I2C cihazındaki belirli bir register’a değer yazar
    i2c_start();i2c_write(addr<<1);i2c_write(reg);i2c_write(val);i2c_stop();}
void i2c_read_burst(uint8_t addr,uint8_t reg,uint8_t *buf,uint8_t len){ // ardısık veri okuyor
    i2c_start();i2c_write(addr<<1);i2c_write(reg);
    i2c_start();i2c_write((addr<<1)|1);
    for(uint8_t i=0;i<len;i++)buf[i]=(i<len-1)?i2c_read_ack():i2c_read_nack();
    i2c_stop();}

/*
   ADC — LDR → A0
*/
void adc_init(void){ADMUX=(1<<REFS0);ADCSRA=(1<<ADEN)|(1<<ADPS2)|(1<<ADPS1)|(1<<ADPS0);} //Sensörlerden gelen analog voltajı sayıya çevirir
uint16_t adc_read(uint8_t ch){
    ADMUX=(ADMUX&0xF8)|(ch&0x07);ADCSRA|=(1<<ADSC); //Analog voltaj / referans voltaj = dijital değer
    while(ADCSRA&(1<<ADSC));return ADC;}

/* 
   Timer1 — 1000 Hz (1ms) Hassas Zamanlayıcı
*/
volatile uint32_t sys_ticks = 0; // volatile - bu degiskeni interrupt degistirebilir
volatile uint32_t millis = 0;
static uint16_t   ms_counter = 0;

ISR(TIMER1_COMPA_vect){ //Timer eşleşince çalışan özel fonksiyon
    millis++;
    ms_counter++;
    if(ms_counter >= 1000){ // mcu her 1ms’de bir interrupt üretir
        sys_ticks++;
        ms_counter = 0;
    }
}

void timer1_init(void){
    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10); // 64 Prescaler
    OCR1A  = 249; // 16MHz / (64 * 1000) - 1 = 249 (1ms periyot)--- Timer 1 → 249’a kadar sayar
    TIMSK1 = (1 << OCIE1A);
}
/* 
   Button — PE4 = INT4
   Kısa basış (<1s)  → sayfa geçişi
   Uzun basış (≥2s)  → lokasyon artırma
   Debouncing: 20ms minimum interval between state changes
   (Wokwi'de simüle etmek için: basılı tut → bırak)
 */
volatile uint8_t  btn_flag        = 0;   /* 1=kısa, 2=uzun */
volatile uint32_t btn_press_tick  = 0;
volatile uint8_t  btn_state       = 1;   /* 1=HIGH/released, 0=LOW/pressed */
volatile uint32_t btn_last_change = 0;   /* debounce timer */

#define BTN_DEBOUNCE_MS 20     /* minimum 20ms between state changes */
#define PAGE_COUNT      3
#define LOCATION_COUNT  99
volatile uint8_t current_page     = 0;
volatile uint8_t current_location = 0;
ISR(INT4_vect){
    uint8_t pin_state = (PINE & (1<<PE4)) ? 1 : 0;
    uint32_t now = millis;

    if (pin_state == 0) { 
        // Butona BASILDI
        if (btn_state == 1) { // Eğer sistem butonun boşta olduğunu sanıyorsa
            if ((now - btn_last_change) > 50) { // 50ms gürültü filtresi
                btn_press_tick = now; // Basılma zamanını kaydet
                btn_state = 0;        // Durumu "basıldı" yap
                btn_last_change = now;
            }
        }
    } else { 
        // Buton BIRAKILDI
        if (btn_state == 0) { // Eğer sistem butonun basılı olduğunu biliyorsa
            if ((now - btn_last_change) > 50) {
                uint32_t held = now - btn_press_tick;
                
                if (held >= 1000) {
                    btn_flag = 2; // 1 saniyeden uzunsa LOKASYON DEĞİŞTİR
                } else if (held >= 50) {
                    btn_flag = 1; // 50ms ile 1 saniye arasıysa SAYFA DEĞİŞTİR
                }
                
                btn_state = 1; // Durumu tekrar 'boşta' yap
                btn_last_change = now;
            }
        }
    }
}

void button_init(void){
    DDRE &= ~(1<<PE4);         
    PORTE |= (1<<PE4); //internal pull-up resistor
    btn_state = 1; // Başlangıçta buton basılı değil
    
    // Her iki değişimi (basma ve bırakma) algılaması için ayar
    EICRB &= ~(1<<ISC41); 
    EICRB |=  (1<<ISC40); 
    
    EIMSK |= (1<<INT4); // INT4 kesmesini etkinleştir
}


/* 
   DHT22 — PH3
 */

#define DHT_DDR   DDRH
#define DHT_PORT  PORTH
#define DHT_PIN   PINH
#define DHT_BIT   PH3
#define DHT_OUTPUT()(DHT_DDR |=(1<<DHT_BIT)) 
#define DHT_INPUT() (DHT_DDR &=~(1<<DHT_BIT))
#define DHT_HIGH()  (DHT_PORT|=(1<<DHT_BIT)) // DHT22 veri hattını HIGH yapar
#define DHT_LOW()   (DHT_PORT&=~(1<<DHT_BIT)) // DHT22 veri hattını LOW yapar
#define DHT_READ()  (DHT_PIN & (1<<DHT_BIT))
typedef enum  {DHT_OK=0,DHT_ERR_TOUT=1,DHT_ERR_CRC=2}dht_err_t;
typedef struct{int16_t temp_x10;}    dht_data_t;
static dht_err_t dht_wait(uint8_t lvl,uint16_t us){
    while(us--){if(lvl?DHT_READ():!DHT_READ())return DHT_OK;_delay_us(1);}
    return DHT_ERR_TOUT;}
dht_err_t dht_read(dht_data_t *out){
    uint8_t raw[5]={0};
    DHT_OUTPUT();DHT_LOW();_delay_ms(18);DHT_HIGH();_delay_us(30);DHT_INPUT(); //pini OUTPUT yapıyor, 18 ms LOW, sonra HIGH yapıp 30 us bekliyor
    if(dht_wait(0,100)!=DHT_OK)return DHT_ERR_TOUT; // SENSÖR HANDSHAKE
    if(dht_wait(1,100)!=DHT_OK)return DHT_ERR_TOUT;
    if(dht_wait(0,100)!=DHT_OK)return DHT_ERR_TOUT;
    for(uint8_t b=0;b<5;b++)
        for(uint8_t bit=7;bit<8;bit--){
            if(dht_wait(1,70)!=DHT_OK)return DHT_ERR_TOUT;
            _delay_us(40);
            if(DHT_READ()){raw[b]|=(1<<bit);
                if(dht_wait(0,80)!=DHT_OK)return DHT_ERR_TOUT;}}
    if((uint8_t)(raw[0]+raw[1]+raw[2]+raw[3])!=raw[4])return DHT_ERR_CRC; //checksum kontrol
    int16_t t=((uint16_t)(raw[2]&0x7F)<<8)|raw[3]; //2 byte birleştiriliyor
    if(raw[2]&0x80)t=-t;out->temp_x10=t;return DHT_OK;}

/* 
   HC-SR04 — TRIG:PG5  ECHO:PE3
*/

#define TRIG_DDR  DDRG
#define TRIG_PORT PORTG
#define TRIG_BIT  PG5
#define ECHO_DDR  DDRE
#define ECHO_PIN  PINE
#define ECHO_BIT  PE3
#define HCSR_TIMEOUT_US 38000U
void hcsr_init(void){
    TRIG_DDR |= (1<<TRIG_BIT);
    TRIG_PORT &= ~(1<<TRIG_BIT);
    ECHO_DDR &= ~(1<<ECHO_BIT);
    
    /* Timer3'ü kronometre olarak kuruyoruz (Prescaler )
       16 MHz / 8 = 2 MHz (Her 1 tick = 0.5 mikrosaniye) */
    TCCR3A = 0;
    TCCR3B = (1 << CS31); 
}

uint16_t hcsr_read_cm(void){
    // 1. Trig sinyalini gönder (10us HIGH)
    TRIG_PORT |= (1<<TRIG_BIT);
    _delay_us(10);
    TRIG_PORT &= ~(1<<TRIG_BIT);
    
    // 2. Sensörden yanıt bekle (ECHO pini HIGH olana kadar)
    uint16_t timeout = 40000; // Sensör takılırsa kodu kilitlememesi için koruma
    while(!(ECHO_PIN & (1<<ECHO_BIT))){
        if(--timeout == 0) return 0;
        _delay_us(1);
    }
    
    // 3. Sinyal başladı! Timer'ı sıfırla
    TCNT3 = 0;
    
    // 4. Sinyal bitene kadar bekle (ECHO pini LOW olana kadar)
    while(ECHO_PIN & (1<<ECHO_BIT)){
        if(TCNT3 > 60000) break; // Menzil aşımı (yaklaşık 5 metre)
    }
    
    // 5. Geçen süreyi (tick) al
    uint16_t ticks = TCNT3;
    
    /* 
       HESAPLAMA:
       1 tick = 0.5 us. Gerçek Süre (us) = ticks / 2
       Ses hızı formülü (20°C): Mesafe = (Süre / 58)
       Yani: (ticks / 2) / 58 = ticks / 116
    */
    uint16_t distance = ticks / 116;

    /* 
       0-5 CM HATALI BÖLGE FİLTRESİ:
       Sensörün kör noktası (blind zone) 0-5 cm arasında
    */
    if (distance < 5) {
        return 0; // Geçersiz bölgeyi sıfır kabul et
    }
    return distance; // 5 cm ve üzerindeki gerçek mesafe
}

/* 
   MPU6050 — tilt-current + hareket algılama
 */
#define MPU_ADDR      0x68
#define MPU_PWR_MGMT  0x6B
#define MPU_ACCEL_CFG 0x1C
#define MPU_ACCEL_OUT 0x3B
#define MPU_SENS      16384.0f // 1g = 16384 raw value
#define K_TILT        1.11f //constant, akıntı tahmini scaling
#define TILT_DEADZONE 2.0f

/* Eğim filtresi: ±15° dışıysa derinlik verisi güvenilmez */
#define TILT_RELIABLE_MAX 15.0f

/* Hareket eşiği: bu g(ivme) değerinin üstündeyse "yeni lokasyon" */
#define MOTION_VERGE_G   0.25f

typedef struct{
    float tilt_deg;
    float current_cms;
    float ax_g, ay_g, az_g;   /* ham ivme (g) */
}mpu_data_t;

void mpu_init(void){
    i2c_write_reg(MPU_ADDR,MPU_PWR_MGMT,0x00);_delay_ms(100);
    i2c_write_reg(MPU_ADDR,MPU_ACCEL_CFG,0x00);_delay_ms(10);}

void mpu_read(mpu_data_t *out){
    uint8_t buf[6];i2c_read_burst(MPU_ADDR,MPU_ACCEL_OUT,buf,6);
    int16_t ax=((int16_t)buf[0]<<8)|buf[1];
    int16_t ay=((int16_t)buf[2]<<8)|buf[3];
    int16_t az=((int16_t)buf[4]<<8)|buf[5];
    out->ax_g=ax/MPU_SENS;out->ay_g=ay/MPU_SENS;out->az_g=az/MPU_SENS;
    float trad=atan2f(sqrtf(out->ax_g*out->ax_g+out->ay_g*out->ay_g),out->az_g);
    float tdeg=fabsf(trad*(180.0f/3.14159265f)-90.0f);
    out->tilt_deg=tdeg;
    out->current_cms=(tdeg<TILT_DEADZONE)?0.0f:tdeg*K_TILT;}

/* Hareket algılama: XY düzleminde toplam yatay ivme eşiği aştı mı */
uint8_t mpu_motion_detected(mpu_data_t *m){
    float horiz=sqrtf(m->ax_g*m->ax_g+m->ay_g*m->ay_g);
    return(horiz>MOTION_VERGE_G)?1:0;}

/* 
   TÜR TAHMİN MOTORU
 */
typedef struct{const char *name;const char *species;}zone_info_t;
static const zone_info_t ZONES[10]={
    {"Akintili Gecit", "Levrek,Kefal"},   // 0: Yüksek akıntılı boğazlar
    {"Gunesli Siglik", "Yengec,Denizy"},  // 1: Sığ, çok aydınlık, sıcak (<50cm)
    {"Karanlik Magara","Istakoz,Muren"},  // 2: Sığ olmasına rağmen karanlık (oyuk/mağara)
    {"Yosun Ormani",   "DenizAti,Lapina"},// 3: Orta sığlık, bitki örtüsünden dolayı loş
    {"Mercan Kusagi",  "Mercan,Vatos"},   // 4: Aydınlık, sıcak ve hafif akıntılı resif
    {"Kumluk Dip",     "Dil,Barbun"},     // 5: Orta derinlik, durgun ve aydınlık zemin
    {"Orta Su",        "Hamsi,Sargan"},   // 6: Standart pelajik (orta derinlik) su
    {"Soguk Termoklin","Uskumru,Kolyoz"}, // 7: Derinleşirken suyun aniden soğuduğu hat
    {"Derin Karanlik", "Fener,Yilan B"},  // 8: Işığın çok azaldığı 3-4 metreler
    {"Dip Cukuru",     "Karagoz,Iskor"}   // 9: Sensör sınırına yakın en dip bölgeler (>4.5m)
};

uint8_t predict_zone(uint16_t depth,uint16_t ldr,int16_t temp,int16_t cur){
    /* --- 1. ÖNCELİK: Ekstrem (Uç) Durumlar --- */
    if(cur>=50)                                                    return 0; // Yüksek akıntı (Zone 0)
    if(depth>=450)                                                 return 9; // HC-SR04 maksimum menziline yakın dip (Zone 9)
    if(depth<200 && ldr<100)                                       return 2; // Sığ ama çok karanlık: Karanlık Mağara (Zone 2)
    if(depth>=150 && temp<160)                                     return 7; // 16°C altı soğuk akıntı hattı: Termoklin (Zone 7)

    /* --- 2. ÖNCELİK: Spesifik Habitatlar (Sensör Kombinasyonları) --- */
    if(depth<50  && ldr>=600)                                      return 1; // Sığ ve güneşli
    if(depth>=50 && depth<=200 && ldr>=600 && temp>=200 && cur>=10 && cur<=40) return 4; // Aydınlık, sıcak, tatlı akıntı: Mercan
    if(depth>=50 && depth<=150 && ldr>=300 && ldr<600)             return 3; // Loş ışıklı yosunluk
    if(depth>=100&& depth<=250 && ldr>=400 && cur<15)              return 5; // Aydınlık ve durgun: Kumluk
    if(depth>=300&& depth<450  && ldr<150)                         return 8; // Işığın kaybolduğu derin bölge
    if(depth>=150&& depth<=300 && ldr>=200 && ldr<500)             return 6; // Standart orta su

    /* --- 3. ÖNCELİK: Kurtarıcı (Fallback) Mantığı --- */
    /* Sensör verileri üstteki dar aralıklara tam oturmazsa, sadece derinliğe göre en olası bölgeyi döndür */
    if(depth<50)  return 1; // Varsayılan: Sığ Kıyı
    if(depth<150) return 3; // Varsayılan: Yosun Ormanı
    if(depth<250) return 6; // Varsayılan: Orta Su
    if(depth<350) return 8; // Varsayılan: Derin Karanlık
    return 9;               // Varsayılan: Dip
}

/* ── Biyoçeşitlilik İndeksi ─────────────────────────────────── */
#define BDI_WINDOW 10  // son 10 ölçümü tutar
typedef struct{
    uint16_t depth[BDI_WINDOW];uint16_t ldr[BDI_WINDOW];
    int16_t  cur[BDI_WINDOW];uint8_t idx;uint8_t filled;}bdi_buf_t;
static bdi_buf_t bdi_buf={0};

void bdi_push(uint16_t d,uint16_t l,int16_t c){ // veriyi buffera yazar
    bdi_buf.depth[bdi_buf.idx]=d;bdi_buf.ldr[bdi_buf.idx]=l;
    bdi_buf.cur[bdi_buf.idx]=c;bdi_buf.idx=(bdi_buf.idx+1)%BDI_WINDOW;
    if(bdi_buf.idx==0)bdi_buf.filled=1;}
static uint16_t std_u16(uint16_t *a,uint8_t n){ // matematiksel işlem
    uint32_t s=0;for(uint8_t i=0;i<n;i++)s+=a[i];
    uint16_t m=(uint16_t)(s/n);uint32_t v=0;
    for(uint8_t i=0;i<n;i++){int32_t d=(int32_t)a[i]-m;v+=(uint32_t)(d*d);}
    return(uint16_t)sqrtf((float)v/n);}
uint8_t bdi_calc(void){
    uint8_t n=bdi_buf.filled?BDI_WINDOW:bdi_buf.idx;if(n<2)return 50;
    uint16_t sd_d=std_u16(bdi_buf.depth,n); // depth stability
    uint16_t sd_l=std_u16(bdi_buf.ldr,n); // light stability
    uint16_t cu[BDI_WINDOW];
    for(uint8_t i=0;i<n;i++)cu[i]=(uint16_t)(bdi_buf.cur[i]<0?0:bdi_buf.cur[i]);
    uint16_t sd_c=std_u16(cu,n); // current stability
    float nd=1.0f-(float)sd_d/200.0f;
    float nl=1.0f-(float)sd_l/400.0f;
    float nc=1.0f-(float)sd_c/50.0f; // sapma büyürse skor duser
    if(nd<0)nd=0;if(nd>1)nd=1;if(nl<0)nl=0;if(nl>1)nl=1;if(nc<0)nc=0;if(nc>1)nc=1;
    return(uint8_t)((nd*0.4f+nl*0.3f+nc*0.3f)*100.0f+0.5f);} //return final BDI skoru (0-100)
static const char* bdi_label(uint8_t b){
    if(b>=80)return "CokStabil";if(b>=60)return "Stabil";
    if(b>=40)return "Orta";if(b>=20)return "Kararsiz";return "Stres";}

/*
   HARITA YÖNETİCİSİ
   - Her lokasyon için min/max/ortalama derinlik tutar
   - Buton uzun basış VEYA MPU hareket → lokasyon artırılır
   - Hareket sonrası 3s bekleme (çift tetikleme önleme)
 */

#define MAP_MAX_LOC 99

typedef struct{
    uint16_t depth_sum;
    uint8_t  sample_count;
    uint8_t  dominant_zone;
    uint8_t  bdi_avg;
}map_cell_t;

static map_cell_t map_grid[MAP_MAX_LOC] = {0};

void map_update(uint8_t loc, uint16_t depth, uint8_t zone, uint8_t bdi){
    if(loc>=MAP_MAX_LOC)return;
    map_cell_t *c=&map_grid[loc];
    c->depth_sum+=depth;
    c->sample_count++;
    c->dominant_zone=zone;
    c->bdi_avg=(uint8_t)(((uint16_t)c->bdi_avg*(c->sample_count-1)+bdi)/c->sample_count);
}

/* UART'a grid özeti yaz */
void map_print_summary(void){
    uart_puts("\r\n=== HARITA OZETI ===\r\n");
    uart_puts("LOC | DepthAvg | Zone            | BDI | N\r\n");
    uart_puts("----|----------|-----------------|-----|---\r\n");
    for(uint8_t i=0;i<MAP_MAX_LOC;i++){
        map_cell_t *c=&map_grid[i];
        if(c->sample_count==0)continue;
        uint16_t avg_d=(c->sample_count>0)?(c->depth_sum/c->sample_count):0;
        uart_printf(" %2u | %7u  | %-15s | %3u | %u\r\n",
            i,avg_d,
            ZONES[c->dominant_zone].name,c->bdi_avg,c->sample_count);
    }
    uart_puts("===================\r\n\r\n");
}

/* 
   LCD 20x4 — I2C PCF8574 0x27
 */
#define LCD_ADDR 0x27
#define LCD_COLS 20
#define LCD_RS (1<<0)
#define LCD_EN (1<<2)
#define LCD_BL (1<<3)
static void lcd_pcf_write(uint8_t d){i2c_start();i2c_write(LCD_ADDR<<1);i2c_write(d);i2c_stop();}
static void lcd_pulse_en(uint8_t d){lcd_pcf_write(d|LCD_EN);_delay_us(1);lcd_pcf_write(d&~LCD_EN);_delay_us(50);}
static void lcd_send_nibble(uint8_t n,uint8_t m){lcd_pulse_en((n&0xF0)|LCD_BL|m);} // nibble'ı (4 bit) LCD'ye gönderir
static void lcd_send(uint8_t b,uint8_t m){lcd_send_nibble(b&0xF0,m);lcd_send_nibble((b<<4)&0xF0,m);}
#define lcd_cmd(c)  lcd_send(c,0)
#define lcd_data(c) lcd_send(c,LCD_RS)
static const uint8_t LCD_ROW_ADDR[4]={0x00,0x40,0x14,0x54};
void lcd_set_cursor(uint8_t col,uint8_t row){lcd_cmd(0x80|(LCD_ROW_ADDR[row]+col));}
void lcd_puts(const char *s){while(*s)lcd_data((uint8_t)*s++);}
void lcd_printf(uint8_t col,uint8_t row,const char *fmt,...){
    char buf[21];va_list a;va_start(a,fmt);vsnprintf(buf,sizeof(buf),fmt,a);va_end(a);
    lcd_set_cursor(col,row);lcd_puts(buf);}
void lcd_clear_all(void){lcd_cmd(0x01);_delay_ms(2);}
void lcd_init(void){
    _delay_ms(50);
    lcd_send_nibble(0x30,0);_delay_ms(5);lcd_send_nibble(0x30,0);_delay_us(200); //reset
    lcd_send_nibble(0x30,0);_delay_us(200);lcd_send_nibble(0x20,0);_delay_us(200); // 4 bit mode aktif 
    lcd_cmd(0x28);_delay_us(50);lcd_cmd(0x0C);_delay_us(50);
    lcd_cmd(0x01);_delay_ms(2);lcd_cmd(0x06);_delay_us(50);}

/* ── Sayfa 1: Çevre ─────────────────────────────────────────── */
void lcd_page_env(dht_data_t *dht,dht_err_t ok,uint16_t ldr){
    lcd_clear_all();
    lcd_printf(0,0,"[S1] L%u CEVRE",current_location);
    if(ok==DHT_OK){
        lcd_printf(0,1,"SICAKLIK:%3d.%dC         ",
            dht->temp_x10/10,dht->temp_x10%10);
    }else{lcd_printf(0,1,"T:---           ");}
    lcd_printf(0,2,"ISIK:%4u",ldr);
    lcd_printf(0,3,"BTN:sayfa  HOLD:loc");}

/* ── Sayfa 2: Ölçüm + Güvenilirlik ─────────────────────────── */
void lcd_page_depth(uint16_t depth,mpu_data_t *mpu,uint8_t reliable){
    lcd_clear_all();
    lcd_printf(0,0,"[S2] L%u OLCUM%s",current_location,reliable?"  ":"[!]");
    if(depth>0) lcd_printf(0,1,"DERINLIK:%4ucm        ",depth);
    else        lcd_printf(0,1,"DERINLIK: -- cm");
    lcd_printf(0,2,"EGIM:%3ddeg",(int16_t)mpu->tilt_deg);
    int16_t ci=(int16_t)mpu->current_cms;
    uint8_t cf=(uint8_t)((mpu->current_cms-ci)*10);
    lcd_printf(0,3,"AKIM:%2d.%dcm/s",ci,cf);}

/* ── Sayfa 3: Tür + Harita özeti ───────────────────────────── */
void lcd_page_species(uint8_t zone,uint8_t bdi){
    lcd_clear_all();
    lcd_printf(0,0,"[S3] L%u TUR",current_location);
    lcd_printf(0,1,"%-16s",ZONES[zone].name);
    lcd_printf(0,2,"BDI:%3u %s",bdi,bdi_label(bdi));
    map_cell_t *c=&map_grid[current_location];
    if(c->sample_count>0)
        lcd_printf(0,3,"N:%3u",
            c->sample_count);
    else
        lcd_printf(0,3,"Bu lokasyon bos");}

void lcd_draw_page(uint8_t pg,dht_data_t *dht,dht_err_t ok,
                   uint16_t ldr,uint16_t depth,mpu_data_t *mpu,
                   uint8_t zone,uint8_t bdi,uint8_t reliable){
    switch(pg){
        case 0:lcd_page_env(dht,ok,ldr);           break;
        case 1:lcd_page_depth(depth,mpu,reliable);  break;
        case 2:lcd_page_species(zone,bdi);          break;}}

/* 
   MAIN
*/
int main(void){
    uart_init();i2c_init();adc_init();timer1_init();
    button_init();hcsr_init();DHT_INPUT();DHT_HIGH();sei();

    mpu_init();lcd_init();

    lcd_printf(0,0,"  Ekosistem Harita");
    lcd_printf(0,1,"   Baslatiliyor...");
    lcd_printf(0,2,"  SD kart kontrol");
    _delay_ms(500);

    sd_logger_init();
    lcd_printf(0,2,sd_ready?"  SD: OK (MAP+ECO)":"  SD: HATA!       ");
    _delay_ms(1000);

    uart_puts("\r\n=== Underwater Ecosystem Mapper [Asama 7] ===\r\n");
    uart_printf("SD: %s\r\n",sd_ready?"OK":"HATA");
    uart_puts("BTN kisa=sayfa  BTN uzun(2s)=lokasyon++\r\n");
    uart_puts("MPU hareket algilama=otomatik lokasyon\r\n\r\n");

    uint32_t last_tick      = 0;
    uint32_t last_dht_tick  = 0;
    uint32_t last_flush     = 0;
    uint32_t last_motion    = 0;   /* son hareket zamanı */
    uint8_t  page_dirty     = 1;

    dht_data_t dht       = {0,0};
    dht_err_t  dht_status= DHT_ERR_TOUT;
    mpu_data_t mpu       = {0};
    uint16_t   depth     = 0;
    uint16_t   ldr       = 0;
    uint8_t    zone      = 3;
    uint8_t    bdi       = 50;
    uint8_t    reliable  = 0;

    while(1){
        /* ── Buton işle ──────────────────────────────────────── */
        if(btn_flag){
            uint8_t f=btn_flag; btn_flag=0;
            if(f==1){
                /* Kısa basış → sayfa geçişi */
                current_page=(current_page+1)%PAGE_COUNT;
                page_dirty=1;
                uart_printf(">> Sayfa: %d\r\n",current_page+1);
            } else {
                /* Uzun basış → lokasyon artır */
                current_location++;
                page_dirty=1;
                uart_printf(">> Lokasyon: %d\r\n",current_location);
                map_print_summary();
            }
        }

        /* ── DHT22 — her 2s ──────────────────────────────────── */
        if(sys_ticks-last_dht_tick>=2){
            last_dht_tick=sys_ticks;
            dht_status=dht_read(&dht);page_dirty=1;}

        /* ── Ana döngü — her saniye ──────────────────────────── */
        if(sys_ticks!=last_tick){
            last_tick=sys_ticks;

            ldr  =adc_read(0);
            depth=hcsr_read_cm();
            mpu_read(&mpu);

            /* Eğim filtresi */
            reliable=(mpu.tilt_deg<=TILT_RELIABLE_MAX)?1:0;

            /* Otomatik lokasyon: hareket algılandı ve
               son hareketten 3s geçtiyse lokasyon artır */
            if(mpu_motion_detected(&mpu)&&
               (sys_ticks-last_motion)>=3){
                last_motion=sys_ticks;
                current_location=(current_location+1)%LOCATION_COUNT;
                page_dirty=1;
                uart_printf(">> [AUTO] Lokasyon: %d\r\n",current_location);
                map_print_summary();
            }

            int16_t cur_cms=(int16_t)mpu.current_cms;
            int16_t temp=(dht_status==DHT_OK)?dht.temp_x10:200;

            zone=predict_zone(depth,ldr,temp,cur_cms);
            bdi_push(depth,ldr,cur_cms);
            bdi=bdi_calc();

            /* Harita grid güncelle */
            map_update(current_location,depth,zone,bdi);

            page_dirty=1;

            /* SD MAP log — sadece güvenilir veri */
            if(reliable){
                sd_log_map_data(sys_ticks,current_location,
                    depth,temp,ldr,cur_cms,zone,1);}
            else{
                /* Güvenilmez veriyi de logla ama reliable=0 */
                sd_log_map_data(sys_ticks,current_location,
                    depth,temp,ldr,cur_cms,zone,0);}

            /* SD ECO log — her zaman */
            int16_t cur_x10=(int16_t)(mpu.current_cms*10);
            int16_t tlt=(int16_t)mpu.tilt_deg;
            if(dht_status==DHT_OK)
                sd_log_eco_data(sys_ticks,current_location,
                    dht.temp_x10,ldr,depth,tlt,cur_x10,zone,bdi);
            else
                sd_log_eco_data(sys_ticks,current_location,
                    0,ldr,depth,tlt,cur_x10,zone,bdi);

            /* Her 10s flush */
            if(sys_ticks-last_flush>=10){
                last_flush=sys_ticks;sd_flush_all();}

            /* UART rapor */
            int16_t ci=(int16_t)mpu.current_cms;
            uint8_t cf=(uint8_t)((mpu.current_cms-ci)*10);

            if(dht_status==DHT_OK)
                uart_printf(
                    "[%lu s] LOC=%u T=%d.%dC LDR=%u "
                    "D=%ucm Tilt=%d Akim=%d.%d "
                    "Zone=%u(%s) BDI=%u Rel=%u\r\n",
                    sys_ticks,current_location,
                    dht.temp_x10/10,dht.temp_x10%10,
                    ldr,depth,tlt,ci,cf,
                    zone,ZONES[zone].name,bdi,reliable);
            else
                uart_printf(
                    "[%lu s] LOC=%u DHT_ERR LDR=%u "
                    "D=%ucm Tilt=%d Akim=%d.%d "
                    "Zone=%u(%s) BDI=%u Rel=%u\r\n",
                    sys_ticks,current_location,
                    ldr,depth,tlt,ci,cf,
                    zone,ZONES[zone].name,bdi,reliable);

                uart_printf("CSV,%lu,%u,%u,%d,%u,%d,%u,%s,%s,%u,%u\r\n",
                sys_ticks, current_location, depth,
                dht_status==DHT_OK ? dht.temp_x10 : 0,
                ldr, cur_cms, zone, ZONES[zone].name, ZONES[zone].species, bdi, reliable);
        }

        /* ── LCD yenile ──────────────────────────────────────── */
        if(page_dirty){
            page_dirty=0;
            lcd_draw_page(current_page,&dht,dht_status,
                          ldr,depth,&mpu,zone,bdi,reliable);}
    }
}