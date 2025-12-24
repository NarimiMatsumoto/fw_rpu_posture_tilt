
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "soc/gpio_sig_map.h"
#include "driver/uart.h"
#include "soc/uart_reg.h"
#include "driver/i2c_master.h"
#include "soc/spi_periph.h"
#include "hal/spi_types.h"
#include "driver/spi_common.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_sntp.h"
#include "tinyusb.h"
// #include "tusb_cdc_acm.h"
#include "tinyusb_cdc_acm.h"
#include "tinyusb_default_config.h"

// #define UART1_DATASEND_EN
#define C6_RESET_EN
#define AIMEZV
// #define TENTSURI
#define SPI_FAST_EN
#define U_USB_EN

// #define TCP_EN
#ifdef TCP_EN
#include <sys/socket.h>
#endif

#define TEST_SW 35
#define TXD 37
#define RXD 38
#ifdef AIMEZV
#define RSTN 33
#define PDN 34
#define EXEC 32
#define SPI_CS0 27
#define SPI_SCLK 30
#define SPI_MOSI 29
#define SPI_MISO 28
// RF_LDO_E : Connect to 1V LDO on AIMEZ-V
#define RF_LDO_E 21
#else
#define RSTN 5
#define PDN 4
#define EXEC 3
#define SPI_CS0 20
#define SPI_SCLK 21
#define SPI_MOSI 22
#define SPI_MISO 23
#endif

// #define DEBUG_TIMEDISP
#define TIME_RESTART_SEC 600

#define AK5816_CHIP_ID 0x61
#define AK5816_STATE_PDN 0x00
#define AK5816_STATE_LP 0x01
#define AK5816_STATE_STBY 0x03
#define AK5816_STATE_TRX 0x04
#define AK5816_STATE_SLP 0x08
#define AK5816_CORE_CHIP_INFO 0x01 /* Chip ID and Chip Version ID */
#define AK5816_CORE_PAGE_SETTING 0x02 /* Register page setting */
#define AK5816_CORE_BASIC_SETTING 0x03 /* Basic settings */
#define AK5816_CORE_MAGIC 0x04 /* T_MAGIC */
#define AK5816_CORE_SPI_ERR 0x05 /* SPI Error indication */
#define AK5816_CORE_CONT_ERR 0x06 /* Continuous Error indication */
#define AK5816_CORE_ONESHOT_ERR 0x07 /* One-shot Error indication */
#define AK5816_CORE_STATE 0x08 /* State indication */
#define AK5816_CORE_RPUSTATE 0x09 /* RPU State indication */
#define AK5816_PAGE0 0x00
#define AK5816_PAGE1 0x01
#define AK5816_PAGE2 0x02
#define AK5816_PAGE3 0x03
#define AK5816_PAGE4 0x04
#define AK5816_PAGE5 0x05
#define AK5816_PAGE6 0x06
#define AK5816_PAGE7 0x07
#define AK5816_PAGE8 0x08
#define AK5816_PAGE9 0x09
#define AK5816_PAGE10 0x0A
#define AK5816_PAGE11 0x0B
#define AK5816_PAGE12 0x0C
#define AK5816_PAGE13 0x0D

void delay(int delay);
void gpio_init(void);
void uart_init(void);
void i2c_init(void);
void led_init(void);
void led_color(int no, uint32_t rgb);
void spi_init(void);
void spi_send(uint16_t data);
void spi_sendread(uint16_t data, uint8_t* val);
void spi_sendread_16b(uint8_t* val, int wordnum);
void ak5816_write(uint8_t *p_reg_page, uint8_t page, uint8_t reg_addr, uint8_t data);
void ak5816_read(uint8_t *p_reg_page, uint8_t page, uint8_t reg_addr, uint8_t *buf);
int ak5816_start_up_demo(uint8_t *p_reg_page);
int ak5816_go_standby_demo(uint8_t *p_reg_page);
int ak5816_correction_cal_demo(uint8_t *p_reg_page);
int ak5816_go_trx_demo(uint8_t *p_reg_page);
int ak5816_go_slp_demo(uint8_t *p_reg_page);
void ak5816_error_read_demo(uint8_t *p_reg_page);
void send_data(void);
void usb_init(void);
void usb_rx_callback(int itf, cdcacm_event_t *event);
void uart_rx_check(void);
void uart_rx_check_sub(void);
void tcp_rx_check_sub(void);
void tcp_connect_send(void);
void mes_send(void);
#ifndef TENTSURI
void gpos_m(float r, float deg, float *x, float *y);
float gposv_m(float r, float deg);
void calc_pos(void);
void calc_target(void);
void conv_xyz(int ran, float deg, float ver, float *x, float *y, float *z, int *ok);
void calc_pos_e(void);
void calc_target_e(void);
#endif
#ifdef TENTSURI
void gpos_m_t(float r, float deg, float ver, float *x, float *y);
float gposv_m_t(float r, float deg, float ver);
void calc_pos_t(void);
void calc_target_t(void);
#endif
float asin_f(float x);
void cont_ini_cacl(void);
void getfloat(float *data);
void getbyte(int *data);
void getbyte2(uint8_t *data);
int cont_set_buf(void);
void cont_ini_set(void);
void cont_ini_set2(void);

int64_t time_us1, time_us2, time_us3, time_us4, time_us5, time_us6;
uint32_t time_min = 0xFFFFFFFF;
uint32_t time_max = 0;
int64_t time_sum = 0;
uint32_t time_num = 0;
uint32_t time2_min = 0xFFFFFFFF;
uint32_t time2_max = 0;
int64_t time2_sum = 0;
uint32_t time2_num = 0;
uint32_t time3_min = 0xFFFFFFFF;
uint32_t time3_max = 0;
int64_t time3_sum = 0;
uint32_t time3_num = 0;
uint32_t time_calc;
struct timeval u_tv;
uint32_t time_start_u32 = 0;
uint32_t time_calc_u32 = 0;
uint32_t time_last_u32 = 0;
int time_disp_cntr = 0;
int64_t time_start1_64 = 0;
int64_t time_start2_64 = 0;
int64_t time_restart_64 = 0;
uint8_t uarttxbuf[1024];
uint16_t uarttxbufmax = 1024;
uint16_t uarttxsize = 0;
i2c_master_dev_handle_t i2c_handle;
spi_device_handle_t spi_handle;
spi_transaction_t spi_transaction;
uint8_t val;
uint8_t ret = 0;
uint8_t reg_page = 0;
QueueHandle_t uart1_queue;

uint8_t txdatabuf[2000];
int txdatabufp = 0;
int error_flg = 0;
int restart_flg = 0;
uint16_t frame_cntr = 0;
uint8_t error_reg_buf[3] = {0,0,0};
#ifdef U_USB_EN
static uint8_t usb_rx_buf[CONFIG_TINYUSB_CDC_RX_BUFSIZE + 1];
#endif
uint8_t uart_rx_buf[256];
int uart_rx_buf_max = 256;
uint8_t usb_error = 0;
bool usb_act = false;
volatile uint8_t rxbuf[1024];
volatile uint16_t rxbufinp = 0;
volatile uint16_t rxbufoutp = 0;
uint16_t rxbufmask = 0x3FF;
uint8_t mesbuf[256];
uint8_t rec_status = 0;
int mesbufp = 0;
uint8_t status_req = 0;
bool uart1_data_send_en = false;
bool uart1_cont_en = true;

float range_lim_d = 0.0f;
float deg_lim_d = 0.0f;
int target_status_lim = 0;
int ran_buf[128];
float deg_buf[128];
float ver_buf[128];
float avebuf_r[128];
float avebuf_d[128];
#ifdef TENTSURI
float avebuf_v[128];
#endif
float inbuf_sel[128];
int list_num2 = 0;
int list_num = 0;

int target_max = 3;
float target_ran_buf[3][20];
float target_deg_buf[3][20];
float target_ver_buf[3][20];
int list_t_num_buf[3][20];
int list_num_buf[3][20];
int target_status[3];
int target_pri[3];
int target_buf_max = 20;
float omomi[128];
uint8_t com_byte[10] = { 0xAA, 0x55, 0x20, 0x01, 0x05, 0x12, 0x10, 0xFF, 0x00, 0x00 };

int cont_solo_only = 0;
float deg_keisu1 = 0.0f;
float ran_keisu1 = 0.0f;
float range_lim_d3_keisu1 = 0.0f;
float deg_lim_d3_keisu1 = 0.0f;
float deg_lim_d3_keisu2 = 0.0f;
float deg_lim_d3_keisu3 = 0.0f;
float radar_deg = 0.0f;
float radar_deg_mult = 0.0f;
float radar_deg_cos = 0.0f;
float radar_deg_sin = 0.0f;
float radar_x_offset = 0.0f;
float radar_y_offset = 0.0f;
float radar_height = 0.0f;
int cont_cut3_en = 0;
float cut3_z_h_lim = 0.0f;
float cut3_z_l_lim = 0.0f;
float x_size_m = 0.0f;
float y_size_m = 0.0f;
float x_size_m_radar_pos = 0.0f;
int cont_cut5_en = 0;
float cut5_1y = 0.0f;
float cut5_2x = 0.0f;
float cut5_3y = 0.0f;
float cut5_4x = 0.0f;
float vhosei_lvl0[3];
int vhosei_pos1[3];
float vhosei_lvl1[3];
int vhosei_pos2[3];
float vhosei_lvl2[3];
int vhosei_pos3[3];
float vhosei_lvl3[3];
float vhosei_lvl4[3];
float target_non_lim = 0.0f;
float keisu_ave_r = 0.0f;
float keisu_ave_d = 0.0f;
float keisu_ave_v = 0.0f;
int keisu_k_val_up = 0;
int keisu_k_val_down = 0;
uint8_t cont_send_ver;
uint8_t page0_0x13;
uint8_t page0_0x14;
uint8_t page1_0x0F;
uint8_t page2_0x52;
uint8_t page2_0x54;
uint8_t page2_0x55;
uint8_t page2_0x56;
uint8_t page2_0x59;
uint8_t page2_0x5A;
uint8_t page2_0x5B;
uint8_t page2_0x5C;
uint8_t page5_0x24;
uint8_t page5_0x25;
uint8_t page5_0x26;
uint8_t page5_0x27;
uint8_t rf_setting_mode = 0;
uint8_t tentsuri_mode = 0;
float kinsetu_m = 0.0f;
float reset_lim = 0.0f;
uint8_t reset_st_num = 0;
uint8_t disp_st_num = 0;
float ten_h_lim1 = 0.0f;
float ten_h_lim2 = 0.0f;
uint8_t page2_0x57;
int cont_cut6_en = 0;
float cut6_1y = 0.0f;
float cut6_2x = 0.0f;
float cut6_3y = 0.0f;
float cut6_4x = 0.0f;
float cardet_up_avekeisu = 0.0;
float cardet_down_avekeisu = 0.0;
float cardet_aveth = 0.0;
int iq_color_en = 0;
int uart_format_no = 0;
float elevation = 0.0f;

int last_k_val;
int last_k_vals[3] = {0,0,0};
float ver1_th[128];
float ver2_th[128];
float ver3_th[128];
float *verx_th;
float tposx[3];
float tposy[3];
float tposz[3];
bool target_en[3];
float sposx[128];
float sposy[128];
float sposz[128];
float asin_tbl[32];
float kinsetu_m2 = 0.0f;

bool phase_hosei_en = false;

extern void tcp_start(void);
extern void u_tcp_client(void);
extern int tcp_sock;
void *u_st_buf = NULL;
size_t u_st_buf_len = 0;
uint8_t tcp_rx_buf[256];
int tcp_rx_buf_max = 256;
bool tcp_data_send_en = false;
int tcp_sendsize = 1436;

// int disp_icon = 0;
int disp_icons[3] = {0,0,0};
int calc_mode = 0;
bool car_detect_mode = false;
uint8_t list_num_g1 = 0;
uint8_t list_num_g2 = 0;
float cardet_avebuf = 0.0;
float cardet_up_avekeisu2 = 0.0;
float cardet_down_avekeisu2 = 0.0;
float cardet_hoseiave = 0.0;
uint8_t cardet_detect = 0;
bool ele_en = false;
float radar_ele_cos = 0.0f;
float radar_ele_sin = 0.0f;
uint8_t cont_set2_ok = 0;
int cont_cutbox_ena[3];
float cut5_1ya[3];
float cut5_2xa[3];
float cut5_3ya[3];
float cut5_4xa[3];
float cut3_z_h_lima[3];
float cut3_z_l_lima[3];
uint8_t cut_check[128];
uint8_t page2_0x17 = 0;
uint8_t page2_0x18 = 0;
uint8_t page2_0x19 = 0;
uint8_t page2_0x1A = 0;
uint8_t page2_0x1B = 0;
uint8_t page2_0x1C = 0;
uint8_t page2_0x1D = 0;
uint8_t page2_0x1E = 0;
uint8_t page2_0x1F = 0;
uint8_t page2_0x20 = 0;
uint8_t page2_0x21 = 0;
uint8_t page2_0x22 = 0;
uint8_t page2_0x23 = 0;
uint8_t page2_0x24 = 0;
uint8_t page2_0x25 = 0;
uint8_t page2_0x26 = 0;
uint8_t page2_0x27 = 0;
uint8_t page2_0x28 = 0;
uint8_t page2_0x29 = 0;
uint8_t page2_0x2A = 0;
uint8_t page2_0x2B = 0;
uint8_t page2_0x2C = 0;
uint8_t page2_0x2D = 0;
uint8_t page2_0x2E = 0;
uint8_t page2_0x2F = 0;

// int dbgcntr = 0;

// Main
void app_main(void)
{
    int i, j, k, m, n;
    // esp_err_t err;
    i=0;j=0;k=0;m=0;n=0;
    i=i&j&k&m&n;

    // Initialise I/Os
    gpio_init();
    uart_init();
    i2c_init();
    spi_init();
    led_init();

    // Ethernet
#ifdef TCP_EN
    u_st_buf_len = 64;
    u_st_buf = heap_caps_aligned_alloc(0x80, u_st_buf_len, MALLOC_CAP_DMA);
    uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"u_st_buf_len, u_st_buf, %d, %p",(int)u_st_buf_len,u_st_buf);
    uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);

    tcp_start();
    delay(500);

    tcp_connect_send();

    uart1_cont_en = true;

    // for(i=0;i<10;i++)
    // {
    //     txdatabuf[i] = 'a' + i;
    // }

    // while(1)
    // {
    //     int err = send(tcp_sock, &txdatabuf[0], 10, 0);
    //     if (err < 0)
    //     {
    //         uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"Error occurred during sending: errno %d", errno);
    //         uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
    //     }
    //     else
    //     {
    //         uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"send.\n");
    //         uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
    //     }

    //     for(i=0;i<20;i++)
    //     {
    //         int len = recv(tcp_sock, tcp_rx_buf, tcp_rx_buf_max, MSG_DONTWAIT);
    //         if(len > 0)
    //         {
    //             uart_write_bytes(UART_NUM_0,tcp_rx_buf,len);
    //         }
    //         delay(100);
    //     }
    // }

#endif

    // USB CDC-ACM
#ifdef U_USB_EN
    usb_init();

    delay(500);

    // Write dummy '00' data to USB
    txdatabuf[0] = 0x00;
    tinyusb_cdcacm_write_queue(TINYUSB_CDC_ACM_0, &txdatabuf[i], 1);

    // Check if USB is active
    if(tinyusb_cdcacm_write_flush(TINYUSB_CDC_ACM_0,1000) != ESP_OK)
    {
        usb_act = false;
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"usb test send is false.\n");
        uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
    }
    else
    {
        usb_act = true;
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"usb test send is ok.\n");
        uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
    }
#endif

    // LED4 Green (power on)
    led_color(4, 0x031804);

    // Initialise parameter
    cont_ini_set();
    cont_ini_set2();
    cont_ini_cacl();

    // for (i = 0; i < 128; i++)
    // {
    //     uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"i=%d, ver=%d\n",i,(int)(ver1_th[i]* 100.0f));
    //     uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
    // }
    // while(1)
    // {
    //     delay(1000);
    // }

    // Get current time
    gettimeofday(&u_tv, NULL);
    time_us1 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;
    time_start1_64 = time_us1;
    time_restart_64 = (int64_t)(TIME_RESTART_SEC) * (int64_t)(1000000);

    // Loop
    while(1)
    {

#ifdef U_USB_EN
        // USB is active and not in restart mode
        if(usb_act && (restart_flg == 0))
        {
            // status_req[0] (Start) == 0
            while((status_req & 0x01) == 0)
            {
                delay(10);

                // uart_rx_check itself does not receive data in USB CDC mode,
                // as it uses Rx callback.
                // Instead, uart_rx_check checks if there's new data in ring buffer,
                // and parse the data. 
                uart_rx_check();
            }
            // Here, status_req[0] (Start) == 1
            // Clear status_req[1] (Stop)
            status_req &= 0x01;
        }
#else
        // uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"--------- push sw -------------\n");
        // uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
        // while(gpio_get_level(TEST_SW) != 0)
        // {
        //     delay(100);
        // }
        delay(500);
#endif

        // uart1_cont_en is true except command 0x02
        if(uart1_cont_en)
        {
            // in normal operation
            if((restart_flg == 0) && (error_flg == 0))
            {
                // status_req[0] (Start) == 0 
                while(((status_req & 0x01) == 0) && (uart1_cont_en))
                {
                    // check rx data
                    delay(10);
                    uart_rx_check();
                }
                // Here, status_req[0] (Start) == 1
                // Clear status_req[1] (Stop)
                status_req &= 0x01;
            }
        }

        restart_flg = 0;
        error_flg = 0;

        // Startup AK5816
        val = ak5816_start_up_demo(&reg_page);
        if(val != 0)
        {
            uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"ak5816_start_up_demo error!\n");
            // uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
            mes_send();
            error_flg = 1;
            // LED4 Red
            led_color(4, 0x200308);
        }
        else {
            // LED4 ON (Green)
            led_color(4, 0x031804);
        }

        // Create header for Tx data
        txdatabufp = 0;
        txdatabuf[txdatabufp] = 0xAA;
        txdatabufp++;
        if (iq_color_en == 0)
            txdatabuf[txdatabufp] = 0x56;
        else
            txdatabuf[txdatabufp] = 0x55;

        txdatabufp++;
        txdatabuf[txdatabufp] = 0x20;
        txdatabufp++;
        // Here, data is 0xAA 56/55 20

        // Get current time
        gettimeofday(&u_tv, NULL);
        time_us1 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;
        time_start_u32 = (uint32_t)(time_us1 & 0xFFFFFFFF);
        time_last_u32 = time_start_u32;
        time_start2_64 = time_us1;

        // Start automatic mode (EXEC = 1)
        if(error_flg == 0)
        {
            gpio_set_level(EXEC,1);
        }

        // LED3 ON
        led_color(3, 0x202020);

        // Initialise values
        int reg_check_cntr = 0;
        uint8_t readreg1 = 0;
        uint8_t readreg2 = 0;
        uint8_t frame_no = 0;
        int timeoutcntr = 0;
        int rpu_status = 0;
        uint8_t reg_list_num = 0;

        while(1)
        {
            // Error: TEST_SW Low, error_flg high, status_req[1] (Stop) high, or restart_flg high
            if((gpio_get_level(TEST_SW) == 0) || (error_flg != 0) || ((status_req & 0x02) != 0) || (restart_flg != 0))
            {
                // Read AK5816 error registers if error_flg is asserted
                if(error_flg == 1)
                {
                    ak5816_read(&reg_page, AK5816_PAGE0, 0x02, &error_reg_buf[0]);
                    ak5816_read(&reg_page, AK5816_PAGE0, 0x06, &error_reg_buf[1]);
                    ak5816_read(&reg_page, AK5816_PAGE0, 0x07, &error_reg_buf[2]);
                }

                // Power down AK5816
                gpio_set_level(RSTN,0);
                gpio_set_level(PDN,0);
                gpio_set_level(EXEC,0);
                // LED3 'EXEC' OFF
                led_color(1, 0x000000);
                led_color(2, 0x000000);
                led_color(3, 0x000000);
                if (error_flg != 0)
                {
                    // LED4 Red
                    led_color(4, 0x200308);
                }

                delay(200);

                // Print metrics to UART
                uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"calc_target time_min[us] = %d\n",(int)(time_min));
                uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"time_max[us] = %d\n",(int)(time_max));
                uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                time_calc = (uint32_t)(time_sum / time_num);
                uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"time_ave[us] = %d\n",(int)(time_calc));
                uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);

                uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"regread time2_min[us] = %d\n",(int)(time2_min));
                uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"time2_max[us] = %d\n",(int)(time2_max));
                uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                time_calc = (uint32_t)(time2_sum / time2_num);
                uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"time2_ave[us] = %d\n",(int)(time_calc));
                uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);

                uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"tcp or uart send time time3_min[us] = %d\n",(int)(time3_min));
                uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"time3_max[us] = %d\n",(int)(time3_max));
                uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                time_calc = (uint32_t)(time3_sum / time3_num);
                uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"time3_ave[us] = %d\n",(int)(time_calc));
                uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);

                // if(usb_act == false)
                // {
                //     uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"stop!\n");
                //     uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                //     while(1)
                //     {
                //         delay(1000);
                //     }
                // }

                // Reset value and break the loop
                frame_cntr = 0;
                status_req = 0;
                delay(100);
                break;
            }

            switch(rpu_status)
            {
                case 0: // IDLE
                    // Read R_CUR_FRAME into readreg2
                    ak5816_read(&reg_page, AK5816_PAGE2, 0x0E, &readreg2);
                    // If this is a new frame
                    if(readreg1 != readreg2)
                    {
                        // update frame_no
                        frame_no = readreg2;
                        timeoutcntr = 0;
                        // rpu_status 1: 
                        rpu_status++;

#ifdef DEBUG_TIMEDISP
                        if(time_disp_cntr < 5)
                        {
                            gettimeofday(&u_tv, NULL);
                            time_us1 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;
                            time_calc_u32 = (uint32_t)(time_us1 & 0xFFFFFFFF);
                            uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"cntr = %d\nframe_no_change, %d, %d\n",time_disp_cntr,
                            (int)(time_calc_u32 - time_start_u32), (int)(time_calc_u32 - time_last_u32));
                            uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                            time_last_u32 = time_calc_u32;
                        }
#endif
                    }
                    break;

                case 1: // check R_RPU_STATE
                    // Read R_RPU_STATE into readreg2
                    ak5816_read(&reg_page, AK5816_PAGE3, 0x09, &readreg2);
                    // if R_RPUSTATE == RPU_DONE
                    if(readreg2 == 0x0C)
                    {
#ifdef DEBUG_TIMEDISP
                        if(time_disp_cntr < 5)
                        {
                            gettimeofday(&u_tv, NULL);
                            time_us1 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;
                            time_calc_u32 = (uint32_t)(time_us1 & 0xFFFFFFFF);
                            uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"reg check 0x0C OK, %d, %d\n",
                            (int)(time_calc_u32 - time_start_u32), (int)(time_calc_u32 - time_last_u32));
                            uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                            time_last_u32 = time_calc_u32;
                        }
#endif

                        // Read data
                        ak5816_write(&reg_page, AK5816_PAGE3, 0x0A, 0x10); //TGTLST_HOLD
                        ak5816_write(&reg_page, AK5816_PAGE3, 0x0E, 0x00); //TGT_ID = 0, this updates R_CNT
                        ak5816_read(&reg_page, AK5816_PAGE3, 0x1B, &reg_list_num); // Reserved read
                        // uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"Reserved read reg_list_num = %d\n", reg_list_num);
                        // uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                        ak5816_write(&reg_page, AK5816_PAGE3, 0x0A, 0x11); //SEQRD_ST Start sequential

                        gettimeofday(&u_tv, NULL);
                        time_us3 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;

                        if (iq_color_en == 0) // SEQRD_DATASEL=1: ID/Range/Azi/Ele = 32b / target
                        {
                            // Read 256 x 16b: 128 targets
                            spi_sendread_16b(&txdatabuf[3],256);
                        }
                        else // SEQRD_DATASEL=0: ID/Range/Azi/Ele/I/Q = 80b / target
                        {
                            // Read 640 x 16b: 128 targets
                            spi_sendread_16b(&txdatabuf[3],640);
                        }

                        ak5816_write(&reg_page, AK5816_PAGE3, 0x0A, 0x10); //SEQRD END
                        ak5816_write(&reg_page, AK5816_PAGE3, 0x0A, 0x00); //TGTLST_UPDATE

#ifdef DEBUG_TIMEDISP
                        if(time_disp_cntr < 5)
                        {
                            gettimeofday(&u_tv, NULL);
                            time_us1 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;
                            time_calc_u32 = (uint32_t)(time_us1 & 0xFFFFFFFF);
                            uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"Reg16 read end, SetTGTLST_UPDATE, %d, %d\n",
                            (int)(time_calc_u32 - time_start_u32), (int)(time_calc_u32 - time_last_u32));
                            uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                            time_last_u32 = time_calc_u32;
                        }
#endif

                        gettimeofday(&u_tv, NULL);
                        time_us4 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;
                        time_calc = (uint32_t)(time_us4 - time_us3);
                        time2_sum += time_calc;
                        time2_num++;
                        if(time_calc < time2_min)
                            time2_min = time_calc;
                        if(time_calc > time2_max)
                            time2_max = time_calc;


                        gettimeofday(&u_tv, NULL);
                        time_us1 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;

                        // number of targets
                        list_num = 0;

                        // j: read address for txdatabuf
                        j = 3 + 1;

                        // k: bytes per target
                        if (iq_color_en == 0)
                            k = 4;
                        else
                            k = 10;

                        // if (calc_mode == 0)
                        if ((calc_mode == 0) && (ele_en == false))
                        {
                            // i: id
                            for (i = 0; i < 128; i++)
                            {
                                // range
                                ran_buf[i] = txdatabuf[j];
                                // azimuth
                                ver_buf[i] = asin_tbl[txdatabuf[j + 1] & 0x1F];
                                // elevation
                                deg_buf[i] = asin_tbl[txdatabuf[j + 2] & 0x1F];
                                if (ran_buf[i] != 0)
                                {
                                    // increment number of targets
                                    list_num++;
                                }
                                // j: read address, incremented by k bytes
                                j += k;
                            }
                        }
                        else
                        {
                            for (i = 0; i < 128; i++)
                            {
                                ran_buf[i] = txdatabuf[j];
                                ver_buf[i] = txdatabuf[j + 1];
                                deg_buf[i] = txdatabuf[j + 2];
                                if (ran_buf[i] != 0)
                                {
                                    list_num++;
                                }
                                j += k;
                            }
                        }


#ifdef TENTSURI
                        calc_pos_t();
                        calc_target_t();
#else
                        if (ele_en)
                        {
                            calc_pos_e();
                            calc_target_e();
                        }
                        else
                        {
                            calc_pos();
                            calc_target();
                        }
#endif

                        gettimeofday(&u_tv, NULL);
                        time_us2 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;
                        time_calc = (uint32_t)(time_us2 - time_us1);
                        time_sum += time_calc;
                        time_num++;
                        if(time_calc < time_min)
                            time_min = time_calc;
                        if(time_calc > time_max)
                            time_max = time_calc;

                        time_us5 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;
                        
                        send_data();

                        gettimeofday(&u_tv, NULL);
                        time_us6 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;
                        time_calc = (uint32_t)(time_us6 - time_us5);
                        time3_sum += time_calc;
                        time3_num++;
                        if(time_calc < time3_min)
                            time3_min = time_calc;
                        if(time_calc > time3_max)
                            time3_max = time_calc;
                        
                        if(usb_error == 4) // Send Failed
                        {
                            error_flg = 2;
                        }

                        timeoutcntr = 0;
                        readreg1 = frame_no;
                        rpu_status = 0;

#ifdef DEBUG_TIMEDISP
                        if(time_disp_cntr < 5)
                        {
                            gettimeofday(&u_tv, NULL);
                            time_us1 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;
                            time_calc_u32 = (uint32_t)(time_us1 & 0xFFFFFFFF);
                            uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"usb send end, %d, %d\n",
                            (int)(time_calc_u32 - time_start_u32), (int)(time_calc_u32 - time_last_u32));
                            uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                            time_last_u32 = time_calc_u32;
                            time_disp_cntr++;
                        }
#endif


                        //debug
                        // dbgcntr++;
                        // if(dbgcntr >= 20)
                        // {
                        //     dbgcntr = 0;
                        //     uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"tcp or uart send time time3_min[us] = %d\n",(int)(time3_min));
                        //     uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                        //     uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"time3_max[us] = %d\n",(int)(time3_max));
                        //     uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                        //     time_calc = (uint32_t)(time3_sum / time3_num);
                        //     uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"time3_ave[us] = %d\n",(int)(time_calc));
                        //     uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                        // }

                        // dbgcntr++;
                        // if(dbgcntr >= 100)
                        // {
                        //     uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"C6 stop!\n");
                        //     uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                        //     gpio_set_level(54,0);       // GPIO54 C6 EN (Reset)
                        //     while(1)
                        //     {
                        //         delay(1000);
                        //     }
                        // }



                    }
                    break;
            }
            timeoutcntr++;
            if(timeoutcntr >= 1000)
            {
                // printf("timeoutcntr = %d\n",timeoutcntr);
                uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"timeoutcntr = %d\n",timeoutcntr);
                mes_send();
                error_flg = 1;
            }

            reg_check_cntr++;
            if(reg_check_cntr >= 30)
            {
                reg_check_cntr = 0;
                ak5816_read(&reg_page, AK5816_PAGE0, 0x02, &val);
                if(val != 0)
                {
                    // printf("err(0x02) is 0x%02x\n", val);
                    uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"err(0x02) is 0x%02x\n", val);
                    mes_send();
                    error_flg = 1;
                }
                ak5816_read(&reg_page, AK5816_PAGE0, 0x06, &val);
                if(val != 0)
                {
                    // printf("err(0x06) is 0x%02x\n", val);
                    uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"err(0x06) is 0x%02x\n", val);
                    mes_send();
                    error_flg = 1;
                }
                ak5816_read(&reg_page, AK5816_PAGE0, 0x07, &val);
                if(val != 0)
                {
                    // printf("err(0x07) is 0x%02x\n", val);
                    uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"err(0x07) is 0x%02x\n", val);
                    mes_send();
                    error_flg = 1;
                }
                // Read RPU Error
                for (int aidx = 0x0F; aidx <= 0x11; aidx++) 
                {
                    ak5816_read(&reg_page, AK5816_PAGE2, aidx, &val);
                    if (val != 0)
                    {
                        // printf("Err: Page 2 Addr 0x%02x: 0x%02x\n", aidx, val);
                        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"Err: Page 2 Addr 0x%02x: 0x%02x\n", aidx, val);
                        mes_send();
                    }
                }
                // Read other errors
                for (int aidx = 0x0A; aidx <= 0x21; aidx++) 
                {
                    ak5816_read(&reg_page, AK5816_PAGE4, aidx, &val);
                    if (val != 0)
                    {
                        // printf("Err: Page 4 Addr 0x%02x: 0x%02x\n", aidx, val);
                        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"Err: Page 4 Addr 0x%02x: 0x%02x\n", aidx, val);
                        mes_send();
                    }
                }

                gettimeofday(&u_tv, NULL);
                time_us1 = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;
                if((time_us1 - time_start2_64) > time_restart_64)
                {
                    restart_flg = 1;
                    uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"--- restart! ---\n");
                    // uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                    mes_send();
                }
            }

            // Check and parse Rx data (from PC)
            uart_rx_check();

            delay(1);
        }

    }

}

void delay(int delay)
{
    // uint32_t delay2 = (delay + 9) / 10;
    uint32_t delay2 = delay;
    vTaskDelay(delay2);
}

void gpio_init(void)
{

#ifdef AIMEZV
    // GPIO21 Output
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << RF_LDO_E),
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    // GPIO21 High
    gpio_set_level(RF_LDO_E, 1);
#endif

    gpio_config_t gpio_conf;
    gpio_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_conf.mode = GPIO_MODE_INPUT;
    gpio_conf.pin_bit_mask = (1ULL<<TEST_SW);
    gpio_conf.pull_down_en = 0;
    gpio_conf.pull_up_en = 0;
    gpio_conf.hys_ctrl_mode = GPIO_HYS_SOFT_DISABLE;
    gpio_config(&gpio_conf);

    gpio_config_t gpio_conf2;
    gpio_conf2.intr_type = GPIO_INTR_DISABLE;
    gpio_conf2.mode = GPIO_MODE_OUTPUT;
#ifdef C6_RESET_EN
    gpio_conf2.pin_bit_mask = (1ULL<<RSTN)|(1ULL<<PDN)|(1ULL<<EXEC)|(1ULL<<54);
#else
    gpio_conf2.pin_bit_mask = (1ULL<<RSTN)|(1ULL<<PDN)|(1ULL<<EXEC);
#endif

    gpio_conf2.pull_down_en = 0;
    gpio_conf2.pull_up_en = 0;
    gpio_conf2.hys_ctrl_mode = GPIO_HYS_SOFT_DISABLE;
    gpio_config(&gpio_conf2);
    gpio_set_level(RSTN,0);
    gpio_set_level(PDN,0);
    gpio_set_level(EXEC,0);
#ifdef C6_RESET_EN
    gpio_set_level(54,0);
#endif

#ifdef AIMEZV
    // No use pin Pull Up
    gpio_config_t gpio_conf3;
    gpio_conf3.intr_type = GPIO_INTR_DISABLE;
    gpio_conf3.mode = GPIO_MODE_DISABLE;
    gpio_conf3.pin_bit_mask = (1ULL<<2)|(1ULL<<3)|(1ULL<<4)|(1ULL<<5)|(1ULL<<9)|(1ULL<<10)|(1ULL<<11)|(1ULL<<12)|(1ULL<<13)
                                |(1ULL<<20)|(1ULL<<43)|(1ULL<<50)|(1ULL<<51)|(1ULL<<52)|(1ULL<<53);
    gpio_conf3.pull_down_en = 0;
    gpio_conf3.pull_up_en = 1;
    gpio_conf3.hys_ctrl_mode = GPIO_HYS_SOFT_DISABLE;
    gpio_config(&gpio_conf3);
#else
    // No use pin Pull Up
    gpio_config_t gpio_conf3;
    gpio_conf3.intr_type = GPIO_INTR_DISABLE;
    gpio_conf3.mode = GPIO_MODE_DISABLE;
    gpio_conf3.pin_bit_mask = (1ULL<<15)|(1ULL<<27)|(1ULL<<43)|(1ULL<<45)|(1ULL<<46)|(1ULL<<47)|(1ULL<<48);
    gpio_conf3.pull_down_en = 0;
    gpio_conf3.pull_up_en = 1;
    gpio_conf3.hys_ctrl_mode = GPIO_HYS_SOFT_DISABLE;
    gpio_config(&gpio_conf3);
#endif

}

void uart_init(void)
{
    uart_config_t uart_conf = {
    // .baud_rate = 115200,
    .baud_rate = 921600,
    .data_bits = UART_DATA_8_BITS,
    .parity = UART_PARITY_DISABLE,
    .stop_bits = UART_STOP_BITS_1,
    .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    .source_clk = UART_SCLK_DEFAULT,
    };
    int intr_alloc_flags = 0;
    // uart_driver_install(UART_NUM_0,1024,0,0,NULL,intr_alloc_flags);
    uart_driver_install(UART_NUM_0,1024,2048,10,&uart1_queue,intr_alloc_flags);
    uart_param_config(UART_NUM_0,&uart_conf);
    uart_set_pin(UART_NUM_0, TXD, RXD, -1, -1);
}

#ifdef AIMEZV
void i2c_init(void)
{
    i2c_master_bus_config_t i2c_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = 23,
        .sda_io_num = 22,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle;
    i2c_new_master_bus(&i2c_config, &bus_handle);
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x75,
        .scl_speed_hz = 100000,
    };
    i2c_master_bus_add_device(bus_handle, &dev_cfg, &i2c_handle);
}
#else
void i2c_init(void)
{
    i2c_master_bus_config_t i2c_config = {
        .clk_source = LP_I2C_SCLK_XTAL_D2,
        .i2c_port = LP_I2C_NUM_0,
        // .scl_io_num = 7,
        // .sda_io_num = 8,
        .scl_io_num = 8,
        .sda_io_num = 7,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle;
    i2c_new_master_bus(&i2c_config, &bus_handle);
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        // .device_address = 0x18,
        .device_address = 0x30,
        .scl_speed_hz = 100000,
    };
    // dev_cfg.flags.disable_ack_check = true;
    i2c_master_bus_add_device(bus_handle, &dev_cfg, &i2c_handle);
}
#endif

void led_init(void)
{
#ifdef AIMEZV
    uint8_t led_buf[2];
    led_buf[0] = 0x02;
    led_buf[1] = 0x58;  // Night Mode, bright_dis, fade32ms
    i2c_master_transmit(i2c_handle, led_buf, 2, -1);
    led_buf[0] = 0x0F;
    led_buf[1] = 0x1F;  // PG off
    i2c_master_transmit(i2c_handle, led_buf, 2, -1);
    led_color(1,0x000000);
    led_color(2,0x000000);
    led_color(3,0x000000);
    led_color(4,0x000000);
#endif
}

void led_color(int no, uint32_t rgb)
{
#ifdef AIMEZV
    if ((1 <= no) && (no <= 4))
    {
        uint8_t led_buf[2];
        led_buf[0] = (uint8_t)(no * 3);
        led_buf[1] = (uint8_t)((rgb >> 16) & 0xFF);
        i2c_master_transmit(i2c_handle, led_buf, 2, -1);
        led_buf[0]++;
        led_buf[1] = (uint8_t)((rgb >> 8) & 0xFF);
        i2c_master_transmit(i2c_handle, led_buf, 2, -1);
        led_buf[0]++;
        led_buf[1] = (uint8_t)(rgb & 0xFF);
        i2c_master_transmit(i2c_handle, led_buf, 2, -1);
    }
#endif
}

void spi_init(void)
{
    esp_err_t err;

    spi_bus_config_t spi_buscfg = {
        .miso_io_num = SPI_MISO,
        .mosi_io_num = SPI_MOSI,
        .sclk_io_num = SPI_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 16,
    };

#ifdef SPI_FAST_EN
    err = spi_bus_initialize(SPI2_HOST, &spi_buscfg, SPI_DMA_DISABLED);
#else
    err = spi_bus_initialize(SPI2_HOST, &spi_buscfg, SPI_DMA_CH_AUTO);
#endif
    if(err != ESP_OK)
    {
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"spi_bus_initialize=%d\n",err);
        uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
    }

    spi_device_interface_config_t spi_devcfg = {
        .command_bits = 0,
        .address_bits = 0,
        .dummy_bits = 0,
        .mode = 0,
#ifdef SPI_FAST_EN
        .clock_speed_hz = 20000000,
#else
        .clock_speed_hz = 10000000,
#endif
        .duty_cycle_pos = 0,
        .cs_ena_pretrans = 0,
        .cs_ena_posttrans = 0,
        .input_delay_ns = 0,
        .spics_io_num = SPI_CS0,
        .flags = 0,
        .queue_size = 1,
    };
    err = spi_bus_add_device(SPI2_HOST, &spi_devcfg, &spi_handle);
    if(err != ESP_OK)
    {
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"spi_bus_add_device=%d\n",err);
        uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
    }

    spi_transaction.flags = SPI_TRANS_USE_RXDATA | SPI_TRANS_USE_TXDATA;
    spi_transaction.length = 16;
    spi_transaction.rxlength = 16;

#ifdef SPI_FAST_EN
    spi_transaction.tx_data[0] = 0;
    spi_transaction.tx_data[1] = 0;
    spi_device_polling_transmit(spi_handle,&spi_transaction); // send 1 times for reg set
    volatile uint32_t *spi_reg1 = (uint32_t *)0x500d0034;
    *spi_reg1 = 0; //SPI_DMA_INT_ENA_REG clear
#endif
}

#ifdef SPI_FAST_EN
void spi_send(uint16_t data)
{
    volatile uint32_t *spi_cmd_reg = (uint32_t *)0x500d0000;
    volatile uint32_t *spi_databuf0_reg = (uint32_t *)0x500d0098;
    data = (data >> 8) | (data << 8);
    *spi_databuf0_reg = data;
    *spi_cmd_reg |= 0x01000000;   //SPI_USER Set(1<<24)
    while((*spi_cmd_reg & 0x01000000) != 0);
}

void spi_sendread(uint16_t data, uint8_t* val)
{
    volatile uint32_t *spi_cmd_reg = (uint32_t *)0x500d0000;
    volatile uint32_t *spi_databuf0_reg = (uint32_t *)0x500d0098;
    data = (data >> 8) | (data << 8);
    *spi_databuf0_reg = data;
    *spi_cmd_reg |= 0x01000000;   //SPI_USER Set(1<<24)
    while((*spi_cmd_reg & 0x01000000) != 0);
    *val = (uint8_t)((*spi_databuf0_reg >> 8) & 0xFF);
}

void spi_sendread_16b(uint8_t* val, int wordnum)
{
    volatile uint32_t *spi_cmd_reg = (uint32_t *)0x500d0000;
    volatile uint32_t *spi_databuf0_reg = (uint32_t *)0x500d0098;
    uint32_t readdata;
    for(int i=0;i<wordnum;i++)
    {
        *spi_databuf0_reg = 0;
        *spi_cmd_reg |= 0x01000000;   //SPI_USER Set(1<<24)
        while((*spi_cmd_reg & 0x01000000) != 0);
        readdata = *spi_databuf0_reg;
        *val = (uint8_t)(readdata & 0xFF);
        val++;
        *val = (uint8_t)((readdata >> 8) & 0xFF);
        val++;
    }
}

#else
void spi_send(uint16_t data)
{
    spi_transaction.tx_data[0] = (uint8_t)((data >> 8) & 0xFF);
    spi_transaction.tx_data[1] = (uint8_t)(data & 0xFF);
    spi_device_polling_transmit(spi_handle,&spi_transaction);
}

void spi_sendread(uint16_t data, uint8_t* val)
{
    spi_transaction.tx_data[0] = (uint8_t)((data >> 8) & 0xFF);
    spi_transaction.tx_data[1] = (uint8_t)(data & 0xFF);
    spi_device_polling_transmit(spi_handle,&spi_transaction);
    *val = spi_transaction.rx_data[1];
}

void spi_sendread_16b(uint8_t* val, int wordnum)
{
  for(int i=0;i<wordnum;i++)
  {
    spi_transaction.tx_data[0] = 0xFF;
    spi_transaction.tx_data[1] = 0xFF;
    spi_device_polling_transmit(spi_handle,&spi_transaction);
    *val = spi_transaction.rx_data[0];
    val++;
    *val = spi_transaction.rx_data[1];
    val++;
  }
}
#endif

void ak5816_write(uint8_t *reg_page, uint8_t page, uint8_t reg_addr, uint8_t data)
{
    uint16_t senddata;

    if (*reg_page != page){
        senddata = (AK5816_CORE_PAGE_SETTING <<8) | (page & 0x0F);
        spi_send(senddata);
        *reg_page = page;
        // printf("Change register page %02d\r\n", page);
    }

    reg_addr = reg_addr & 0x7F; // write bit 0

    senddata =  (reg_addr << 8) | data;
    spi_send(senddata);

    // printf("Write (page, addr, data) is (%02d, 0x%02x, 0x%02x)\r\n", page, reg_addr, data);

}

void ak5816_read(uint8_t *reg_page, uint8_t page, uint8_t reg_addr, uint8_t *buf)
{
    uint16_t senddata;
    uint16_t addr;

    if (*reg_page != page){
        senddata = (AK5816_CORE_PAGE_SETTING <<8) | (page & 0x0F);
        spi_send(senddata);
        *reg_page = page;
        // printf("Change register page %02d\r\n", page);
    }

    addr = (reg_addr | 0x80) <<8; // read bit 1
    spi_sendread(addr, buf);

    // printf("Read (page, addr, data) is (%02d, 0x%02x, 0x%02x)\r\n", page, reg_addr, *buf);

}

int ak5816_start_up_demo(uint8_t *p_reg_page)
{
    uint8_t ret;

    *p_reg_page = 0;
    gpio_set_level(PDN,0);
    gpio_set_level(PDN,0);
    delay(2);   // waiting for 2ms

    // printf("---AK5816 IC reset & start up----\n");
    uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"---AK5816 IC reset & start up----\n");
    mes_send();
    gpio_set_level(PDN,1);  // PDN High
    delay(1);

    // Chip ID check
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, AK5816_CORE_CHIP_INFO, &ret);
    if (ret != AK5816_CHIP_ID){
        // printf("%s : Chip ID is incorrect. IC is not AK5816(0x%02x).\n", __FUNCTION__, ret);
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"%s : Chip ID is incorrect. IC is not AK5816(0x%02x).\n", __FUNCTION__, ret);
        mes_send();
        return -1;
    }
    // Error check after PDN released
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x02, &ret);
    if ((ret & 0x70) != 0x00){
        // printf("%s : Error detected after PDN released. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"%s : Error detected after PDN released. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        mes_send();
        return -1;
    }

    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, AK5816_CORE_BASIC_SETTING, &ret);

    delay(24); // waiting for more than 24ms
    gpio_set_level(RSTN,1); // RSTN High
    delay(1);

    // Error check after reset released
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x02, &ret);
    if ((ret & 0x70) != 0x00){
        // printf("%s : Error detected after RSTN released. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"%s : Error detected after RSTN released. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        mes_send();
        return -1;
    }
    // Chip state check
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, AK5816_CORE_STATE, &ret);
    if ((ret & 0x3F) != AK5816_STATE_LP){
        // printf("%s : IC is not in LP state(0x%02x).\n", __FUNCTION__, ret);
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"%s : IC is not in LP state(0x%02x).\n", __FUNCTION__, ret);
        mes_send();
        return -1;
    }

    ak5816_write(p_reg_page, AK5816_PAGE0, 0x0B, 0x30); // STB to TRX time / TRX error ignored running / trigger input setting
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x0D, 0x09); // Internal trigger period: (Value x 10) + 10ms
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x35, 0x00); // SSETCNTA : 16chirp only in RPU mode
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x2F, 0x01); // SFSWEEPA: If this is 1, "- (256 - Value) x 40" MHz. If this is 0, "Value x 40" MHz.
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x30, 0x83); // SFSWEEPA : ex. -7GHz(81)/-5GHz(131)/-3GHz(181)/-1GHz(231)/1GHz(25)/3GHz(75)/5GHz(125)/7GHz(175)
//    ak5816_write(p_reg_page, AK5816_PAGE0, 0x1A, 0x36); // SFCWA : (256 * this value) + another value
//    ak5816_write(p_reg_page, AK5816_PAGE0, 0x1B, 0x37); // SFCWA : another value    ex. 64GHz (256*54+176) / 63.879GHz (256*54+55)
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x1A, 0x2F); // SFCWA : (256 * this value) + another value
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x1B, 0xA8); // SFCWA : another value    ex. 62.2GHz (25647+168)

    ak5816_write(p_reg_page, AK5816_PAGE0, 0x19, 0x01); // SFCWA activate
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x1F, 0x00); // SWAIT1A : 12.5ns x {(256 x this value) + another value} + 12.5ns
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x20, 0x9B); // SWAIT1A : another value    ex. (12.5*(256*0+155)+12.5)=1.950us
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x27, 0x01); // STM1A : 12.5ns x {(256 x this value) + another value} + 12.5ns
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x28, 0xFF); // STM1A : another value    ex. (12.5*(256*5+47)+12.5)=16.6us  / (12.5*(256*1+255)+12.5)=6.40us
 //   ak5816_write(p_reg_page, AK5816_PAGE0, 0x23, 0x00); // SWAIT2A : 12.5ns x {(256 x this value) + another value} + 12.5ns
 //   ak5816_write(p_reg_page, AK5816_PAGE0, 0x24, 0x00); // SWAIT2A : another value    ex. (12.5*(256*0+2)+12.5)=0.0375us  /  (12.5*(256*0+0)+12.5)=0.0125us
 //   ak5816_write(p_reg_page, AK5816_PAGE0, 0x2B, 0x00); // STM2A : 12.5ns x {(256 x this value) + another value} + 12.5ns
 //   ak5816_write(p_reg_page, AK5816_PAGE0, 0x2C, 0x00); // STM2A : another value    ex. (12.5*(256*0+159)+12.5)=2.000us
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x23, 0x00); // SWAIT2A : 12.5ns x {(256 x this value) + another value} + 12.5ns
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x24, 0x01); // SWAIT2A : another value    ex. (12.5*(256*0+1)+12.5)=0.025us
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x2B, 0x00); // STM2A : 12.5ns x {(256 x this value) + another value} + 12.5ns
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x2C, 0x01); // STM2A : another value    ex. (12.5*(256*0+1)+12.5)=0.025us

    ak5816_write(p_reg_page, AK5816_PAGE0, 0x0F, 0x33); // CSI-2 Sampling point setting   ex. 0x33 = Not auto sampling point, 256 points for set A/B
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x12, 0x53); // R-FFT Window / Decimation Filter / RPU Sampling point setting
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x15, 0x20); // Sampling freq. / Digital filter for 20Msps case  ex. "0x20" = 53.3Msps
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x38, 0x00); // CWAIT1A : 12.5ns x {(256 x this value) + another value}
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x39, 0x50); // CWAIT1A : another value    ex. 12.5*(256*0+80)= 1.0us  /  12.5*(256*0+40)= 0.5us
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x13, 0x66); // (Add.0x13) HPF1 and HPF2 : Fc (0x22)400kHz -> (0x66)4MHz
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x14, 0x05); // (Add.0x14) Rx Gain settings : PGA gain (0x02)0dB -> (0x05)9dB
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x1E, 0xC8); // (Add.0x1E) SWAIT0 Default:Min.+ (12.5ns*200)=2.5us
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x73, 0x00); // (Add.0x73) Masked Saturation detect area
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x74, 0x50); // 86 (Add.0x74) Masked Saturation detect area : 1.075us(86) 1.0us(80)
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x72, 0x01); // (Add.0x72) Enable Masked Saturation detect area
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x0E, 0x7F); // (Add.0x0E) Initial CAL setting (127(0x7F):Default)
//    ak5816_write(p_reg_page, AK5816_PAGE1, 0x0F, 0x2F); // (Add.0x0F) Initial CAL setting (47(0x2F):Default)
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x0F, 0x2D); // (Add.0x0F) Initial CAL setting (45(0x2D):Disable TXG)

    ak5816_write(p_reg_page, AK5816_PAGE1, 0x10, 0x3E); // (Add.0x10) Correction CAL setting (62(0x3E):Default)
//    ak5816_write(p_reg_page, AK5816_PAGE1, 0x11, 0x2F); // (Add.0x11) Correction CAL setting (47(0x2F):Default)
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x11, 0x00); // (Add.0x11) Correction CAL setting (00(0x00):Disable SVCO/STDC/SLIN/TXG/RXG)

//    ak5816_write(p_reg_page, AK5816_PAGE1, 0x12, 0x27); // 54 (Add.0x12) Frequency during TXG/RXG CAL : 64GHz(54) 60GHz(39)
//    ak5816_write(p_reg_page, AK5816_PAGE1, 0x13, 0x10); // 176 (Add.0x13) Frequency during TXG/RXG CAL : 64GHz(176) 60GHz(16)
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x12, 0x27); // 39 (Add.0x12) Frequency during TXG/RXG CAL : 64GHz(54) 60GHz(39)
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x13, 0x10); // 16 (Add.0x13) Frequency during TXG/RXG CAL : 64GHz(176) 60GHz(16)

//    ak5816_write(p_reg_page, AK5816_PAGE5, 0x24, 0x02); // (Add.0x24) TXG CAL Target level : +6dBm(Default,2)
//    ak5816_write(p_reg_page, AK5816_PAGE5, 0x25, 0x66); // (Add.0x25) TXG CAL Target level : +6dBm(Default,102)
    ak5816_write(p_reg_page, AK5816_PAGE5, 0x24, 0x02); // (Add.0x24) TXG CAL Target level : +5dBm(200h=512d)
    ak5816_write(p_reg_page, AK5816_PAGE5, 0x25, 0x00); // (Add.0x25) TXG CAL Target level : +5dBm(200h=512d)

    ak5816_write(p_reg_page, AK5816_PAGE5, 0x26, 0x93); // (Add.0x26) TXG CAL Reference level 168(Default)
    ak5816_write(p_reg_page, AK5816_PAGE5, 0x27, 0x06); // (Add.0x27) TXG CAL Reference level 192(Default)
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x0A, 0x10); // (Add.0x0A) RPU disable,AngleFFT,ContinuedRadarProcess after CFAR, Radar calc stop after stored data cube.
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x14, 0x00); // (Add.0x14) Antenna array configulation = 0
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x16, 0x00); // (Add.0x16) Antenna array pitch : half ramda
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x31, 0x00); // (Add.0x31) ADC data output : Disable
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x52, 0x44); //64 (Add.0x52) Default:(=0x40) // MTI filter setting: HPF mode (Detect only moving object) / MTI cutoff : Fs/1
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x53, 0x00); // (Add.0x53) 0 // Beamforming mode setting
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x54, 0x1C); // (Add.0x54) 0x1C // RCFAR type : CACFAR / RCFAR guard : 4bin / RCFAR window : 16bin
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x55, 0x01); //  (Add.0x55)  1(=0x01)  0x0134(=308) // RCFAR threshold : 1.203125
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x56, 0x80); //52, 244 (Add.0x56) 52(=0x34)  0x0134(=308) // RCFAR threshold : 1.203125
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x57, 0x31); //116 (Add.0x57) Peak only: Enable / Target limit : No limit / Mask : bin 0~3
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x58, 0x10); // (Add.0x58) Angular FFT point : 32x32 / Angular FFT window : Rectangular (All default)
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x59, 0x00); // (Add.0x59) Angular CFAR peak only: Disable / ACFAR type : CACFAR (All default)
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x5A, 0x23); //51 (Add.0x5A) 0x23 // ACFAR Guard bin : 2bin / ACFAR Window bin : 8bin
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x5B, 0x03); //4 (Add.0x5B) Default:0x0499(=1177)// ACFAR threshold setting : 4.597656
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x5C, 0xE8); //153 (Add.0x5C) Default:0x0499(=1177)// ACFAR threshold setting : 4.597656

    if (rf_setting_mode == 1)
    {
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x1A, 0x2F); // SFCWA : (256 * this value) + another value
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x1B, 0xA8); // SFCWA : another value    ex. 62.2GHz (25647+168)
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x2F, 0x01); // SFSWEEPA: If this is 1, "- (256 - Value) x 40" MHz. If this is 0, "Value x 40" MHz.
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x30, 0x9D); // SFSWEEPA : ex. -3.96GHz(-99)
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x1E, 0xC8); // (Add.0x1E) SWAIT0 Default:Min.+ (12.5ns*200)=2.5us
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x1F, 0x03); // SWAIT1A : 12.5ns x {(256 x this value) + another value} + 12.5ns
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x20, 0x8F); // SWAIT1A : another value    ex. (12.5*(256*3+143)+12.5)=11.4us
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x27, 0x03); // STM1A : 12.5ns x {(256 x this value) + another value} + 12.5ns
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x28, 0xBF); // STM1A : another value    ex. (12.5*(256*3+191)+12.5)=12us
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x23, 0x00); // SWAIT2A : 12.5ns x {(256 x this value) + another value} + 12.5ns
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x24, 0x00); // SWAIT2A : another value    ex. (12.5*(256*0+0)+12.5)=12.5us
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x2B, 0x00); // STM2A : 12.5ns x {(256 x this value) + another value} + 12.5ns
        ak5816_write(p_reg_page, AK5816_PAGE0, 0x2C, 0x00); // STM2A : another value    ex. (12.5*(256*0+0)+12.5)=12.5us
    }

    // Over write reg
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x0C, 0x02); //EXEC_SLEEP_DIS = 0, STBCHK_INIT_AUTO = 1

    // ext setting
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x13, page0_0x13);
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x14, page0_0x14);
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x0F, page1_0x0F);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x52, page2_0x52);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x54, page2_0x54);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x55, page2_0x55);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x56, page2_0x56);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x57, page2_0x57);   // ver3 add
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x59, page2_0x59);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x5A, page2_0x5A);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x5B, page2_0x5B);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x5C, page2_0x5C);
    ak5816_write(p_reg_page, AK5816_PAGE5, 0x24, page5_0x24);
    ak5816_write(p_reg_page, AK5816_PAGE5, 0x25, page5_0x25);
    ak5816_write(p_reg_page, AK5816_PAGE5, 0x26, page5_0x26);
    ak5816_write(p_reg_page, AK5816_PAGE5, 0x27, page5_0x27);

    ak5816_write(p_reg_page, AK5816_PAGE2, 0x17, page2_0x17);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x18, page2_0x18);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x19, page2_0x19);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x1A, page2_0x1A);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x1B, page2_0x1B);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x1C, page2_0x1C);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x1D, page2_0x1D);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x1E, page2_0x1E);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x1F, page2_0x1F);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x20, page2_0x20);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x21, page2_0x21);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x22, page2_0x22);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x23, page2_0x23);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x24, page2_0x24);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x25, page2_0x25);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x26, page2_0x26);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x27, page2_0x27);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x28, page2_0x28);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x29, page2_0x29);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x2A, page2_0x2A);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x2B, page2_0x2B);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x2C, page2_0x2C);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x2D, page2_0x2D);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x2E, page2_0x2E);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x2F, page2_0x2F);

    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE0, 0x13, &ret);printf("page0_0x13=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE0, 0x14, &ret);printf("page0_0x14=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE1, 0x0F, &ret);printf("page1_0x0F=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE2, 0x52, &ret);printf("page2_0x52=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE2, 0x54, &ret);printf("page2_0x54=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE2, 0x55, &ret);printf("page2_0x55=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE2, 0x56, &ret);printf("page2_0x56=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE2, 0x57, &ret);printf("page2_0x57=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE2, 0x59, &ret);printf("page2_0x59=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE2, 0x5A, &ret);printf("page2_0x5A=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE2, 0x5B, &ret);printf("page2_0x5B=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE2, 0x5C, &ret);printf("page2_0x5C=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE5, 0x24, &ret);printf("page5_0x24=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE5, 0x25, &ret);printf("page5_0x25=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE5, 0x26, &ret);printf("page5_0x26=0x%02X\n", ret);
    // ret = 0xff;ak5816_read(p_reg_page, AK5816_PAGE5, 0x27, &ret);printf("page5_0x27=0x%02X\n", ret);

    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x02, &ret);
    if ((ret & 0x70) != 0x00){
        // printf("%s : Error detected before LPCAL. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"%s : Error detected before LPCAL. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        mes_send();
        return -1;
    }

    ak5816_write(p_reg_page, AK5816_PAGE1, 0x0A, 0x03); //LPCAL Execution
    delay(1);

    // Check for LPCAL completion
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE1, 0x0A, &ret);
    if ((ret & 0x10) != 0x10){
        // printf("%s : LPCAL hasn't been completed. Read-back data is (0x%02x).\n", __FUNCTION__, ret);
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"%s : LPCAL hasn't been completed. Read-back data is (0x%02x).\n", __FUNCTION__, ret);
        mes_send();
        return -1;
    }
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x02, &ret);
    if ((ret & 0x70) != 0x00){
        // printf("%s : Error detected after LPCAL. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"%s : Error detected after LPCAL. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        mes_send();
        return -1;
    }


    ak5816_write(p_reg_page, AK5816_PAGE0, 0x0A, 0x02); //Go Standby state
    delay(2);

    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, AK5816_CORE_STATE, &ret);
    if ((ret & 0x3F) != AK5816_STATE_STBY){
        // printf("%s : IC is not in STB state(0x%02x).\n", __FUNCTION__, ret);
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"%s : IC is not in STB state(0x%02x).\n", __FUNCTION__, ret);
        mes_send();
        return -1;
    }
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x02, &ret);
    if ((ret & 0x70) != 0x00){
        // printf("%s : Error detected before Initial CAL. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"%s : Error detected before Initial CAL. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        mes_send();
        return -1;
    }

    ak5816_write(p_reg_page, AK5816_PAGE1, 0x0B, 0x05); //Initial CAL Execution
    delay(12);
    // Check for Initial CAL completion
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE1, 0x0B, &ret);
    if ((ret & 0x11) != 0x10){
        // printf("%s : Initial CAL hasn't been completed. Read-back data is (0x%02x).\n", __FUNCTION__, ret);
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"%s : Initial CAL hasn't been completed. Read-back data is (0x%02x).\n", __FUNCTION__, ret);
        mes_send();
        return -1;
    }
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x02, &ret);
    if ((ret & 0x70) != 0x00){
        // printf("%s : Error detected after Initial CAL. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"%s : Error detected after Initial CAL. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        mes_send();
        return -1;
    }

    // -------------------------------------------------------------------------------
    // Run manual RXG cal 
    // -------------------------------------------------------------------------------
    const int RXGCAL_TGT_CH = 2;

    int16_t rfpow_code;
    float rfpow_dBm;
    int16_t bbpow_code;
    float bbpow_dBm;
    float rxgdev_dB;

    uint8_t hpf_buf, gain_buf;

    int rxg_rmx_adj;
    int rxg_rpga_adj;

    ak5816_write(p_reg_page, AK5816_PAGE0, 0x04, 0x5A); // Magic

    ak5816_read(p_reg_page, AK5816_PAGE0, 0x03, &ret);
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x03, ret & 0xFD); // CTCHK_E = 0;

    ak5816_read(p_reg_page, AK5816_PAGE1, 0x3D, &ret);
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x3D, ret & 0xDF); // RINTSG_RF0HPF1 = 0

    // Check R_PWMEAS_R*_NEW == 0 -------------------------
    ak5816_read(p_reg_page, AK5816_PAGE1, 0x20, &ret); // R_PWMEAS_R*_NEW
    // Clear by ACK
    if (((ret >> RXGCAL_TGT_CH) & 0x1) != 0)
    {
        ak5816_write(p_reg_page, AK5816_PAGE1, 0x1E, 0x10); // PWMEAS_RX_ACK
    }
    ak5816_read(p_reg_page, AK5816_PAGE1, 0x20, &ret); // R_PWMEAS_R*_NEW
    if (((ret >> RXGCAL_TGT_CH) & 0x1) != 0)
    {
        // printf("[ERROR] MRXG: R_PWMEAS_R*_NEW not cleared by ACK!\n");
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"[ERROR] MRXG: R_PWMEAS_R*_NEW not cleared by ACK!\n");
        mes_send();
        return -1;
    }

    // Select PWMEAS_R*_E
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x1F, 0x01 << RXGCAL_TGT_CH);

    ak5816_write(p_reg_page, AK5816_PAGE10, 0x13, 0xC4); // 
    ak5816_write(p_reg_page, AK5816_PAGE10, 0x67, 0x72); // 
    ak5816_write(p_reg_page, AK5816_PAGE11, 0x25, 0x08); // 
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x3E, 0x01); // 

    // Start measurement
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x1E, 0x01); // PWMEAS_RX_RUN
    delay(2); // 180 us

    // Check R_PWMEAS_R*_NEW == 1 -------------------------
    ak5816_read(p_reg_page, AK5816_PAGE1, 0x20, &ret); // R_PWMEAS_R*_NEW
    // Clear by ACK
    if (((ret >> RXGCAL_TGT_CH) & 0x1) == 1)
    {
        ak5816_write(p_reg_page, AK5816_PAGE1, 0x1E, 0x10); // PWMEAS_RX_ACK
    }
    else
    {
        // printf("[ERROR] MRXG: R_PWMEAS_R*_NEW not set after 180 us!\n");
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"[ERROR] MRXG: R_PWMEAS_R*_NEW not set after 180 us!\n");
        mes_send();
        return -1;
    }

    // Read BIST RF Power
    ak5816_read(p_reg_page, AK5816_PAGE1, 0x21 + RXGCAL_TGT_CH * 2, &ret);
    rfpow_code = ret << 8;
    ak5816_read(p_reg_page, AK5816_PAGE1, 0x22 + RXGCAL_TGT_CH * 2, &ret);
    rfpow_code += ret;

    // Calculate BIST RF Power
    rfpow_dBm = 10 * log10(rfpow_code) - 85.86;

    ak5816_write(p_reg_page, AK5816_PAGE10, 0x13, 0x04); // 
    ak5816_write(p_reg_page, AK5816_PAGE10, 0x67, 0x42); // 

    // BB Power Measurement ------------------------------
    // keep current value
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x13, &hpf_buf);
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x14, &gain_buf);
    // change HPF / Gain
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x13, 0x00); // HPF fc=200kHz
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x3D, 0x03); // RINTSG_F = 3 (1.67 MHz)
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x12, 0x4F + (RXGCAL_TGT_CH << 4)); // RX_CHSEL
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x14, 0x02); // RMX Low, RPGA 0dB TODO
    ak5816_write(p_reg_page, AK5816_PAGE11, 0x25, 0x00); // 
    // Start measurement
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x3E, 0x01); // RINTSG_MEAS
    delay(2); // 300 us

    // Check RINTSG_MEAS == 0 -------------------------
    ak5816_read(p_reg_page, AK5816_PAGE1, 0x3E, &ret); // RINTSG_MEAS
    if ((ret & 0x1) != 0)
    {
        // printf("[ERROR] MRXG: RINTSG_MEAS not cleared after 300 us!\n");
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"[ERROR] MRXG: RINTSG_MEAS not cleared after 300 us!\n");
        mes_send();
        return -1;
    }

    // Read BB Power
    ak5816_read(p_reg_page, AK5816_PAGE1, 0x3F, &ret); // R_RINTLV
    bbpow_code = ret << 8;
    ak5816_read(p_reg_page, AK5816_PAGE1, 0x40, &ret); // R_RINTLV
    bbpow_code += ret;

    // Calculate BB Power
    bbpow_dBm = 20 * log10(bbpow_code) - 92.35;

    // Calculate calibration codes
    rxgdev_dB = 34.0 - (bbpow_dBm - rfpow_dBm);

    rxg_rmx_adj = round(rxgdev_dB / 1.5) + 2;
    // limit to 0 ~ 4
    if (rxg_rmx_adj < 0) rxg_rmx_adj = 0;
    else if (rxg_rmx_adj > 4) rxg_rmx_adj = 4;

    rxg_rpga_adj = round( (rxgdev_dB - (rxg_rmx_adj - 2) * 1.5) / 0.3) + 17;
    // limit to 0 ~ 45
    if (rxg_rpga_adj < 0) rxg_rpga_adj = 0;
    else if (rxg_rpga_adj > 45) rxg_rpga_adj = 45;


    // Write calibration result
    ak5816_write(p_reg_page, AK5816_PAGE6, 0x60, rxg_rpga_adj & 0x3F); // RXGCAL_RPGA0_ADJ
    ak5816_write(p_reg_page, AK5816_PAGE6, 0x61, rxg_rpga_adj & 0x3F); // RXGCAL_RPGA1_ADJ
    ak5816_write(p_reg_page, AK5816_PAGE6, 0x62, rxg_rpga_adj & 0x3F); // RXGCAL_RPGA2_ADJ
    ak5816_write(p_reg_page, AK5816_PAGE6, 0x63, rxg_rpga_adj & 0x3F); // RXGCAL_RPGA3_ADJ
    ak5816_write(p_reg_page, AK5816_PAGE6, 0x65, ((rxg_rmx_adj & 0x07) << 4) + (rxg_rmx_adj & 0x07)); // RXGCAL_RMX0/1_ADJ
    ak5816_write(p_reg_page, AK5816_PAGE6, 0x66, ((rxg_rmx_adj & 0x07) << 4) + (rxg_rmx_adj & 0x07)); // RXGCAL_RMX2/3_ADJ

    printf("[INFO] MRXG: RF/BB: %.2f/%.2f dBm (Correction %.2f dB), RMX %d, PGA %d\n", rfpow_dBm, bbpow_dBm, rxgdev_dB, rxg_rmx_adj, rxg_rpga_adj);

    // HPF
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x13, hpf_buf);
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x14, gain_buf);

    ak5816_read(p_reg_page, AK5816_PAGE0, 0x03, &ret);
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x03, ret | 0x02); // CTCHK_E = 1;
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x04, 0x00); // Magic







    ak5816_write(p_reg_page, AK5816_PAGE0, 0x0A, 0x08); // Go to LP state
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x0A, 0x11); // (Add.0x0A) RPU enable,AngleFFT,ContinuedRadarProcess after CFAR, Radar calc stop after stored data cube.
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x11, 0xF0); // default write?
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x02, 0x10); // clear?

    //-----------------
    delay(1);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x0A, 0x00); // (Add.0x0A) RPU disable,AngleFFT,ContinuedRadarProcess after CFAR, Radar calc stop after stored data cube.
    delay(1);
    ak5816_write(p_reg_page, AK5816_PAGE2, 0x0A, 0x01); // (Add.0x0A) RPU Enable
    delay(1);

    if (iq_color_en == 0)
        ak5816_write(p_reg_page, AK5816_PAGE3, 0x0B, 0x01); // Set SEQRD_DATASEL,BEGIN,END
    else
        ak5816_write(p_reg_page, AK5816_PAGE3, 0x0B, 0x00); // Set SEQRD_DATASEL,BEGIN,END

    ak5816_write(p_reg_page, AK5816_PAGE3, 0x0C, 0x00); //
    ak5816_write(p_reg_page, AK5816_PAGE3, 0x0D, 0x7F); //
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x02, 0x13); // ERR_ONESHOT temporary Disabled, and Page.3 select (d'19 = 0x13)

    // ak5816_write(p_reg_page, AK5816_PAGE0, 0x02, 0x00); //dummy write

    // printf("---AK5816 IC reset & start up End----\n");
    uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"---AK5816 IC reset & start up End----\n");
    mes_send();

    return 0;
}

int ak5816_go_standby_demo(uint8_t *p_reg_page)
{
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x0A, 0x02); //Go Standby state
    delay(2);
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, AK5816_CORE_STATE, &ret);
    if ((ret & 0x3F) != AK5816_STATE_STBY){
        printf("%s : IC is not in STB state(0x%02x).\n", __FUNCTION__, ret);
        return -1;
    }
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x02, &ret);
    if ((ret & 0x70) != 0x00){
        printf("%s : Error detected before Initial CAL. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        return -1;
    }
    return 0;
}

int ak5816_correction_cal_demo(uint8_t *p_reg_page)
{
    ak5816_write(p_reg_page, AK5816_PAGE1, 0x0B, 0x07); //Correction CAL Execution
    delay(10);
    // Check for Initial CAL completion
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE1, 0x0B, &ret);
    if ((ret & 0x31) != 0x30){
        printf("%s : ERROR: Correction CAL hasn't been completed. Read-back data is (0x%02x).\n", __FUNCTION__, ret);
        return -1;
    }
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x02, &ret);
    if ((ret & 0x70) != 0x00){
        printf("%s : Error detected after Initial CAL. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        return -1;
    }
    return 0;
}

int ak5816_go_trx_demo(uint8_t *p_reg_page)
{
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x0A, 0x01); //Go TRX state
    delay(2);
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x02, &ret);
    if ((ret & 0x70) != 0x00){
        printf("%s : Error detected after transition to TRX state. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        return -1;
    }
    return 0;
}

int ak5816_go_slp_demo(uint8_t *p_reg_page)
{
    ak5816_write(p_reg_page, AK5816_PAGE0, 0x0A, 0x04); //Go Sleep state
    delay(2);
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x02, &ret);
    if ((ret & 0x70) != 0x00){
        printf("%s : Error detected after transition to sleep state. Address 0x02 is (0x%02x).\n", __FUNCTION__, ret);
        ak5816_error_read_demo(p_reg_page);
        return -1;
    }
    return 0;
}

void ak5816_error_read_demo(uint8_t *p_reg_page)
{
    uint8_t readdata1, readdata2;
    ret = 0xff;
    ak5816_read(p_reg_page, AK5816_PAGE0, 0x02, &ret);
    if ((ret & 0x20) != 0x00){
        ak5816_read(p_reg_page, AK5816_PAGE0, 0x06, &readdata1);
        printf("%s : Core 0x06 is (0x%02x).\n", __FUNCTION__, readdata1);
        if ((readdata1 & 0x01) != 0x00){
            ak5816_read(p_reg_page, AK5816_PAGE4, 0x0E, &readdata2);
            printf("%s : PAGE4 0x0E is (0x%02x).\n", __FUNCTION__, readdata2);
            ak5816_read(p_reg_page, AK5816_PAGE4, 0x0F, &readdata2);
            printf("%s : PAGE4 0x0F is (0x%02x).\n", __FUNCTION__, readdata2);
        }
        if ((readdata1 & 0x02) != 0x00){
            ak5816_read(p_reg_page, AK5816_PAGE4, 0x11, &readdata2);
            printf("%s : PAGE4 0x11 is (0x%02x).\n", __FUNCTION__, readdata2);
        }
        if ((readdata1 & 0x04) != 0x00){
            ak5816_read(p_reg_page, AK5816_PAGE4, 0x0B, &readdata2);
            printf("%s : PAGE4 0x0B is (0x%02x).\n", __FUNCTION__, readdata2);
        }
    }
}

void send_data(void)
{
    int i,j,k;
    uint32_t calc1, calc2, calcsum;
    float pos1, pos2;
    float deg = 0.0f;
    float ver = 0.0f;

    if (iq_color_en == 0) // No IQ
        j = 512;
    else // with IQ
        j = 1280;

    calcsum = 0;
    uint8_t *calcbufp = &txdatabuf[3];
    // i: bytes
    for(i=0;i<j;i++)
    {
        calc1 = *calcbufp;
        calcsum += calc1;
        calcbufp++;
    }
    txdatabufp = j + 3;
    gettimeofday(&u_tv, NULL);
    int64_t time_us_lo = (int64_t)u_tv.tv_sec * 1000000L + (int64_t)u_tv.tv_usec;
    uint32_t time = (uint32_t)(time_us_lo & 0xFFFFFFFF);
    calc1 = time - time_start_u32;
    calc2 = ((calc1 >> 24) & 0xFF);
    calcsum += calc2;
    txdatabuf[txdatabufp] = (uint8_t)calc2;
    txdatabufp++;
    calc2 = ((calc1 >> 16) & 0xFF);
    calcsum += calc2;
    txdatabuf[txdatabufp] = (uint8_t)calc2;
    txdatabufp++;
    calc2 = ((calc1 >> 8) & 0xFF);
    calcsum += calc2;
    txdatabuf[txdatabufp] = (uint8_t)calc2;
    txdatabufp++;
    calc2 = (calc1 & 0xFF);
    calcsum += calc2;
    txdatabuf[txdatabufp] = (uint8_t)calc2;
    txdatabufp++;

    calc2 = ((frame_cntr >> 8) & 0xFF);
    calcsum += calc2;
    txdatabuf[txdatabufp] = (uint8_t)calc2;
    txdatabufp++;
    calc2 = (frame_cntr & 0xFF);
    calcsum += calc2;
    txdatabuf[txdatabufp] = (uint8_t)calc2;
    txdatabufp++;
    frame_cntr++;

    if (car_detect_mode)
    {
        k = 2;
    }
    else
    {
        k = target_max;
    }

    for(i=0;i<k;i++)
    {
        calc2 = target_status[i];

#ifdef TENTSURI
        calc2 += (disp_icons[i] << 6) & 0xC0;
        if (i == 0)
        {
            calc2 += (uart_format_no << 5) & 0x20;
        }
#else
        if (uart_format_no == 0)
        {
            if(i == 2)
            {
                calc2 += (disp_icons[0] << 6) & 0xC0;
            }
        }
        else
        {
            calc2 += (disp_icons[i] << 6) & 0xC0;
            if (i == 0)
            {
                calc2 += (uart_format_no << 5) & 0x20;
            }
        }
#endif
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;

        if (ele_en)
        {
            pos1 = target_deg_buf[i][0];
            pos2 = target_ran_buf[i][0];
        }
        else
        {
            deg = target_deg_buf[i][0];
            ver = target_ver_buf[i][0];
            if (calc_mode != 0)
            {
                deg = asin_f(deg);
                ver = asin_f(ver);
            }
#ifdef TENTSURI
            gpos_m_t(target_ran_buf[i][0],deg,ver,&pos1, &pos2);
#else
            gpos_m(target_ran_buf[i][0],deg,&pos1, &pos2);
#endif
        }

        if (pos1 < (-10.0f))
            pos1 = (-10.0f);
        if (pos2 < (-10.0f))
            pos2 = (-10.0f);
        calc1 = (uint32_t)((pos1 + 10.0f) * 100.0f + 0.5f);
        calc2 = ((calc1 >> 8) & 0xFF);
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;
        calc2 = (calc1 & 0xFF);
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;

        calc1 = (uint32_t)((pos2 + 10.0f) * 100.0f + 0.5f);
        calc2 = ((calc1 >> 8) & 0xFF);
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;
        calc2 = (calc1 & 0xFF);
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;

        if (ele_en)
        {
            pos1 = target_ver_buf[i][0];
        }
        else
        {
#ifdef TENTSURI
            pos1 = gposv_m_t(target_ran_buf[i][0],deg,ver);
#else
            pos1 = gposv_m(target_ran_buf[i][0],ver);
#endif
        }
        if (pos1 < (-10.0f))
            pos1 = (-10.0f);
        calc1 = (uint32_t)((pos1 + 10.0f) * 100.0f + 0.5f);
        calc2 = ((calc1 >> 8) & 0xFF);
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;
        calc2 = (calc1 & 0xFF);
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;
    }

    if (k == 2)
    {
        calc2 = 0;
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;

        calc2 = list_num_g1;
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;

        calc2 = list_num_g2;
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;

        calc2 = (uint32_t)cardet_hoseiave;
        if (calc2 > 255)
            calc2 = 255;
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;
        
        calc2 = (uint32_t)cardet_avebuf;
        if (calc2 > 255)
            calc2 = 255;
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;
        
        calc2 = cardet_detect;
        calcsum += calc2;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;

        calc2 = 0;
        txdatabuf[txdatabufp] = (uint8_t)calc2;
        txdatabufp++;
    }

    txdatabuf[txdatabufp] = (uint8_t)((calcsum >> 16) & 0xFF);
    txdatabufp++;
    txdatabuf[txdatabufp] = (uint8_t)((calcsum >> 8) & 0xFF);
    txdatabufp++;
    txdatabuf[txdatabufp] = (uint8_t)(calcsum & 0xFF);
    txdatabufp++;

    if (uart_format_no >= 2)
    {
        txdatabufp = snprintf((char*)txdatabuf,50,"This firmware is old.\n");
    }

#ifdef TCP_EN
    // if chunk size is smaller than send size, mark the end with '0'
    while(txdatabufp < tcp_sendsize)
    {
        txdatabuf[txdatabufp] = 0;
        txdatabufp++;
    }
#endif

    i = 0; // i: pointer to send
    j = txdatabufp; // j: number of bytes to send

    // for USB CDC-ACM, max allowed chunk size is CONFIG_TINYUSB_CDC_TX_BUFSIZE
#ifdef U_USB_EN
    j = CONFIG_TINYUSB_CDC_TX_BUFSIZE;
#endif

    // while data to send remains
    while(i!=txdatabufp)
    {
        // if remaining data is smaller than j bytes, shrink j
        if((i+j)>txdatabufp)
        {
            j = txdatabufp - i;
        }

#ifdef U_USB_EN
        if(usb_act)
        {
            tinyusb_cdcacm_write_queue(TINYUSB_CDC_ACM_0, &txdatabuf[i], j);
            if(tinyusb_cdcacm_write_flush(TINYUSB_CDC_ACM_0,1000) != ESP_OK)
            {
                usb_error = 4; // 4: Send Failed
            }
            else
            {
                // This is required since usb_error == 4 triggers error_flg = 2,
                // and will not cleared as long as usb_error == 4
                usb_error = 0; // 0: No Error
            }

        }
#endif

#ifdef UART1_DATASEND_EN
        if(uart1_data_send_en)
        {
            uart_write_bytes(UART_NUM_0,&txdatabuf[i], j);
        }
#endif

#ifdef TCP_EN
        if(tcp_data_send_en)
        {
            if(send(tcp_sock, &txdatabuf[i], j, 0) < 0)
            {
                tcp_data_send_en = false;
            };
        }
#endif

        i += j;
    }

}

#ifdef U_USB_EN
void usb_init(void)
{
    const tinyusb_config_t usb_cfg = TINYUSB_DEFAULT_CONFIG();
    tinyusb_driver_install(&usb_cfg);

    if(tinyusb_driver_install(&usb_cfg) != ESP_OK)
      usb_error = 2; // 2: TinyUSB Install Failed

    tinyusb_config_cdcacm_t acm_cfg = {
        .cdc_port = TINYUSB_CDC_ACM_0,
        .callback_rx = &usb_rx_callback, // the first way to register a callback
        .callback_rx_wanted_char = NULL,
        .callback_line_state_changed = NULL,
        .callback_line_coding_changed = NULL
    };
    if(tinyusb_cdcacm_init(&acm_cfg) != ESP_OK)
      usb_error = 3; // 3: CDC-ACM Init Failed
}

// USB CDC-ACM Rx Callback
void usb_rx_callback(int itf, cdcacm_event_t *event)
{
    size_t rx_size = 0;
    // Read Rx data
    esp_err_t ret = tinyusb_cdcacm_read(itf, usb_rx_buf, CONFIG_TINYUSB_CDC_RX_BUFSIZE, &rx_size);
    if (ret == ESP_OK)
    {
        int i;
        // Copy Rx data to rxbuf from address rxbufinp, rolled at rxbufmask
        for(i=0;i<rx_size;i++)
        {
            rxbuf[rxbufinp] = usb_rx_buf[i];
            rxbufinp = (rxbufinp + 1) & rxbufmask;
        }
    }
    else
    {

    }
}
#endif

void uart_rx_check(void)
{

#ifndef U_USB_EN
    // If USB CDC-ACM is not used, receive data from UART
    uart_rx_check_sub();
#endif

    // If USB CDC-ACM is used, data should be received with callback,
    // so nothing to be done here

#ifdef TCP_EN
    // Receive data from Ether/tcp
    tcp_rx_check_sub();
#endif


    uint8_t indata;
    uint8_t endflg1;

    endflg1 = 0;

    // Parse header
    // If received data is not yet parsed
    while((rxbufoutp != rxbufinp) && (endflg1 == 0))
    {
        // copy rxbuf to indata, roll address at rxbufmask
        indata = rxbuf[rxbufoutp];
        rxbufoutp = (rxbufoutp + 1) & rxbufmask;

        // Looks like an FSM
        switch (rec_status)
        {
            case 3: //PAYLOAD
                // Receive 8 bytes to mesbuf
                // this should be 0x11 CMD __ __ __ __ __ __
                mesbuf[mesbufp] = indata;
                mesbufp++;
                if (mesbufp == 7)
                {
                    // If 8 bytes has been received, go to 4: DONE?
                    // also assert endflg1
                    rec_status++;
                    endflg1 = 1;
                }
                break;

            case 5: // CONT_SET
                // Receive 201 bytes to mesbuf
                mesbuf[mesbufp] = indata;
                mesbufp++;
                if (mesbufp == 200)
                {
                    // If 201 bytes has been received, go to 6: CONT_SET_DONE?
                    // also assert endflg1
                    rec_status++;
                    endflg1 = 1;
                }
                break;

            case 0: // IDLE
                // Header byte 0 received (header: 0xAA 55 20 11 CMD)
                //                             or  0xAA 55 30)
                if (indata == 0xAA)
                {
                    rec_status++;
                }
                break;

            case 1: // HEADER_BYTE0_RECEIVED
                // Header byte 1 received
                if (indata == 0x55)
                {
                    rec_status++;
                }
                else
                {
                    // If this is header byte 0, continue 1: HEADER_BYTE0_RECEIVED
                    if (indata == 0xAA)
                        rec_status = 1;
                    // If data is collapsed, go back to 0: IDLE
                    else
                        rec_status = 0;
                }
                break;

            case 2: // HEADER_BYTE1_RECEIVED
                // Header byte 2 received : 0xAA 55 20 (uart_command), go to 3: PAYLOAD
                if (indata == 0x20)
                {
                    rec_status = 3;
                    mesbufp = 0;
                }
                // if Header is 0xAA 55 30 (cont_set), go to 5: CONT_SET
                else if (indata == 0x30)
                {
                    rec_status = 5;
                    mesbufp = 0;
                }
                else
                {
                    // If this is header byte 0, goto 1: HEADER_BYTE0_RECEIVED
                    if (indata == 0xAA)
                        rec_status = 1;
                    // If data is collapsed, go back to 0: IDLE
                    else
                        rec_status = 0;
                }
                break;
        }
    }

    // CONT_SET_DONE
    if(rec_status == 6)
    {
        // change parameters using mesbuf[0:200]
        if(cont_set_buf() == 0)
        {
            // if succeeded, issue cmd 0x01 (start) and go to 4: DONE
            mesbuf[0] = 0x11;
            mesbuf[1] = 0x01; // start set
            rec_status = 4;
        }
        else
        {
            // if failed, go to 0: IDLE
            rec_status = 0;
        }
    }

    // DONE
    if(rec_status == 4)
    {
        // Correct header byte 3 received
        if(mesbuf[0] == 0x11)
        {
#ifdef U_USB_EN
            if(mesbuf[1] == 0x01) // Command 0x01: Start
            {
                status_req |= 0x01; // status_req[0] : Start
            }
            if(mesbuf[1] == 0x00) // Command 0x00: Stop
            {
                status_req |= 0x02; // status_req[1] : Stop
            }
#else
            if(mesbuf[1] == 0x01) // Command 0x01: Start
            {
                uart1_data_send_en = true;
                uart1_cont_en = true;
                status_req |= 0x01; // status_req[0] : Start
            }
            else if(mesbuf[1] == 0x00) // Command 0x00: Stop
            {
                uart1_data_send_en = false;
                uart1_cont_en = true;
                status_req |= 0x02; // status_req[1] : Stop
            }
            else if(mesbuf[1] == 0x02)
            {
                uart1_data_send_en = false;
                uart1_cont_en = false;
                status_req |= 0x02;
            }
#endif

#ifdef TCP_EN
            if(mesbuf[1] == 0x01) // Command 0x01: Start
            {
                tcp_data_send_en = true;
            }
            else if(mesbuf[1] == 0x00) // Command 0x00: Stop
            {
                tcp_data_send_en = false;
            }
#endif

            if ((status_req & 0x02) != 0)
            {
                cont_set2_ok = 0; // clear
            }

            if(mesbuf[1] == 0xFF) // Command 0xFF: Reset
            {
                uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"+++ reset! +++\n");
                uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
                delay(500);
                // Restart
                esp_restart();

                while(1)
                {
                    delay(1000);
                }
            }

            // debug
            if(mesbuf[1] == 0x08) // Command 0x08: Enable phase compensation
            {
                phase_hosei_en = true;
            }
            if(mesbuf[1] == 0x09) // Command 0x09: Disable phase compensation
            {
                phase_hosei_en = false;
            }

        }

        // Go to 0: IDLE
        rec_status = 0;
    }

}

// Check if data has been arrived at UART0
// and copy the data to rxbuf (from index rxbufinp)
void uart_rx_check_sub(void)
{
    int i;
    int len;

    // Get length of data arrived at UART0
    esp_err_t ret = uart_get_buffered_data_len(UART_NUM_0,(size_t *)&len);

    // If data is available
    if ((ret == ESP_OK) && (len > 0))
    {
        // Clip length to uart_rx_buf_max
        if(len > uart_rx_buf_max)
            len = uart_rx_buf_max;

        // Read arrived data
        uarttxsize = uart_read_bytes(UART_NUM_0, uart_rx_buf, len, 100);
        
        // copy to rxbuf, address rolled at rxbufmask
        for(i=0;i<len;i++)
        {
            rxbuf[rxbufinp] = uart_rx_buf[i];
            rxbufinp = (rxbufinp + 1) & rxbufmask;
        }
    }
}

// Check if data has been arrived at Ether/tcp
// and copy the data to rxbuf (from index rxbufinp)
void tcp_rx_check_sub(void)
{
#ifdef TCP_EN
    int i;

    // Get length of data arrived at Ether / tcp
    int len = recv(tcp_sock, tcp_rx_buf, tcp_rx_buf_max, MSG_DONTWAIT);

    // If data is available
    if(len > 0)
    {
        // copy to rxbuf, address rolled at rxbufmask
        for(i=0;i<len;i++)
        {
            rxbuf[rxbufinp] = tcp_rx_buf[i];
            rxbufinp = (rxbufinp + 1) & rxbufmask;
        }
    }
#endif
}

void tcp_connect_send(void)
{
#ifdef TCP_EN
    uint8_t senddata[3] = {0xAA, 0x50, 0x20};

    if(send(tcp_sock, senddata, 3, 0) < 0)
    {
        tcp_data_send_en = false;
    }
    else
    {
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"tcp_connect_send.\n");
        uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
    }
#endif
}

void mes_send(void)
{
    uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
#ifdef U_USB_EN
    if(usb_act)
    {
        tinyusb_cdcacm_write_queue(TINYUSB_CDC_ACM_0, uarttxbuf, uarttxsize);
        if(tinyusb_cdcacm_write_flush(TINYUSB_CDC_ACM_0,1000) != ESP_OK)
        {
            usb_error = 4; // 4: Send Failed
        }
        else
        {
            // This is required since usb_error == 4 triggers error_flg = 2,
            // and will not cleared as long as usb_error == 4
            usb_error = 0; // 0: No Error
        }
    }
#endif
}

#ifndef TENTSURI
void gpos_m(float r, float deg, float *x, float *y)
{
    float calc1, calc2;
    float x1, y1, x2, y2;

    calc1 = r * ran_keisu1;
    calc2 = deg - 16.0f;
    calc2 = calc2 * deg_keisu1;
    x1 = calc1 * (-(float)sin(calc2));
    y1 = calc1 * ((float)cos(calc2));

    x2 = x1 * radar_deg_cos - y1 * radar_deg_sin + radar_x_offset;
    y2 = x1 * radar_deg_sin + y1 * radar_deg_cos + radar_y_offset;
    *x = x2;
    *y = y2;
}

float gposv_m(float r, float deg)
{
    float calc1, calc2;
    calc1 = r * ran_keisu1;
    calc2 = deg - 16.0f;
    calc2 = calc2 * deg_keisu1;
    calc1 = calc1 * ((float)sin(calc2));
    return calc1;
}

void calc_pos(void)
{
    int i, r;

    if (calc_mode == 0)
    {
        for (i = 0; i < 128; i++)
        {
            r = ran_buf[i];
            if (r != 0)
            {
                gpos_m(r, deg_buf[i], &sposx[i], &sposy[i]);
                sposz[i] = gposv_m(r, ver_buf[i]);
            }
        }
    }
    else
    {
        float deg, ver;
        for (i = 0; i < 128; i++)
        {
            r = ran_buf[i];
            if (r != 0)
            {

                deg = deg_buf[i];
                deg = asin_tbl[((int)round(deg)) & 0x1F];
                ver = ver_buf[i];
                ver = asin_tbl[((int)round(ver)) & 0x1F];
                gpos_m(r, deg, &sposx[i], &sposy[i]);
                sposz[i] = gposv_m(r, ver);
            }
        }
    }
}

void conv_xyz(int ran, float deg, float ver, float *x, float *y, float *z, int *ok)
{
    float deg2, ver2;
    float x1, y1, z1;
    deg2 = asinf((deg - 16.0f) / 16.0f);
    ver2 = asinf((ver - 16.0f) / 16.0f);
    x1 = sinf(deg2);
    y1 = sinf(ver2);
    z1 = 1.0 - (x1 * x1) - (y1 * y1);

    if (z1 >= 0.0)
    {
        z1 = sqrtf(z1);
        *x = -ran * x1 * ran_keisu1;
        *y = ran * z1 * ran_keisu1;
        *z = ran * y1 * ran_keisu1;
        *ok = 1;
    }
    else
    {
        *x = 0;
        *y = 0;
        *z = 0;
        *ok = 0;
    }
}

void calc_pos_e(void)
{
    int i, r, ret_ok;
    float calc1, calc2, ret_x, ret_y, ret_z;

    for (i = 0; i < 128; i++)
    {
        r = ran_buf[i];
        if (r != 0)
        {
            conv_xyz(r, deg_buf[i], ver_buf[i], &ret_x, &ret_y, &ret_z, &ret_ok);
            if(ret_ok != 0)
            {
                calc1 = ret_y * radar_ele_cos - ret_z * radar_ele_sin;
                calc2 = ret_y * radar_ele_sin + ret_z * radar_ele_cos;
                ret_y = calc1;
                ret_z = calc2;
                sposx[i] = ret_x * radar_deg_cos - ret_y * radar_deg_sin + radar_x_offset;
                sposy[i] = ret_x * radar_deg_sin + ret_y * radar_deg_cos + radar_y_offset;
                sposz[i] = ret_z;
            }
            else
            {
                ran_buf[i] = 0;
            }
        }
    }
}

void calc_target_e(void)
{
    int i, j, k, m, n, p;
    float calc1, calc2, calc3;
    float range, deg;

    float range_lim_d1, range_lim_d2;
    float deg_lim_d1, deg_lim_d2;
    // float deg_offset;
    // int[] list_t_num = new int[target_max];
    // float[] newpos_r = new float[target_max];
    // float[] newpos_d = new float[target_max];
    // float[] newpos_v = new float[target_max];
    // Boolean reset_flg = false;
    int list_t_num[target_max];
    float newpos_r[target_max];
    float newpos_d[target_max];
    float newpos_v[target_max];
    bool reset_flg = false;

    // out of area
    // if (cont_cut3_en != 0)
    // {
    //     for (i = 0; i < 128; i++)
    //     {
    //         if (ran_buf[i] != 0)
    //         {
    //             if ((sposz[i] > cut3_z_h_lim) || (sposz[i] < cut3_z_l_lim))
    //             {
    //                 ran_buf[i] = 0;
    //             }
    //         }
    //     }
    // }

    // if (cont_cut5_en != 0)
    // {
    //     for (i = 0; i < 128; i++)
    //     {
    //         if (ran_buf[i] != 0)
    //         {
    //             if (sposy[i] < cut5_1y)
    //             {
    //                 ran_buf[i] = 0;
    //             }
    //         }
    //     }
    //     for (i = 0; i < 128; i++)
    //     {
    //         if (ran_buf[i] != 0)
    //         {
    //             if (sposx[i] > cut5_2x)
    //             {
    //                 ran_buf[i] = 0;
    //             }
    //         }
    //     }

    //     for (i = 0; i < 128; i++)
    //     {
    //         if (ran_buf[i] != 0)
    //         {
    //             if (sposy[i] > cut5_3y)
    //             {
    //                 ran_buf[i] = 0;
    //             }
    //         }
    //     }
    //     for (i = 0; i < 128; i++)
    //     {
    //         if (ran_buf[i] != 0)
    //         {
    //             if (sposx[i] < cut5_4x)
    //             {
    //                 ran_buf[i] = 0;
    //             }
    //         }
    //     }
    // }

    for (i = 0; i < 128; i++)
    {
        cut_check[i] = 0;
    }
    k = 1;
    if (cont_cut3_en != 0)
    {
        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if ((sposz[i] > cut3_z_h_lim) || (sposz[i] < cut3_z_l_lim))
                {
                    cut_check[i] |= k;
                }
            }
        }
    }
    if (cont_cut5_en != 0)
    {
        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if (sposy[i] < cut5_1y)
                {
                    cut_check[i] |= k;
                }
                if (sposx[i] > cut5_2x)
                {
                    cut_check[i] |= k;
                }
                if (sposy[i] > cut5_3y)
                {
                    cut_check[i] |= k;
                }
                if (sposx[i] < cut5_4x)
                {
                    cut_check[i] |= k;
                }
            }
        }
    }
    m = 0;
    for (j = 0; j < 3; j++)
    {
        k = 1 << (j + 1);
        if (cont_cutbox_ena[j] == 0)
        {
            m |= k;
        }
        else
        {
            for (i = 0; i < 128; i++)
            {
                if (ran_buf[i] != 0)
                {
                    if ((sposz[i] > cut3_z_h_lima[j]) || (sposz[i] < cut3_z_l_lima[j]))
                    {
                        cut_check[i] |= k;
                    }
                    if (sposy[i] < cut5_1ya[j])
                    {
                        cut_check[i] |= k;
                    }
                    if (sposx[i] > cut5_2xa[j])
                    {
                        cut_check[i] |= k;
                    }
                    if (sposy[i] > cut5_3ya[j])
                    {
                        cut_check[i] |= k;
                    }
                    if (sposx[i] < cut5_4xa[j])
                    {
                        cut_check[i] |= k;
                    }
                }
            }
        }
    }
    for (i = 0; i < 128; i++)
    {
        if (ran_buf[i] != 0)
        {
            k = cut_check[i] | m;
            if (k == 0x0F)
            {
                ran_buf[i] = 0;
            }
        }
    }

    list_num = 0;
    for (i = 0; i < 128; i++)
    {
        if (ran_buf[i] != 0)
        {
            list_num++;
        }
    }

    list_num2 = list_num;
    float range_lim_d4, deg_lim_d3;

    for (p = 0; p < target_max; p++)
    {
        m = target_pri[p] & 0xFF;
        reset_flg = false;
        if ((target_status[m] != 0) || (list_num2 != 0))
        {
            if (target_status[m] == 0)
            {
                for (i = 0; i < 128; i++)
                {
                    if (ran_buf[i] != 0)
                    {
                        deg_lim_d3 = deg_lim_d3_keisu2 * ran_buf[i];
                        range_lim_d4 = range_lim_d3_keisu1 + (deg_lim_d3 * deg_lim_d3_keisu3);
                        range = sposy[i];
                        range_lim_d1 = range - range_lim_d4;
                        range_lim_d2 = range + range_lim_d4;
                        deg = sposx[i];
                        deg_lim_d1 = deg - deg_lim_d3;
                        deg_lim_d2 = deg + deg_lim_d3;
                        calc1 = 0.0f;
                        calc2 = 0.0f;
                        k = 0;
                        for (j = 0; j < 128; j++)
                        {
                            range = sposy[j];
                            if (ran_buf[j] != 0)
                            {
                                deg = sposx[j];
                                if ((range_lim_d1 <= range) && (range <= range_lim_d2) && (deg_lim_d1 <= deg) && (deg <= deg_lim_d2))
                                {
                                    calc1 += range;
                                    calc2 += deg;
                                    k++;
                                }
                            }
                        }
                        avebuf_r[i] = calc1 / k;
                        avebuf_d[i] = calc2 / k;
                        // j = (int)avebuf_r[i];
                        // if (j < 0)
                        //     j = 0;
                        // if (j > 127)
                        //     j = 127;
                        // inbuf_sel[i] = omomi[j] * k;
                        inbuf_sel[i] = k;
                    }
                    else
                    {
                        inbuf_sel[i] = 0.0f;
                    }
                }
                calc1 = -1.0f;
                n = -1;
                for (i = 0; i < 128; i++)
                {
                    if (inbuf_sel[i] > calc1)
                    {
                        calc1 = inbuf_sel[i];
                        n = i;
                    }
                }
                newpos_r[m] = avebuf_r[n];
                newpos_d[m] = avebuf_d[n];

                i = n;
                deg_lim_d3 = deg_lim_d3_keisu2 * ran_buf[i];
                range_lim_d4 = range_lim_d3_keisu1 + (deg_lim_d3 * deg_lim_d3_keisu3);
                range = sposy[i];
                range_lim_d1 = range - range_lim_d4;
                range_lim_d2 = range + range_lim_d4;
                deg = sposx[i];
                deg_lim_d1 = deg - deg_lim_d3;
                deg_lim_d2 = deg + deg_lim_d3;
                calc1 = 0.0f;
                k = 0;
                for (j = 0; j < 128; j++)
                {
                    if (ran_buf[j] != 0)
                    {
                        range = sposy[j];
                        deg = sposx[j];
                        if ((range_lim_d1 <= range) && (range <= range_lim_d2) && (deg_lim_d1 <= deg) && (deg <= deg_lim_d2))
                        {
                            calc1 += sposz[j];
                            k++;
                        }
                    }
                }
                newpos_v[m] = calc1 / k;
            }
            else if (target_status[m] == 1)
            {
                newpos_r[m] = target_ran_buf[m][0];
                newpos_d[m] = target_deg_buf[m][0];
                newpos_v[m] = target_ver_buf[m][0];
            }
            else
            {
                newpos_r[m] = target_ran_buf[m][0];
                newpos_d[m] = target_deg_buf[m][0];
                newpos_v[m] = target_ver_buf[m][0];
                newpos_r[m] += (target_ran_buf[m][0] - target_ran_buf[m][target_status[m] - 1]) / (target_status[m] - 1) * 0.5f;
                newpos_d[m] += (target_deg_buf[m][0] - target_deg_buf[m][target_status[m] - 1]) / (target_status[m] - 1) * 0.5f;
                newpos_v[m] += (target_ver_buf[m][0] - target_ver_buf[m][target_status[m] - 1]) / (target_status[m] - 1) * 0.5f;
            }

            list_t_num[m] = 0;
            if (list_num2 >= 1)
            {
                calc1 = sqrtf((newpos_r[m] * newpos_r[m]) + (newpos_d[m] * newpos_d[m]) + (newpos_v[m] * newpos_v[m]));
                deg_lim_d3 = deg_lim_d3_keisu1 * calc1;
                range_lim_d4 = range_lim_d3_keisu1 + (deg_lim_d3 * deg_lim_d3_keisu3);
                range_lim_d1 = newpos_r[m] - range_lim_d4;
                range_lim_d2 = newpos_r[m] + range_lim_d4;
                deg_lim_d1 = newpos_d[m] - deg_lim_d3;
                deg_lim_d2 = newpos_d[m] + deg_lim_d3;
                calc1 = 0.0f;
                calc2 = 0.0f;
                calc3 = 0.0f;
                for (j = 0; j < 128; j++)
                {
                    if (ran_buf[j] != 0)
                    {
                        range = sposy[j];
                        deg = sposx[j];
                        if ((range_lim_d1 <= range) && (range <= range_lim_d2) && (deg_lim_d1 <= deg) && (deg <= deg_lim_d2))
                        {
                            calc1 += range;
                            calc2 += deg;
                            calc3 += sposz[j];
                            list_t_num[m]++;

                            ran_buf[j] = 0;
                            list_num2--;
                        }
                    }
                }
                if (list_t_num[m] > 0)
                {
                    calc1 = calc1 / list_t_num[m];
                    calc2 = calc2 / list_t_num[m];
                    calc3 = calc3 / list_t_num[m];
                    newpos_r[m] += (calc1 - newpos_r[m]) * keisu_ave_r;
                    newpos_d[m] += (calc2 - newpos_d[m]) * keisu_ave_d;
                    newpos_v[m] += (calc3 - newpos_v[m]) * keisu_ave_v;
                }
            }
            j = list_t_num[m];
            k = list_num;
            for (i = 0; i < target_status[m]; i++)
            {
                j += list_t_num_buf[m][i];
                k += list_num_buf[m][i];
            }
            if (k != 0)
            {
                calc1 = (float)j / k;
                // j = (int)newpos_r[m];
                // if (j < 0)
                //     j = 0;
                // if (j > 127)
                //     j = 127;

                // calc2 = 0.2f;
                calc2 = reset_lim;

                // if ((calc1 * omomi[j]) <= calc2)
                if (calc1 <= calc2)
                {
                    if ((tentsuri_mode & 0x02) == 0)
                    {
                        if (p == 0)
                        {
                            // if (target_status[m] == target_status_lim)
                            if (target_status[m] >= reset_st_num)
                            {
                                reset_flg = true;
                            }
                        }
                        else
                        {
                            reset_flg = true;
                        }
                    }
                    else
                    {
                        if (target_status[m] >= reset_st_num)
                        {
                            reset_flg = true;
                        }
                    }
                }

                calc1 = k;
                calc2 = target_non_lim;
                if (target_status[m] >= 1)
                {
                    calc2 = calc2 * (target_status[m] + 1);
                }
                if (calc1 < calc2)
                {
                    reset_flg = true;
                }
            }
            else
            {
                reset_flg = true;
            }

            for (i = 0; i < (target_buf_max - 1); i++)
            {
                j = target_buf_max - 1 - i;
                k = j - 1;
                target_ran_buf[m][j] = target_ran_buf[m][k];
                target_deg_buf[m][j] = target_deg_buf[m][k];
                target_ver_buf[m][j] = target_ver_buf[m][k];
                list_t_num_buf[m][j] = list_t_num_buf[m][k];
                list_num_buf[m][j] = list_num_buf[m][k];
            }
            target_ran_buf[m][0] = newpos_r[m];
            target_deg_buf[m][0] = newpos_d[m];
            target_ver_buf[m][0] = newpos_v[m];
            list_t_num_buf[m][0] = list_t_num[m];
            list_num_buf[m][0] = list_num;

            target_status[m]++;
            if (target_status[m] > target_status_lim)
                target_status[m] = target_status_lim;

            if (reset_flg)
            {
                if (p == 0)
                {
                    for (i = 0; i < target_max; i++)
                    {
                        target_status[i] = 0;
                        target_pri[i] = i;
                    }
                }
                else
                {
                    target_status[m] = 0;
                }
            }
        }
    }

    int k_val;
    for (m = 0; m < target_max; m++)
    {
        target_en[m] = false;
        if (target_status[m] >= 1)
            target_en[m] = true;

        if (target_en[m])
        {
            tposx[m] = target_deg_buf[m][0];
            tposy[m] = target_ran_buf[m][0];
            tposz[m] = target_ver_buf[m][0];
        }
    }

    if (target_en[0])
    {
        if (target_en[1])
        {
            calc1 = (tposx[0] - tposx[1]);
            calc2 = calc1 * calc1;
            calc1 = (tposy[0] - tposy[1]);
            calc2 += calc1 * calc1;
            if(calc2 < kinsetu_m2)
            {
                target_status[1] = 0;
                target_en[1] = false;
            }
        }
        if (target_en[2])
        {
            calc1 = (tposx[0] - tposx[2]);
            calc2 = calc1 * calc1;
            calc1 = (tposy[0] - tposy[2]);
            calc2 += calc1 * calc1;
            if(calc2 < kinsetu_m2)
            {
                target_status[2] = 0;
                target_en[2] = false;
            }
        }
        if (target_en[1] && target_en[2])
        {
            calc1 = (tposx[1] - tposx[2]);
            calc2 = calc1 * calc1;
            calc1 = (tposy[1] - tposy[2]);
            calc2 += calc1 * calc1;
            if(calc2 < kinsetu_m2)
            {
                target_status[2] = 0;
                target_en[2] = false;
            }
        }
    }

    for (m = 0; m < target_max; m++)
    {
        if (target_en[m])
        {
            k = (int)roundf(tposy[m] * 10.0f);
            if (k < 0)
                k = 0;
            if (k > 127)
                k = 127;

            calc1 = tposz[m];
            if (calc1 >= ver1_th[k])
            {
                k_val = 127;
            }
            else if (calc1 >= ver2_th[k])
            {
                k_val = 64;
            }
            else
            {
                k_val = 0;
            }

            k = k_val;
            j = last_k_vals[m];
            if (k < j)
            {
                j -= keisu_k_val_down;
                if (k > j)
                {
                    j = k;
                }
            }
            else
            {
                j += keisu_k_val_up;
                if (k < j)
                {
                    j = k;
                }
            }
            last_k_vals[m] = j;
            k_val = j;

            if (k_val >= 96)
            {
                disp_icons[m] = 1;
            }
            else if (k_val >= 16)
            {
                disp_icons[m] = 2;
            }
            else
            {
                disp_icons[m] = 3;
            }
        }
        else
        {   // no target
            disp_icons[m] = 0;
        }
    }
    cardet_detect = 0;
}

void calc_target(void)
{
    int i, j, k, m, n, p;
    float calc1, calc2, calc3;
    int range;
    float deg, ver;

    float range_lim_d1, range_lim_d2;
    float deg_lim_d1, deg_lim_d2;
    float deg_offset;
    // int[] list_t_num = new int[target_max];
    // float[] newpos_r = new float[target_max];
    // float[] newpos_d = new float[target_max];
    // float[] newpos_v = new float[target_max];
    // Boolean reset_flg = false;
    int list_t_num[target_max];
    float newpos_r[target_max];
    float newpos_d[target_max];
    float newpos_v[target_max];
    bool reset_flg = false;

    list_num_g1 = list_num;

    // out of area
    if (cont_cut3_en != 0)
    {
        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if ((sposz[i] > cut3_z_h_lim) || (sposz[i] < cut3_z_l_lim))
                {
                    ran_buf[i] = 0;
                    list_num--;
                }
            }
        }
    }

    if (cont_cut5_en != 0)
    {
        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if (sposy[i] < cut5_1y)
                {
                    ran_buf[i] = 0;
                    list_num--;
                }
            }
        }
        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if (sposx[i] > cut5_2x)
                {
                    ran_buf[i] = 0;
                    list_num--;
                }
            }
        }

        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if (sposy[i] > cut5_3y)
                {
                    ran_buf[i] = 0;
                    list_num--;
                }
            }
        }
        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if (sposx[i] < cut5_4x)
                {
                    ran_buf[i] = 0;
                    list_num--;
                }
            }
        }
    }

    if (cont_cut6_en != 0)
    {
        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if ((cut6_1y < sposy[i]) && (sposy[i] < cut6_3y))
                {
                    if ((cut6_4x < sposx[i]) && (sposx[i] < cut6_2x))
                    {
                        ran_buf[i] = 0;
                        list_num--;
                    }
                }
            }
        }
    }

    list_num_g2 = list_num;
    if (car_detect_mode)
    {
        cardet_hoseiave = 0.0f;
        for (i = 0; i < 128; i++)
        {
            range = ran_buf[i];
            if (range != 0)
            {
                cardet_hoseiave += ver3_th[range & 0x7F];
            }
        }
    }

    list_num2 = list_num;
    for (p = 0; p < target_max; p++)
    {
        m = target_pri[p] & 0xFF;
        reset_flg = false;
        if ((target_status[m] != 0) || (list_num2 != 0))
        {
            if (target_status[m] == 0)
            {
                for (i = 0; i < 128; i++)
                {
                    range = ran_buf[i];
                    if (range != 0)
                    {
                        // deg = deg_buf[i];
                        range_lim_d1 = range - range_lim_d;
                        range_lim_d2 = range + range_lim_d;
                        // deg_lim_d1 = deg - deg_lim_d;
                        // deg_lim_d2 = deg + deg_lim_d;
                        deg = deg_buf[i];
                        if (calc_mode == 0)
                            deg_offset = 0.0f;
                        else
                            deg_offset = 16.0f - deg;
                        deg_lim_d1 = deg - deg_lim_d + deg_offset;
                        deg_lim_d2 = deg + deg_lim_d + deg_offset;
                        calc1 = 0.0f;
                        calc2 = 0.0f;
                        k = 0;
                        for (j = 0; j < 128; j++)
                        {
                            range = ran_buf[j];
                            if (range != 0)
                            {
                                // deg = deg_buf[j];
                                deg = deg_buf[j] + deg_offset;
                                if (deg < 0.0f)
                                    deg += 32.0f;
                                if (deg >= 32.0f)
                                    deg -= 32.0f;
                                if ((range_lim_d1 <= range) && (range <= range_lim_d2) && (deg_lim_d1 <= deg) && (deg <= deg_lim_d2))
                                {
                                    calc1 += range;
                                    calc2 += deg;
                                    k++;
                                }
                            }
                        }
                        avebuf_r[i] = calc1 / k;
                        // avebuf_d[i] = calc2 / k;
                        avebuf_d[i] = calc2 / k - deg_offset;
                        j = (int)avebuf_r[i];
                        if (j < 0)
                            j = 0;
                        if (j > 127)
                            j = 127;
                        inbuf_sel[i] = omomi[j] * k;
                    }
                    else
                    {
                        inbuf_sel[i] = 0.0f;
                    }
                }
                calc1 = -1.0f;
                n = -1;
                for (i = 0; i < 128; i++)
                {
                    if (inbuf_sel[i] > calc1)
                    {
                        calc1 = inbuf_sel[i];
                        n = i;
                    }
                }
                newpos_r[m] = avebuf_r[n];
                newpos_d[m] = avebuf_d[n];

                i = n;
                range = ran_buf[i];
                // deg = deg_buf[i];
                range_lim_d1 = range - range_lim_d;
                range_lim_d2 = range + range_lim_d;
                // deg_lim_d1 = deg - deg_lim_d;
                // deg_lim_d2 = deg + deg_lim_d;
                deg = deg_buf[i];
                if (calc_mode == 0)
                    deg_offset = 0.0f;
                else
                    deg_offset = 16.0f - deg;
                deg_lim_d1 = deg - deg_lim_d + deg_offset;
                deg_lim_d2 = deg + deg_lim_d + deg_offset;
                calc1 = 0.0f;
                k = 0;
                for (j = 0; j < 128; j++)
                {
                    range = ran_buf[j];
                    if (range != 0)
                    {
                        // deg = deg_buf[j];
                        deg = deg_buf[j] + deg_offset;
                        if (deg < 0.0f)
                            deg += 32.0f;
                        if (deg >= 32.0f)
                            deg -= 32.0f;
                        if ((range_lim_d1 <= range) && (range <= range_lim_d2) && (deg_lim_d1 <= deg) && (deg <= deg_lim_d2))
                        {
                            calc1 += ver_buf[j];
                            k++;
                        }
                    }
                }
                newpos_v[m] = calc1 / k;
            }
            else if (target_status[m] == 1)
            {
                newpos_r[m] = target_ran_buf[m][0];
                newpos_d[m] = target_deg_buf[m][0];
                newpos_v[m] = target_ver_buf[m][0];
            }
            else
            {
                newpos_r[m] = target_ran_buf[m][0];
                newpos_d[m] = target_deg_buf[m][0];
                newpos_v[m] = target_ver_buf[m][0];
                newpos_r[m] += (target_ran_buf[m][0] - target_ran_buf[m][target_status[m] - 1]) / (target_status[m] - 1) * 0.5f;
                newpos_d[m] += (target_deg_buf[m][0] - target_deg_buf[m][target_status[m] - 1]) / (target_status[m] - 1) * 0.5f;
                newpos_v[m] += (target_ver_buf[m][0] - target_ver_buf[m][target_status[m] - 1]) / (target_status[m] - 1) * 0.5f;
            }

            list_t_num[m] = 0;
            if (list_num2 >= 1)
            {
                calc1 = 0.0f;
                calc2 = 0.0f;
                calc3 = 0.0f;
                range_lim_d1 = newpos_r[m] - range_lim_d;
                range_lim_d2 = newpos_r[m] + range_lim_d;
                // deg_lim_d1 = newpos_d[m] - deg_lim_d;
                // deg_lim_d2 = newpos_d[m] + deg_lim_d;
                if (calc_mode == 0)
                    deg_offset = 0.0f;
                else
                    deg_offset = 16.0f - newpos_d[m];
                deg_lim_d1 = newpos_d[m] - deg_lim_d + deg_offset;
                deg_lim_d2 = newpos_d[m] + deg_lim_d + deg_offset;
                for (j = 0; j < 128; j++)
                {
                    range = ran_buf[j];
                    if (range != 0)
                    {
                        // deg = deg_buf[j];
                        deg = deg_buf[j] + deg_offset;
                        if (deg < 0.0f)
                            deg += 32.0f;
                        if (deg >= 32.0f)
                            deg -= 32.0f;
                        if ((range_lim_d1 <= range) && (range <= range_lim_d2) && (deg_lim_d1 <= deg) && (deg <= deg_lim_d2))
                        {
                            calc1 += range;
                            calc2 += deg;
                            calc3 += ver_buf[j];
                            list_t_num[m]++;

                            ran_buf[j] = 0;
                            list_num2--;
                        }
                    }
                }
                if (list_t_num[m] > 0)
                {
                    calc1 = calc1 / list_t_num[m];
                    // calc2 = calc2 / list_t_num[m];
                    calc2 = calc2 / list_t_num[m] - deg_offset;
                    calc3 = calc3 / list_t_num[m];
                    newpos_r[m] += (calc1 - newpos_r[m]) * keisu_ave_r;
                    // newpos_d[m] += (calc2 - newpos_d[m]) * keisu_ave_d;
                    deg = newpos_d[m] + ((calc2 - newpos_d[m]) * keisu_ave_d);
                    if (deg < 0.0f)
                        deg += 32.0f;
                    if (deg >= 32.0f)
                        deg -= 32.0f;
                    newpos_d[m] = deg;
                    // newpos_v[m] += (calc3 - newpos_v[m]) * keisu_ave_v;
                    ver = newpos_v[m] + ((calc3 - newpos_v[m]) * keisu_ave_v);
                    if (ver < 0.0f)
                        ver += 32.0f;
                    if (ver >= 32.0f)
                        ver -= 32.0f;
                    newpos_v[m] = ver;
                }
            }
            j = list_t_num[m];
            k = list_num;
            for (i = 0; i < target_status[m]; i++)
            {
                j += list_t_num_buf[m][i];
                k += list_num_buf[m][i];
            }
            if (k != 0)
            {
                calc1 = (float)j / k;
                j = (int)newpos_r[m];
                if (j < 0)
                    j = 0;
                if (j > 127)
                    j = 127;

                // calc2 = 0.2f;
                calc2 = reset_lim;

                if ((calc1 * omomi[j]) <= calc2)
                {
                    if ((tentsuri_mode & 0x02) == 0)
                    {
                        if (p == 0)
                        {
                            // if (target_status[m] == target_status_lim)
                            if (target_status[m] >= reset_st_num)
                            {
                                reset_flg = true;
                            }
                        }
                        else
                        {
                            reset_flg = true;
                        }
                    }
                    else
                    {
                        if (target_status[m] >= reset_st_num)
                        {
                            reset_flg = true;
                        }
                    }
                }

                calc1 = k;
                calc2 = target_non_lim;
                if (target_status[m] >= 1)
                {
                    calc2 = calc2 * (target_status[m] + 1);
                }
                if (calc1 < calc2)
                {
                    reset_flg = true;
                }
            }
            else
            {
                reset_flg = true;
            }

            for (i = 0; i < (target_buf_max - 1); i++)
            {
                j = target_buf_max - 1 - i;
                k = j - 1;
                target_ran_buf[m][j] = target_ran_buf[m][k];
                target_deg_buf[m][j] = target_deg_buf[m][k];
                target_ver_buf[m][j] = target_ver_buf[m][k];
                list_t_num_buf[m][j] = list_t_num_buf[m][k];
                list_num_buf[m][j] = list_num_buf[m][k];
            }
            target_ran_buf[m][0] = newpos_r[m];
            target_deg_buf[m][0] = newpos_d[m];
            target_ver_buf[m][0] = newpos_v[m];
            list_t_num_buf[m][0] = list_t_num[m];
            list_num_buf[m][0] = list_num;

            target_status[m]++;
            if (target_status[m] > target_status_lim)
                target_status[m] = target_status_lim;

            if (reset_flg)
            {
                if (p == 0)
                {
                    for (i = 0; i < target_max; i++)
                    {
                        target_status[i] = 0;
                        target_pri[i] = i;
                    }
                }
                else
                {
                    target_status[m] = 0;
                }
            }
        }
    }

    int k_val;
    for (m = 0; m < target_max; m++)
    {
        target_en[m] = false;
        if ((tentsuri_mode & 0x02) == 0)
        {
            if (m == 0)
            {
                if (target_status[m] >= 1)
                    target_en[m] = true;
            }
            else
            {
                if (cont_solo_only == 0)
                {
                    if (target_status[m] == target_status_lim)
                    {
                        target_en[m] = true;
                    }
                }
            }
        }
        else
        {
            if (target_status[m] >= 1)
                target_en[m] = true;
        }

        if (target_en[m])
        {
            deg = target_deg_buf[m][0];
            ver = target_ver_buf[m][0];
            if (calc_mode != 0)
            {
                deg = asin_f(deg);
                ver = asin_f(ver);
            }
            gpos_m(target_ran_buf[m][0], deg, &tposx[m], &tposy[m]);
            tposz[m] = gposv_m(target_ran_buf[m][0], ver);
        }
    }

    if (target_en[0])
    {
        if (target_en[1])
        {
            calc1 = (tposx[0] - tposx[1]);
            calc2 = calc1 * calc1;
            calc1 = (tposy[0] - tposy[1]);
            calc2 += calc1 * calc1;
            if(calc2 < kinsetu_m2)
            {
                target_status[1] = 0;
                target_en[1] = false;
            }
        }
        if (target_en[2])
        {
            calc1 = (tposx[0] - tposx[2]);
            calc2 = calc1 * calc1;
            calc1 = (tposy[0] - tposy[2]);
            calc2 += calc1 * calc1;
            if(calc2 < kinsetu_m2)
            {
                target_status[2] = 0;
                target_en[2] = false;
            }
        }
        if (target_en[1] && target_en[2])
        {
            calc1 = (tposx[1] - tposx[2]);
            calc2 = calc1 * calc1;
            calc1 = (tposy[1] - tposy[2]);
            calc2 += calc1 * calc1;
            if(calc2 < kinsetu_m2)
            {
                target_status[2] = 0;
                target_en[2] = false;
            }
        }
    }

    for (m = 0; m < target_max; m++)
    {
        if (target_en[m])
        {
            k = (int)(target_ran_buf[m][0]);
            if (k < 0)
                k = 0;
            if (k > 127)
                k = 127;
            calc1 = tposz[m];

            if (calc1 >= ((ver1_th[k] + ver2_th[k]) / 2.0f))
            {
                k_val = 127;
            }
            else if (calc1 >= ((ver2_th[k] + ver3_th[k]) / 2.0f))
            {
                k_val = 64;
            }
            else
            {
                k_val = 0;
            }

            k = k_val;
            j = last_k_vals[m];
            if (k < j)
            {
                j -= keisu_k_val_down;
                if (k > j)
                {
                    j = k;
                }
            }
            else
            {
                j += keisu_k_val_up;
                if (k < j)
                {
                    j = k;
                }
            }
            last_k_vals[m] = j;
            k_val = j;

            if (k_val >= 96)
            {
                disp_icons[m] = 1;
            }
            else if (k_val >= 16)
            {
                disp_icons[m] = 2;
            }
            else
            {
                disp_icons[m] = 3;
            }
        }
        else
        {   // no target
            disp_icons[m] = 0;
        }
    }

    if (car_detect_mode)
    {
        if(cardet_avebuf < cardet_hoseiave)
        {
            cardet_avebuf = (cardet_avebuf * cardet_up_avekeisu2) + (cardet_hoseiave * cardet_up_avekeisu);
        }
        else
        {
            cardet_avebuf = (cardet_avebuf * cardet_down_avekeisu2) + (cardet_hoseiave * cardet_down_avekeisu);
        }

        if (cardet_avebuf >= cardet_aveth)
        {
            cardet_detect = 1;
        }
        else
        {
            cardet_detect = 0;
        }
    }
    else
    {
        cardet_detect = 0;
    }

}
#endif

#ifdef TENTSURI

void gpos_m_t(float r, float deg, float ver, float *x, float *y)
{
    float calc1, calc2, calc3;
    float x1, y1, x2, y2;

    calc1 = r * ran_keisu1;
    calc2 = deg - 16.0f;
    calc2 = calc2 * deg_keisu1;
    calc3 = ver - 16.0f;
    calc3 = calc3 * deg_keisu1;
    x1 = calc1 * ((float)sin(calc2));
    y1 = calc1 * (-(float)sin(calc3));

    x2 = x1 + radar_x_offset;
    y2 = y1 + radar_y_offset;
    *x = x2;
    *y = y2;
}

float gposv_m_t(float r, float deg, float ver)
{
    float calc1, calc2, calc3;
    calc1 = r * ran_keisu1;
    calc2 = deg - 16.0f;
    calc2 = calc2 * deg_keisu1;
    calc3 = ver - 16.0f;
    calc3 = calc3 * deg_keisu1;
    calc1 = -calc1 * ((float)cos(calc2)) * ((float)cos(calc3));
    return calc1;
}

void calc_pos_t(void)
{
    int i, r;

    if (calc_mode == 0)
    {
        for (i = 0; i < 128; i++)
        {
            r = ran_buf[i];
            if (r != 0)
            {
                gpos_m_t(r, deg_buf[i], ver_buf[i], &sposx[i], &sposy[i]);
                sposz[i] = gposv_m_t(r, deg_buf[i], ver_buf[i]);
            }
        }
    }
    else
    {
        float deg, ver;
        for (i = 0; i < 128; i++)
        {
            r = ran_buf[i];
            if (r != 0)
            {
                deg = deg_buf[i];
                deg = asin_tbl[((int)round(deg)) & 0x1F];
                ver = ver_buf[i];
                ver = asin_tbl[((int)round(ver)) & 0x1F];
                gpos_m_t(r, deg, ver, &sposx[i], &sposy[i]);
                sposz[i] = gposv_m_t(r, deg, ver);
            }
        }
    }
}

void calc_target_t(void)
{
    int i, j, k, m, n, p;
    float calc1, calc2, calc3;
    int range;
    float deg;
    float ver;

    float range_lim_d1, range_lim_d2;
    float deg_lim_d1, deg_lim_d2;
    float ver_lim_d1, ver_lim_d2;
    float deg_offset, ver_offset;
    int list_t_num[target_max];
    float newpos_r[target_max];
    float newpos_d[target_max];
    float newpos_v[target_max];
    bool reset_flg = false;

    // out of area
    if (cont_cut3_en != 0)
    {
        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if ((sposz[i] > cut3_z_h_lim) || (sposz[i] < cut3_z_l_lim))
                {
                    ran_buf[i] = 0;
                    list_num--;
                }
            }
        }
    }

    if (cont_cut5_en != 0)
    {
        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if (sposy[i] < cut5_1y)
                {
                    ran_buf[i] = 0;
                    list_num--;
                }
            }
        }
        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if (sposx[i] > cut5_2x)
                {
                    ran_buf[i] = 0;
                    list_num--;
                }
            }
        }

        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if (sposy[i] > cut5_3y)
                {
                    ran_buf[i] = 0;
                    list_num--;
                }
            }
        }
        for (i = 0; i < 128; i++)
        {
            if (ran_buf[i] != 0)
            {
                if (sposx[i] < cut5_4x)
                {
                    ran_buf[i] = 0;
                    list_num--;
                }
            }
        }
    }

    list_num2 = list_num;
    for (p = 0; p < target_max; p++)
    {
        m = target_pri[p] & 0xFF;
        reset_flg = false;
        if ((target_status[m] != 0) || (list_num2 != 0))
        {
            if (target_status[m] == 0)
            {
                for (i = 0; i < 128; i++)
                {
                    range = ran_buf[i];
                    if (range != 0)
                    {
                        range_lim_d1 = range - range_lim_d;
                        range_lim_d2 = range + range_lim_d;
                        deg = deg_buf[i];
                        deg_offset = 16.0f - deg;
                        deg_lim_d1 = deg - deg_lim_d + deg_offset;
                        deg_lim_d2 = deg + deg_lim_d + deg_offset;
                        ver = ver_buf[i];
                        ver_offset = 16.0f - ver;
                        ver_lim_d1 = ver - deg_lim_d + ver_offset;
                        ver_lim_d2 = ver + deg_lim_d + ver_offset;
                        calc1 = 0.0f;
                        calc2 = 0.0f;
                        k = 0;
                        for (j = 0; j < 128; j++)
                        {
                            range = ran_buf[j];
                            if (range != 0)
                            {
                                deg = deg_buf[j] + deg_offset;
                                if (deg < 0.0f)
                                    deg += 32.0f;
                                if (deg >= 32.0f)
                                    deg -= 32.0f;
                                ver = ver_buf[j] + ver_offset;
                                if (ver < 0.0f)
                                    ver += 32.0f;
                                if (ver >= 32.0f)
                                    ver -= 32.0f;
                                if ((range_lim_d1 <= range) && (range <= range_lim_d2) && (deg_lim_d1 <= deg) && (deg <= deg_lim_d2) && (ver_lim_d1 <= ver) && (ver <= ver_lim_d2))
                                {
                                    calc1 += deg;
                                    calc2 += ver;
                                    k++;
                                }
                            }
                        }
                        avebuf_d[i] = calc1 / k - deg_offset;
                        avebuf_v[i] = calc2 / k - ver_offset;
                        inbuf_sel[i] = k;
                    }
                    else
                    {
                        inbuf_sel[i] = 0.0f;
                    }
                }
                calc1 = -1.0f;
                n = -1;
                for (i = 0; i < 128; i++)
                {
                    if (inbuf_sel[i] > calc1)
                    {
                        calc1 = inbuf_sel[i];
                        n = i;
                    }
                }
                newpos_d[m] = avebuf_d[n];
                newpos_v[m] = avebuf_v[n];

                i = n;
                range = ran_buf[i];
                range_lim_d1 = range - range_lim_d;
                range_lim_d2 = range + range_lim_d;
                deg = deg_buf[i];
                deg_offset = 16.0f - deg;
                deg_lim_d1 = deg - deg_lim_d + deg_offset;
                deg_lim_d2 = deg + deg_lim_d + deg_offset;
                ver = ver_buf[i];
                ver_offset = 16.0f - ver;
                ver_lim_d1 = ver - deg_lim_d + ver_offset;
                ver_lim_d2 = ver + deg_lim_d + ver_offset;
                calc1 = 0.0f;
                k = 0;
                for (j = 0; j < 128; j++)
                {
                    range = ran_buf[j];
                    if (range != 0)
                    {
                        deg = deg_buf[j] + deg_offset;
                        if (deg < 0.0f)
                            deg += 32.0f;
                        if (deg >= 32.0f)
                            deg -= 32.0f;
                        ver = ver_buf[j] + ver_offset;
                        if (ver < 0.0f)
                            ver += 32.0f;
                        if (ver >= 32.0f)
                            ver -= 32.0f;
                        if ((range_lim_d1 <= range) && (range <= range_lim_d2) && (deg_lim_d1 <= deg) && (deg <= deg_lim_d2) && (ver_lim_d1 <= ver) && (ver <= ver_lim_d2))
                        {
                            calc1 += range;
                            k++;
                        }
                    }
                }
                newpos_r[m] = calc1 / k;
            }
            else if (target_status[m] == 1)
            {
                newpos_r[m] = target_ran_buf[m][0];
                newpos_d[m] = target_deg_buf[m][0];
                newpos_v[m] = target_ver_buf[m][0];
            }
            else
            {
                newpos_r[m] = target_ran_buf[m][0];
                newpos_d[m] = target_deg_buf[m][0];
                newpos_v[m] = target_ver_buf[m][0];
                newpos_r[m] += (target_ran_buf[m][0] - target_ran_buf[m][target_status[m] - 1]) / (target_status[m] - 1) * 0.5f;
                newpos_d[m] += (target_deg_buf[m][0] - target_deg_buf[m][target_status[m] - 1]) / (target_status[m] - 1) * 0.5f;
                newpos_v[m] += (target_ver_buf[m][0] - target_ver_buf[m][target_status[m] - 1]) / (target_status[m] - 1) * 0.5f;
            }

            list_t_num[m] = 0;
            if (list_num2 >= 1)
            {
                calc1 = 0.0f;
                calc2 = 0.0f;
                calc3 = 0.0f;
                range_lim_d1 = newpos_r[m] - range_lim_d;
                range_lim_d2 = newpos_r[m] + range_lim_d;
                deg_offset = 16.0f - newpos_d[m];
                deg_lim_d1 = newpos_d[m] - deg_lim_d + deg_offset;
                deg_lim_d2 = newpos_d[m] + deg_lim_d + deg_offset;
                ver_offset = 16.0f - newpos_v[m];
                ver_lim_d1 = newpos_v[m] - deg_lim_d + ver_offset;
                ver_lim_d2 = newpos_v[m] + deg_lim_d + ver_offset;

                for (j = 0; j < 128; j++)
                {
                    range = ran_buf[j];
                    if (range != 0)
                    {
                        deg = deg_buf[j] + deg_offset;
                        if (deg < 0.0f)
                            deg += 32.0f;
                        if (deg >= 32.0f)
                            deg -= 32.0f;
                        ver = ver_buf[j] + ver_offset;
                        if (ver < 0.0f)
                            ver += 32.0f;
                        if (ver >= 32.0f)
                            ver -= 32.0f;
                        if ((range_lim_d1 <= range) && (range <= range_lim_d2) && (deg_lim_d1 <= deg) && (deg <= deg_lim_d2) && (ver_lim_d1 <= ver) && (ver <= ver_lim_d2))
                        {
                            calc1 += range;
                            calc2 += deg;
                            calc3 += ver;
                            list_t_num[m]++;

                            ran_buf[j] = 0;
                            list_num2--;
                        }
                    }
                }
                if (list_t_num[m] > 0)
                {
                    calc1 = calc1 / list_t_num[m];
                    calc2 = calc2 / list_t_num[m] - deg_offset;
                    calc3 = calc3 / list_t_num[m] - ver_offset;
                    newpos_r[m] += (calc1 - newpos_r[m]) * keisu_ave_r;
                    deg = newpos_d[m] + ((calc2 - newpos_d[m]) * keisu_ave_d);
                    if (deg < 0.0f)
                        deg += 32.0f;
                    if (deg >= 32.0f)
                        deg -= 32.0f;
                    newpos_d[m] = deg;
                    ver = newpos_v[m] + ((calc3 - newpos_v[m]) * keisu_ave_v);
                    if (ver < 0.0f)
                        ver += 32.0f;
                    if (ver >= 32.0f)
                        ver -= 32.0f;
                    newpos_v[m] = ver;
                }
            }
            j = list_t_num[m];
            k = list_num;
            for (i = 0; i < target_status[m]; i++)
            {
                j += list_t_num_buf[m][i];
                k += list_num_buf[m][i];
            }
            if (k != 0)
            {
                calc1 = (float)j / k;
                //j = (int)newpos_r[m];
                //if (j < 0)
                //    j = 0;
                //if (j > 127)
                //    j = 127;
                // calc2 = 0.2f;
                calc2 = reset_lim;
                //if ((calc1 * omomi[j]) <= calc2)
                if (calc1 <= calc2)
                {
                    if ((tentsuri_mode & 0x02) == 0)
                    {
                        if (p == 0)
                        {
                            if (target_status[m] >= reset_st_num)
                            {
                                reset_flg = true;
                            }
                        }
                        else
                        {
                            reset_flg = true;
                        }
                    }
                    else
                    {
                        if (target_status[m] >= reset_st_num)
                        {
                            reset_flg = true;
                        }
                    }
                }

                calc1 = k;
                calc2 = target_non_lim;
                if (target_status[m] >= 1)
                {
                    calc2 = calc2 * (target_status[m] + 1);
                }
                if (calc1 < calc2)
                {
                    reset_flg = true;
                }
            }
            else
            {
                reset_flg = true;
            }

            for (i = 0; i < (target_buf_max - 1); i++)
            {
                j = target_buf_max - 1 - i;
                k = j - 1;
                target_ran_buf[m][j] = target_ran_buf[m][k];
                target_deg_buf[m][j] = target_deg_buf[m][k];
                target_ver_buf[m][j] = target_ver_buf[m][k];
                list_t_num_buf[m][j] = list_t_num_buf[m][k];
                list_num_buf[m][j] = list_num_buf[m][k];
            }
            target_ran_buf[m][0] = newpos_r[m];
            target_deg_buf[m][0] = newpos_d[m];
            target_ver_buf[m][0] = newpos_v[m];
            list_t_num_buf[m][0] = list_t_num[m];
            list_num_buf[m][0] = list_num;

            target_status[m]++;
            if (target_status[m] > target_status_lim)
                target_status[m] = target_status_lim;

            if (reset_flg)
            {
                if (p == 0)
                {
                    for (i = 0; i < target_max; i++)
                    {
                        target_status[i] = 0;
                        target_pri[i] = i;
                    }
                }
                else
                {
                    target_status[m] = 0;
                }
            }
        }
    }

    int k_val;
    // xy_m posmxy = new xy_m();

    for (m = 0; m < target_max; m++)
    {
        target_en[m] = false;
        if ((tentsuri_mode & 0x02) == 0)
        {
            if (m == 0)
            {
                if (target_status[m] >= 1)
                    target_en[m] = true;
            }
            else
            {
                if (cont_solo_only == 0)
                {
                    if (target_status[m] == target_status_lim)
                    {
                        target_en[m] = true;
                    }
                }
            }
        }
        else
        {
            if (target_status[m] >= 1)
                target_en[m] = true;
        }

        if (target_en[m])
        {
            deg = target_deg_buf[m][0];
            ver = target_ver_buf[m][0];
            if (calc_mode != 0)
            {
                deg = asin_f(deg);
                ver = asin_f(ver);
            }
            gpos_m_t(target_ran_buf[m][0], deg, ver,&tposx[m],&tposy[m]);
            tposz[m] = gposv_m_t(target_ran_buf[m][0], deg, ver);
        }
    }

    if (target_en[0])
    {
        if (target_en[1])
        {
            calc1 = (tposx[0] - tposx[1]);
            calc2 = calc1 * calc1;
            calc1 = (tposy[0] - tposy[1]);
            calc2 += calc1 * calc1;
            if(calc2 < kinsetu_m2)
            {
                target_status[1] = 0;
                target_en[1] = false;
            }
        }
        if (target_en[2])
        {
            calc1 = (tposx[0] - tposx[2]);
            calc2 = calc1 * calc1;
            calc1 = (tposy[0] - tposy[2]);
            calc2 += calc1 * calc1;
            if(calc2 < kinsetu_m2)
            {
                target_status[2] = 0;
                target_en[2] = false;
            }
        }
        if (target_en[1] && target_en[2])
        {
            calc1 = (tposx[1] - tposx[2]);
            calc2 = calc1 * calc1;
            calc1 = (tposy[1] - tposy[2]);
            calc2 += calc1 * calc1;
            if(calc2 < kinsetu_m2)
            {
                target_status[2] = 0;
                target_en[2] = false;
            }
        }
    }

    for (m = 0; m < target_max; m++)
    {
        if (target_en[m])
        {
            calc1 = tposz[m];
            calc2 = ten_h_lim1 - radar_height;
            calc3 = ten_h_lim2 - radar_height;

            if (calc1 >= calc2)
            {
                k_val = 127;
            }
            else if (calc1 >= calc3)
            {
                k_val = 64;
            }
            else
            {
                k_val = 0;
            }

            k = k_val;
            j = last_k_vals[m];
            if (k < j)
            {
                j -= keisu_k_val_down;
                if (k > j)
                {
                    j = k;
                }
            }
            else
            {
                j += keisu_k_val_up;
                if (k < j)
                {
                    j = k;
                }
            }
            last_k_vals[m] = j;
            k_val = j;

            if (k_val >= 96)
            {
                disp_icons[m] = 1;
            }
            else if (k_val >= 16)
            {
                disp_icons[m] = 2;
            }
            else
            {
                disp_icons[m] = 3;
            }
        }
        else
        {   // no target
            disp_icons[m] = 0;
        }
    }

}
#endif

float asin_f(float x)
{
    float x2 = (x - 16.0f) * (1.0f / 16.0f);
    if (x2 > 1.0f)
        x2 = 1.0f;
    if (x2 < -1.0f)
        x2 = -1.0f;
    return (float)(asin(x2)) * (32.0f / 3.1415926f) + 16.0f;
}

void cont_ini_cacl(void)
{
    int i, j;
    float calc1;

    deg_keisu1 = radar_deg_mult * (3.1415926f / 32.0f);
    radar_deg_cos = (float)cos(radar_deg * (3.1415926f / 180.0f));
    radar_deg_sin = (float)sin(radar_deg * (3.1415926f / 180.0f));
    if (rf_setting_mode == 1)
    {
        ran_keisu1 = 12.11f / 128.0f;
    }
    else
    {
        ran_keisu1 = 5.12f / 128.0f;
    }

    deg_lim_d3_keisu1 = tanf(deg_lim_d * (1.0f / 32.0f * M_PI));
    deg_lim_d3_keisu2 = deg_lim_d3_keisu1 * ran_keisu1;
    calc1 = elevation;
    if (calc1 < 0.0f)
    {
        calc1 = (-calc1);
    }
    calc1 = calc1 / 90.0f;
    if(calc1 > 1.0f)
    {
        calc1 = 1.0f;
    }
    deg_lim_d3_keisu3 = calc1;
    range_lim_d3_keisu1 = range_lim_d * ran_keisu1 * (1.0f - calc1);

    float startlvl, endlvl, pos1lvl, pos2lvl, pos3lvl;
    int pos1, pos2, pos3;

    for (j = 0; j < 3; j++)
    {
        startlvl = vhosei_lvl0[j];
        pos1 = vhosei_pos1[j];
        pos1lvl = vhosei_lvl1[j];
        pos2 = vhosei_pos2[j];
        pos2lvl = vhosei_lvl2[j];
        pos3 = vhosei_pos3[j];
        pos3lvl = vhosei_lvl3[j];
        endlvl = vhosei_lvl4[j];
        if(j == 0)
            verx_th = ver1_th;
        else if(j == 1)
            verx_th = ver2_th;
        else
            verx_th = ver3_th;

        for (i = 0; i < 128; i++)
        {
            if (i < pos1)
            {
                verx_th[i] = startlvl - ((float)(i - 0) * ((startlvl - pos1lvl) / (pos1 - 0)));
            }
            else if (i < pos2)
            {
                verx_th[i] = pos1lvl - ((float)(i - pos1) * ((pos1lvl - pos2lvl) / (pos2 - pos1)));
            }
            else if (i < pos3)
            {
                verx_th[i] = pos2lvl - ((float)(i - pos2) * ((pos2lvl - pos3lvl) / (pos3 - pos2)));
            }
            else
            {
                verx_th[i] = pos3lvl - ((float)(i - pos3) * ((pos3lvl - endlvl) / (127 - pos3)));
            }
        }        
    }

    startlvl = 2.0f;
    endlvl = 0.5f;
    pos1 = 20;
    pos2 = 70;
    for (i = 0; i < 128; i++)
    {
        if (i < pos1)
        {
            omomi[i] = startlvl;
        }
        else if (i < pos2)
        {
            omomi[i] = startlvl - ((float)(i - pos1) * ((startlvl - endlvl) / (pos2 - pos1)));
        }
        else
        {
            omomi[i] = endlvl;
        }
    }
    
    for (i = 0; i < target_max; i++)
    {
        target_status[i] = 0;
        target_pri[i] = i;
    }
    last_k_val = 127;
    last_k_vals[0] = 127;
    last_k_vals[1] = 127;
    last_k_vals[2] = 127;

    for (i = 0; i < 32; i++)
    {
        asin_tbl[i] = (float)(asin(((float)(i - 16)) * (1.0f / 16.0f))) * (32.0f / 3.1415926f) + 16.0f;
    }

    kinsetu_m2 = kinsetu_m * kinsetu_m;

#ifdef TENTSURI
    calc_mode = 1;
#else
    calc_mode = (tentsuri_mode >> 2) & 0x01;
#endif

    if ((tentsuri_mode & 0x08) == 0)
        car_detect_mode = false;
    else
        car_detect_mode = true;

    if ((tentsuri_mode & 0x10) == 0)
        iq_color_en = 0;
    else
        iq_color_en = 1;

    uart_format_no = ((tentsuri_mode & 0x02) >> 1) + ((tentsuri_mode & 0x20) >> 4);

    if ((tentsuri_mode & 0x40) == 0)
        ele_en = false;
    else
        ele_en = true;
    
    cardet_avebuf = 0.0f;
    cardet_up_avekeisu2 = 1.0 - cardet_up_avekeisu;
    cardet_down_avekeisu2 = 1.0 - cardet_down_avekeisu;
    cardet_hoseiave = 0.0f;

    radar_ele_cos = (float)cos(elevation * (3.1415926f / 180.0f));
    radar_ele_sin = (float)sin(elevation * (3.1415926f / 180.0f));
}

void getfloat(float *data)
{
    uint8_t *inbuf = (uint8_t *)data;
    int i;
    for(i=0;i<4;i++)
    {
        inbuf[i] = mesbuf[mesbufp];
        mesbufp++;
    }
}

void getbyte(int *data)
{
    *data = (int)(mesbuf[mesbufp]);
    mesbufp++;
}

void getbyte2(uint8_t *data)
{
    *data = mesbuf[mesbufp];
    mesbufp++;
}

int cont_set_buf(void)
{
    int i, sum, sum2, sum3;
    int dmy_int;
    float dmy_float;
    int mode = 0;
    int ret_val = 0;

    sum = 0;
    for(i=0;i<197;i++)
    {
        sum += mesbuf[i];
    }
    sum2 = mesbuf[i] << 16;
    i++;
    sum2 += mesbuf[i] << 8;
    i++;
    sum2 += mesbuf[i];
    i++;
    sum3 = sum2 ^ 0x800000;

    if (sum == sum2)
    {
        mode = 0;
    }
    else if (sum == sum3)
    {
        mode = 1;
    }
    else
    {
        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"cont_set_buf sum error\n");
        // uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
        mes_send();
        return -1;
    }

    mesbufp = 0;
    if (mode == 0)
    {
        cont_ini_set();

        getfloat(&radar_height);
        getfloat(&x_size_m);
        getfloat(&y_size_m);
        getfloat(&x_size_m_radar_pos);

        getbyte(&cont_cut5_en);
        getfloat(&cut5_1y);
        getfloat(&cut5_2x);
        getfloat(&cut5_3y);
        getfloat(&cut5_4x);

        if ((cont_cut5_en & 0x80) == 0)
        {
            getfloat(&vhosei_lvl0[0]);
            getbyte(&vhosei_pos1[0]);
            getfloat(&vhosei_lvl1[0]);
            getbyte(&vhosei_pos2[0]);
            getfloat(&vhosei_lvl2[0]);
            getbyte(&vhosei_pos3[0]);
            getfloat(&vhosei_lvl3[0]);
            getfloat(&vhosei_lvl4[0]);

            getfloat(&vhosei_lvl0[1]);
            getbyte(&vhosei_pos1[1]);
            getfloat(&vhosei_lvl1[1]);
            getbyte(&vhosei_pos2[1]);
            getfloat(&vhosei_lvl2[1]);
            getbyte(&vhosei_pos3[1]);
            getfloat(&vhosei_lvl3[1]);
            getfloat(&vhosei_lvl4[1]);

            getfloat(&vhosei_lvl0[2]);
            getbyte(&vhosei_pos1[2]);
            getfloat(&vhosei_lvl1[2]);
            getbyte(&vhosei_pos2[2]);
            getfloat(&vhosei_lvl2[2]);
            getbyte(&vhosei_pos3[2]);
            getfloat(&vhosei_lvl3[2]);
            getfloat(&vhosei_lvl4[2]);
        }
        else
        {
            cont_cut6_en = (cont_cut5_en >> 1) & 0x01;
            getfloat(&cut6_1y);
            getbyte(&dmy_int);
            getfloat(&cut6_2x);
            getbyte(&dmy_int);
            getfloat(&cut6_3y);
            getbyte(&dmy_int);
            getfloat(&cut6_4x);
            getfloat(&cardet_up_avekeisu);

            getfloat(&cardet_down_avekeisu);
            getbyte(&dmy_int);
            getfloat(&cardet_aveth);
            getbyte(&dmy_int);
            getfloat(&dmy_float);
            getbyte(&dmy_int);
            getfloat(&dmy_float);
            getfloat(&dmy_float);

            getfloat(&vhosei_lvl0[2]);
            getbyte(&vhosei_pos1[2]);
            getfloat(&vhosei_lvl1[2]);
            getbyte(&vhosei_pos2[2]);
            getfloat(&vhosei_lvl2[2]);
            getbyte(&vhosei_pos3[2]);
            getfloat(&vhosei_lvl3[2]);
            getfloat(&vhosei_lvl4[2]);
        }
        cont_cut5_en = cont_cut5_en & 0x01;

        getfloat(&range_lim_d);
        getfloat(&deg_lim_d);
        getbyte(&target_status_lim);
        getbyte(&cont_solo_only);

        getfloat(&radar_x_offset);
        getfloat(&radar_y_offset);
        getfloat(&radar_deg);
        getfloat(&radar_deg_mult);

        getbyte(&cont_cut3_en);
        getfloat(&cut3_z_h_lim);
        getfloat(&cut3_z_l_lim);

        getfloat(&target_non_lim);
        getfloat(&keisu_ave_r);
        getfloat(&keisu_ave_d);
        getfloat(&keisu_ave_v);
        getbyte(&keisu_k_val_up);
        getbyte(&keisu_k_val_down);

        getbyte2(&cont_send_ver);
        if (cont_send_ver == 1)
        {
            getbyte2(&page0_0x13);
            getbyte2(&page0_0x14);
            getbyte2(&page1_0x0F);
            getbyte2(&page2_0x52);
            getbyte2(&page2_0x54);
            getbyte2(&page2_0x55);
            getbyte2(&page2_0x56);
            getbyte2(&page2_0x59);
            getbyte2(&page2_0x5A);
            getbyte2(&page2_0x5B);
            getbyte2(&page2_0x5C);
            getbyte2(&page5_0x24);
            getbyte2(&page5_0x25);
            getbyte2(&page5_0x26);
            getbyte2(&page5_0x27);
        }

        getbyte2(&cont_send_ver);
        if (cont_send_ver == 2)
        {
            getbyte2(&rf_setting_mode);
            getbyte2(&tentsuri_mode);
            getfloat(&kinsetu_m);
            getfloat(&reset_lim);
            getbyte2(&reset_st_num);
            getbyte2(&disp_st_num);
            getfloat(&ten_h_lim1);
            getfloat(&ten_h_lim2);
        }

        getbyte2(&cont_send_ver);
        if (cont_send_ver == 3)
        {
            getbyte2(&page2_0x57);
        }

        getbyte(&i);
        if (i >= 0x80)
        {
            i -= 0x100;
        }
        elevation = i;

        ret_val = 0;
        getbyte(&i); // cont_set_send2 check flg
        if ((i & 0x01) != 0)
        {
            if (cont_set2_ok == 0)
            {
                ret_val = -1;
            }
        }

        cont_ini_cacl();

        // for(i=0;i<128;i++)
        // {
        //     uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"%d,%f,%f,%f\n",i,ver1_th[i],ver2_th[i],ver3_th[i]);
        //     uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
        // }

        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"cont_set2 %d.\n", mesbufp);
        // uart_write_bytes(UART_NUM_0,uarttxbuf,uarttxsize);
        mes_send();

        return ret_val;
    }
    else
    {
        cont_ini_set2();
        cont_set2_ok = 1;

        for (i=0;i<3;i++)
        {
            getbyte(&cont_cutbox_ena[i]);
            cont_cutbox_ena[i] &= 0x01;
            getfloat(&cut5_1ya[i]);
            getfloat(&cut5_2xa[i]);
            getfloat(&cut5_3ya[i]);
            getfloat(&cut5_4xa[i]);
            getfloat(&cut3_z_h_lima[i]);
            getfloat(&cut3_z_l_lima[i]);
        }

        getbyte2(&page2_0x17);
        getbyte2(&page2_0x18);
        getbyte2(&page2_0x19);
        getbyte2(&page2_0x1A);
        getbyte2(&page2_0x1B);
        getbyte2(&page2_0x1C);
        getbyte2(&page2_0x1D);
        getbyte2(&page2_0x1E);
        getbyte2(&page2_0x1F);
        getbyte2(&page2_0x20);
        getbyte2(&page2_0x21);
        getbyte2(&page2_0x22);
        getbyte2(&page2_0x23);
        getbyte2(&page2_0x24);
        getbyte2(&page2_0x25);
        getbyte2(&page2_0x26);
        getbyte2(&page2_0x27);
        getbyte2(&page2_0x28);
        getbyte2(&page2_0x29);
        getbyte2(&page2_0x2A);
        getbyte2(&page2_0x2B);
        getbyte2(&page2_0x2C);
        getbyte2(&page2_0x2D);
        getbyte2(&page2_0x2E);
        getbyte2(&page2_0x2F);

        uarttxsize = snprintf((char*)uarttxbuf,uarttxbufmax,"cont_set1 %d.\n", mesbufp);
        mes_send();
        return -1;  // not started
    }

}

void cont_ini_set(void)
{
    radar_height = 0.7f;
    x_size_m = 1.5f;
    y_size_m = 1.5f;
    x_size_m_radar_pos = 0.7f;

    float radar_lim_add = 0.1f;
    cont_cut5_en = 0;
    cut5_1y = radar_lim_add;
    cut5_2x = x_size_m - x_size_m_radar_pos - radar_lim_add;
    cut5_3y = y_size_m - radar_lim_add;
    cut5_4x = -x_size_m_radar_pos + radar_lim_add;

    vhosei_lvl0[0] = 0.0f;
    vhosei_pos1[0] = 10;
    vhosei_lvl1[0] = 0.0f;
    vhosei_pos2[0] = 24;
    vhosei_lvl2[0] = 0.24f;
    vhosei_pos3[0] = 38;
    vhosei_lvl3[0] = 0.22f;
    vhosei_lvl4[0] = 0.22f;

    vhosei_lvl0[1] = 0.0f;
    vhosei_pos1[1] = 17;
    vhosei_lvl1[1] = -0.2f;
    vhosei_pos2[1] = 30;
    vhosei_lvl2[1] = -0.3f;
    vhosei_pos3[1] = 34;
    vhosei_lvl3[1] = -0.35f;
    vhosei_lvl4[1] = -0.35f;

    vhosei_lvl0[2] = -0.45f;
    vhosei_pos1[2] = 17;
    vhosei_lvl1[2] = -0.45f;
    vhosei_pos2[2] = 30;
    vhosei_lvl2[2] = -0.45f;
    vhosei_pos3[2] = 34;
    vhosei_lvl3[2] = -0.45f;
    vhosei_lvl4[2] = -0.45f;

    range_lim_d = 12.0f;
    deg_lim_d = 6.0f;
    target_status_lim = 10;
    cont_solo_only = 0;

    radar_x_offset = 0.0f;
    radar_y_offset = 0.0f;
    radar_deg = 0.0f;
    radar_deg_mult = 1.0f;

    cont_cut3_en = 1;
    cut3_z_h_lim = 2.3f - radar_height;
    cut3_z_l_lim = 0.1f - radar_height;

    target_non_lim = 0.0f;
    keisu_ave_r = 0.5f;
    keisu_ave_d = 0.5f;
    keisu_ave_v = 0.03f;
    keisu_k_val_up = 12;
    keisu_k_val_down = 2;

    page0_0x13 = 0x66;
    page0_0x14 = 0x05;
    //page1_0x0F = 0x2D;
    page1_0x0F = 0x2C; // No RXG
    page2_0x52 = 0x44;
    page2_0x54 = 0x1C;
    page2_0x55 = 0x01;
    page2_0x56 = 0x80;
    page2_0x59 = 0x00;
    page2_0x5A = 0x23;
    page2_0x5B = 0x03;
    page2_0x5C = 0xE8;
    page5_0x24 = 0x02;
    page5_0x25 = 0x00;
    page5_0x26 = 0x93;
    page5_0x27 = 0x06;

    rf_setting_mode = 0;
    tentsuri_mode = 0;
    kinsetu_m = 0.0f;
    reset_lim = 0.2f;
    reset_st_num = 10;
    disp_st_num = 1;
    ten_h_lim1 = 1.2f;
    ten_h_lim2 = 0.6f;

    page2_0x57 = 0x31;

    cont_cut6_en = 0;
    cut6_1y = 0.0f;
    cut6_2x = 0.0f;
    cut6_3y = 0.0f;
    cut6_4x = 0.0f;

    cardet_up_avekeisu = 0.0f;
    cardet_down_avekeisu = 0.0f;
    cardet_aveth = 0.0f;

    iq_color_en = 0;
    uart_format_no = 0;
    elevation = 0;
}

void cont_ini_set2(void)
{
    int i;
    for (i=0;i<3;i++)
    {
        cont_cutbox_ena[i] = 0;
        cut5_1ya[i] = 0.0f;
        cut5_2xa[i] = 0.0f;
        cut5_3ya[i] = 0.0f;
        cut5_4xa[i] = 0.0f;
        cut3_z_h_lima[i] = 0.0f;
        cut3_z_l_lima[i] = 0.0f;
    }
    page2_0x17 = 0x00; // FORCE_DET_N_E, N=0 to 7
    page2_0x18 = 0; // FORCE_DET_0_RBIN
    page2_0x19 = 0; // FORCE_DET_0_ABIN
    page2_0x1A = 0; // FORCE_DET_0_EBIN
    page2_0x1B = 0; // FORCE_DET_1_RBIN
    page2_0x1C = 0; // FORCE_DET_1_ABIN
    page2_0x1D = 0; // FORCE_DET_1_EBIN
    page2_0x1E = 0; // FORCE_DET_2_RBIN
    page2_0x1F = 0; // FORCE_DET_2_ABIN
    page2_0x20 = 0; // FORCE_DET_2_EBIN
    page2_0x21 = 0; // FORCE_DET_3_RBIN
    page2_0x22 = 0; // FORCE_DET_3_ABIN
    page2_0x23 = 0; // FORCE_DET_3_EBIN
    page2_0x24 = 0; // FORCE_DET_4_RBIN
    page2_0x25 = 0; // FORCE_DET_4_ABIN
    page2_0x26 = 0; // FORCE_DET_4_EBIN
    page2_0x27 = 0; // FORCE_DET_5_RBIN
    page2_0x28 = 0; // FORCE_DET_5_ABIN
    page2_0x29 = 0; // FORCE_DET_5_EBIN
    page2_0x2A = 0; // FORCE_DET_6_RBIN
    page2_0x2B = 0; // FORCE_DET_6_ABIN
    page2_0x2C = 0; // FORCE_DET_6_EBIN
    page2_0x2D = 0; // FORCE_DET_7_RBIN
    page2_0x2E = 0; // FORCE_DET_7_ABIN
    page2_0x2F = 0; // FORCE_DET_7_EBIN
}



