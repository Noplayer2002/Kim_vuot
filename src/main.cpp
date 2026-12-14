#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <util/delay.h>
#include <stdint.h>

// ============================================================================
// KHU VỰC CẤU HÌNH THEO SƠ ĐỒ MẠCH U2
// ============================================================================
#define PIN_MOTOR   PB0   // out (chân 5)
#define PIN_LED     PB1   // LED256_RGB (chân 6)
#define PIN_HALL    PB2   // HALL_INT / INT0 (chân 7)

// Chọn Vref theo bảng 17-3 datasheet ATtiny85 (CHÚ Ý: không dùng 111 để trống PB0)
#define VREF_VCC    0x00
#define VREF_2V56   ((1 << REFS2) | (1 << REFS1))

// Chọn kênh MUX[3:0]
#define MUX_ADC2    (1 << MUX1)                   // PB4: Đo pin
#define MUX_ADC3    ((1 << MUX1) | (1 << MUX0))   // PB3: Đo dòng động cơ

// Ngưỡng ADC2 đo pin (hiện dùng Vref = VCC để test hết hành trình pot1 trên Wokwi)
// Khi chốt mạch thật, tính lại theo cầu phân áp pin (có thể đổi sang VREF_2V56)
#define ADC2_VREF   VREF_VCC
#define BAT_FULL    750   // >= 75% -> Xanh lá
#define BAT_MED     450   // 45%..74% -> Vàng
#define BAT_CUTOFF  200   // < 20% -> Khóa động cơ & nháy Đỏ

// Ngưỡng ADC3 đo dòng (Vref = 2.56V -> 400 đơn vị / 1V; shunt 0.05R x gain 20 = 1V/A)
//   0.15V (ngưỡng dưới)          -> 60  (không tải ~0.16V -> ~64)
//   1.60V (làm việc bình thường) -> 640 (2.0V là tham chiếu thiết kế phần cứng)
//   1.70V (ngưỡng quá tải/kẹt)   -> 680
#define CURR_MIN    60    // >= 0.15V: Ngưỡng dưới nhận biết động cơ đang có dòng chạy (không tải ~0.16V -> ~64)
#define CURR_STALL  680   // >= 1.70V: Quá tải / kẹt dây -> Cắt động cơ, sáng Đỏ 2s rồi ngủ

// Cấu hình thời gian không chặn (ms)
#define HALL_DEBOUNCE_MS    20UL    // Chống dội kích Hall
#define HALL_RELEASE_MS     30UL    // Chống dội nhả Hall sau cảnh báo
#define INRUSH_BLANK_MS     100UL   // Bỏ qua dòng khởi động động cơ
#define SAMPLE_INTERVAL_MS  50UL    // Chu kỳ lấy mẫu ADC khi đang chạy
#define AFTERGLOW_MS        1500UL  // Giữ LED màu pin sau khi nhả Hall
#define LOWBAT_BLINK_MS     180UL   // Nhịp nháy Đỏ báo pin cạn (3 lần)
#define OVERLOAD_LED_MS     2000UL  // Sáng Đỏ liên tục khi quá tải >= 1.7V
// ============================================================================

typedef enum {
  ST_SLEEP = 0,
  ST_DEBOUNCE_ON,
  ST_BLANKING,
  ST_RUNNING,
  ST_AFTERGLOW,
  ST_ALERT_LOWBAT,
  ST_ALERT_OVERLOAD,
  ST_WAIT_RELEASE
} SystemState;

static volatile uint32_t g_millis = 0;
static uint8_t s_last_vref = 0xFF;

ISR(INT0_vect) {
  GIMSK &= ~(1 << INT0);
}

ISR(TIM0_COMPA_vect) {
  g_millis++;
}

static uint32_t millis_now(void) {
  uint8_t sreg = SREG;
  cli();
  uint32_t ms = g_millis;
  SREG = sreg;
  return ms;
}

static void timer0_start(void) {
  PRR &= ~(1 << PRTIM0);
  TCCR0A = (1 << WGM01);                  // CTC mode
  OCR0A = 124;                            // 8 MHz / 64 / 125 = 1000 Hz (1 ms)
  TCNT0 = 0;
  TIFR = (1 << OCF0A);
  TIMSK |= (1 << OCIE0A);
  TCCR0B = (1 << CS01) | (1 << CS00);     // Prescaler 64
}

static void timer0_stop(void) {
  TCCR0B = 0;
  TIMSK &= ~(1 << OCIE0A);
  TIFR = (1 << OCF0A);
  PRR |= (1 << PRTIM0);
}

static inline uint8_t hall_active(void) {
  return !(PINB & (1 << PIN_HALL));
}

// Xuất 1 byte chuẩn WS2812-2020 ở 8 MHz (125 ns / chu kỳ)
// T0H = 250 ns, T0L = 750 ns | T1H = 750 ns, T1L = 375 ns
static void ws2812_send_byte(uint8_t val) {
  uint8_t hi = PORTB | (1 << PIN_LED);
  uint8_t lo = PORTB & ~(1 << PIN_LED);
  uint8_t cnt = 8;

  __asm__ __volatile__(
    "lsl  %[val]          \n\t"
    "1:                   \n\t"
    "out  %[port], %[hi]  \n\t"
    "brcs 2f              \n\t"
    "out  %[port], %[lo]  \n\t"
    "nop                  \n\t"
    "lsl  %[val]          \n\t"
    "dec  %[cnt]          \n\t"
    "brne 1b              \n\t"
    "rjmp 3f              \n\t"
    "2:                   \n\t"
    "nop                  \n\t"
    "lsl  %[val]          \n\t"
    "dec  %[cnt]          \n\t"
    "out  %[port], %[lo]  \n\t"
    "brne 1b              \n\t"
    "3:                   \n\t"
    : [val] "+r" (val), [cnt] "+r" (cnt)
    : [port] "I" (_SFR_IO_ADDR(PORTB)), [hi] "r" (hi), [lo] "r" (lo)
  );
}

// WS2812-2020 truyền thứ tự G -> R -> B, chốt khung Reset > 280 us (chỉ gửi lại khi đổi màu)
static void ws2812_set_rgb(uint8_t r, uint8_t g, uint8_t b) {
  static uint8_t s_led_r = 0;
  static uint8_t s_led_g = 0;
  static uint8_t s_led_b = 0;
  static uint8_t s_led_init = 0;

  if (s_led_init && r == s_led_r && g == s_led_g && b == s_led_b) {
    return;
  }

  s_led_r = r;
  s_led_g = g;
  s_led_b = b;
  s_led_init = 1;

  uint8_t sreg = SREG;
  cli();
  ws2812_send_byte(g);
  ws2812_send_byte(r);
  ws2812_send_byte(b);
  SREG = sreg;
  _delay_us(300);
}

// Hàm đọc ADC dùng chung cho cả ADC2 và ADC3 (chỉ chờ 1 ms khi mới đổi sang Vref nội)
static uint16_t adc_read(uint8_t vref_bits, uint8_t mux_bits) {
  PRR &= ~(1 << PRADC);                               // Cấp clock lại cho khối ADC
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1); // Bật ADC, chia 64 -> 125 kHz @ 8 MHz
  ADMUX = vref_bits | mux_bits;

  // Khi mới chuyển sang Vref nội (1.1V / 2.56V), datasheet yêu cầu chờ 1 ms để ổn định
  if (vref_bits != VREF_VCC && vref_bits != s_last_vref) {
    _delay_ms(1);
  }
  s_last_vref = vref_bits;

  // Bỏ mẫu chuyển đổi đầu tiên sau khi bật ADC hoặc đổi Vref/kênh
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC));

  uint16_t sum = 0;
  for (uint8_t i = 0; i < 4; i++) {
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));
    sum += ADC;
  }
  return (sum >> 2);
}

// Hiển thị màu pin theo 1 mức sáng ổn định
static void show_battery_led(uint16_t bat_adc) {
  if (bat_adc >= BAT_FULL) {
    ws2812_set_rgb(0, 180, 0);      // Pin đầy: Xanh lá
  } else if (bat_adc >= BAT_MED) {
    ws2812_set_rgb(180, 120, 0);    // Pin trung bình: Vàng
  } else {
    ws2812_set_rgb(200, 0, 0);      // Pin yếu: Đỏ
  }
}

static void enter_power_down(void) {
  PORTB &= ~(1 << PIN_MOTOR);       // Chắc chắn tắt động cơ
  ws2812_set_rgb(0, 0, 0);          // Xóa trạng thái LED RGB
  ADCSRA &= ~(1 << ADEN);           // Tắt khối ADC trước khi ngắt clock
  PRR |= (1 << PRADC);              // Ngắt clock ADC để giảm dòng ngủ
  s_last_vref = 0xFF;               // Reset cache Vref vì đã tắt ADC
  timer0_stop();                    // Tắt Timer0 trước khi ngủ

  // Power-down (SM[1:0] = 10) + INT0 kích mức thấp (ISC0[1:0] = 00)
  MCUCR = (MCUCR & ~((1 << SM1) | (1 << SM0) | (1 << ISC01) | (1 << ISC00))) | (1 << SM1);

  while (1) {
    cli();
    if (hall_active()) {
      sei();
      break;
    }
    GIMSK |= (1 << INT0);
    sleep_enable();

#if defined(BODS) && defined(BODSE)
    sleep_bod_disable();
#endif

    sei();
    sleep_cpu();
    sleep_disable();
  }

  timer0_start();                   // Khởi động lại bộ đếm 1 ms khi tỉnh dậy
}

static void system_init(void) {
  // Tắt Watchdog phòng trường hợp còn giữ cờ sau Reset
  MCUSR &= ~(1 << WDRF);
  WDTCR |= (1 << WDCE) | (1 << WDE);
  WDTCR = 0x00;

  // PB0, PB1 là Output; CHỈ kéo lên nội cho PB2 (Hall).
  // BẮT BUỘC không bật pull-up cho PB3 (ADC3) và PB4 (ADC2) để tránh sai lệch áp analog!
  DDRB = (1 << PIN_MOTOR) | (1 << PIN_LED);
  PORTB = (1 << PIN_HALL);

  DIDR0 |= (1 << ADC2D) | (1 << ADC3D); // Tắt bộ đệm số trên 2 chân ADC
  ACSR |= (1 << ACD);                   // Tắt Analog Comparator
  PRR = (1 << PRTIM1) | (1 << PRUSI);   // Chỉ tắt TIM1 & USI, giữ TIM0 cho millis_now()

  timer0_start();
  ws2812_set_rgb(0, 0, 0);
  sei();
}

int main(void) {
  system_init();

  SystemState state = ST_SLEEP;
  uint32_t last_time = 0;
  uint8_t low_bat_cnt = 0;
  uint8_t stall_cnt = 0;
  uint8_t alert_step = 0;
  uint8_t led_on = 0;

  while (1) {
    uint32_t current_time = millis_now();

    switch (state) {
      case ST_SLEEP:
        PORTB &= ~(1 << PIN_MOTOR);
        ws2812_set_rgb(0, 0, 0);
        if (!hall_active()) {
          enter_power_down();
        }
        if (hall_active()) {
          last_time = millis_now();
          state = ST_DEBOUNCE_ON;
        }
        break;

      case ST_DEBOUNCE_ON:
        if (!hall_active()) {
          state = ST_SLEEP;
          break;
        }
        if ((current_time - last_time) >= HALL_DEBOUNCE_MS) {
          uint16_t bat = adc_read(ADC2_VREF, MUX_ADC2);
          if (bat < BAT_CUTOFF) {
            PORTB &= ~(1 << PIN_MOTOR);
            alert_step = 0;
            ws2812_set_rgb(200, 0, 0);
            last_time = current_time;
            state = ST_ALERT_LOWBAT;
          } else {
            PORTB |= (1 << PIN_MOTOR);
            low_bat_cnt = 0;
            stall_cnt = 0;
            led_on = 0;
            last_time = current_time;
            state = ST_BLANKING;
          }
        }
        break;

      case ST_BLANKING:
        if (!hall_active()) {
          PORTB &= ~(1 << PIN_MOTOR);
          state = ST_SLEEP;
          break;
        }
        if ((current_time - last_time) >= INRUSH_BLANK_MS) {
          last_time = current_time - SAMPLE_INTERVAL_MS;
          state = ST_RUNNING;
        }
        break;

      case ST_RUNNING:
        if (!hall_active()) {
          PORTB &= ~(1 << PIN_MOTOR);
          if (led_on) {
            last_time = current_time;
            state = ST_AFTERGLOW;
          } else {
            state = ST_SLEEP;
          }
          break;
        }
        if ((current_time - last_time) >= SAMPLE_INTERVAL_MS) {
          last_time = current_time;

          uint16_t curr = adc_read(VREF_2V56, MUX_ADC3);
          uint16_t bat = adc_read(ADC2_VREF, MUX_ADC2);

          // 1. Bảo vệ quá tải / kẹt dây (ADC3 >= 1.7V liên tiếp 3 lần)
          if (curr >= CURR_STALL) {
            if (++stall_cnt >= 3) {
              PORTB &= ~(1 << PIN_MOTOR);
              ws2812_set_rgb(200, 0, 0);
              last_time = current_time;
              state = ST_ALERT_OVERLOAD;
              break;
            }
          } else {
            stall_cnt = 0;
          }

          // 2. Bảo vệ sụt áp pin sâu khi có tải (ADC2 < ngưỡng liên tiếp 3 lần)
          if (bat < BAT_CUTOFF) {
            if (++low_bat_cnt >= 3) {
              PORTB &= ~(1 << PIN_MOTOR);
              alert_step = 0;
              ws2812_set_rgb(200, 0, 0);
              last_time = current_time;
              state = ST_ALERT_LOWBAT;
              break;
            }
          } else {
            low_bat_cnt = 0;
          }

          // 3. Từ 0.15V đến < 1.70V: sáng LED theo màu pin; dưới 0.15V: tắt LED
          if (curr >= CURR_MIN && curr < CURR_STALL) {
            show_battery_led(bat);
            led_on = 1;
          } else if (curr < CURR_MIN) {
            ws2812_set_rgb(0, 0, 0);
            led_on = 0;
          }
        }
        break;

      case ST_AFTERGLOW:
        if (hall_active()) {
          last_time = current_time;
          state = ST_DEBOUNCE_ON;
          break;
        }
        if ((current_time - last_time) >= AFTERGLOW_MS) {
          ws2812_set_rgb(0, 0, 0);
          state = ST_SLEEP;
        }
        break;

      case ST_ALERT_LOWBAT:
        if ((current_time - last_time) >= LOWBAT_BLINK_MS) {
          last_time = current_time;
          alert_step++;
          if (alert_step >= 6) {
            ws2812_set_rgb(0, 0, 0);
            state = ST_WAIT_RELEASE;
          } else if (alert_step & 1) {
            ws2812_set_rgb(0, 0, 0);
          } else {
            ws2812_set_rgb(200, 0, 0);
          }
        }
        break;

      case ST_ALERT_OVERLOAD:
        if ((current_time - last_time) >= OVERLOAD_LED_MS) {
          ws2812_set_rgb(0, 0, 0);
          last_time = current_time;
          state = ST_WAIT_RELEASE;
        }
        break;

      case ST_WAIT_RELEASE:
        if (hall_active()) {
          last_time = current_time;
        } else if ((current_time - last_time) >= HALL_RELEASE_MS) {
          state = ST_SLEEP;
        }
        break;
    }
  }
}
