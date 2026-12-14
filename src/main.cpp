#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <util/delay.h>
#include <stdint.h>

// ============================================================================
// KHU VỰC CẤU HÌNH THEO MẠCH THẬT (CHỈ SỬA TẠI ĐÂY TRƯỚC KHI CHỐT FILE .HEX)
// ============================================================================
#define PIN_MOTOR   PB0   // out (chân 5)
#define PIN_LED     PB1   // LED256_RGB (chân 6)
#define PIN_HALL    PB2   // HALL_INT / INT0 (chân 7)

// Chọn Vref cho ADC2 (PB4):
//   0x00 = VCC (mặc định đang dùng)
//   (1 << REFS1) = Nội 1.1V
//   (1 << REFS2) | (1 << REFS1) = Nội 2.56V (yêu cầu VCC >= 3.0V)
#define ADC_VREF_BITS   0x00

// Ngưỡng ADC 10-bit (0..1023) -> cập nhật lại theo cầu phân áp pin thực tế
#define BAT_FULL        750   // Xanh lá
#define BAT_MED         450   // Vàng
#define BAT_CUTOFF      200   // Dưới ngưỡng này: khóa động cơ & nháy đỏ cảnh báo
// ============================================================================

// Ngắt INT0 đánh thức chip từ Power-down
ISR(INT0_vect) {
  GIMSK &= ~(1 << INT0);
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

// WS2812-2020 nhận thứ tự màu G -> R -> B, sau đó chốt Reset trên 280 us
static void ws2812_set_rgb(uint8_t r, uint8_t g, uint8_t b) {
  uint8_t sreg = SREG;
  cli();
  ws2812_send_byte(g);
  ws2812_send_byte(r);
  ws2812_send_byte(b);
  SREG = sreg;
  _delay_us(300);
}

// Đọc trung bình 4 mẫu ADC2 (PB4)
static uint16_t adc2_read(void) {
  PRR &= ~(1 << PRADC);                               // Cấp lại xung nhịp cho ADC
  ADMUX = ADC_VREF_BITS | (1 << MUX1);                // Chọn Vref và kênh ADC2 (PB4)
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1); // Bật ADC, chia 64 -> 125 kHz @ 8 MHz

#if (ADC_VREF_BITS != 0x00)
  _delay_ms(1); // Chờ Vref nội ổn định 1 ms theo datasheet
#endif

  // Bỏ mẫu đầu tiên sau khi bật ADC / đổi Vref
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

static void show_battery_led(uint16_t adc_val) {
  if (adc_val >= BAT_FULL) {
    ws2812_set_rgb(0, 180, 0);      // Pin đầy: Xanh lá
  } else if (adc_val >= BAT_MED) {
    ws2812_set_rgb(180, 120, 0);    // Pin trung bình: Vàng
  } else {
    ws2812_set_rgb(200, 0, 0);      // Pin yếu: Đỏ
  }
}

static void enter_power_down(void) {
  PORTB &= ~(1 << PIN_MOTOR);       // Tắt động cơ
  ws2812_set_rgb(0, 0, 0);          // Xóa trạng thái (tắt) LED RGB
  ADCSRA &= ~(1 << ADEN);           // Tắt khối ADC trước khi ngắt clock
  PRR |= (1 << PRADC);              // Ngắt clock ADC để giảm dòng ngủ

  // Chọn Power-down (SM[1:0] = 10) và INT0 kích mức thấp (ISC0[1:0] = 00)
  MCUCR = (MCUCR & ~((1 << SM1) | (1 << SM0) | (1 << ISC01) | (1 << ISC00))) | (1 << SM1);

  while (1) {
    cli();
    if (!(PINB & (1 << PIN_HALL))) {
      sei();
      break;                        // Hall đang mức LOW -> thoát ngủ
    }
    GIMSK |= (1 << INT0);           // Bật ngắt ngoài INT0 (PB2)
    sleep_enable();

#if defined(BODS) && defined(BODSE)
    // Chuỗi định thời tắt BOD trong Power-down (từ ATtiny85 Rev C trở lên)
    uint8_t mcucr1 = MCUCR | (1 << BODS) | (1 << BODSE);
    uint8_t mcucr2 = mcucr1 & ~(1 << BODSE);
    MCUCR = mcucr1;
    MCUCR = mcucr2;
#endif

    sei();
    sleep_cpu();
    sleep_disable();
  }
}

static void system_init(void) {
  // Tắt Watchdog phòng trường hợp còn lưu cờ sau reset
  MCUSR &= ~(1 << WDRF);
  WDTCR |= (1 << WDCE) | (1 << WDE);
  WDTCR = 0x00;

  // PB0, PB1 là Output; PB2 kéo lên nội (Hall), PB3 kéo lên nội (tránh thả nổi)
  DDRB = (1 << PIN_MOTOR) | (1 << PIN_LED);
  PORTB = (1 << PIN_HALL) | (1 << PB3);

  // Tắt bộ đệm số ở chân analog và tắt các ngoại vi không dùng
  DIDR0 |= (1 << ADC2D) | (1 << ADC3D);
  ACSR |= (1 << ACD);
  PRR = (1 << PRTIM1) | (1 << PRTIM0) | (1 << PRUSI);

  ws2812_set_rgb(0, 0, 0);
}

int main(void) {
  system_init();

  while (1) {
    // Chưa kích Hall (PB2 = HIGH) -> tắt LED RGB & đi ngủ Power-down
    if (PINB & (1 << PIN_HALL)) {
      enter_power_down();
    }

    // --- TỈNH DẬY DO HALL KÍCH HOẠT (PB2 = LOW) ---
    _delay_ms(20);
    if (PINB & (1 << PIN_HALL)) continue;

    uint16_t bat = adc2_read();

    if (bat < BAT_CUTOFF) {
      // Pin cạn: Khóa động cơ, nháy đỏ 3 lần
      PORTB &= ~(1 << PIN_MOTOR);
      for (uint8_t i = 0; i < 3; i++) {
        ws2812_set_rgb(200, 0, 0);
        _delay_ms(200);
        ws2812_set_rgb(0, 0, 0);
        _delay_ms(200);
      }
      while (!(PINB & (1 << PIN_HALL)));
      _delay_ms(30);
    } else {
      // Pin đủ áp: Chạy động cơ & báo màu LED theo mức pin
      PORTB |= (1 << PIN_MOTOR);
      show_battery_led(bat);

      uint8_t low_cnt = 0;
      while (!(PINB & (1 << PIN_HALL))) {
        bat = adc2_read();
        show_battery_led(bat);

        if (bat < BAT_CUTOFF) {
          if (++low_cnt >= 3) break;
        } else {
          low_cnt = 0;
        }
        _delay_ms(50);
      }

      PORTB &= ~(1 << PIN_MOTOR);

      // Giữ đèn màu pin thêm 1.5s sau khi nhả Hall rồi tự xóa đèn đi ngủ
      for (uint8_t t = 0; t < 30; t++) {
        if (!(PINB & (1 << PIN_HALL))) break;
        _delay_ms(50);
      }
    }
  }
}