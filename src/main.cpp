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
// ============================================================================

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

// WS2812-2020 truyền thứ tự G -> R -> B, chốt khung Reset > 280 us
static void ws2812_set_rgb(uint8_t r, uint8_t g, uint8_t b) {
  uint8_t sreg = SREG;
  cli();
  ws2812_send_byte(g);
  ws2812_send_byte(r);
  ws2812_send_byte(b);
  SREG = sreg;
  _delay_us(300);
}

// Hàm đọc ADC dùng chung cho cả ADC2 và ADC3 (có chờ ổn định Vref & lọc trung bình 4 mẫu)
static uint16_t adc_read(uint8_t vref_bits, uint8_t mux_bits) {
  PRR &= ~(1 << PRADC);                               // Cấp clock lại cho khối ADC
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1); // Bật ADC, chia 64 -> 125 kHz @ 8 MHz
  ADMUX = vref_bits | mux_bits;

  // Khi dùng Vref nội (1.1V / 2.56V), datasheet yêu cầu bật ADC và chờ 1 ms để ổn định
  if (vref_bits != VREF_VCC) {
    _delay_ms(1);
  }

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

static void blink_alert(uint8_t r, uint8_t g, uint8_t b, uint8_t times) {
  for (uint8_t i = 0; i < times; i++) {
    ws2812_set_rgb(r, g, b);
    _delay_ms(180);
    ws2812_set_rgb(0, 0, 0);
    _delay_ms(180);
  }
}

static void enter_power_down(void) {
  PORTB &= ~(1 << PIN_MOTOR);       // Chắc chắn tắt động cơ
  ws2812_set_rgb(0, 0, 0);          // Xóa trạng thái LED RGB
  ADCSRA &= ~(1 << ADEN);           // Tắt khối ADC trước khi ngắt clock
  PRR |= (1 << PRADC);              // Ngắt clock ADC để giảm dòng ngủ

  // Power-down (SM[1:0] = 10) + INT0 kích mức thấp (ISC0[1:0] = 00)
  MCUCR = (MCUCR & ~((1 << SM1) | (1 << SM0) | (1 << ISC01) | (1 << ISC00))) | (1 << SM1);

  while (1) {
    cli();
    if (!(PINB & (1 << PIN_HALL))) {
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
  PRR = (1 << PRTIM1) | (1 << PRTIM0) | (1 << PRUSI);

  ws2812_set_rgb(0, 0, 0);
}

int main(void) {
  system_init();

  while (1) {
    // Nghỉ: PB2 = HIGH -> xóa LED RGB & ngủ Power-down
    if (PINB & (1 << PIN_HALL)) {
      enter_power_down();
    }

    // --- TỈNH DẬY DO HALL KÍCH HOẠT (PB2 = LOW) ---
    _delay_ms(20);
    if (PINB & (1 << PIN_HALL)) continue;

    uint16_t bat = adc_read(ADC2_VREF, MUX_ADC2);

    if (bat < BAT_CUTOFF) {
      // Pin cạn kiệt: Khóa động cơ, nháy Đỏ 3 lần
      PORTB &= ~(1 << PIN_MOTOR);
      blink_alert(200, 0, 0, 3);
      while (!(PINB & (1 << PIN_HALL)));
      _delay_ms(30);
      continue;
    }

    // Pin đủ áp -> Bật động cơ (chưa bật LED cho tới khi đo được dòng >= 0.15V)
    PORTB |= (1 << PIN_MOTOR);

    // Bỏ qua kiểm tra quá tải trong 100 ms đầu (inrush blanking) để tránh ngắt nhầm dòng khởi động
    for (uint8_t b = 0; b < 5; b++) {
      if (PINB & (1 << PIN_HALL)) break;
      _delay_ms(20);
    }

    uint8_t low_bat_cnt = 0;
    uint8_t stall_cnt = 0;
    uint8_t trip_reason = 0; // 0: nhả bình thường, 1: pin cạn, 2: quá tải 1.7V
    uint8_t led_on = 0;

    while (!(PINB & (1 << PIN_HALL))) {
      uint16_t curr = adc_read(VREF_2V56, MUX_ADC3);
      bat = adc_read(ADC2_VREF, MUX_ADC2);

      // 1. Bảo vệ quá tải / kẹt dây (ADC3 >= 1.7V liên tiếp 3 lần)
      if (curr >= CURR_STALL) {
        if (++stall_cnt >= 3) {
          trip_reason = 2;
          break;
        }
      } else {
        stall_cnt = 0;
      }

      // 2. Bảo vệ sụt áp pin sâu khi có tải (ADC2 < ngưỡng liên tiếp 3 lần)
      if (bat < BAT_CUTOFF) {
        if (++low_bat_cnt >= 3) {
          trip_reason = 1;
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
      _delay_ms(50);
    }

    // Ngắt động cơ ngay lập tức
    PORTB &= ~(1 << PIN_MOTOR);

    if (trip_reason == 2) {
      // Quá tải >= 1.7V: Sáng ĐỎ liên tục 2 giây rồi tắt LED, chờ nhả Hall để vào ngủ
      ws2812_set_rgb(200, 0, 0);
      _delay_ms(2000);
      ws2812_set_rgb(0, 0, 0);
      while (!(PINB & (1 << PIN_HALL)));
      _delay_ms(30);
    } else if (trip_reason == 1) {
      // Pin cạn giữa chừng: Nháy ĐỎ 3 lần và chờ nhả công tắc Hall
      blink_alert(200, 0, 0, 3);
      while (!(PINB & (1 << PIN_HALL)));
      _delay_ms(30);
    } else if (led_on != 0) {
      // Nhả Hall bình thường: giữ đèn báo mức pin thêm 1.5s rồi tự quay về Power-down tắt đèn
      for (uint8_t t = 0; t < 30; t++) {
        if (!(PINB & (1 << PIN_HALL))) break;
        _delay_ms(50);
      }
    }
  }
}