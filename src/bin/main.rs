#![no_std]
#![no_main]

use arrform::{arrform, ArrForm};
use defmt::info;
use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use embedded_graphics::{
    draw_target::*,
    geometry::{Point, Size},
    mono_font::iso_8859_7::{FONT_4X6 as FONT_SUB, FONT_6X10 as FONT_MAIN},
    mono_font::MonoTextStyle,
    pixelcolor::BinaryColor,
    primitives::*,
    text::Text,
    Drawable,
};
use esp_hal::{
    analog::adc::{Adc, AdcConfig, Attenuation},
    clock::CpuClock,
    i2c::master::{Config, I2c},
    ledc::timer::config::Duty,
    ledc::{channel, timer, Ledc},
    time::Rate,
    timer::timg::TimerGroup,
};
use esp_hal_servo::{Servo, ServoConfig};
use oled_i2c::{Oled, OledConfig, OledKind};
use panic_rtt_target as _;

esp_bootloader_esp_idf::esp_app_desc!();

// Potentiometer calibration values
const MIN_READING: f32 = 1965.0;
const MAX_READING: f32 = 3900.0;

// Vehicle geometry
const WHEELBASE: f32 = 200.0; // front axle to rear axle
const TRACK: f32 = 150.0; // left wheel to right wheel
const MAX_STEER_DEG: f32 = 30.0; // steering angle at either end of the pot

const SERVO_SWING_DEG: f32 = 40.0; // servo travel each side of centre, tune this
const SERVO_DEADBAND_DEG: f32 = 1.0;
const SCROLL_PERIOD: i32 = 300;
const NAMES: &str = "Ahmed Salah Anas Mabrouk Yusuf Ghazi Zeyad Tarek";

fn draw_text<D>(display: &mut D, x: i32, y: i32, text: &str) -> Result<(), D::Error>
where
    D: DrawTarget<Color = BinaryColor>,
{
    let stroke = PrimitiveStyle::with_stroke(BinaryColor::On, 1);
    let main = MonoTextStyle::new(&FONT_MAIN, BinaryColor::On);
    let sub = MonoTextStyle::new(&FONT_SUB, BinaryColor::On);

    let mut cursor = Point::new(x, y);
    let mut rest = text;

    while let Some(c) = rest.chars().next() {
        match rest.strip_prefix("_{") {
            Some(after) if let Some((inside, remaining)) = after.split_once('}') => {
                let next = Text::new(inside, cursor + Point::new(0, 2), sub).draw(display)?;
                cursor.x = next.x + 1;
                rest = remaining;
                continue;
            }
            _ => (),
        }

        let (this, remaining) = rest.split_at(c.len_utf8());

        if c == '∠' {
            Line::new(cursor, cursor + Point::new(6, 0))
                .into_styled(stroke)
                .draw(display)?;
            Line::new(cursor, cursor + Point::new(5, -6))
                .into_styled(stroke)
                .draw(display)?;
            cursor.x += 8;
        } else {
            cursor = Text::new(this, cursor, main).draw(display)?;
        }

        rest = remaining;
    }

    Ok(())
}

fn ackermann(steer_deg: f32) -> (f32, f32) {
    let t = libm::tanf(libm::fabsf(steer_deg).to_radians());
    let half_track = 0.5 * TRACK * t;

    // Same as atan(L / (R -+ W/2)) with R = L / t, but safe when t = 0
    let inner = libm::atanf(WHEELBASE * t / (WHEELBASE - half_track)).to_degrees();
    let outer = libm::atanf(WHEELBASE * t / (WHEELBASE + half_track)).to_degrees();

    (inner, outer)
}

#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    rtt_target::rtt_init_defmt!();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    let timer_group0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timer_group0.timer0, peripherals.FROM_CPU_INTR0);

    // Servo
    let servo_config = ServoConfig::mg995(Duty::Duty12Bit);
    let mut ledc = Ledc::new(peripherals.LEDC);
    let servo_timer = servo_config
        .configure_timer(&mut ledc, timer::Number::Timer0, timer::LSClockSource::APBClk)
        .expect("failed to configure timer");

    let mut servo = Servo::new(
        "steering",
        servo_config.clone(),
        &mut ledc,
        &servo_timer,
        channel::Number::Channel0,
        peripherals.GPIO2,
    )
    .expect("failed to create servo");

    // Potentiometer
    let mut adc1_config = AdcConfig::new();
    let mut pin = adc1_config.enable_pin(peripherals.GPIO3, Attenuation::_11dB);
    let mut adc1 = Adc::new(peripherals.ADC1, adc1_config);

    // Display
    let i2c = I2c::new(
        peripherals.I2C0,
        Config::default().with_frequency(Rate::from_khz(400)),
    )
    .expect("I2C config failed")
    .with_sda(peripherals.GPIO8)
    .with_scl(peripherals.GPIO9);

    let mut display = Oled::new(
        i2c,
        0x3C,
        OledConfig::new(OledKind::Sh1106, 128, 64).with_contrast(0xCF),
    )
    .expect("OLED init failed");

    display.clear().expect("clear failed");
    draw_text(&mut display, 11, 9, "Ackermann Steering").unwrap();

    let mut offset: i32 = 0;
    let mut filtered: Option<f32> = None;
    let mut servo_target: f32 = -100.0; // forces the first update

    loop {
        let mut sum: u32 = 0;
        for _ in 0..16 {
            sum += u32::from(nb::block!(adc1.read_oneshot(&mut pin)).unwrap());
        }
        let raw = sum as f32 / 16.0;
        let value = match filtered {
            Some(prev) => prev + 0.25 * (raw - prev),
            None => raw,
        };
        filtered = Some(value);

        let angle = ((value - MIN_READING) * 180.0 / (MAX_READING - MIN_READING))
            .clamp(0.0, 180.0);

        // Map pot 0..180 to the linkage's travel around 90 deg
        let command = 90.0 + (angle - 90.0) / 90.0 * SERVO_SWING_DEG;
        if libm::fabsf(command - servo_target) >= SERVO_DEADBAND_DEG {
            servo_target = command;
            servo.set_angle(servo_target);
            info!("raw: {}, angle: {}, servo: {}", raw, angle, command);
        }

        // 90 deg on the potentio is straight
        let steer = (angle - 90.0) / 90.0 * MAX_STEER_DEG;
        let (inner, outer) = ackermann(steer);
        let direction = if steer > 1.0 {
            "R"
        } else if steer < -1.0 {
            "L"
        } else {
            "-"
        };

        display
            .fill_solid(
                &Rectangle::new(Point::new(0, 12), Size::new(128, 52)),
                BinaryColor::Off,
            )
            .unwrap();

        let pot_text = arrform!(64, "Pot: {:.0}°  {}", angle, direction);
        draw_text(&mut display, 4, 22, pot_text.as_str()).unwrap();

        let inner_text = arrform!(64, "δ_{{i}} = ∠{:.1}°", inner);
        draw_text(&mut display, 30, 35, inner_text.as_str()).unwrap();

        let outer_text = arrform!(64, "δ_{{o}} = ∠{:.1}°", outer);
        draw_text(&mut display, 30, 48, outer_text.as_str()).unwrap();

        // Scrolling names
        draw_text(&mut display, offset, 61, NAMES).unwrap();
        draw_text(&mut display, offset + SCROLL_PERIOD, 61, NAMES).unwrap();

        display.flush().expect("flush failed");

        offset -= 1;
        if offset <= -SCROLL_PERIOD {
            offset = 0;
        }

        Timer::after(Duration::from_millis(16)).await;
    }
}