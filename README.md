# FPV Quadcopter (ESP32-CAM + MPU-6500 PID + Android Controller)

پروژه کامل کنترل کوادکوپتر با **ESP32-CAM (AI-Thinker)**، سنسور ژیروسکوپ/شتاب‌سنج **MPU-6500** با حلقه کنترل **PID** و اپلیکیشن اندروید (دارای جویستیک دوگانه لمسی، کنترل با شیب گوشی `Tilt` + کالیبراسیون `Zero` و استریم زنده MJPEG).

## ساختار مخزن
- `android-app/`: پروژه کامل اندروید مبتنی بر Kotlin و Gradle (قابل بیلد خودکار با GitHub Actions یا خط فرمان لینوکس)
- `esp32-firmware/`: کد کامل میکروکنترلر ESP32-CAM (`code.ino` و `app_httpd.cpp`) با ادغام MPU-6500 و PID
- `.github/workflows/build_apk.yml`: پایپ‌لاین خودکار GitHub Actions برای تولید فایل `app-debug.apk`

---

## دریافت خودکار فایل APK از طریق GitHub Actions
1. محتویات این پوشه را در یک مخزن جدید GitHub پوش (`push`) کنید.
2. وارد تب **Actions** در مخزن شوید و اجرای **Build Android Debug APK** را باز کنید.
3. پس از پایان بیلد (حدود ۲ دقیقه)، فایل **`fpv-quad-controller-debug`** را از بخش **Artifacts** دانلود کرده و روی گوشی نصب کنید.

---

## اتصال سخت‌افزار ESP32-CAM
- **موتورهای کورلس (PWM تک‌پایه):**
  - `GPIO 12`: جلو-چپ (CW)
  - `GPIO 13`: جلو-راست (CCW)
  - `GPIO 14`: عقب-چپ (CCW)
  - `GPIO 15`: عقب-راست (CW)
  - *(کارت microSD را خارج کنید تا با پین‌های 12 تا 15 تداخل نداشته باشد.)*
- **سنسور MPU-6500 (I2C با آدرس `0x68`):**
  - `VCC` -> `3.3V`
  - `GND` -> `GND`
  - `SDA` -> `GPIO 3` (U0R)
  - `SCL` -> `GPIO 1` (U0T)
  - `AD0` -> `GND`
  - *(هنگام آپلود کد روی ESP32-CAM سیم‌های `GPIO 1` و `GPIO 3` را جدا کنید.)*
