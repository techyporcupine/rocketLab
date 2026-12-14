from machine import Pin, I2C, SDCard
import os
from mpu6050 import MPU6050 # https://github.com/roman-wolfensperger/MPU6050
from time import sleep_ms, ticks_ms, ticks_diff
from micropython_ms5611 import ms5611 # https://pypi.org/project/micropython-ms5611/
import jpeg
from camera import Camera, FrameSize, PixelFormat, GrabMode

# VARIABLES
SCL = 6
SDA = 5
MPU6050_ADDR = 0x68 # Gyro/Accel
MS5611_ADDR = 0x77 # Temp/Altitude
INTERVAL_MS = 50
DURATION_MS = 600000

FRAME_SIZE = FrameSize.XGA
W, H = 1024, 768

csv_filename = "sensor_log.csv"
csv_path = "/sd/" + csv_filename

# esp32 i2c definitions
i2c = I2C(0, scl=Pin(SCL), sda=Pin(SDA), freq=400000)

# mpu setup
mpu = MPU6050(i2c)
ms = ms5611.MS5611(i2c)

# sd setup
sd = SDCard(slot=2, width=1, sck=7, miso=8, mosi=9, cs=21)
vfs = os.VfsFat(sd)
os.mount(vfs, "/sd")

if csv_filename not in os.listdir("/sd"):
    with open(csv_path, "w") as f:
        f.write("Timestamp,MPU_temp,MS_temp,MS_pressure_kPa,MS_alt_meters,MPU_accelX,MPU_accelY,MPU_accelZ,MPU_gyroX,MPU_gyroY,MPU_gyroZ\n")

print("Files:", os.listdir("/sd"))


cam = Camera(
    pixel_format=PixelFormat.RGB565,
    frame_size=FRAME_SIZE,
    fb_count=2,
    grab_mode=GrabMode.LATEST,
)
encoder = jpeg.Encoder(width=W, height=H, pixel_format="RGB565_BE", quality=85)

try:
    cam.set_ae_level(-2)

    # run 8 warm-up frames so AE and AWB fix themselves
    for _ in range(8):
        cam.capture()
        sleep_ms(50)

    raw_frame = cam.capture()
    jpg_data = encoder.encode(raw_frame)

    with open("/sd/photo.jpg", "wb") as f:
        f.write(jpg_data)

    print("Saved /sd/photo.jpg:", len(jpg_data), "bytes")
finally:
    cam.deinit()

# print address of i2c devices
devices = i2c.scan()
print("found addresses:", [hex(device) for device in devices])


def get_altitude(press_kpa, sea_level_kpa=102.98):
    return 44330.0 * (1.0 - (press_kpa / sea_level_kpa) ** 0.1903)

def record_sensor_data(f):
    timestamp = ticks_ms()

    # MPU6050
    mpuData = mpu.get_all_data()

    # --------------Temperature Calibration -2 C
    mpuTempCalibrate = mpuData['temp'] - 2
    # --------------Accel (m/s^2) ------X: no correction-------- y: +0.35 correction -------- Z: -11.5 correction
    mpuAccelCalibrate = [mpuData['accel'][0] - 0, mpuData['accel'][1] + 10.05, mpuData['accel'][2] - 1.6]
    # --------------Gyro (°/s) ------X: +6.8 correction-------- y: +1 correction -------- Z: + 1 correction
    mpuGyroCalibrate = [mpuData['gyro'][0] + 6.8, mpuData['gyro'][1] + 1, mpuData['gyro'][2] + 1]

    ms_temp, ms_press = ms.measurements
    ms_alt_meters = get_altitude(ms_press)

    #print(mpuTempCalibrate)
    #print(mpuAccelCalibrate)
    #print(mpuGyroCalibrate)
    #print(msData)

    row = f"{timestamp},{mpuTempCalibrate},{ms_temp},{ms_press},{ms_alt_meters},{mpuAccelCalibrate[0]},{mpuAccelCalibrate[1]},{mpuAccelCalibrate[2]},{mpuGyroCalibrate[0]},{mpuGyroCalibrate[1]},{mpuGyroCalibrate[2]}\n"
    f.write(row)

    # MS5611
    #print(f"Temperature: {ms_temp:.2f}°C")
    #print(f"Pressure: {ms_press:.2f} kPa")
    #print(f"Altitude: {ms_alt_meters:.2f} m")

with open(csv_path, "a") as f:
    loop_start = ticks_ms()
    count = 0

    while ticks_diff(ticks_ms(), loop_start) < DURATION_MS:
        start = ticks_ms()
        record_sensor_data(f)

        count += 1
        if count % 20 == 0:
            f.flush()

        elapsed = ticks_diff(ticks_ms(), start)
        if elapsed < INTERVAL_MS:
            sleep_ms(INTERVAL_MS - elapsed)

    f.write("END\n")
    f.flush()

print("done!")

os.umount("/sd")
sd.deinit()


#while True: