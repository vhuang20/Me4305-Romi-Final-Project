import json
import time


def validate_calibration(data, configuration):
    if not isinstance(data, dict):
        raise ValueError("Invalid IMU calibration file")

    if data.get("configuration") != configuration:
        raise ValueError("IMU configuration does not match")

    profile = data.get("profile")

    if not isinstance(profile, list) or len(profile) != 22:
        raise ValueError("Calibration must contain 22 bytes")

    for value in profile:
        if type(value) is not int or not 0 <= value <= 255:
            raise ValueError("Invalid calibration byte")

    return profile


def startup_calibration(
    imu,
    configuration,
    filename="imu_calibration.json",
    force=False
):
    profile = None

    if not force:
        try:
            with open(filename, "r") as file:
                data = json.load(file)

            profile = validate_calibration(data, configuration)

        except (OSError, ValueError, TypeError) as error:
            print("Fresh IMU calibration required:", error)

    if profile is not None:
        imu.set_mode(0x00)
        time.sleep_ms(25)

        try:
            # Your driver needs a bytes-like object for mem_write().
            imu.set_calibration_data(bytes(profile))

        finally:
            imu.set_mode(0x08)
            time.sleep_ms(25)

        print("Saved IMU calibration restored.")
        return

    print("Keep both motors disabled.")
    print("Hold the IMU still for gyro calibration.")
    print("Then hold it still in each of six orientations:")
    print("+X up, -X up, +Y up, -Y up, +Z up, -Z up.")
    print("Ctrl+C cancels calibration.")

    start = time.ticks_ms()

    while True:
        status = imu.calibration_status()

        print(
            "Gyro:", status["gyro"],
            "Accelerometer:", status["accel"]
        )

        if status["gyro"] == 3 and status["accel"] == 3:
            break

        if time.ticks_diff(time.ticks_ms(), start) > 180000:
            raise RuntimeError("IMU calibration timed out")

        time.sleep_ms(500)

    imu.set_mode(0x00)
    time.sleep_ms(25)

    try:
        profile = list(imu.get_calibration_data())

    finally:
        imu.set_mode(0x08)
        time.sleep_ms(25)

    data = {
        "configuration": configuration,
        "profile": profile
    }

    validate_calibration(data, configuration)

    with open(filename, "w") as file:
        json.dump(data, file)

    print("IMU calibration saved.")