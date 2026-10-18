# Sensor Converter

Bridge sensor data from MSP protocol to CRSF/IBUS telemetry protocols.
Multi-platform support: ESP32-C6 and STM3F401.

## Hardware
- MSP airspeed sensor (57600 baud)
- CRSF telemetry (420000 baud, ELRS receiver)
- IBUS telemetry (115200 baud, Futaba receiver)

## Build

### ESP32-C6 (ESP-IDF)

```bash
export IDF_PATH=/path/to/esp-idf
cd esp32c6/build && cmake .. && make
```

### STM32F401

```bash
mkdir -p stm32f401/build && cd stm32f401/build
cmake -DCMAKE_C_COMPILER=arm-none-eabi-gcc \
      -DTARGET_DIR=/path/to/STM32Cube_F4 \
      ..
make
```

## Flash

### ESP32-C6

```bash
esptool.py --chip esp32c6 write_flash 0 bin/sensor_converter.bin
```

### STM32F401

```bash
openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg -c "flash write_image erase sensor_converter.bin 0x08000000 ihex" -c "reset run" -c "shutdown"
```

## Platform
- Default: ESP32-C6
- Alternative: STM32F401 (compile flag TARGET_STM32F401)

## License
MIT
