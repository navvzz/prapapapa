/*
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 * Bosch BNO055 datasheet BST-BNO055-DS000
 */
#include "AP_Compass_config.h"

#if AP_COMPASS_BNO055_ENABLED

#include "AP_Compass_BNO055.h"

#include <AP_HAL/utility/sparse-endian.h>

// page 0 registers
#define BNO055_REG_CHIP_ID      0x00
#define BNO055_REG_PAGE_ID      0x07
#define BNO055_REG_MAG_DATA     0x0E    // X LSB, X MSB, Y LSB, Y MSB, Z LSB, Z MSB
#define BNO055_REG_OPR_MODE     0x3D
#define BNO055_REG_PWR_MODE     0x3E

#define BNO055_CHIP_ID          0xA0
#define BNO055_OPR_MODE_CONFIG  0x00
#define BNO055_OPR_MODE_MAGONLY 0x02
#define BNO055_PWR_MODE_NORMAL  0x00

// magnetometer output, any unit setting: 16 LSB per microtesla
#define BNO055_MAG_LSB_PER_UT   16.0f

extern const AP_HAL::HAL &hal;

AP_Compass_Backend *AP_Compass_BNO055::probe(AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                             bool force_external,
                                             enum Rotation rotation)
{
    if (!dev) {
        return nullptr;
    }
    AP_Compass_BNO055 *sensor = NEW_NOTHROW AP_Compass_BNO055(std::move(dev), force_external, rotation);
    if (!sensor || !sensor->init()) {
        delete sensor;
        return nullptr;
    }
    return sensor;
}

AP_Compass_BNO055::AP_Compass_BNO055(AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                     bool force_external,
                                     enum Rotation rotation)
    : _dev(std::move(dev))
    , _rotation(rotation)
    , _force_external(force_external)
{
}

// Only reads until the chip has answered with the BNO055 ID, so nothing else that sits at 0x28 / 0x29 is written to.
// The BNO055 starts on register page 0, where the chip ID is.
bool AP_Compass_BNO055::check_chip_id()
{
    // the BNO055 needs about 650 ms after power-up before it answers: give it a few tries
    for (uint8_t i = 0; i < 5; i++) {
        uint8_t id = 0;
        if (_dev->read_registers(BNO055_REG_CHIP_ID, &id, 1) && id == BNO055_CHIP_ID) {
            return true;
        }
        hal.scheduler->delay(20);
    }
    return false;
}

bool AP_Compass_BNO055::init()
{
    WITH_SEMAPHORE(_dev->get_semaphore());

    _dev->set_retries(10);

    if (!check_chip_id()) {
        return false;
    }

    // config mode first: the operating mode can only be changed from there (any mode to config takes 19 ms)
    if (!_dev->write_register(BNO055_REG_OPR_MODE, BNO055_OPR_MODE_CONFIG)) {
        return false;
    }
    hal.scheduler->delay(25);

    if (!_dev->write_register(BNO055_REG_PAGE_ID, 0) ||
        !_dev->write_register(BNO055_REG_PWR_MODE, BNO055_PWR_MODE_NORMAL)) {
        return false;
    }
    hal.scheduler->delay(10);

    // magnetometer only (config to any mode takes 7 ms). Default magnetometer setting in this mode: 20 Hz.
    // Both registers are checked while running, so the mode comes back if the chip resets (it powers up in config).
    _dev->setup_checked_registers(2);
    if (!_dev->write_register(BNO055_REG_PWR_MODE, BNO055_PWR_MODE_NORMAL, true) ||
        !_dev->write_register(BNO055_REG_OPR_MODE, BNO055_OPR_MODE_MAGONLY, true)) {
        return false;
    }
    hal.scheduler->delay(10);

    uint8_t mode = 0;
    if (!_dev->read_registers(BNO055_REG_OPR_MODE, &mode, 1) || (mode & 0x0F) != BNO055_OPR_MODE_MAGONLY) {
        return false;
    }

    _dev->set_retries(3);

    _dev->set_device_type(DEVTYPE_BNO055);
    if (!register_compass(_dev->get_bus_id())) {
        return false;
    }

    set_rotation(_rotation);
    if (_force_external) {
        set_external(true);
    }

    // 20 Hz, the magnetometer's rate in MAGONLY mode
    _dev->register_periodic_callback(50000, FUNCTOR_BIND_MEMBER(&AP_Compass_BNO055::timer, void));

    return true;
}

void AP_Compass_BNO055::timer()
{
    le16_t data[3];
    if (!_dev->read_registers(BNO055_REG_MAG_DATA, (uint8_t *)data, sizeof(data))) {
        _dev->check_next_register();
        return;
    }

    // A live magnetometer's noise changes the reading every sample. If the bytes stop changing for 1 s the chip
    // has stopped measuring, so stop passing samples on and let ArduPilot mark the compass unhealthy.
    if (memcmp(data, _last_data, sizeof(data)) == 0) {
        if (_unchanged_count < UINT8_MAX) {
            _unchanged_count++;
        }
    } else {
        memcpy(_last_data, data, sizeof(data));
        _unchanged_count = 0;
    }
    if (_unchanged_count >= 20) {
        _dev->check_next_register();
        return;
    }

    // The BNO055's default axes (AXIS_MAP_CONFIG 0x24, AXIS_MAP_SIGN 0x00) are right-handed with Z up out of the
    // top of the chip. ArduPilot's sensor frame has Z down, so Y and Z are flipped here: with ROTATION_NONE the
    // board lies flat, chip side up, its X axis pointing forward. Any other mounting: COMPASS_ORIENTn.
    Vector3f field {
        (float)(int16_t)le16toh(data[0]),
        -(float)(int16_t)le16toh(data[1]),
        -(float)(int16_t)le16toh(data[2]),
    };

    // microtesla, then milligauss
    field *= 10.0f / BNO055_MAG_LSB_PER_UT;

    accumulate_sample(field);

    _dev->check_next_register();
}

void AP_Compass_BNO055::read()
{
    drain_accumulated_samples();
}

#endif  // AP_COMPASS_BNO055_ENABLED
