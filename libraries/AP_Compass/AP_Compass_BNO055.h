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
 */
#pragma once

#include "AP_Compass_config.h"

#if AP_COMPASS_BNO055_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Device.h>

#include "AP_Compass.h"
#include "AP_Compass_Backend.h"

#define BNO055_I2C_ADDR_MIN 0x28    // COM3 / ADR pin low
#define BNO055_I2C_ADDR_MAX 0x29    // COM3 / ADR pin high

/*
  Bosch BNO055 used as a plain magnetometer: the chip runs in MAGONLY mode and ArduPilot reads its magnetometer
  (a BMM150 inside, already compensated by the BNO055) and does its own calibration and fusion. The BNO055's own
  fusion (NDOF heading) is not used.
 */
class AP_Compass_BNO055 : public AP_Compass_Backend
{
public:
    static AP_Compass_Backend *probe(AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                     bool force_external,
                                     enum Rotation rotation);

    void read() override;

    static constexpr const char *name = "BNO055";

private:
    AP_Compass_BNO055(AP_HAL::OwnPtr<AP_HAL::Device> dev,
                      bool force_external,
                      enum Rotation rotation);

    bool init();
    bool check_chip_id();
    void timer();

    AP_HAL::OwnPtr<AP_HAL::Device> _dev;
    enum Rotation _rotation;
    bool _force_external;

    // stale-data check: last raw sample and how many reads in a row it has not changed
    uint8_t _last_data[6] {};
    uint8_t _unchanged_count = 0;
};

#endif  // AP_COMPASS_BNO055_ENABLED
