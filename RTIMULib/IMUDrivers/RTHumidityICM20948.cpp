////////////////////////////////////////////////////////////////////////////
//
//  This file is part of RTIMULib
//
//  Permission is hereby granted, free of charge, to any person obtaining a copy of
//  this software and associated documentation files (the "Software"), to deal in
//  the Software without restriction, including without limitation the rights to use,
//  copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the
//  Software, and to permit persons to whom the Software is furnished to do so,
//  subject to the following conditions:
//
//  The above copyright notice and this permission notice shall be included in all
//  copies or substantial portions of the Software.
//
//  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
//  INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A
//  PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT
//  HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION
//  OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
//  SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

#include "RTHumidityICM20948.h"
#include "RTHumidityDefs.h"

RTHumidityICM20948::RTHumidityICM20948(RTIMUSettings *settings) : RTHumidity(settings)
{
    m_temperatureValid = false;
 }

RTHumidityICM20948::~RTHumidityICM20948()
{
}

bool RTHumidityICM20948::humidityInit()
{
    m_humidityAddr = m_settings->m_I2CSlaveAddress;

    return true;
}


bool RTHumidityICM20948::humidityRead(RTIMU_DATA& data)
{
    unsigned char temp_out_h, temp_out_l;
    uint16_t temp_out;


    data.humidityValid = false;
    data.humidity = 0;

    if (!m_settings->HALRead(m_humidityAddr, ICM20948_TEMP_OUT_H, 1, &temp_out_h, "Failed to read ICM20948 temperature high"))
        return false;

    if (!m_settings->HALRead(m_humidityAddr, ICM20948_TEMP_OUT_L, 1, &temp_out_l, "Failed to read ICM20948 temperature low"))
        return false;

    temp_out = (temp_out_h << 8) | (temp_out_l);


    m_temperature = ((temp_out - ICM20948_ROOM_TEMP_OFFSET) / ICM20948_TEMP_SENSITIVITY) + 21.0;
    m_temperatureValid = true;

    data.temperatureValid = m_temperatureValid;
    data.temperature = m_temperature;

    return true;
}
