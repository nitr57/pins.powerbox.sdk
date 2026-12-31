/* *******************************************************************************
 * MIT License
 *
 * Copyright (c) 2026 Nico Trost
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 * **************************************************************************** */

#ifndef PWM_H
#define PWM_H

#include <string>

class PWM
{
    public:
        /* The chip numbers (pwmchipN) follow the order in which the kernel finds
         * the chips and change with other overlays (e.g. a fan). These chips are
         * found by their device tree node instead: */
        static constexpr const char* RP1_PWM0 = "rp1-pwm0";              // RP1 hardware PWM of GPIO12-19
        static constexpr const char* RP1_PIO_GPIO12 = "rp1-pio-gpio12";  // dtoverlay=pwm-pio,gpio=12
        static constexpr const char* RP1_PIO_GPIO16 = "rp1-pio-gpio16";  // dtoverlay=pwm-pio,gpio=16

        /* chip: one of the names above, or a fixed "pwmchipN". A chip that is not
         * found, or not unique, is never replaced by another one: all accesses
         * fail, and it is searched again by exists() and setExport(). */
        PWM(const char* chip, int ch);
        ~PWM(void);

        /* Exports the channel. With wait = true a failing export is retried for
         * up to 2 s (chip not there yet), and after a successful export it waits
         * up to 2 s until udev made period/duty_cycle/enable writable. After the
         * first export timeout in the process further exports do not wait, after
         * the first udev timeout no further channel waits for udev. An already
         * exported channel is used as it is. */
        bool setExport(bool wait = true);

        /* The channel is exported (pwmN exists) */
        bool exists(void) const;

        bool setPeriod(unsigned int period_ns);
        bool setDutyCycle(unsigned int duty_ns);
        bool setState(bool state);

        unsigned int getPeriod(void) const;
        /* false if the period could not be read (getPeriod() reads 0 then) */
        bool readPeriod(unsigned int& period_ns) const;
        unsigned int getDutyCycle(void) const;
        int getState(void) const;

    private:
        /* Finds the chip if needed, false if it is not there (or not unique) */
        bool findChip_(void) const;
        bool writable_(void) const;
        std::string read_(const std::string& path) const;
        bool write_(const std::string& path, const std::string& val);

        std::string spec_;          // chip as given to the constructor
        bool byNode_;               // found by the device tree node
        mutable std::string chip_;  // its sysfs directory, empty = not found
        int channel_;
        bool exported_;
        bool exportErrorLogged_;
};

#endif /* PWM_H */