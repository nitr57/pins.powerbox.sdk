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

#include "MCP320X.h"
#include "common.h"
#include "SPIBus.h"
#include "GPIOManager.h"
#include <thread>
#include <chrono>
#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>

namespace PowerBox
{
    static constexpr uint32_t SPI_SPEED = 1000000;

    template <uint8_t NCH, uint8_t BIT>
    MCP320X_<NCH, BIT>::MCP320X_(const GPIOManager& gpio)
    {
        this->gpio_ = &gpio;
        this->init_ = false;
        this->v_ref_ = 0.0f;

        this->spi_ = new SPIBus("/dev/spidev0.0");
    }

    template <uint8_t NCH, uint8_t BIT>
    MCP320X_<NCH, BIT>::~MCP320X_(void)
    {
        if(this->spi_) {
            delete this->spi_;
            this->spi_ = nullptr;
        }
        this->init_ = false;
        this->v_ref_ = 0.0f;
    }

    template <uint8_t NCH, uint8_t BIT>
    void MCP320X_<NCH, BIT>::begin(float vRef)
    {
        // Also without a bus: it is opened later (see ready_), the measuring range
        // must be known then
        this->v_ref_ = vRef;
        this->last_ok_ = std::chrono::steady_clock::now();
        this->next_open_ = this->last_ok_ + REOPEN_INTERVAL;

        if (!this->spi_->isConnected()) {
            PB_ERROR("MCP320X: SPI bus not available, no current / voltage measurement and no over current check of the 12 V side (retried)");
            this->read_error_.fail();
            this->init_ = false;
            return;
        }

        this->spi_->begin(SPI_SPEED, 8, 0);
        this->init_ = true;
    }

    template <uint8_t NCH, uint8_t BIT>
    bool MCP320X_<NCH, BIT>::ready_(void) const
    {
        if (this->init_) {
            return true;
        }

        auto now = std::chrono::steady_clock::now();
        if (now < this->next_open_) {
            return false;
        }
        this->next_open_ = now + REOPEN_INTERVAL;

        if (!this->spi_->reopen()) {
            return false;
        }
        this->spi_->begin(SPI_SPEED, 8, 0);
        this->last_ok_ = now;
        this->init_ = true;
        return true;
    }

    template <uint8_t NCH, uint8_t BIT>
    bool MCP320X_<NCH, BIT>::failed_(void) const
    {
        // Every sample of every port would log: rate limited
        if (this->read_error_.fail()) {
            PB_ERROR("MCP320X: ADC not readable, no current / voltage measurement and no over current check of the 12 V side while it lasts (%u times)", this->read_error_.failures());
        }

        // Open, but nothing works for a while: open it again
        if (this->init_ && std::chrono::steady_clock::now() - this->last_ok_ > REOPEN_INTERVAL) {
            this->init_ = false;
        }
        return false;
    }

    template <uint8_t NCH, uint8_t BIT>
    uint8_t MCP320X_<NCH, BIT>::isConnected(void) const
    {
        return this->init_;
    }

    template <uint8_t NCH, uint8_t BIT>
    bool MCP320X_<NCH, BIT>::analogRead(uint8_t ch, uint16_t& raw) const
    {
        if (!this->ready_()) {
            return this->failed_();
        }

        std::vector<uint8_t> tx;
        std::vector<uint8_t> rx;

        // Build the SPI command (matches Python daemon)
        tx.push_back(NCH == 2 ? 0x01 : 0x06);
        tx.push_back(NCH == 2 ? (ch == 0 ? 0xA0 : 0xE0) : (ch << 6));
        tx.push_back(0x00);

        // Perform single SPI transaction with all 3 bytes
        if (!this->spi_->transfer(tx, rx) || rx.size() < 3) {
            return this->failed_();
        }

        this->last_ok_ = std::chrono::steady_clock::now();
        if (this->read_error_.succeed()) {
            PB_INFO("MCP320X: ADC readable again, currents are measured and checked");
        }

        // Extract the 12-bit result from bytes 1 and 2
        raw = ((rx[1] << 8) | rx[2]) & 0xFFF;
        return true;
    }

    template <uint8_t NCH, uint8_t BIT>
    float MCP320X_<NCH, BIT>::analogReadAverage(uint8_t ch, uint8_t n, uint16_t delay_us) const
    {
        uint32_t sum = 0;
        int valid = 0;

        // Ends early once more than half of the reads failed
        for(int i = 0; i < n && (i - valid) * 2 <= n; ++i)
        {
            uint16_t raw = 0;
            if(this->analogRead(ch, raw))
            {
                sum += raw;
                ++valid;
            }
            if(delay_us > 0)
            {
                std::this_thread::sleep_for(std::chrono::microseconds(delay_us));
            }
        }

        if(valid == 0 || (n - valid) * 2 > n)
        {
            return std::numeric_limits<float>::quiet_NaN();
        }

        // Average as whole mV, using the digital range and the reference voltage
        return std::floor((float)sum / valid * this->v_ref_ * 1e3f / (1 << BIT));
    }

    template <uint8_t NCH, uint8_t BIT>
    void MCP320X_<NCH, BIT>::analogReadStats(uint8_t ch, uint8_t count, uint16_t delay_us, SenseStats& stats) const
    {
        stats = SenseStats();

        // Valid samples only; ends early once more than half of the reads failed
        uint16_t raw[255];
        int n = 0;
        uint32_t sum = 0;
        uint16_t lo = 0xFFFF;
        uint16_t hi = 0;
        for(int i = 0; i < count && (i - n) * 2 <= count; ++i)
        {
            if(this->analogRead(ch, raw[n]))
            {
                sum += raw[n];
                lo = std::min(lo, raw[n]);
                hi = std::max(hi, raw[n]);
                ++n;
            }
            if(delay_us > 0)
            {
                std::this_thread::sleep_for(std::chrono::microseconds(delay_us));
            }
        }
        if(n == 0 || (count - n) * 2 > count)
        {
            return;
        }

        const uint16_t full = (1 << BIT) - 1;
        const uint16_t satLevel = (uint16_t)(full * 95 / 100);
        const float mV = this->v_ref_ * 1e3f / (1 << BIT);

        stats.n = n;
        stats.mean_mV = (float)sum / n * mV;
        stats.min_mV = lo * mV;
        stats.max_mV = hi * mV;

        // Upper cluster (on-phase of a chopped current), only with a clear spread
        // above the noise. Its median, so that a single spike does not set it.
        uint16_t upper[255];
        int nUpper = 0;
        if(hi - lo >= SPREAD_MIN)
        {
            uint16_t split = (uint16_t)((lo + hi) / 2);
            for(int i = 0; i < n; ++i)
            {
                if(raw[i] > split)
                {
                    upper[nUpper++] = raw[i];
                }
            }
        }
        if(nUpper > 0)
        {
            std::nth_element(upper, upper + nUpper / 2, upper + nUpper);
            stats.on_mV = upper[nUpper / 2] * mV;
            stats.on_count = nUpper;
        }

        for(int i = 0; i < n; ++i)
        {
            if(raw[i] >= satLevel)
            {
                ++stats.saturated;
            }
        }
    }

    template class MCP320X_<2, 12>;
    template class MCP320X_<4, 12>;
} /* namespace PowerBox */