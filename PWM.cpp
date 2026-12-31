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

#include "PWM.h"
#include <thread>
#include <chrono>
#include <string>
#include <fstream>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <climits>
#include <iterator>
#include <vector>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>
#include <atomic>
#include "PowerBoxLogging.h"

/* Separate, so a missing chip (e.g. PIO overlay) does not stop healthy chips from
 * waiting for udev. Each channel waits at most 2 s for its export and 2 s for
 * udev; after the first export timeout and the first udev timeout in the process
 * no further channel waits for that (scan under the global mutex) */
static std::atomic<bool> g_exportTimedOut{false};
static std::atomic<bool> g_udevTimedOut{false};
static const std::chrono::milliseconds EXPORT_TIMEOUT{2000};
static const std::chrono::milliseconds EXPORT_POLL{50};

static const std::string PWM_CLASS = "/sys/class/pwm/";

/* Device tree property: big endian 32 bit cells */
static std::vector<uint32_t> ReadCells(const std::string& path)
{
    std::ifstream ifs(path, std::ios::binary);
    std::string data((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    std::vector<uint32_t> cells;
    for(size_t i = 0; i + 4 <= data.size(); i += 4)
    {
        cells.push_back(((uint32_t)(uint8_t)data[i] << 24) | ((uint32_t)(uint8_t)data[i + 1] << 16) |
                        ((uint32_t)(uint8_t)data[i + 2] << 8) | (uint32_t)(uint8_t)data[i + 3]);
    }
    return cells;
}

/* Device tree property: list of zero terminated strings */
static bool IsCompatible(const std::string& node, const std::string& compatible)
{
    std::ifstream ifs(node + "/compatible", std::ios::binary);
    std::string entry;
    while(std::getline(ifs, entry, '\0'))
    {
        if(entry == compatible)
        {
            return true;
        }
    }
    return false;
}

static bool IsChip(const std::string& spec, const std::string& node)
{
    if(spec == PWM::RP1_PWM0)
    {
        // reg = <address (2 cells) size (2 cells)>. The second block of the same
        // type (0x4009c000) belongs to the fan.
        std::vector<uint32_t> reg = ReadCells(node + "/reg");
        return IsCompatible(node, "raspberrypi,rp1-pwm") && reg.size() >= 2 && reg[1] == 0x40098000u;
    }

    // gpios = <controller pin flags>
    uint32_t pin = spec == PWM::RP1_PIO_GPIO12 ? 12 : 16;
    std::vector<uint32_t> gpios = ReadCells(node + "/gpios");
    return IsCompatible(node, "raspberrypi,pwm-pio-rp1") && gpios.size() >= 2 && gpios[1] == pin;
}

PWM::PWM(const char* chip, int ch)
{
    this->spec_ = chip;
    this->byNode_ = this->spec_ == RP1_PWM0 || this->spec_ == RP1_PIO_GPIO12 || this->spec_ == RP1_PIO_GPIO16;
    if(!this->byNode_)
    {
        this->chip_ = PWM_CLASS + this->spec_;
    }
    this->channel_ = ch;
    this->exported_ = false;
    this->exportErrorLogged_ = false;
}

PWM::~PWM(void)
{
}

bool PWM::findChip_(void) const
{
    if(!this->byNode_)
    {
        return true;
    }

    // Found before and still there. The directory of the device is used, not
    // /sys/class/pwm/pwmchipN: a number may belong to another chip later.
    if(!this->chip_.empty() && access(this->chip_.c_str(), F_OK) == 0)
    {
        return true;
    }
    this->chip_.clear();

    DIR* dir = opendir(PWM_CLASS.c_str());
    if(dir == nullptr)
    {
        return false;
    }

    std::string found, name;
    int count = 0;
    while(const dirent* entry = readdir(dir))
    {
        if(std::strncmp(entry->d_name, "pwmchip", 7) != 0)
        {
            continue;
        }
        std::string path = PWM_CLASS + entry->d_name;
        char real[PATH_MAX];
        if(IsChip(this->spec_, path + "/device/of_node") && realpath(path.c_str(), real) != nullptr)
        {
            ++count;
            found = real;
            name = entry->d_name;
        }
    }
    closedir(dir);

    if(count != 1)
    {
        return false;
    }

    this->chip_ = found;
    PB_INFO("PWM %s is %s", this->spec_.c_str(), name.c_str());
    return true;
}

bool PWM::exists(void) const
{
    if(!this->findChip_())
    {
        return false;
    }

    struct stat st;
    return stat((this->chip_ + "/pwm" + std::to_string(this->channel_)).c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

bool PWM::writable_(void) const
{
    // udev changes group and mode of all attributes, not in a fixed order
    const std::string ch = this->chip_ + "/pwm" + std::to_string(this->channel_);
    return access((ch + "/period").c_str(), W_OK) == 0 &&
           access((ch + "/duty_cycle").c_str(), W_OK) == 0 &&
           access((ch + "/enable").c_str(), W_OK) == 0;
}

bool PWM::setExport(bool wait)
{
    // The channel is gone if the driver or overlay was reloaded
    if(this->exported_ && this->exists())
    {
        return true;
    }
    this->exported_ = false;

    const std::string name = this->spec_ + "/pwm" + std::to_string(this->channel_);

    // Already exported (e.g. by an earlier process): keep it as it is, no wait
    if(this->exists())
    {
        this->exported_ = true;
        if(!this->writable_())
        {
            PB_ERROR("PWM %s is not writable (udev rule for /sys/class/pwm, group gpio?)", name.c_str());
        }
        return true;
    }

    // The chip or the permission for export may not be there yet at boot
    const bool waitExport = wait && !g_exportTimedOut;
    const auto exportDeadline = std::chrono::steady_clock::now() + (waitExport ? EXPORT_TIMEOUT : std::chrono::milliseconds(0));
    for(;;)
    {
        if(this->findChip_() &&
           (this->write_(this->chip_ + "/export", std::to_string(this->channel_)) || this->exists()))
        {
            break;
        }
        if(std::chrono::steady_clock::now() >= exportDeadline)
        {
            if(waitExport)
            {
                g_exportTimedOut = true;
            }
            // Retries keep failing the same way: report it once as error
            if(!this->exportErrorLogged_)
            {
                if(this->findChip_())
                {
                    PB_ERROR("PWM %s could not be exported (PWM overlay loaded? permission for %s/export?)", name.c_str(), this->chip_.c_str());
                }
                else
                {
                    PB_ERROR("PWM %s: chip not found in the device tree, or not unique (PWM overlay loaded?), not used", name.c_str());
                }
                this->exportErrorLogged_ = true;
            }
            else
            {
                PB_DEBUG("PWM %s could not be exported", name.c_str());
            }
            return false;
        }
        std::this_thread::sleep_for(EXPORT_POLL);
    }

    this->exported_ = true;

    // udev makes the attributes group writable shortly after the export: own
    // deadline from the export on, so a late chip still gets its udev time
    const bool waitUdev = wait && !g_udevTimedOut;
    const auto udevDeadline = std::chrono::steady_clock::now() + (waitUdev ? EXPORT_TIMEOUT : std::chrono::milliseconds(0));
    while(!this->writable_())
    {
        if(std::chrono::steady_clock::now() >= udevDeadline)
        {
            if(waitUdev)
            {
                g_udevTimedOut = true;
            }
            if(wait)
            {
                PB_ERROR("PWM %s not writable after the export (udev rule for /sys/class/pwm, group gpio?)", name.c_str());
            }
            else
            {
                // A retry without waiting: udev is usually just not done yet
                PB_DEBUG("PWM %s not writable yet after the export", name.c_str());
            }
            break;
        }
        std::this_thread::sleep_for(EXPORT_POLL);
    }

    return true;
}

bool PWM::setPeriod(unsigned int period_ns)
{
    return this->write_(this->chip_ + "/pwm" + std::to_string(this->channel_) + "/period", std::to_string(period_ns));
}

bool PWM::setDutyCycle(unsigned int duty_ns)
{
    return this->write_(this->chip_ + "/pwm" + std::to_string(this->channel_) + "/duty_cycle", std::to_string(duty_ns));
}

bool PWM::setState(bool state)
{
    return this->write_(this->chip_ + "/pwm" + std::to_string(this->channel_) + "/enable", state ? "1" : "0");
}

unsigned int PWM::getPeriod(void) const
{
    std::string val = this->read_(this->chip_ + "/pwm" + std::to_string(this->channel_) + "/period");
    // strtoul instead of std::stoul, this runs in device threads and must not throw
    return val.empty() ? 0 : (unsigned int)std::strtoul(val.c_str(), nullptr, 10);
}

bool PWM::readPeriod(unsigned int& period_ns) const
{
    std::string val = this->read_(this->chip_ + "/pwm" + std::to_string(this->channel_) + "/period");
    if(val.empty())
    {
        return false;
    }
    period_ns = (unsigned int)std::strtoul(val.c_str(), nullptr, 10);
    return true;
}

unsigned int PWM::getDutyCycle(void) const
{
    std::string val = this->read_(this->chip_ + "/pwm" + std::to_string(this->channel_) + "/duty_cycle");
    // strtoul instead of std::stoul, this runs in device threads and must not throw
    return val.empty() ? 0 : (unsigned int)std::strtoul(val.c_str(), nullptr, 10);
}

int PWM::getState(void) const
{
    std::string val = this->read_(this->chip_ + "/pwm" + std::to_string(this->channel_) + "/enable");
    return val == "1";
}

std::string PWM::read_(const std::string& path) const
{
    std::ifstream ifs(path);
    if(!ifs)
    {
        return "";
    }

    std::string val;
    ifs >> val;

    return val;
}

bool PWM::write_(const std::string& path, const std::string& val)
{
    // No chip: the path would not be in sysfs
    if(this->chip_.empty())
    {
        return false;
    }

    std::ofstream ofs(path);
    if(!ofs)
    {
        return false;
    }

    ofs << val;

    // sysfs reports rejected values (EINVAL, EBUSY) from write(2), which the
    // stream only issues when it is flushed: close explicitly and check
    ofs.close();
    return !ofs.fail();
}