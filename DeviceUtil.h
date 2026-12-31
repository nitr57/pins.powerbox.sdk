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

#ifndef DEVICE_UTIL_H
#define DEVICE_UTIL_H

#include "PowerBoxLogging.h"
#include <json/json.h>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fstream>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <fcntl.h>
#include <unistd.h>

/* Helpers shared by the Raspberry Pi based devices. None of them throws: they run
 * inside SDK API calls and device threads, where an escaping C++ exception
 * terminates the host process (NINA) */

namespace PowerBox
{
    enum class SettingsLoad
    {
        Missing,    /* file does not exist yet */
        Invalid,    /* file exists, but cannot be read or is not a valid JSON object */
        Ok
    };

    /* Settings files that could not be used. The defaults are in use then, and the
     * next save must not destroy the settings of the user: SaveSettingsFile keeps
     * the old file as <path>.bak first. */
    struct UnusableSettings
    {
        std::mutex mutex;
        std::set<std::string> paths;
    };

    inline UnusableSettings &GetUnusableSettings(void)
    {
        static UnusableSettings unusable;
        return unusable;
    }

    inline void MarkSettingsFile(const char *path, bool usable)
    {
        UnusableSettings &unusable = GetUnusableSettings();
        std::lock_guard<std::mutex> lock(unusable.mutex);
        if (usable)
        {
            unusable.paths.erase(path);
        }
        else
        {
            unusable.paths.insert(path);
        }
    }

    inline bool IsSettingsFileUsable(const char *path)
    {
        UnusableSettings &unusable = GetUnusableSettings();
        std::lock_guard<std::mutex> lock(unusable.mutex);
        return unusable.paths.count(path) == 0;
    }

    /* Reads the whole file, returns 0 or the errno */
    inline int ReadWholeFile(const char *path, std::string &content)
    {
        int fd = ::open(path, O_RDONLY | O_CLOEXEC);
        if (fd < 0)
        {
            return errno;
        }

        char buffer[4096];
        ssize_t n;
        int err = 0;
        while ((n = ::read(fd, buffer, sizeof(buffer))) != 0)
        {
            if (n > 0)
            {
                content.append(buffer, (size_t)n);
            }
            else if (errno != EINTR)
            {
                err = errno;
                break;
            }
        }
        ::close(fd);
        return err;
    }

    /* Parses a JSON settings file into root, which must be a JSON object. Only a
     * file that does not exist is Missing (created with defaults by the caller) */
    inline SettingsLoad LoadSettingsFile(const char *path, Json::Value &root)
    {
        MarkSettingsFile(path, true);

        std::string content;
        int err = ReadWholeFile(path, content);
        if (err == ENOENT)
        {
            return SettingsLoad::Missing;
        }
        if (err != 0)
        {
            PB_ERROR("Cannot read settings file %s, using defaults (%s)", path, strerror(err));
            MarkSettingsFile(path, false);
            return SettingsLoad::Invalid;
        }

        try
        {
            Json::CharReaderBuilder builder;
            std::string errs;
            std::istringstream stream(content);
            if (!Json::parseFromStream(builder, stream, &root, &errs) || !root.isObject())
            {
                PB_ERROR("Invalid settings file %s, using defaults (%s)", path, errs.c_str());
                MarkSettingsFile(path, false);
                return SettingsLoad::Invalid;
            }
        }
        catch (const std::exception &e)
        {
            PB_ERROR("Cannot read settings file %s, using defaults (%s)", path, e.what());
            MarkSettingsFile(path, false);
            return SettingsLoad::Invalid;
        }

        return SettingsLoad::Ok;
    }

    /* Stored sensor offset, 0 if it is not a number in the range of PBSetConfig */
    inline float CheckedOffset(const char *name, float offset)
    {
        if (!(offset >= -12.5f && offset <= 12.5f))
        {
            PB_ERROR("Stored %s offset %.2f out of range [-12.5, 12.5], using 0", name, offset);
            return 0.f;
        }
        return offset;
    }

    /* Writes root to a temp file, syncs it and renames it over path, so a power
     * loss during the write cannot leave a truncated settings file behind. A file
     * that could not be used when it was loaded is kept as <path>.bak. */
    inline bool SaveSettingsFile(const char *path, const Json::Value &root)
    {
        std::string content;
        try
        {
            Json::StreamWriterBuilder builder;
            content = Json::writeString(builder, root);
        }
        catch (const std::exception &e)
        {
            PB_ERROR("Cannot serialize settings for %s (%s)", path, e.what());
            return false;
        }

        std::string tmpPath = std::string(path) + ".tmp";
        int fd = ::open(tmpPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (fd < 0)
        {
            PB_ERROR("Cannot open %s", tmpPath.c_str());
            return false;
        }

        bool ok = ::write(fd, content.data(), content.size()) == (ssize_t)content.size();
        ok = (::fsync(fd) == 0) && ok;
        ok = (::close(fd) == 0) && ok;

        /* The existing file could not be used: never replaced without a copy */
        const std::string backup = std::string(path) + ".bak";
        const bool keepOld = ok && !IsSettingsFileUsable(path);
        bool kept = false;
        if (keepOld)
        {
            kept = std::rename(path, backup.c_str()) == 0;
            if (!kept && errno != ENOENT)
            {
                PB_ERROR("Settings not saved: the unusable file %s could not be kept as %s (%s)", path, backup.c_str(), strerror(errno));
                std::remove(tmpPath.c_str());
                return false;
            }
        }

        if (!ok || std::rename(tmpPath.c_str(), path) != 0)
        {
            PB_ERROR("Failed to write settings file %s", path);
            if (kept)
            {
                std::rename(backup.c_str(), path);
            }
            std::remove(tmpPath.c_str());
            return false;
        }

        if (keepOld)
        {
            MarkSettingsFile(path, true);
            if (kept)
            {
                PB_ERROR("The unusable settings file was kept as %s, the settings in use were saved in %s", backup.c_str(), path);
            }
        }

        return true;
    }

    /* SoC temperature in degrees, or fallback if it cannot be read */
    inline float ReadCoreTemp(float fallback)
    {
        std::ifstream ifs("/sys/class/thermal/thermal_zone0/temp");
        std::string line;
        if (!ifs || !std::getline(ifs, line))
        {
            return fallback;
        }

        /* The file holds millidegrees; strtol instead of std::stoi so an empty or
         * garbled read cannot throw */
        char *end = nullptr;
        long milli = std::strtol(line.c_str(), &end, 10);
        if (end == line.c_str())
        {
            return fallback;
        }

        return milli / 1000.f;
    }

    /* Last 7 characters of the serial, or the whole serial if it is shorter */
    inline std::string ShortSerial(const std::string &serial)
    {
        return serial.length() >= 7 ? serial.substr(serial.length() - 7) : serial;
    }

} /* namespace PowerBox */

#endif /* DEVICE_UTIL_H */
