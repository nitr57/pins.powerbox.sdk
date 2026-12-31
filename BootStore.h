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

#ifndef BOOT_STORE_H
#define BOOT_STORE_H

#include "ErrorThrottle.h"
#include "PowerBoxLogging.h"
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

namespace PowerBox
{
    /* Small state files that are valid for one Linux boot. They are in /run/lock,
     * a tmpfs (cleared at every boot), and hold the boot id, which protects
     * against a /run/lock that is not. */
    inline std::string ReadBootId(void)
    {
        std::ifstream ifs("/proc/sys/kernel/random/boot_id");
        std::string id;
        ifs >> id;
        return id;
    }

    /* Replaces the file atomically (temp file + rename), so a reader never sees a
     * partial one; readable for every user (root and a normal user may both start
     * the SDK). The temp file is created exclusively (never follows or reuses an
     * existing path in the world writable directory); a leftover is removed once.
     * On failure error says why. */
    inline bool WriteBootFile(const std::string &path, const std::string &data, std::string &error)
    {
        const std::string tmp = path + "." + std::to_string(getpid());
        const int flags = O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC;
        int fd = open(tmp.c_str(), flags, 0644);
        if(fd < 0 && errno == EEXIST)
        {
            unlink(tmp.c_str());
            fd = open(tmp.c_str(), flags, 0644);
        }
        if(fd < 0)
        {
            error = strerror(errno);
            return false;
        }

        ssize_t written = write(fd, data.c_str(), data.size());
        bool ok = written == (ssize_t)data.size();
        if(!ok)
        {
            error = written < 0 ? strerror(errno) : "short write";
        }
        fchmod(fd, 0644);
        close(fd);

        if(ok && rename(tmp.c_str(), path.c_str()) != 0)
        {
            error = strerror(errno);
            ok = false;
        }
        if(!ok)
        {
            unlink(tmp.c_str());
        }
        return ok;
    }

    /* Over current lockouts of the dew ports (bit i = port i), kept over a restart
     * of the process until the next Linux boot: auto mode would otherwise switch a
     * faulty heater on again after every restart. Not thread safe. */
    class DewLockStore
    {
        public:
            explicit DewLockStore(const std::string &path) : path_(path) {}

            /* Lockouts saved in this boot, 0 = none */
            unsigned load(const std::string &bootId)
            {
                this->bootId_ = bootId;
                this->saved_ = 0;

                std::ifstream ifs(this->path_);
                std::string id;
                unsigned mask = 0;
                if(!bootId.empty() && (ifs >> id >> mask) && id == bootId)
                {
                    this->saved_ = mask;
                }
                return this->saved_;
            }

            /* Writes only a change. A failed write is retried by the next call. */
            void save(unsigned mask)
            {
                if(mask == this->saved_ || this->bootId_.empty())
                {
                    return;
                }

                std::string error;
                if(!WriteBootFile(this->path_, this->bootId_ + " " + std::to_string(mask) + "\n", error))
                {
                    if(this->error_.fail())
                    {
                        PB_ERROR("Over current lockout of the dew ports could not be saved in %s (%s), retried: a restart uses the old one", this->path_.c_str(), error.c_str());
                    }
                    return;
                }

                this->saved_ = mask;
                if(this->error_.succeed())
                {
                    PB_INFO("Over current lockout of the dew ports saved");
                }
            }

        private:
            std::string path_;
            std::string bootId_;
            unsigned saved_ = 0;
            ErrorThrottle error_;
    };
} /* namespace PowerBox */

#endif /* BOOT_STORE_H */
